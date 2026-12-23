#!/usr/bin/env python3
"""Client per il braccio 5-DOF (vedi docs/protocol.md). Solo libreria standard; per --serial serve pyserial.

Da riga di comando:
    braccio.py status
    braccio.py diag
    braccio.py arm                    # se la posa non e' nota dice dove mettere il braccio
    braccio.py arm --yes              # il braccio e' gia' in quella posa
    braccio.py move 0 120 --speed 0.3 --wait
    braccio.py pose 90 180 10 90 90
    braccio.py lookat 300 100 200
    braccio.py hold
    braccio.py bench 3                # prova un servo da solo, a impulsi in us
    braccio.py release --yes          # il braccio cade: va sostenuto

Come modulo:
    from braccio import Braccio
    with Braccio() as b:
        b.arm(); b.lookat(300, 0, 200, speed=0.4); b.wait_still()

Se il firmware ha un token, va in BRACCIO_TOKEN.

Codici di uscita: 0 ok, 1 comando rifiutato o fault, 2 argomenti sbagliati, 3 braccio non raggiungibile.
"""
import argparse
import base64
import hashlib
import json
import os
import select
import socket
import struct
import sys
import time

DEFAULT_HOST = os.environ.get("BRACCIO_HOST", "esp32-manipolatore.local")


class CommandError(Exception):
    """Il braccio ha risposto, ma ha rifiutato il comando. reply e' la risposta completa."""

    def __init__(self, message, reply=None):
        super().__init__(message)
        self.reply = reply or {}


class LinkError(Exception):
    """Braccio non raggiungibile o connessione caduta."""


class WebSocketLink:
    """Client WebSocket minimo (RFC 6455): solo messaggi di testo."""

    GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

    def __init__(self, host, timeout):
        name, _, port = host.partition(":")
        try:
            self.sock = socket.create_connection((name, int(port or 80)), timeout)
        except (OSError, ValueError) as e:
            raise LinkError(f"{host} non raggiungibile: {e}") from e
        self.buf = b""
        self.partial = b""
        try:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._handshake(host, timeout)
        except BaseException:
            self.sock.close()
            raise

    def _handshake(self, host, timeout):
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall((f"GET /ws HTTP/1.1\r\nHost: {host}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                           f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
        deadline = time.monotonic() + timeout
        while b"\r\n\r\n" not in self.buf:
            if not self._fill(deadline):
                raise LinkError("nessuna risposta all'handshake WebSocket")
        head, self.buf = self.buf.split(b"\r\n\r\n", 1)
        expected = base64.b64encode(hashlib.sha1((key + self.GUID).encode()).digest())
        if b" 101 " not in head.split(b"\r\n")[0] + b" " or expected not in head:
            raise LinkError("il server non accetta il WebSocket: " + head.split(b"\r\n")[0].decode(errors="replace"))

    def _fill(self, deadline):
        """Legge altri byte; False se scade il tempo."""
        left = deadline - time.monotonic()
        if left <= 0:
            return False
        self.sock.settimeout(left)
        try:
            data = self.sock.recv(4096)
        except socket.timeout:
            return False
        except OSError as e:
            raise LinkError(f"connessione caduta: {e}") from e
        if not data:
            raise LinkError("connessione chiusa dal braccio")
        self.buf += data
        return True

    def _frame(self):
        """Toglie dal buffer un frame completo: (fin, opcode, dati), oppure None."""
        b = self.buf
        if len(b) < 2:
            return None
        size, pos = b[1] & 0x7F, 2
        if size == 126:
            if len(b) < 4:
                return None
            size, pos = struct.unpack(">H", b[2:4])[0], 4
        elif size == 127:
            if len(b) < 10:
                return None
            size, pos = struct.unpack(">Q", b[2:10])[0], 10
        if len(b) < pos + size:
            return None
        self.buf = b[pos + size:]
        return bool(b[0] & 0x80), b[0] & 0x0F, b[pos:pos + size]

    def _send_frame(self, opcode, data):
        mask = os.urandom(4)
        size = len(data)
        head = bytes([0x80 | opcode]) + (bytes([0x80 | size]) if size < 126 else b"\xfe" + struct.pack(">H", size))
        self.sock.settimeout(2.0)
        try:
            self.sock.sendall(head + mask + bytes(c ^ mask[i % 4] for i, c in enumerate(data)))
        except OSError as e:
            raise LinkError(f"connessione caduta: {e}") from e

    def send(self, text):
        self._send_frame(0x1, text.encode())

    def receive(self, deadline):
        """Prossimo messaggio di testo, o None allo scadere."""
        while True:
            frame = self._frame()
            if frame is None:
                if not self._fill(deadline):
                    return None
                continue
            fin, opcode, data = frame
            if opcode == 0x8:
                raise LinkError("connessione chiusa dal braccio")
            if opcode == 0x9:
                self._send_frame(0xA, data)
            elif opcode in (0x0, 0x1):
                self.partial += data
                if fin:
                    data, self.partial = self.partial, b""
                    return data.decode(errors="replace")

    def close(self):
        try:
            self._send_frame(0x8, b"")
        except LinkError:
            pass
        self.sock.close()


class SerialLink:
    def __init__(self, port):
        try:
            import serial
        except ImportError as e:
            raise LinkError("per la seriale serve pyserial (pip install pyserial)") from e
        self.error = serial.SerialException
        try:
            # DTR e RTS restano ai valori predefiniti: sulla USB nativa dell'S3 certe combinazioni riavviano il chip,
            # e un riavvio spegne i servo.
            self.port = serial.Serial(port, 115200, timeout=0.05, write_timeout=2)
        except (OSError, ValueError) as e:  # SerialException deriva da OSError
            raise LinkError(f"{port} non disponibile: {e}") from e
        self.buf = b""

    def send(self, text):
        try:
            self.port.write(text.encode() + b"\n")
        except OSError as e:
            raise LinkError(f"seriale caduta: {e}") from e

    def receive(self, deadline):
        while True:
            line, sep, rest = self.buf.partition(b"\n")
            if sep:
                self.buf = rest
                if line.startswith(b"{"):  # le altre righe sono log
                    return line.decode(errors="replace")
                continue
            if time.monotonic() >= deadline:
                return None
            try:
                self.buf += self.port.read(max(1, self.port.in_waiting))
            except OSError as e:
                raise LinkError(f"seriale caduta: {e}") from e

    def close(self):
        self.port.close()


class Braccio:
    def __init__(self, host=DEFAULT_HOST, serial=None, timeout=3.0, token=None):
        self.timeout = timeout
        self.token = os.environ.get("BRACCIO_TOKEN", "") if token is None else token
        self.seen = None  # (uptime_ms del braccio, ora locale) dell'ultimo stato
        self.link = SerialLink(serial) if serial else WebSocketLink(host, timeout)
        self.req = 0

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        self.link.close()

    def _read(self, deadline):
        while True:
            text = self.link.receive(deadline)
            if text is None:
                return None
            try:
                message = json.loads(text)
            except ValueError:
                continue
            if isinstance(message, dict):
                if message.get("type") == "status":
                    self.seen = message["uptime_ms"], time.monotonic()
                return message

    def request(self, cmd, timeout=None, **fields):
        """Manda un comando e ne aspetta la risposta. CommandError se viene rifiutato."""
        fields = {k: v for k, v in fields.items() if v is not None}
        if cmd not in ("status", "diag", "hold", "release"):
            # Dice al braccio quanto e' recente cio' che sappiamo: un comando arrivato in ritardo viene scartato
            if self.seen is None or time.monotonic() - self.seen[1] > 0.5:
                self.status()
            fields["seen"] = self.seen[0]
        if self.token and cmd not in ("status", "diag", "hold"):
            fields["token"] = self.token
        self.req += 1
        self.link.send(json.dumps({"cmd": cmd, "req": self.req, **fields}))
        deadline = time.monotonic() + (timeout or self.timeout)
        while True:
            m = self._read(deadline)
            if m is None:
                raise LinkError(f"nessuna risposta a {cmd}")
            if m.get("req") != self.req:
                continue
            if m.get("type") == "ack" and not m.get("ok"):
                raise CommandError(m.get("error", "rifiutato"), m)
            return m

    def status(self):
        return self.request("status")

    def diag(self):
        return self.request("diag", timeout=max(self.timeout, 5.0))

    def arm(self, confirm=False, wait=True):
        """Accende i servo, un giunto alla volta. Con wait torna quando il braccio e' pronto (~2 s).

        Se la posa non e' nota serve confirm=True, dopo aver messo il braccio a mano negli angoli indicati
        (CommandError.reply["angles"], o status()["angles"]): altrimenti i giunti ci arrivano di scatto.
        """
        ack = self.request("arm", confirm=True if confirm else None)
        if not wait:
            return ack
        # Un hold durante l'accensione la sospende: resta "holding" con meno di 5 giunti accesi e scade il tempo
        return self._wait(lambda s: s["state"] in ("ready", "holding") and s["powered"] == 5, 5.0, "armamento")

    def hold(self):
        return self.request("hold")

    def release(self):
        """Toglie gli impulsi: il braccio puo' cadere. Se la risposta ha "pending" sono ancora attivi."""
        return self.request("release")

    def home(self, speed=None):
        return self.request("home", speed=speed)

    def move(self, joint, angle, speed=None):
        return self.request("move", id=joint, angle=angle, speed=speed)

    def pose(self, angles, speed=None):
        return self.request("pose", angles=list(angles), speed=speed)

    def ik(self, x, y, z, speed=None):
        return self.request("ik", x=x, y=y, z=z, speed=speed)

    def lookat(self, x, y, z, speed=None):
        return self.request("lookat", x=x, y=y, z=z, speed=speed)

    def track(self, angles):
        """Target continuo a 10-50 Hz. Aspetta la conferma, quindi un errore (es. hold) si vede subito."""
        return self.request("track", angles=list(angles))

    def bench(self, joint, us=None, confirm=False):
        """Un servo solo, a impulsi in us e passi di 100 al massimo. Senza us: posa di riposo, dove si accende sempre."""
        return self.request("bench", id=joint, us=us, confirm=True if confirm else None)

    def wait_still(self, timeout=60.0):
        return self._wait(lambda s: not s["moving"], timeout, "movimento")

    def _wait(self, done, timeout, what):
        deadline = time.monotonic() + timeout
        time.sleep(0.05)  # l'ordine parte al ciclo di controllo successivo (20 ms)
        while time.monotonic() < deadline:
            s = self.status()
            if s["state"] in ("fault", "disarmed"):
                raise CommandError(f"{what} interrotto: {s['fault'] or s['state']}")
            if done(s):
                return s
            time.sleep(0.1)
        raise CommandError(f"{what} non concluso entro {timeout:.0f} s")


BENCH_HELP = """comandi:  +20  -20  si sposta di tanti us (al massimo 100)
          Invio    ripete l'ultimo passo
          r        torna alla posa di riposo
          q        spegne il servo ed esce"""


def bench_session(b, joint):
    """Prova guidata di un servo. Finisce sempre spegnendolo, anche con Ctrl-C o dopo un errore."""
    try:
        b.bench(joint)
    except CommandError as e:
        if not e.reply.get("confirm_required"):
            raise
        start = e.reply
    else:
        raise CommandError("c'e' gia' una prova in corso: prima release --yes")
    print(f"J{joint} si accende di scatto nella sua posa di riposo: {start['angle']:.0f} gradi, {start['us']} us.\n"
          "Mettilo a mano li' vicino. Braccio sostenuto, area libera, mano sull'interruttore.")
    if input("Scrivi si per accenderlo: ").strip().lower() not in ("si", "sì", "s"):
        print("annullato")
        return 1
    us, step = start["us"], 0
    try:
        print(f"acceso sul canale {b.bench(joint, confirm=True)['channel']}\n{BENCH_HELP}")
        while True:
            print(f"J{joint}  {us:4d} us  (nominali {(us - 500) * 0.09:5.1f} gradi) > ", end="", flush=True)
            # Il firmware spegne dopo 60 s senza comandi: finche' questa finestra e' aperta si rinnova
            while not select.select([sys.stdin], [], [], 10)[0]:
                b.bench(joint, us)
            line = sys.stdin.readline()
            text = line.strip().lower()
            if not line or text == "q":
                return 0
            try:
                if text == "r":
                    target, step = start["us"], 0
                elif text:
                    if text[0] not in "+-":
                        raise ValueError
                    step = int(text)
                    target = us + step
                else:
                    target = us + step
            except ValueError:
                print(BENCH_HELP)
                continue
            try:
                b.bench(joint, target)
                us = target
                b.wait_still(10)
            except CommandError as e:
                step = 0
                state = b.status()
                if not state["bench"]:
                    raise
                print(f"rifiutato: {e}")
                us = state["bench"]["us"]
    except KeyboardInterrupt:
        print()
        return 0
    finally:
        try:
            reply = b.release()
            print(f"ATTENZIONE: {reply['warning']}" if reply.get("pending") else "servo spento")
        except (LinkError, CommandError) as e:
            print(f"NON so se il servo e' spento ({e}): togli i 5 V. Da solo si spegne entro 60 s.", file=sys.stderr)


def show_status(s):
    driver = "SIMULAZIONE (PCA9685 assente)" if s["sim"] else "PCA9685 ok" if s["driver"] else "PCA9685 assente"
    print(f"stato    {s['state']}{', in moto' if s['moving'] else ''}  [{driver}]")
    if s["fault"]:
        print(f"fault    {s['fault']}")
    if s["warning"]:
        print(f"avviso   {s['warning']}")
    if s.get("bench"):
        print("banco    J{id} a {us} us".format(**s["bench"]))
    elif not s["pose_known"]:
        print("posa     SCONOSCIUTA: prima di armare metti il braccio a mano in questi angoli")
    print("angoli  ", " ".join(f"{a:6.1f}" for a in s["angles"]), " (comandati, non misurati)")
    print("target  ", " ".join(f"{a:6.1f}" for a in s["target"]))
    print("punta    x={x:.1f} y={y:.1f} z={z:.1f} mm".format(**s["pos"]))
    print(f"acceso   da {s['uptime']} s")


def show_diag(d):
    def level(t):
        if not t:
            return "non eseguito"
        return ", ".join(f"{k.upper()} {'HIGH' if t[k] else 'LOW'}" for k in ("sda", "scl"))

    i2c, pca, ctl, system = d["i2c"], d["pca"], d["control"], d["system"]
    print(f"diagnosi       {d['diagnosis']}")
    print(f"linee a riposo {level({'sda': i2c['sda_high'], 'scl': i2c['scl_high']})}")
    print(f"con pull-down  ora: {level(i2c['pulldown_now'])}; all'avvio: {level(i2c['pulldown_boot'])}")
    print("indirizzi I2C ", (" ".join(i2c["found"]) or "nessuno") if i2c["scanned"] else "scansione non eseguita")
    print(f"PCA9685        MODE1 {pca['mode1'] or '-'}, PRESCALE {pca['prescale'] or '-'} (atteso {pca['prescale_expected']})")
    print(f"controllo      jitter max {ctl['jitter_max_us']} us, durata max {ctl['exec_max_us']} us, "
          f"ritardi {ctl['late_cycles']} su {ctl['cycles']} cicli")
    wifi = f"{system['ip']}, {system['rssi']} dBm" if system["wifi"] else "non connesso"
    print(f"sistema        ultimo riavvio: {system['reset_reason']}, heap {system['heap_free']} B, WiFi {wifi}")


def main(argv=None):
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--host", default=DEFAULT_HOST, help="nome o IP (o variabile BRACCIO_HOST), predefinito %(default)s")
    common.add_argument("--serial", metavar="PORTA", help="usa la seriale, es. /dev/ttyACM0")
    common.add_argument("--timeout", type=float, default=3.0)
    common.add_argument("--json", action="store_true", help="stampa la risposta grezza")
    motion = argparse.ArgumentParser(add_help=False)
    motion.add_argument("--speed", type=float, help="da 0.05 a 1")
    motion.add_argument("--wait", action="store_true", help="aspetta la fine del movimento")

    p = argparse.ArgumentParser(description="Comandi per il braccio 5-DOF")
    sub = p.add_subparsers(dest="cmd", required=True)
    for name, text in (("status", "stato attuale"), ("diag", "diagnostica I2C e del ciclo di controllo"),
                       ("arm", "accende i servo e aspetta che sia pronto"), ("hold", "ferma il braccio, servo accesi")):
        sub.add_parser(name, parents=[common], help=text)
    sub.choices["arm"].add_argument("--yes", action="store_true", help="il braccio e' gia' negli angoli indicati")
    r = sub.add_parser("release", parents=[common], help="spegne i servo: il braccio CADE")
    r.add_argument("--yes", action="store_true", help="conferma che il braccio e' sostenuto")
    sub.add_parser("home", parents=[common, motion], help="posa di riposo")
    sub.add_parser("bench", parents=[common], help="prova un servo da solo").add_argument("joint", type=int, choices=range(5))
    m = sub.add_parser("move", parents=[common, motion], help="muove un giunto")
    m.add_argument("joint", type=int)
    m.add_argument("angle", type=float)
    sub.add_parser("pose", parents=[common, motion], help="muove tutti i giunti").add_argument("angles", type=float, nargs=5)
    for name, text in (("ik", "porta la punta in un punto (mm)"), ("lookat", "punta la camera verso un punto (mm)")):
        q = sub.add_parser(name, parents=[common, motion], help=text)
        for axis in "xyz":
            q.add_argument(axis, type=float)
    a = p.parse_args(argv)

    if a.cmd == "release" and not a.yes:
        print("release spegne i servo e il braccio cade: sostienilo e ripeti con --yes", file=sys.stderr)
        return 2
    try:
        with Braccio(a.host, a.serial, a.timeout) as b:
            if a.cmd == "bench":
                return bench_session(b, a.joint)
            if a.cmd == "arm":
                reply = b.arm(confirm=a.yes)
            elif a.cmd in ("status", "diag", "hold", "release"):
                reply = getattr(b, a.cmd)()
            elif a.cmd == "home":
                reply = b.home(a.speed)
            elif a.cmd == "move":
                reply = b.move(a.joint, a.angle, a.speed)
            elif a.cmd == "pose":
                reply = b.pose(a.angles, a.speed)
            else:
                reply = getattr(b, a.cmd)(a.x, a.y, a.z, a.speed)
            if getattr(a, "wait", False):
                reply = b.wait_still()
    except CommandError as e:
        print(f"errore: {e}", file=sys.stderr)
        if e.reply.get("confirm_required"):
            print("angoli J0-J4: " + "  ".join(f"{x:.0f}" for x in e.reply["angles"]) + "\npoi: braccio.py arm --yes", file=sys.stderr)
        if e.reply.get("auth_required"):
            print("imposta il token in BRACCIO_TOKEN", file=sys.stderr)
        return 1
    except LinkError as e:
        print(f"errore: {e}", file=sys.stderr)
        return 3

    if reply.get("pending"):
        print(f"ATTENZIONE: {reply['warning']}", file=sys.stderr)
        return 1
    if a.json:
        print(json.dumps(reply, ensure_ascii=False))
    elif reply["type"] == "status":
        show_status(reply)
    elif reply["type"] == "diag":
        show_diag(reply)
    else:
        extra = {k: v for k, v in reply.items() if k not in ("type", "req", "ok")}
        print(f"{a.cmd}: ok" + (f"  {json.dumps(extra)}" if extra else ""))
    return 1 if a.cmd == "status" and reply["state"] == "fault" else 0


if __name__ == "__main__":
    sys.exit(main())
