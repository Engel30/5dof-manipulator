#!/usr/bin/env python3
"""Un braccio finto per provare la pagina senza hardware: http://127.0.0.1:8765

Serve gli stessi file dell'ESP32 (tools/genera_web.py) e fa girare su PC il firmware vero, compilato con i sostituti di
test/test_firmware/fake: stati, limiti, IK e zone vietate sono quelli reali, solo il PCA9685 e' simulato.
Ascolta solo su 127.0.0.1 e non si collega mai al braccio.

    python3 tools/braccio_finto.py                   # PCA9685 presente, si parte da disarmed
    python3 tools/braccio_finto.py --senza-pca       # arm parte in simulazione
    python3 tools/braccio_finto.py --token prova     # il firmware chiede il token
    BRACCIO_HOST=127.0.0.1:8765 python3 tools/braccio.py status    # vale anche per il client

Incidenti, da un altro terminale (curl) o dalla barra del browser:
    /_finto/bus/0   il PCA9685 smette di rispondere      /_finto/bus/1   torna
    /_finto/reset   il PCA9685 si riavvia: fault         /_finto/muto/1  il braccio tace (0: riprende)
    /_finto/cade    chiude tutte le connessioni          /_finto/ricevuti  gli ultimi comandi, in JSON

Serve g++ e ArduinoJson, che scarica `pio test -e native` (o `pio run`). Le modifiche a web/ si vedono ricaricando.
"""
import argparse
import asyncio
import base64
import hashlib
import json
import re
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import genera_web  # noqa: E402

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def compile_firmware():
    out = ROOT / ".pio/finto"
    json_lib = next((p for p in ROOT.glob(".pio/libdeps/*/ArduinoJson/src")), None)
    if not json_lib:
        sys.exit("manca ArduinoJson: esegui prima `pio test -e native`")
    fake = ROOT / "test/test_firmware/fake"
    sources = [ROOT / "tools/finto/finto.cpp", fake / "hal.cpp", *(ROOT / "lib/arm_core/src").glob("*.cpp")]
    sources += [ROOT / f"src/{n}.cpp" for n in ("Controller", "Commander", "Protocol", "Pca9685")]
    headers = [p for d in ("include", "lib", "test/test_firmware/fake") for p in (ROOT / d).rglob("*.h")]
    if out.exists() and out.stat().st_mtime > max(p.stat().st_mtime for p in sources + headers if p.name != "WebAssets.h"):
        return out
    print("compilo il firmware per PC...", flush=True)
    out.parent.mkdir(exist_ok=True)
    subprocess.run(["g++", "-std=gnu++17", "-O1", f"-I{fake}", f"-I{ROOT / 'include'}", f"-I{ROOT / 'lib/arm_core/src'}",
                    f"-I{json_lib}", *map(str, sources), "-pthread", "-o", str(out)], check=True)
    return out


def frame(data, opcode=1):
    n = len(data)
    return bytes([0x80 | opcode]) + (bytes([n]) if n < 126 else b"\x7e" + struct.pack(">H", n)) + data


class Finto:
    def __init__(self, firmware):
        self.firmware, self.clients, self.last_id = firmware, {}, 0
        self.config, self.mute, self.received = b"{}", False, []

    async def pump(self):
        """Dal firmware ai browser."""
        while line := await self.firmware.stdout.readline():
            who, _, text = line.rstrip(b"\n").partition(b"\t")
            if who == b"config":
                self.config = text
            elif not self.mute:
                for client, writer in list(self.clients.items()):
                    if int(who) in (0, client):
                        writer.write(frame(text))

    def tell(self, who, text):
        self.firmware.stdin.write(f"{who}\t{text}\n".encode())

    async def handle(self, reader, writer):
        try:
            head = (await reader.readuntil(b"\r\n\r\n")).decode("latin-1")
            path = head.split()[1].split("?")[0]
            headers = {k.lower(): v for k, v in re.findall(r"^([\w-]+): *(.*?)\r$", head, re.M)}
            # Lo stesso controllo del firmware: niente pagine di altri siti
            if "origin" in headers and headers["origin"].lower() != "http://" + headers.get("host", "").lower():
                self.reply(writer, "403 Forbidden", "text/plain", b"")
            elif path == "/ws":
                await self.websocket(reader, writer, headers)
            else:
                self.http(writer, path, headers)
            await writer.drain()
        except (asyncio.IncompleteReadError, ConnectionError):
            pass
        finally:
            writer.close()

    def reply(self, writer, status, kind, body, extra=()):
        lines = [f"HTTP/1.1 {status}", f"Content-Type: {kind}", f"Content-Length: {len(body)}", "Connection: close", *extra]
        writer.write(("\r\n".join(lines) + "\r\n\r\n").encode() + body)

    def http(self, writer, path, headers):
        if path == "/config":
            return self.reply(writer, "200 OK", "application/json", self.config)
        if path.startswith("/_finto/"):
            return self.stage(writer, path.split("/")[2:])
        for a in genera_web.build(ROOT):
            if a["path"] != path:
                continue
            cache = "public, max-age=31536000, immutable" if a["immutable"] else "no-cache"
            extra = [f'ETag: "{a["etag"]}"', f"Cache-Control: {cache}"]
            if headers.get("if-none-match") == f'"{a["etag"]}"':
                return self.reply(writer, "304 Not Modified", a["type"], b"", extra)
            return self.reply(writer, "200 OK", a["type"], a["data"], extra + ["Content-Encoding: gzip"])
        self.reply(writer, "404 Not Found", "text/plain", b"non trovato")

    def stage(self, writer, words):
        body = b"ok"
        if words[0] == "bus":
            self.tell("!", f"bus {words[1]}")
        elif words[0] == "reset":
            self.tell("!", "reset")
        elif words[0] == "muto":
            self.mute = words[1] == "1"
        elif words[0] == "cade":
            for w in self.clients.values():
                w.close()
        elif words[0] == "ricevuti":
            body, self.received = json.dumps(self.received).encode(), []
        self.reply(writer, "200 OK", "application/json", body)

    async def websocket(self, reader, writer, headers):
        accept = base64.b64encode(hashlib.sha1((headers["sec-websocket-key"] + GUID).encode()).digest()).decode()
        writer.write(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                      f"Sec-WebSocket-Accept: {accept}\r\n\r\n").encode())
        self.last_id += 1
        me = self.last_id
        self.clients[me] = writer
        try:
            while True:
                first, second = await reader.readexactly(2)
                size = second & 127
                if size == 126:
                    size = struct.unpack(">H", await reader.readexactly(2))[0]
                mask = await reader.readexactly(4)
                data = bytes(c ^ mask[i % 4] for i, c in enumerate(await reader.readexactly(size)))
                if first & 15 == 8:
                    break
                if first & 15 == 1:
                    text = data.decode().replace("\n", " ")
                    self.received = (self.received + [json.loads(text)])[-500:]
                    if not self.mute:
                        self.tell(me, text)
        finally:
            del self.clients[me]


async def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--senza-pca", action="store_true", help="PCA9685 assente")
    ap.add_argument("--token", default="", help="token richiesto dal firmware")
    args = ap.parse_args()
    firmware = await asyncio.create_subprocess_exec(
        str(compile_firmware()), *(["--senza-pca"] if args.senza_pca else []), *([args.token] if args.token else []),
        stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    try:
        finto = Finto(firmware)
        pump = asyncio.create_task(finto.pump())  # noqa: F841  (va tenuto un riferimento)
        async with await asyncio.start_server(finto.handle, "127.0.0.1", args.port) as server:
            print(f"braccio finto su http://127.0.0.1:{args.port}", flush=True)
            await server.serve_forever()
    finally:
        firmware.kill()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
