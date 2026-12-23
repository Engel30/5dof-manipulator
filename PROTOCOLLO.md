# Protocollo di controllo

Un oggetto JSON per messaggio, identico su WebSocket (`ws://esp32-manipolatore.local/ws`) e su seriale (una riga per
messaggio, 115200; le righe che iniziano con `#` sono log). Al massimo 512 byte.

> **Ordine di accensione.** Prima `release`, poi i 5 V dei servo, poi `arm`. Se si danno i 5 V con il PCA9685 già armato
> gli impulsi ci sono già su tutti i canali e i cinque servo scattano insieme. Il firmware non può accorgersene: non
> misura i 5 V.

## Comandi

| `cmd` | Campi | Effetto |
|---|---|---|
| `arm` | `confirm` | Accende i servo un giunto alla volta |
| `release` | — | Toglie gli impulsi: i servo restano liberi e **il braccio può cadere** |
| `hold` (alias `stop`) | — | Frena lungo il percorso e resta in posizione con i servo accesi |
| `home` (alias `reset`) | `speed` | Torna alla posa di riposo |
| `move` | `id` 0-4, `angle`, `speed` | Muove un giunto |
| `pose` | `angles` [5], `speed` | Muove tutti i giunti, con arrivo sincronizzato |
| `track` | `angles` [5] | Target continuo (10-50 Hz). Se il flusso si ferma per 500 ms: `hold` |
| `ik` | `x` `y` `z`, `speed` | End effector nel punto (mm, frame base) |
| `lookat` | `x` `y` `z`, `speed` | Camera puntata verso il punto (mm, frame base) |
| `bench` | `id` 0-4, `us` 500-2500, `confirm` | Prova di **un servo solo**, a impulsi in µs (vedi sotto) |
| `status` | — | Stato immediato |
| `diag` | — | Scansione I2C, controllo del PCA9685 e tempi del ciclo |

Campi comuni, tutti facoltativi:

- `req` (intero): torna uguale nella risposta.
- `speed`: da 0.05 a 1 (default 1). Il cursore del sito va da 0.5 (10%) a 1 (100%): più piano il moto è a scatti.
- `seen` (intero): `uptime_ms` dell'ultimo stato ricevuto. Se è più vecchio di 2 s il comando viene rifiutato: chi lo ha
  mandato non sta vedendo il braccio. Ignorato da `hold`, `release`, `status` e `diag`.
- `token`: obbligatorio se `API_TOKEN` in `secrets.h` non è vuoto, tranne per `hold`, `status` e `diag`.

Regole:

- `hold` e `release` agiscono subito, scavalcano la coda, annullano ogni comando arrivato prima e valgono anche se il
  resto del messaggio è malformato (`release` vuole comunque il token, se attivo).
- `move` e `pose` fuori dai limiti sono un errore; `track` viene saturato ai limiti.
- Dopo un `hold` un flusso di `track` già in corso resta rifiutato finché non si interrompe per 1 s.
- Ogni moto è verificato contro gli ostacoli di `include/Installation.h` prima di partire.
- Il pulsante BOOT della scheda è un `hold` fisico.

## Posa nota e `confirm`

I servo non rimandano la posizione. `pose_known` dice se gli angoli comandati corrispondono a dove sta davvero il braccio:
è falso dopo `release`, dopo un `fault` e dopo ogni avvio in cui il PCA9685 non stava già tenendo il braccio.

Con `pose_known` falso `arm` viene rifiutato con `"confirm_required":true` e gli `angles` da raggiungere. Si mette il
braccio **a mano** in quella posa e si ripete con `"confirm":true`. In simulazione non serve.

## Prova al banco (`bench`)

Serve a trovare canale, verso e fine corsa veri di un servo prima di usare `arm`. Solo da `disarmed`, con il PCA9685 presente.

- Il primo comando vuole `"confirm":true` e accende il servo **sempre nella sua posa di riposo** (`restDeg` in
  `ArmConfig.h`), qualunque `us` si chieda: ci arriva di scatto, quindi va messo a mano lì vicino. Gli altri quattro canali restano spenti.
- Poi si sposta di 100 µs al massimo per comando, con una rampa di 300 µs/s. Senza `us` torna alla posa di riposo, sempre
  ammesso.
- `hold` lo ferma dov'è; `release` lo spegne. Per cambiare giunto o per armare serve prima `release`.
- Qui nel dubbio **si spegne**, al contrario del braccio armato: dopo 60 s senza comandi, se l'ESP32 si riavvia, o appena
  possibile se il PCA9685 smette di rispondere. Il braccio va quindi sostenuto.
- Non controlla gli ostacoli né i limiti dei giunti: non sa dov'è il braccio.
- I µs sono nominali: valgono se l'oscillatore del PCA9685 è davvero a `OSC_HZ` (`include/Pwm.h`).

`python3 tools/braccio.py bench 3` fa la prova guidata e spegne il servo all'uscita.

## Risposte

- `{"type":"ack","req":1,"ok":true}` oppure `{"type":"ack","req":1,"ok":false,"error":"..."}`. Campi in più:
  - `ik`: `angles`, `pos_err_mm`; `lookat`: `angles`, `aim_err_deg`, `roll_err_deg`;
  - `arm`: `sim` se parte in simulazione, `confirm_required` e `angles` se serve la conferma;
  - `bench`: `us` e `channel`, oppure `confirm_required` con `angle` e `us` di partenza;
  - `release`: `pending` e `warning` se il PCA9685 non risponde e **gli impulsi sono ancora attivi**;
  - `track`: `skipped` se superato da uno più recente; `auth_required` se il token manca o è sbagliato.
- `status`, a 10 Hz e a richiesta:

| Campo | Significato |
|---|---|
| `state` | vedi sotto |
| `fault` | motivo del fault, altrimenti vuoto |
| `warning` | avviso con il braccio ancora sostenuto (bus assente, `release` in attesa, posa ripresa...) |
| `driver` | PCA9685 presente e configurato |
| `sim` | armato in simulazione |
| `moving` | almeno un giunto non è ancora sul target |
| `powered` | quanti giunti sono accesi (0-5). Per muoversi devono essere 5 |
| `bench` | `id` e `us` del servo in prova, altrimenti `null` |
| `pose_known` | vedi sopra |
| `angles`, `target` | angoli **comandati** adesso e di arrivo, non misurati |
| `pos` | punta (`x` `y` `z`, mm) calcolata dagli angoli comandati |
| `auth` | il firmware vuole un token |
| `uptime`, `uptime_ms` | secondi e millisecondi dall'avvio (il secondo serve per `seen`) |

- `diag`: `i2c` (livelli a riposo, prova dei pull-up esterni, indirizzi trovati), `pca`, `diagnosis` (un'ipotesi, non una
  certezza), `control` (jitter e durata massima dall'ultima `diag`), `system`.

## Stati

`disarmed` (nessun impulso) → `arming` → `ready` ⇄ `holding`. `hold` durante `arming` sospende l'accensione: `arm` la
riprende dal giunto successivo. `disarmed` ⇄ `bench` per la prova di un servo solo.

**Il PCA9685 non risponde.** Di norma continua da solo a generare gli ultimi impulsi, quindi non si spegne nulla: il moto si
ferma, lo stato è `holding` con `driver` falso e un `warning`, i comandi di moto sono rifiutati. Al ritorno si riscrivono gli
stessi conteggi e si resta in `holding`. Un `release` chiesto nel frattempo viene eseguito appena il chip torna; un `hold`
successivo lo annulla.

**Il PCA9685 si è resettato** (3,3 V mancati): gli impulsi sono già spariti. Stato `fault`, serve `arm`. Mai riarmo automatico.

**L'ESP32 si è riavviato e il PCA9685 no**: se il chip sta generando gli impulsi di questo firmware, la posa viene letta da lì
e si riparte in `holding` senza spegnere né scrivere nulla. Se erano accesi solo alcuni giunti, `arm` completa gli altri
(con `confirm`). Per questo un riavvio **non** spegne i servo: per quello c'è `release`.

Senza PCA9685 `arm` da `disarmed` funziona in simulazione (`sim: true`).

## HTTP

`/` è la pagina di controllo, `/config` la geometria. I file della pagina (`/three.<hash>.js`, `/braccio.<hash>.bin`...) sono
compressi in flash e si possono tenere in cache per sempre: il nome cambia col contenuto. HTTP e WebSocket rispondono solo se l'intestazione `Host` è l'IP del
braccio o `esp32-manipolatore.local`.
