# Beacon remote control — serial commands

Reference firmware: **v1.3.0-dev-T2c** (board B). Document of 12/11/2026, derived from the code
(`firmware/main/main.c`, `tele_cfg.c`, `tele_cmd.c`, `beacon_cfg.c`).

## How to connect

- **USB serial** port of the board (UART0, TTL CH340 port), **115200 baud 8N1**. The beacon has no SSH and no shell.
- One command per line, upper or lower case indifferent. Every command answers with `OK …` or `ERR …` and the reason.
- **Warning:** any character received during a transmission **stops the TX**. Give the commands with the beacon stopped.
- The same settings can also be given from the web dashboard (hotspot `<QRZ>-BEACON`, `http://192.168.4.1`).
- `SET` changes only the memory: to keep the changes after a restart you need **`SAVE`**, which saves
  beacon and remote control together.
- In the tables `ON/OFF` means: you write `ON` or `OFF`.

## Remote control

| Command | Values | Notes |
|---|---|---|
| `TELE` | — | status: ON/OFF, callsigns, QSY frequencies, channels, PIN, BEACON OFF |
| `SET tele` | `ON/OFF` | factory default **OFF**; when on, at least one callsign is needed |
| `SET tcall0` … `SET tcall9` | `<QRZ>` or `-` | up to 10 authorized callsigns; the base callsign is stored (IZ7PDX/P = IZ7PDX); `-` deletes |
| `SET tqsy1` … `SET tqsy6` | `<MHz>` or `0` | frequencies F1–F6, 2300.000–2450.000 MHz; `0` = not set |
| `SET tch0` … `SET tch20` | `<function>` | function of the channel (table below) |
| `SET tret` | `0`–`168` hours | return to the base frequency after a QSY; `0` = never; default 6 |
| `SET tpin` | `<PIN>` or `-` | 4–8 letters or digits; if set, the PIN must appear in the **SDT provider** of whoever commands |
| `SET toff` | `ON/OFF` | BEACON OFF (listening only) switched on or off by hand |
| `TELESAFE` | — | the current beacon configuration becomes the "safe" one recalled by the `safe` channel |
| `SAVE` | — | saves beacon and remote control in NVS |

## Channel functions

| Function (`tch`) | Name on air | What it does |
|---|---|---|
| `none` | – | channel without a function |
| `help` | HELP | list of commands in the reply, then 30 s listening for the next channel |
| `resume` | RESUME | leaves BEACON OFF, the cycle restarts immediately |
| `off` | BEACON OFF | no cycle, listening only; replies only to valid commands |
| `qsy` | QSY MENU | shows F1–F6, then 120 s listening for the choice |
| `qsy1` … `qsy6` | QSY F1 … F6 | switches to the frequency (valid within 120 s of the QSY MENU) |
| `lvldn` / `lvlup` | LEVEL −3 dB / +3 dB | level within −40 … −5 dB |
| `srnext` | SR NEXT | next symbol rate, from the following cycle |
| `status` | STATUS | status page in the reply |
| `monostd` | MONO STD | standard test card in the cycle |
| `monousr` | MONO USER | custom video in the cycle (if uploaded) |
| `cam` | CAMERA | camera on or off in the cycle |
| `safe` | SAFE CFG | recalls the configuration saved with `TELESAFE` |
| `reboot` | REBOOT | restart after the reply |
| `test` | TEST | test page in the reply |
| `wifi` | WIFI SETUP | hotspot and dashboard for 10 minutes without TX, then returns to the previous state |

Factory assignment:

| Channel | Function | Channel | Function | Channel | Function |
|---|---|---|---|---|---|
| CH00 | `help` | CH07 | `status` | CH14 | `qsy5` |
| CH01 | `resume` | CH08 | `monostd` | CH15 | `qsy6` |
| CH02 | `off` | CH09 | `monousr` | CH16 | `cam` |
| CH03 | `qsy` | CH10 | `qsy1` | CH17 | `safe` |
| CH04 | `lvldn` | CH11 | `qsy2` | CH18 | `reboot` |
| CH05 | `lvlup` | CH12 | `qsy3` | CH19 | `wifi` |
| CH06 | `srnext` | CH13 | `qsy4` | CH20 | `test` |

## Parrot (required for the remote control)

Remote control works only with the Parrot on: the tones are read in the recording of the pause.

| Command | Values | Notes |
|---|---|---|
| `SET parrot` | `ON/OFF` | Parrot in the pauses of the cycle |
| `SET preply` | `10`–`250` s | duration of the reply |
| `SET pstab` | `0`–`30` s | settling wait before the recording |
| `SET pause` | `0`–`3600` s | pause of the cycle (with the Parrot at least 30 s, otherwise a warning) |

## Tests without RF

| Command | What it does |
|---|---|
| `PARROTPAUSE <s> dry` | listening during the pause without transmitting |
| `PARROTPAUSE <s> QSY` | listening with the QSY window open (channels F1–F6 valid) |
| `PARROTDEC [QSY]` | decodes the last recording again and shows the verdict |
| `TELEEXEC` | applies in RAM, **without saving**, the command decided by the last `PARROTDEC` |
| `TONETEST <ch> <dBFS> [s] [noise dBFS]` | recognizer test with synthetic tones |
| `TONEDEC` | looks for the tones in the last recording |
| `TELEWIFI <s> dry` | WIFI SETUP test without the final restart |
| `TELEOFF` | starts BEACON OFF (listening only) |

## Beacon in general

| Command | What it does |
|---|---|
| `INFO` | information about the board and the firmware |
| `CONFIG` | current beacon configuration |
| `SET <chiave> <valore>` | changes an item (keys below) |
| `SAVE` / `DEFAULTS` | saves to NVS / returns to the factory values |
| `BEACON` | starts the cycle with the current configuration |
| `WIFI ON/OFF` | configuration hotspot |
| `MEDIA` | custom test cards in flash |

`SET` keys: `auto freq sr fec level dci dcq mono monosrc cam cammode pipbg ovl pause wait call loc appass lo xvtr led telem camh camv parrot preply pstab`.

## Complete example

Remote control on, two callsigns, three frequencies, return to base after 6 hours, Parrot with a 30 s reply:

```
SET tele ON
SET tcall0 IZ7PDX
SET tcall1 IQ7GC
SET tqsy1 2350
SET tqsy2 2375
SET tqsy3 2440
SET tret 6
SET tpin -
SET parrot ON
SET preply 30
SET pstab 1
SET pause 40
TELESAFE
SAVE
TELE
```

`TELESAFE` must be given when the beacon configuration is the good one: it is the one the `safe` channel (CH17) recalls.

## Notes

- A command is valid only if the **callsign read from the SDT** (service name) is among the authorized ones; otherwise
  the reply says `CMD NOT AUTHORIZED`.
- The reply always declares on the air the recognized command; the command is executed **after** the complete reply.
- The Parrot is never switched off remotely.
- With a wrong function name in `SET tch…` the error message does not list `wifi`, but `SET tch19 wifi` works.
