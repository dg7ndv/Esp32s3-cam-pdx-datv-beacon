# Dissemination of the project

Where to present **ESP32-S3-CAM_PDX DATV Beacon** after the publication on GitHub, with what and in which order.
Material ready in `docs/presentazione/`: one presentation per language (Markdown + PDF) with the invitation to collaborate.

## Material to attach to the messages

| Material | File |
|---|---|
| Presentation in the language of the group | `docs/presentazione/ESP32-S3-CAM_PDX_DATV_Beacon_<language>.pdf` (it, en, de, es, fr, pt, nl, pl, el, ja, ar) |
| Complete document | `docs/ESP32-S3-CAM_PDX_DATV_Beacon.pdf` |
| Photo of the reception (MER 26 dB) | `docs/img/test_mer_20261030/05_m9.6dB_MER26.0.jpg` |
| Spectrum at 333 kS | `docs/img/spettro_2375_333k.jpg` |
| Halloween test card (video) | `docs/media/halloween.mp4` |
| Web page from the phone | `docs/img/web_it.png`, `docs/img/web_en.png` |

## Channels

### Italy

| Channel | How | Notes |
|---|---|---|
| **ARI** — Associazione Radioamatori Italiani ([ari.it](https://www.ari.it)) | news item for the site and proposal of an article for **RadioRivista** | contact of the editorial office to be looked up on the ARI site (not found with the search) |
| **ATV Italia** | post in the group / page | address to be confirmed by IZ7PDX |
| **ARI Fidenza** ([arifidenza.it](https://www.arifidenza.it)) | message to the section, active for a long time in ATV experimentation | check the current channel (site / social) |
| Italian Facebook groups on DATV, QO-100 and radio amateurs | post with photos, Halloween video and the Italian PDF | choose the groups that IZ7PDX has already joined |
| Regional ATV groups (Piedmont-Liguria, Lombardy, Triveneto, Emilia, Tuscany-Lazio, Apulia) | direct contact | list of the groups from [qsl.net/i/ik1hgi](https://qsl.net/i/ik1hgi/atv/xxtxhgi.htm) |

### International

| Channel | How | Notes |
|---|---|---|
| **BATC** — British Amateur Television Club, forum ([forum.batc.org.uk](https://forum.batc.org.uk)) | new topic in the DATV / Portsdown section, English PDF | the world reference for DATV; wiki with Portsdown and Minitiouner |
| **CQ-DATV** (free electronic magazine of the BATC community) | proposal of an article | address for the articles to be asked on the BATC forum |
| **AMSAT-DL** forum ([forum.amsat-dl.org](https://forum.amsat-dl.org)) | post in the QO-100 section | interesting for use with a transverter towards 2.4 GHz |
| **DARC — AGAF section** (Germany, amateur TV) | message with the German PDF | AGAF is today a section of the DARC |
| **REF** (France) | message / bulletin with the French PDF | |
| National associations for the other languages | PDF in the language: URE (Spain), REP (Portugal), VERON (Netherlands), PZK (Poland), RAAG (Greece), JARL (Japan), associations of the Arab countries | specific DATV channels to be identified |
| **Hackaday** (submission of a project) | "tip" with link to the repository | often publishes ESP32 projects for radio amateurs |
| Reddit r/amateurradio, r/esp32 | post with photos and link | |
| **QRZ.com** | page of IZ7PDX with link to the project | |

## Recommended order

1. **Day 0** — release v1.0.0 on GitHub (with PDF and Halloween video).
2. **Day 0–1** — BATC forum (English) and Italian groups (ATV Italia, ARI Fidenza, Facebook).
3. **Day 2–3** — ARI (news + proposal for RadioRivista), AMSAT-DL, CQ-DATV.
4. **Day 3–7** — foreign associations with the PDF in their language, Hackaday, Reddit.
5. **Always** — answer questions, collect reports and on-air tests in the Issues / Discussions.

## Short text for social media (Italian, for the Italian groups — kept in Italian because it is the text to be posted)

Happy Halloween a tutti !!! Questo è il mio ultimo progetto: una scheda con telecamera basata sulla nuova  ESP32-S3 (no C3 !) , economica, che si trasforma in un trasmettitore DVB-S2 completo (telecamera inclusa nel kit)!
Il trasmettitore Wi-Fi del chip funge da modulatore I/Q, mentre la codifica video H.264/H.265, il multiplexing TS e la codifica DVB-S2 vengono gestiti interamente dalla scheda.
Copre la banda 2300–2450 MHz (altre bande sono accessibili tramite un mixer), supporta riprese in diretta e funzione PiP (Picture-in-Picture), consente di creare monoscopi personalizzati dallo smartphone ed è configurabile in 11 lingue.
Segnale ricevuto con un MER di 23–27 dB utilizzando Portsdown 4 e Minitiouner. Progetto open source (licenza GPL-3.0): provatelo e inviatemi i vostri report di trasmissione e le vostre idee!

Potete trovare il progetto completo e tutte le istruzioni qui:
https://github.com/Photoluis/esp32s3-cam-pdx-datv-beacon

73 de IZ7PDX

## Short text for social media (English)

Happy Halloween, everyone!!! This is my latest project: an affordable camera board based on the new ESP32-S3 (not the C3!) that functions as a complete DVB-S2 transmitter (camera included in the kit)!
The chip’s Wi-Fi transmitter acts as an I/Q modulator, while H.264/H.265 video encoding, TS multiplexing, and DVB-S2 encoding are handled entirely by the board itself.
It covers the 2300–2450 MHz band (other bands can be accessed via a mixer), supports live streaming and a Picture-in-Picture (PiP) function, allows for the creation of custom test patterns from a smartphone, and is configurable in 11 languages.
The signal is received with an MER of 23–27 dB using Portsdown 4 and Minitiouner. It is an open-source project (GPL-3.0 license)—give it a try and send me your transmission reports and ideas!

You can find the complete project and all instructions here:
https://github.com/Photoluis/esp32s3-cam-pdx-datv-beacon

73 de IZ7PDX


## Sources of the research (30/10/2026)

- [BATC](https://batc.org.uk/), [BATC forum](https://forum.batc.org.uk/viewtopic.php?p=27715), [BATC wiki — Portsdown](https://wiki.batc.org.uk/The_Portsdown_Transmitter)
- [CQ-DATV on the BATC forum](https://forum.batc.org.uk/viewtopic.php?p=23321)
- [AMSAT-DL — QO-100 WB bandplan](https://amsat-dl.org/en/p4-a-wb-transponder-bandplan-and-operating-guidelines/)
- [DARC — AGAF ATV news](https://www.darc.de/en/der-club/referate/agaf/aktuelles/)
- [REF](https://en.wikipedia.org/wiki/R%C3%A9seau_des_%C3%89metteurs_Fran%C3%A7ais)
- [ARI — RadioRivista](https://www.ari.it/component/content/article/57-inbacheca/8713-leditoriale-di-maggio.html)
- [Italian ATV groups (IK1HGI)](https://qsl.net/i/ik1hgi/atv/xxtxhgi.htm)
- [Hackaday — ESP32 projects](https://hackaday.com/tag/ESP32/page/37/)
