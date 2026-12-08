# RF output: PCB antenna or IPEX connector

Many ESP32-S3 modules used on the ESP32-S3-CAM boards have **both** a printed (PCB) antenna and an **IPEX (U.FL)
connector**. Only one of them is connected to the chip, chosen by a tiny 0402 component next to the IPEX connector.
**The firmware cannot change this choice**: the board has no RF switch, so there is no "antenna" option in the web page.

On the tested board (GOOUUU ESP32-S3-CAM V1.5) the module left the factory with the RF output on the **PCB antenna**:
a cable plugged into the IPEX connector carries nothing.

### How to recognise the setting

Next to the IPEX connector, close to the R6 / R7 markings, there is a "V"-shaped selection pad: one common pad and two
alternative positions.
- The position towards the track that goes to the printed antenna → **PCB antenna**.
- The position towards the centre pin of the IPEX connector → **IPEX output**.

Only one position carries a component; the other shows two bare tinned pads.

**Check without transmitting (recommended):** with the board unpowered, measure continuity between the IPEX centre pin
and the two pads of the fitted component. No continuity with either pad = the output goes to the PCB antenna.
**Check on air:** transmit at low level and cover the printed antenna with a finger: if the received signal drops a
lot, the signal is coming from there.

### Moving the output to the IPEX connector

1. Unsolder the component from the PCB-antenna position and solder it, rotated, on the IPEX position (between the
   common pad and the IPEX connector). Alternatively fit a new 0 Ω 0402 resistor on the IPEX position and leave the
   other position empty.
2. Use a fine-tip iron or hot air and a magnifier: it is an 0402 part.
3. **Never leave both positions fitted**: the printed antenna would stay in parallel and mismatch the output.
4. The fitted part may have a light-coloured body: it could be a DC-blocking capacitor rather than a 0 Ω resistor.
   It makes no difference for the move, but **reuse the same part** and do not replace it with a different value.
5. After the change, **always connect the pigtail with an antenna, a filter or a 50 Ω load** before transmitting:
   without it the chip transmits into an open connector.

The IPEX output is needed for any **power measurement** (spectrum analyser, power meter) and for an external
**band-pass filter**, which is required for on-air use. The modification is at your own risk and may void the
warranty of the board.
