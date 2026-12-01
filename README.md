# Micro Four Thirds lens protocol

The camera body uses the mount bus to identify the lens, poll its state during
live view, and control the aperture during a shot. This guide follows the
Panasonic Lumix G6 and H-FS1442A 14–42 mm lens. The G1 traces cover some of the
same exchanges with different startup packets and timing.

## How an exchange works

The body always supplies the clock. The body and lens take turns driving one
shared DATA line. Each side has its own ACK line, Body ACK or Lens ACK, to
coordinate when a byte or burst can be clocked. The current sender releases
DATA before the other side drives it.

On the wire, each byte is sent least significant bit first. During a transfer,
the clock idles high, the sender changes DATA on the falling edge, and the
receiver samples on the rising edge (SPI mode 3). The G6 captures show about
500 kHz at startup and 2.4 MHz later.

In the observed exchanges, the body sends a four-byte command and the lens
returns the low byte of their sum. Any further data depends on the command.
An aperture reply can have a one-byte length followed by that many data bytes.
An `81 E3` status reply has a two-byte, little-endian length that includes
the trailing payload checksum. For example, `29 00` means 40 data bytes
plus one checksum byte. That checksum is the low byte of the payload sum.

## A session on the G6

1. **Wake and identify.** The body powers the lens and raises Body ACK. The
   lens pulses Lens ACK. The body sends `B0 F2 00 00` to initialize the lens,
   then requests configuration and identity data.
2. **Live view.** The body sends `81 E3 04 03` about every 17 ms to read
   lens status, including the reported aperture.
3. **Take a photo.** In the captured stopped-down shot, the body sends
   `B1 89` during the shutter sequence and `B1 D2` to stop down the lens.
   The body then requests a table with `C1 FA` and polls capture status with
   `81 E3 00 03`. Afterward, `B1 D7` reopens the iris and live-view polling resumes.

## Decoded packet from a real shot

During the stock G6 single-shot capture, the body asked the lens to stop down.
The lens returned an aperture value that decodes to about **f/11.1**.

| Phase | Sender | Bytes in wire order | Meaning |
| --- | --- | --- | --- |
| 1 | Body | `B1 D2 00 07` | Aperture command `B1 D2` with argument bytes `00 07`. The argument encoding is still unconfirmed. |
| 2 | Lens | `8A` | Command checksum. The four bytes add to `0x18A`, whose low byte is `0x8A`. |
| 3 | Lens | `02` | Two payload bytes follow. The stock lens held Lens ACK high for about 22.84 ms in the aperture phase before sending this length. |
| 4 | Lens | `F3 06` | Little-endian aperture word `0x06F3` (1779). Using the observed aperture scale, the f-number is `2^(1779 / 512)`, or about f/11.1. The reply ends here. |

[Raw capture, stock lens rows 8–14](docs/g6-single-shot.csv#L8-L14)

## Reference and emulator

- [G6 command sequence and timing](docs/g6.md)
- [Mount pinout and capture wiring](notes.md)
- [ESP32-C3 setup, lens settings, and firmware coverage](docs/emulator.md)

The [verified single-shot firmware](https://github.com/Marbelymarble/mft-protocol-reverse-engineering/tree/g6-single-shot-verified)
took one photo on the G6 at the captured setting. Burst shooting remains unverified.
