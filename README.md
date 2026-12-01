# Micro Four Thirds Protocol Reverse Engineering

Bench notes, decoded exchanges, and ESP32-C3 firmware for emulating a Micro
Four Thirds lens. The main reference pair is the Panasonic Lumix G6 and
H-FS1442A 14–42 mm. Earlier captures also cover parts of Lumix G1 startup and
polling.

- [Mount pinout and bench wiring](notes.md)
- [G6 startup, live view, and shutter exchanges](docs/g6.md)
- [ESP32-C3 emulator source](src/)

The G6 successfully took a single photo using the firmware at the
[`g6-single-shot-verified` tag](https://github.com/Marbelymarble/mft-protocol-reverse-engineering/tree/g6-single-shot-verified). The
default branch contains the refactored GPIO/SPI2 implementation. It builds
successfully and includes the measured shutter replies. The hardware result
applies to the tagged revision. Burst capture and other exposure settings
remain open.

## Build and flash

Install PlatformIO Core or the VS Code PlatformIO extension. Open this folder.

```sh
pio run
pio run --target upload
```

Disconnect the camera and plug the SuperMini into USB-C with a data cable.
If PlatformIO cannot connect, hold **BOOT**, press and release **RESET**, then
release **BOOT** and retry the upload. Linux typically exposes the board as
`/dev/ttyACM*`. If several ports are present, use `pio device list` and pass
the board's port with `--upload-port`. Press **RESET** after flashing if the
board stays in the bootloader.

The project uses PlatformIO's `esp32-c3-devkitm-1` board profile for the
SuperMini's ESP32-C3 and 4 MB flash, with DIO flash and native USB Serial/JTAG.
The first build needs internet access to fetch the platform, core and toolchain.

## Startup capture

With the G6 off, connect Saleae ground and configure D0 VDD, D1 Body ACK,
D2 Lens ACK, D3 DATA and D4 CLK. Trigger on D1 rising. Decode D3 as MOSI
and D4 as CLK with no enable signal, Mode 3, 8 bits and LSB first.

The stock H-FS1442A raises Lens ACK about 6.83 ms after the first Body ACK
rise and holds it for about 1.52 ms. The next Body ACK rise starts the
`B0 F2 00 00` exchange, which returns checksum `A2`. The firmware uses the
measured G6 timing for the wake pulse and the approximately 198.5 ms
initialization hold after the checksum.

## Lens settings

Edit [`src/lens_settings.h`](src/lens_settings.h), then rebuild and flash.
The configured values describe a 28 mm manual lens with an f/2.8–16 aperture
range. By default, the firmware starts with the captured profile and aperture
for troubleshooting.

| Setting | Effect |
| --- | --- |
| `focalLengthMm` | Fixed focal length in whole millimetres. Populates both bounds and all 32 positions in the captured G1 focal-length table. |
| `widestAperture`, `narrowestAperture` | Aperture limits as f-numbers. Set both equal for a fixed-aperture lens. |
| `initialAperture` | Reported f-number at boot, within those limits. |
| `focusMode`, `opticalStabilization`, `name` | Local lens description. Camera-visible AF and OIS capability bits are still undocumented. |
| `useCustomMetadata` | Allows custom profile and aperture values. |
| `useCustomStartupProfile` | Substitutes the configured focal length and aperture limits in the startup profile if the G1 requests it. |
| `useCustomApertureAtBoot` | Sends `initialAperture` in the polls as soon as the board boots. |

The G1 focal-length and aperture-limit fields are inferred from the
H-FS1442A profile. The aperture override writes little-endian APEX Av
(`round(512 × log2(f-number))`) at zero-based payload offsets 8–9 in the two
G1 `81 E3` replies. In regular `81 E3 04 03` polls from the H-FS1442A at
14 mm, the field reads `BA 03` wide open (about f/3.64), `0C 04` during
f/4 preview (about f/4.07), and `E1 05` during f/8 preview (about f/7.67).
The preview comparison confirms that this field tracks the stopped-down
iris. Firmware updates the packet checksums after substituting values.
Verify the G1 display and saved EXIF. The surrounding identification and
calibration bytes still describe the donor lens.

An aperture sensor can call `lens::setAperture(fNumber)` from the Arduino loop.
The firmware applies the new value to subsequent polls.

## Wiring

Use the [measured mount pinout and ESP32-C3 wiring](notes.md). The verified G6
test used a separately powered ESP32-C3 with common signal ground.

## Protocol coverage

Mode 3, 8 bits, LSB first, body-generated clock (references show approximately
500 kHz at startup and about 2.25 MHz later in the G1 capture). The lens
samples on rising edges and drives reply bits on falling edges. A measured
CLK low pulse under 0.5 µs in the last received byte selects SPI2 for replies.
The G1 reply burst always uses SPI2. The ESP32-C3 counts clock edges to
frame SPI2 transfers with an internal chip select and enables the pin's
hardware glitch filter on CLK.
It releases the shared data line after the last rising edge of each transfer.
Commands and incoming payloads are acknowledged with a modulo-256 additive sum.
Replies use command-specific framing. Common forms include a one-byte count
followed by payload and checksum, and a little-endian 16-bit count followed
by a burst whose count includes the checksum. Body ACK separates byte or
burst phases.

Implemented observations:

- Startup awake pulse and `B0 F2 00 00` initialization.
- `C0 F6 00 00`, `A0 F5 01 00` clock resynchronization, `C1 F9 00 00`.
- `C0 F9 00 00` with the H-FS1442A identity reply captured on the G1.
- `C0 F6 00 00` and `C0 F9 00 00` use the Lens ACK pacing measured in
  the G1 startup captures.
- `C0 F4 00 00` five-byte reply, `A0 42 FF FF` checksum, and
  `81 E3 00 03` burst reply from the G1 and H-FS1442A capture. The
  `81 E3` length bytes use separate handshakes, with
  roughly 240 µs of Lens ACK low before the length and 80 µs before the burst.
- `C1 80 01 06` / `C1 80 01 02` status polling (E-PL1 / E-P1 examples).
- `81 E3 04 03` regular G1 polling returns the 41-byte reply (including
  checksum) recovered from repeated H-FS1442A exchanges in `NewFile1.wfm`.
- `60 F0 00 00` five-byte and `60 80 06 FE` / `60 80 FE 02` ten-byte incoming payloads.
- `60 10` receives a body-supplied byte count and acknowledges the
  payload with its additive checksum. The last two command bytes are
  treated as arguments, including the observed `FF FF`, `FF FE`, and `06 FE`.
- `B1 88 03 02` single-byte response.
- `C3 F0 20 00` and its five follow-up requests replay the checksummed
  H-FS1442A data from `NewFile6.wfm`.
  The G1 clocks two length bytes, then receives the data in bursts of up to
  64 bytes while holding Body ACK high.
- The G6 sends `81 10 18 7E` after lens identification. Its seven-byte
  reply matches the G1's `81 10 0A 00` reply. This request selects the
  captured G6 `81 E3` replies and `B1 88 03 02` ACK timing until the next
  startup. The G6 startup packets come from `G6-1442A-startup-late.wfm`.
- During a G6 photo, the body sends `B1 89` with two argument bytes that
  vary between shots. For example, `B1 89 56 04` gets checksum `94`. The two USB
  photo-window captures show the G6 clocking a final `00` after a
  roughly 234 µs Body ACK hold, then sending `B1 D2 D5 04` and
  `C1 FA D5 04`. The adapter uses the G6 `B1 88` handshake format for
  the final byte, with timing inferred from Body ACK.
  In the earlier `beginningofphotoshutter.wfm` capture the body sends
  one `81 E3 04 03` poll after that pause, then all four lines stay low
  for the remaining 34.74 ms of the recording. The end-of-photo capture
  (`endofphotowindow.wfm`) shows a fresh wake handshake and a new
  `B0 F2 00 00` initialization with checksum `A2`.
- The successful stopped-down G6 shot used `B1 D2 00 07`,
  `C1 FA 00 07`, and six `81 E3 00 03` capture polls. The
  [G6 notes](docs/g6.md) record the payloads and timing.
- The stock G6 burst capture contains `B1 D7 00 00` and `B1 D2 9D 03`
  with two-byte aperture replies, `C1 FA 9D 03` with a 33-byte reply
  including checksum, and six `81 E3 00 03` short status polls. The
  adapter replays those exchanges from
  `wide12-5mmsasviewlumixlensg6.wfm`.

Unknown commands receive the command checksum. A byte transfer has a 1 ms
clock timeout. Reply bursts renew that deadline after each complete byte.
Handshake waits have a 250 ms timeout. The firmware releases DATA and
drops Lens ACK on failure, then waits for a fresh Body ACK rise. With
optional awake sensing enabled, GPIO6 going low aborts the transaction.
After a quiet period, a Body ACK rise with CLK held low starts a new wake
handshake.

The blog also observes `B0 F0 00 00` and `80 ED 01 00` on MFT.
These variants remain unsupported.

## References

- [Steven Bell: microfourthirds](https://github.com/stevenbell/microfourthirds),
  particularly `fakelens.cpp` (commands/response bytes/handshakes) and `common.h`
  (single shared data line). This firmware implements those observations on
  the ESP32-C3.
- [Marcus Wolschon: Reverse Engineering (Micro) Four Thirds lens protocol](https://marcuswolschon.blogspot.com/2013/12/reverse-engineering-micro-four-thirds.html).
  Distinguishes FT from MFT; many fields and MFT responses remain unknown.
- [ESP32-C3 SuperMini pinout and schematic](https://dl.artronshop.co.th/ESP32-C3%20SuperMini%20datasheet.pdf).
- [Espressif USB Serial/JTAG guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-guides/usb-serial-jtag-console.html).

Verify clock edges, byte order, ACK turnaround and data release with a logic
analyser before relying on the emulator. A successful build does not establish
that a camera will recognize the lens or report the requested metadata.
