# Mount pinout and electrical notes

These contact numbers come from the bench notes for the Panasonic Lumix G6.
They describe the order used while looking toward the sensor. Confirm the
physical numbering by continuity before wiring a lens-side connector, where the
contact order can appear mirrored.

| Contact | Observed signal | Notes |
| --- | --- | --- |
| 1 | VLens | About 4.2 V on the measured body. |
| 2 | GND | Ground. |
| 3 | GND | Ground. |
| 4 | Lens detect | Pulled low to indicate a lens. |
| 5 | VDD | Switched logic rail, about 3 V on the measured body. |
| 6 | Body ACK | Body to lens. The body raises this line to start the wake exchange. |
| 7 | Lens ACK | Lens to body. The stock H-FS1442A raises it about 6.8 ms after Body ACK at startup. |
| 8 | DATA | Shared bidirectional serial data. |
| 9 | CLK | Clock driven by the body. |
| 10 | Unknown | Function unconfirmed. |
| 11 | Unknown periodic signal | Roughly 4 ms high and 4 ms low in an early observation. Function unconfirmed. |

In one startup observation, VLens rose first, VDD followed about 5 ms
later, and Body ACK rose about 10 ms after VDD. These voltages and timings
describe a bench measurement on one body.

## ESP32-C3 SuperMini connections

| Signal | ESP32-C3 GPIO | Saleae channel |
| --- | --- | --- |
| Mount VDD | Connect to the analyzer for the standard externally powered setup | D0 |
| Body ACK | GPIO4 | D1 |
| Lens ACK | GPIO5 | D2 |
| DATA | GPIO3 | D3 |
| CLK | GPIO1 | D4 |
| Signal ground | GND | GND |
| Optional awake sense | GPIO6, left open by default | — |

The G6 tests used an externally powered ESP32-C3 and common signal ground.
Check signal levels at both ends of each connection. Lens ACK is a push-pull
output and the adapter releases DATA between transmissions. For an optional
awake input, sense mount VDD through a 3.3 V-compatible circuit.
