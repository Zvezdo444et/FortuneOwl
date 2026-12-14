# FortuneOwl

**English** | [Русский](README.ru.md)

![C++](https://img.shields.io/badge/C%2B%2B-Arduino-orange?style=flat-square) ![Board](https://img.shields.io/badge/Board-Nano-blue?style=flat-square) ![License](https://img.shields.io/github/license/Zvezdo444et/FortuneOwl?style=flat-square)

An Arduino Nano fortune-telling owl: when someone walks up, it turns its head, lights its eyes and plays a random greeting followed by a prediction from an SD card.

## Features

- **Presence detection** — GY-53 distance sensor with frame validation and a short hold time to reject false triggers
- **Sound** — DFPlayer Mini, three groups of tracks (greeting, transition, prediction); the same prediction is never played twice in a row
- **Moving head** — 28BYJ-48 stepper on ULN2003, driven with AccelStepper; turns to a random side and returns during the prediction
- **Eyes** — two LEDs with smooth brightness fade
- **No repeat on the same track** — picking uses a list of earlier choices; lost play commands are retried up to three times
- **Non-blocking show** — the distance sensor is disabled while a track plays, because SoftwareSerial on reception overloaded the CPU and cut the audio

## Wiring

| Device | Arduino Nano pins |
| --- | --- |
| GY-53 (UART) | TX → D2, VCC → 5V, GND → GND |
| DFPlayer Mini | RX → D7 through 1 kΩ, BUSY → D4, VCC → 5V, GND → GND; do not connect TX |
| Left / right eye | D5 / D6 through 220 Ω to GND |
| ULN2003 (28BYJ-48) | IN1 → D8, IN2 → D9, IN3 → D10, IN4 → D11, separate power supply |

Connect all grounds together: Nano, sensor, player, motor driver and motor supply. Do not power the motor or speaker from Nano. Leave A0 unconnected — it is used as a noise source for `randomSeed`.

## SD card

FAT32; files must be named with four digits and copied to the card one by one in order: `0001.mp3`, `0002.mp3`, … The track numbers are the copy order, not the file names. Edit the lists at the top of `src/main.cpp` to match your card:

- `SOUNDS_GREETING` — played when a person approaches (no immediate repeats)
- `SOUNDS_BEFORE_PREDICTION` — short sound before the prediction
- `PREDICTIONS` — the predictions themselves (no immediate repeats)

## Building and uploading

```bash
pio run
pio run -t upload
pio device monitor
```

Port can be set explicitly with `pio run -t upload --upload-port COM12`. If a Nano with the old bootloader refuses to upload, replace `board = nanoatmega328new` with `board = nanoatmega328` in `platformio.ini`.

Dependencies are pulled by PlatformIO: `DFRobotDFPlayerMini` and `AccelStepper`.

## Show sequence

1. A person approaches — GY-53 reports a distance below 700 mm
2. A random greeting starts; the head turns and the eyes light at the same time
3. When it ends, a transition sound plays
4. Then a prediction plays while the head returns to centre
5. The eyes fade out, the head stops, and a 10-second cooldown begins

## License

MIT — see [LICENSE](LICENSE).
