# Wemos D1 Mini + C4002 mmWave Presence Sensor

Arduino sketch for the **Wemos (LOLIN) D1 Mini** (ESP8266) and the **DFRobot SEN0691 Fermion C4002 24 GHz mmWave human presence sensor**. It is a port of [FireBeetleC6_C4002_Presence](https://github.com/SteveRMann/FireBeetleC6_C4002_Presence).

The sensor detects people who are moving and people who are sitting still. Every 0.5 s the sketch reads its UART reports and prints:

- the target state: *No target*, *Static presence* or *Motion*
- the ambient light level (lux)
- the presence hold countdown
- presence distance and signal energy
- motion distance, energy, speed and direction (approaching or away)

The sensor's **OUT** pin is also read as a fast hardware occupancy signal, and the D1 Mini's onboard LED (GPIO2 / D4) shows its state.

## Hardware

| Part | Notes |
|---|---|
| Wemos / LOLIN D1 Mini (ESP8266) | Use the D-numbers on the silkscreen |
| DFRobot SEN0691 (C4002 mmWave sensor) | UART at 115200 baud, needs **3.6–5.5 V** |

## Wiring

| Sensor pin | D1 Mini pin |
|---|---|
| VIN | **5V** |
| GND | G |
| TX | D5 / GPIO14 (ESP RX) |
| RX | D6 / GPIO12 (ESP TX) |
| OUT | D7 / GPIO13 (optional) |

### Power note

The D1 Mini's **5V** pin is connected to USB 5 V through a diode, so it gives about 4.7 V when the board runs on USB. That is within the sensor's 3.6–5.5 V range, so no separate supply is needed. The 3V3 pin is below the sensor's minimum, so don't use it.

### Why SoftwareSerial

The ESP8266 has only one full UART, and `Serial` (USB) already uses it. The second UART (`Serial1`) can only transmit. So the sensor uses **SoftwareSerial** on D5/D6. This is the library's own ESP8266 path, and the library needs no extra changes for it.

The sketch turns WiFi off at startup, because WiFi interrupts can corrupt SoftwareSerial bytes at 115200 baud. Any frame that does get corrupted fails the library's checksum and is skipped. Setting **Tools → CPU Frequency** to **160 MHz** makes SoftwareSerial at 115200 a little more reliable.

D3, D4 and D8 are avoided for the sensor, because they set the boot mode at power-up.

## Software

- Arduino IDE with the **esp8266 core 3.x** (it includes SoftwareSerial)
- Board: **LOLIN(WEMOS) D1 R2 & mini**
- Serial Monitor at **115200** baud

### Included, patched copy of DFRobot_C4002

This project includes its own copy of DFRobot's [DFRobot_C4002](https://github.com/DFRobot/DFRobot_C4002) library (`DFRobot_C4002.h` / `.cpp`). The copy sits next to the `.ino` file and is pulled in with:

```cpp
#include "DFRobot_C4002.h"
```

The copy is patched because the upstream library gives garbled readings on 32-bit microcontrollers, and the ESP8266 is one of them. It copies the raw sensor report into the struct `sDetectResult_t` with `memcpy`, but that struct isn't packed. The compiler adds padding between fields, so every field after the target state is read from the wrong bytes. Distances came out as hundreds of metres, energy went above 99, and the hold timer showed multiples of 256.

The fix is one line in `DFRobot_C4002.h`:

```cpp
typedef struct __attribute__((packed)) {   // was: typedef struct {
  uint8_t  targetStatus;
  uint16_t light;
  ...
} sDetectResult_t;
```

Keeping the patched copy in the project means a library update from the Library Manager can't overwrite the fix. The fix has been reported to DFRobot. If they include it in a release, you can delete the local copy and use the installed library instead.

To confirm which copy is being compiled, turn on **File → Preferences → Show verbose output during compile**. There should be **no** line saying `Using library DFRobot_C4002 at …`.

## Project layout

```
WemosD1_C4002_Presence/
├── WemosD1_C4002_Presence.ino
├── DFRobot_C4002.h        ← patched (packed sDetectResult_t)
├── DFRobot_C4002.cpp
└── README.md
```

## Configuration

These settings are constants at the top of the sketch:

| Constant | Default | Meaning |
|---|---|---|
| `PIN_C4002_RX` / `PIN_C4002_TX` | D5 / D6 | SoftwareSerial pins (ESP side) |
| `PIN_C4002_OUT` | D7 | Sensor OUT pin |
| `PIN_LED` | `LED_BUILTIN` (D4) | Onboard LED, active LOW |
| `RANGE_NEAR_CM` / `RANGE_FAR_CM` | 0 / 600 | Detection range (0–1100 cm) |
| `DISAPPEAR_DELAY_S` | 10 | Seconds that presence is held after the target is lost |
| `REPORT_PERIOD_x100` | 5 | Report interval in 0.1 s steps (5 = 0.5 s) |
| `LIGHT_THRESH_LUX` | 0 | Light threshold (0 = ignore light) |

The sensor uses 80 cm distance gates (15 gates, about 11.6 m maximum), with all motion and presence gates enabled. The OUT pin is set to mode 3, so it goes high on motion **or** presence.

### Environment calibration (optional)

Once the sensor is mounted in its final position, uncomment this line in `setup()`:

```cpp
c4002.startEnvCalibration(10, 30);   // start in 10 s, calibrate for 30 s
```

Then leave the room while it runs. The sensor learns the empty room, which reduces false detections from fans, curtains and similar movement.

## Example output

```
Static presence  | light  52.7 lx | hold  10 s | presence 1.46 m (E80)
>>> State change: Static presence -> Motion
Motion           | light  52.7 lx | hold  10 s | presence 1.75 m (E99) | motion 1.45 m (E99) 0.12 m/s Away
Motion           | light  52.7 lx | hold  10 s | presence 1.55 m (E99) | motion 1.28 m (E99) -0.01 m/s None
>>> State change: Motion -> Static presence
Static presence  | light  52.7 lx | hold  10 s | presence 1.39 m (E99)
```

- **hold** stays at the disappear delay while someone is detected, then counts down after they are lost.
- **E** is signal energy, from 0 to 99.
- A positive speed means the target is moving away from the sensor, a negative speed means it is moving towards it. The sensor reports *None* when the speed is too small to give a direction.

## References

- [SEN0691 wiki](https://wiki.dfrobot.com/sen0691/)
- [DFRobot_C4002 library](https://github.com/DFRobot/DFRobot_C4002)
- [Wemos D1 Mini](https://www.wemos.cc/en/latest/d1/d1_mini.html)

## License

No license: all rights reserved.

The included `DFRobot_C4002.h` and `DFRobot_C4002.cpp` belong to DFRobot and remain under their original MIT License.
