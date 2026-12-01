/*
  Wemos D1 Mini (ESP8266)  +  DFRobot SEN0691 Fermion C4002 mmWave presence sensor

  Reads the C4002 over UART (115200 baud) using the DFRobot_C4002 library and prints
  target state, light level, presence/motion distance, energy, speed and direction.
  The sensor's OUT pin is also read as a fast hardware presence signal, and the
  D1 Mini's onboard LED (GPIO2 / D4, active LOW) mirrors it.

  Ported from FireBeetleC6_C4002_Presence (FireBeetle 2 ESP32-C6).

  Library:  DFRobot_C4002 (patched local copy in this folder, see README)
  Board:    "LOLIN(WEMOS) D1 R2 & mini" (esp8266 core 3.x)
            Optional: Tools > CPU Frequency: 160 MHz (helps SoftwareSerial at 115200)

  The ESP8266 has only one full UART and it's used by USB Serial, so the sensor
  runs on SoftwareSerial (the library's ESP8266 path). WiFi is switched off
  because its interrupts can corrupt SoftwareSerial bytes at 115200.

  Wiring (sensor -> D1 Mini):
    VIN -> 5V    (USB 5 V; sensor needs 3.6-5.5 V, the 3V3 pin is NOT enough)
    GND -> G
    TX  -> D5 / GPIO14  (ESP RX)
    RX  -> D6 / GPIO12  (ESP TX)
    OUT -> D7 / GPIO13  (optional)

Some optional tweaks for later:
If you get short dropouts like the 0.00 m lines while someone is sitting still, a longer DISAPPEAR_DELAY_S (e.g. 30–60 s) will hide them. A smart-home light would want that anyway.
Set RANGE_FAR_CM to the actual size of the room so it doesn't pick up movement beyond a wall or through a doorway.
The empty-room calibration (startEnvCalibration) is worth running once the sensor is mounted where it'll stay.
*/

#include <ESP8266WiFi.h>
#include <SoftwareSerial.h>
#include "DFRobot_C4002.h"

// ---------------- Pins ----------------
const uint8_t PIN_C4002_RX  = D5;  // GPIO14: D1 Mini receives here  (sensor TX)
const uint8_t PIN_C4002_TX  = D6;  // GPIO12: D1 Mini transmits here (sensor RX)
const uint8_t PIN_C4002_OUT = D7;  // GPIO13: sensor OUT level pin
const uint8_t PIN_LED       = LED_BUILTIN;  // GPIO2 / D4, active LOW

// ---------------- Sensor settings ----------------
const uint16_t RANGE_NEAR_CM      = 0;     // 0-1100 cm
const uint16_t RANGE_FAR_CM       = 600;   // e.g. a 6 m room
const uint16_t DISAPPEAR_DELAY_S  = 10;    // hold "presence" this long after target is lost
const uint8_t  REPORT_PERIOD_x100 = 5;     // report every 5 x 0.1 s = 0.5 s
const float    LIGHT_THRESH_LUX   = 0;     // 0 = ignore light level (range 0-50 lux)

SoftwareSerial c4002Serial(PIN_C4002_RX, PIN_C4002_TX);
DFRobot_C4002  c4002(&c4002Serial, 115200);

eTargetState_t lastState = eNoTarget;
bool           lastOut   = false;

const char *stateName(eTargetState_t s)
{
  switch (s) {
    case eNoTarget: return "No target";
    case ePresence: return "Static presence";
    case eMotion:   return "Motion";
    default:        return "Unknown";
  }
}

const char *directionName(uint8_t d)
{
  if (d == eAway)        return "Away";
  if (d == eApproaching) return "Approaching";
  return "None";
}

void setup()
{
  Serial.begin(115200);
  delay(500);
  Serial.println("\nWemos D1 Mini + C4002 mmWave presence sensor");

  // WiFi isn't used; turning it off keeps SoftwareSerial reliable at 115200
  WiFi.mode(WIFI_OFF);
  WiFi.forceSleepBegin();
  delay(1);

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);               // LED off (active LOW)

  while (!c4002.begin(PIN_C4002_OUT)) {
    Serial.println("C4002 begin failed - check VIN (needs >=3.6 V) and TX/RX crossover");
    delay(1000);
  }
  Serial.println("C4002 found");

  // Configure the sensor (each setter returns true on success)
  delay(50); c4002.setRunLedState(eLedOn);
  delay(50); c4002.setOutLedState(eLedOn);          // blue LED follows OUT pin
  delay(50); c4002.setOutPinMode(eOutpinMode3);     // OUT high on motion OR presence
  delay(50); c4002.setResolutionMode(eResolution80Cm); // 15 gates, up to ~11.6 m
  delay(50);
  if (!c4002.setDetectRange(RANGE_NEAR_CM, RANGE_FAR_CM)) Serial.println("setDetectRange failed");
  delay(50); c4002.setLightThresh(LIGHT_THRESH_LUX);

  uint8_t gates[15];
  for (uint8_t i = 0; i < 15; i++) gates[i] = C4002_ENABLE;
  delay(50); c4002.configureGate(eMotionDistGate,   gates);
  delay(50); c4002.configureGate(ePresenceDistGate, gates);

  delay(50);
  if (!c4002.setTargetDisappearDelay(DISAPPEAR_DELAY_S)) Serial.println("setTargetDisappearDelay failed");
  delay(50);
  if (!c4002.setReportPeriod(REPORT_PERIOD_x100)) Serial.println("setReportPeriod failed");

  // Optional: learn the empty room once (leave the room for the calibration time).
  // c4002.startEnvCalibration(10, 30);   // start in 10 s, calibrate for 30 s

  Serial.println("Running...\n");
}

void loop()
{
  // ---- Fast path: OUT pin ----
  bool out = digitalRead(PIN_C4002_OUT) == HIGH;
  digitalWrite(PIN_LED, out ? LOW : HIGH);   // active LOW
  if (out != lastOut) {
    lastOut = out;
    Serial.printf("[OUT] %s\n", out ? "OCCUPIED" : "clear");
  }

  // ---- Detailed UART reports ----
  sRetResult_t note = c4002.getNoteInfo();

  if (note.noteType == eCalibration) {
    Serial.printf("Calibrating... %u s left\n", note.calibCountdown);
    return;
  }

  if (note.noteType != eResult) return;

  eTargetState_t    state    = c4002.getTargetState();
  float             lux      = c4002.getLightIntensity();
  uint16_t          countDn  = c4002.getPresenceCountDown();
  sPresenceTarget_t presence = c4002.getPresenceTargetInfo();
  sMotionTarget_t   motion   = c4002.getMotionTargetInfo();

  if (state != lastState) {
    Serial.printf(">>> State change: %s -> %s\n", stateName(lastState), stateName(state));
    lastState = state;
  }

  Serial.printf("%-16s | light %5.1f lx | hold %3u s", stateName(state), lux, countDn);

  if (state == ePresence || state == eMotion) {
    Serial.printf(" | presence %.2f m (E%u)", presence.distance, presence.energy);
  }
  if (state == eMotion) {
    Serial.printf(" | motion %.2f m (E%u) %.2f m/s %s",
                  motion.distance, motion.energy, motion.speed,
                  directionName(motion.direction));
  }
  Serial.println();
}
