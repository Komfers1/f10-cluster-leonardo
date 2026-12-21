// BMW F10 instrument cluster controller — Arduino Leonardo + MCP2515
//
// Hardware:
//   Arduino Leonardo -> MCP2515 (8 MHz crystal, 500 kbit/s):
//     VCC -> 5V, GND -> GND, CS -> D10,
//     SCK -> ICSP-3 (D15), MISO -> ICSP-1 (D14), MOSI -> ICSP-4 (D16)
//   BMW F10 cluster:
//     pins 1,2 -> +12V, pin 11 -> +12V wake-up, pins 7,8 -> GND,
//     pin 6 -> CAN-H (MCP2515 CANH), pin 12 -> CAN-L (MCP2515 CANL)
//
// Telemetry:
//   SimHub -> Custom Serial Devices (115200, 30-60 Hz, JSON action:10)
//   Message template: simhub/custom_serial_message.js
//   Library needed: MCP_CAN (coryjfowler, v1.5.1) via Arduino Library Manager.
//
// Manual test commands via Serial Monitor (115200, newline):
//   S120 (speed), R3000 (rpm), GD / GP / GR / GN (gear), F50 (fuel),
//   H1/H0 (handbrake), I1/I0 (ignition), L1/Q1 (blinkers)
//
// License: GPL-3.0. Based on r00li/CarCluster and
// JackieZ123430/CarCluster-F10-Enhanced (BMW F-series CAN frames).

#include <SPI.h>
#include <mcp_can.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

constexpr uint8_t CAN_CS = 10;

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t TELEMETRY_TIMEOUT_MS = 1500;
constexpr float RPM_CORRECTION = 0.9677f; // calibrated by your test on this cluster
constexpr float SPEED_NEEDLE_EASING = 0.22f; // Keep the already-smooth speed response
constexpr float RPM_NEEDLE_EASING = 0.08f;   // Stronger smoothing for the coarser-resolution tachometer
constexpr bool ENABLE_EXPERIMENTAL_CLOCK_FRAME = true; // CAN ID 0x39E is unconfirmed on all F10 KOMBI revisions

MCP_CAN CAN(CAN_CS);

// Coolant remains fixed at 90 C per prior setup; fuel is updated from ETS2 (0-100%).
int coolantTemp = 90;
int fuelPercent = 50;
int clockHours = 12;
int clockMinutes = 0;
bool clockTimeReceived = false;

// ETS2 targets and locally smoothed gauge values.
int targetSpeedKmh = 0;
int targetRpmValue = 0;
float smoothSpeedKmh = 0.0f;
float smoothRpmValue = 0.0f;
int speedKmh = 0;
int rpmValue = 0;

char gear = 'P'; // P/R/N/D shown by the cluster
bool ignition = true;
bool handbrake = false;
bool leftBlinker = false;
bool rightBlinker = false;
bool hazardLights = false;
bool lowBeam = false;
bool parkingLights = false;
bool highBeam = false;
bool tractionActive = false;
bool gameRunning = false;
bool gamePaused = false;
bool telemetryReceived = false;
bool manualMode = false;

uint8_t counter4 = 0;
uint8_t messageCount = 0;
uint8_t accCounter = 0;
uint16_t distanceCounter = 0;

uint32_t lastNeedleUpdate = 0;
uint32_t lastFastUpdate = 0;
uint32_t lastSlowUpdate = 0;
uint32_t lastTelemetryTime = 0;
uint32_t lastClockSend = 0;

char serialBuffer[300];
size_t serialIndex = 0;
bool serialOverflow = false;

// ---------------------------------------------------------------------------
// BMW CRC-8 SAE J1850, init 0xFF and message-specific final XOR
// ---------------------------------------------------------------------------
uint8_t crc8(const uint8_t *data, uint8_t len, uint8_t finalXor) {
  uint8_t crc = 0xFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x1D)
                         : (uint8_t)(crc << 1);
    }
  }
  return crc ^ finalXor;
}

void sendCRC(uint16_t id, const uint8_t *payload, uint8_t len, uint8_t finalXor) {
  if (len > 7) return;
  uint8_t frame[8];
  frame[0] = crc8(payload, len, finalXor);
  for (uint8_t i = 0; i < len; i++) frame[i + 1] = payload[i];
  CAN.sendMsgBuf(id, 0, len + 1, frame);
}

void sendRaw(uint16_t id, const uint8_t *data, uint8_t len) {
  CAN.sendMsgBuf(id, 0, len, (uint8_t *)data);
}

// ---------------------------------------------------------------------------
// CAN frames for the BMW F-series cluster
// ---------------------------------------------------------------------------
void sendIgnition() {
  uint8_t data[] = {
    (uint8_t)(0x80 | counter4), (uint8_t)(ignition ? 0x8A : 0x08),
    0xDD, 0xF1, 0x01, 0x30, 0x06
  };
  sendCRC(0x12F, data, 7, 0x44);
}

void sendSpeed(float valueKmh) {
  float s = valueKmh;
  if (s < 0) s = 0;
  if (s > 260) s = 260;
  uint16_t value = (uint16_t)(s * 64.01f);
  uint8_t data[] = {
    (uint8_t)(0xC0 | counter4),
    (uint8_t)(value & 0xFF),
    (uint8_t)(value >> 8),
    (uint8_t)(s < 0.5f ? 0x81 : 0x91)
  };
  sendCRC(0x1A1, data, 4, 0xA9);
}

void sendRPM(float inputRpm) {
  int rpm = (int)(inputRpm + 0.5f);
  rpm = constrain(rpm, 0, 6900);
  int correctedRPM = (int)(rpm * RPM_CORRECTION + 0.5f);
  uint8_t rpmScaled = (uint8_t)map(correctedRPM, 0, 6900, 0, 0x2B);

  uint8_t gearCode = 0;
  if (gear == 'R') gearCode = 2;
  if (gear == 'N') gearCode = 1;

  uint8_t data[] = {
    (uint8_t)(0x60 | counter4), rpmScaled, 0xC0, 0xF0,
    gearCode, 0xFF, 0xFF
  };
  sendCRC(0x0F3, data, 7, 0x7A);
}

void sendGear() {
  uint8_t selectedGear = 0x20;
  switch (gear) {
    case 'P': selectedGear = 0x20; break;
    case 'R': selectedGear = 0x40; break;
    case 'N': selectedGear = 0x60; break;
    case 'D': selectedGear = 0x80; break;
    default:  selectedGear = 0x60; break;
  }
  uint8_t data[] = { counter4, selectedGear, 0xFC, 0xFF };
  sendCRC(0x3FD, data, 4, 0xD6);
}

void sendBasicFrames() {
  uint8_t data4[] = { (uint8_t)(0xF0 | counter4), 0xFE, 0xFF, 0x14 };
  sendCRC(0x36E, data4, 4, 0xD8);

  uint8_t alive[] = { messageCount, 0xFF };
  sendRaw(0x0D7, alive, 2);
  sendCRC(0x2A7, data4, 4, 0x9E);

  uint8_t cruise[] = {
    (uint8_t)(0xF0 | counter4), 0xE0, 0xE0, 0xE1, 0x00, 0xEC, 0x01
  };
  sendCRC(0x289, cruise, 7, 0x82);

  uint8_t restraint1[] = {
    (uint8_t)(0x40 | counter4), 0x40, 0x55, 0xFD, 0xFF, 0xFF, 0xFF
  };
  sendCRC(0x19B, restraint1, 7, 0xFF);

  uint8_t restraint2[] = {
    (uint8_t)(0xE0 | counter4), 0xF1, 0xF0, 0xF2, 0xF2, 0xFE
  };
  sendCRC(0x297, restraint2, 6, 0x28);

  uint8_t tpms[] = { (uint8_t)(0xF0 | counter4), 0xA2, 0xA0, 0xA0 };
  sendCRC(0x369, tpms, 4, 0xC5);

  uint8_t oil[] = {
    (uint8_t)(0x10 | counter4), 0x82, 0x4E, 0x7E,
    (uint8_t)(constrain(coolantTemp, 0, 200) + 50), 0x05, 0x89
  };
  sendCRC(0x3F9, oil, 7, 0xF1);

  uint8_t temp[] = {
    0x3E, (uint8_t)constrain(coolantTemp, 0, 200),
    0x64, 0x64, 0x64, 0x01, 0xF1
  };
  sendCRC(0x2C4, temp, 7, 0xB2);

  uint8_t brake[] = {
    (uint8_t)(0xF0 | counter4), 0x38, 0x00,
    (uint8_t)(handbrake ? 0x15 : 0x14)
  };
  sendCRC(0x36F, brake, 4, 0x17);
}

void sendFuel() {
  // BMW F-series uses a nonlinear fuel-gauge mapping (CarCluster F10 calibration):
  // 0% -> 37, 50% -> 18, 100% -> 4. The mirrored bytes are intentional.
  const int percent = constrain(fuelPercent, 0, 100);
  const int mappedFuel = (percent <= 50)
      ? map(percent, 0, 50, 37, 18)
      : map(percent, 50, 100, 18, 4);

  const uint8_t data[] = {
    0x00, (uint8_t)mappedFuel,
    0x00, (uint8_t)mappedFuel,
    0x00
  };
  sendRaw(0x349, data, 5);
}

// Experimental F10 clock frame. Related F10 firmware projects report that
// this frame does NOT set the clock on every cluster revision. Bench-test only.
void sendClusterClock() {
  if (!ENABLE_EXPERIMENTAL_CLOCK_FRAME || !clockTimeReceived) return;

  const uint8_t data[] = {
    (uint8_t)constrain(clockHours, 0, 23),
    (uint8_t)constrain(clockMinutes, 0, 59),
    0x00, 0x01, 0x01, 0xDF, 0x07, 0xF2
  };
  sendRaw(0x39E, data, 8);
}

void sendDistanceFrames() {
  uint8_t mpg[] = { messageCount, 0xFF, 0x64, 0x64, 0x64, 0x01, 0xF1 };
  sendCRC(0x2C4, mpg, 7, 0xC6);

  uint8_t mpg2[] = {
    (uint8_t)(0xF0 | counter4),
    (uint8_t)(distanceCounter & 0xFF),
    (uint8_t)(distanceCounter >> 8), 0xF2
  };
  sendCRC(0x2BB, mpg2, 4, 0xDE);
  distanceCounter += (uint16_t)(speedKmh * 2.9f);
}

void sendBlinkers(bool left, bool right) {
  uint8_t status = (!left && !right)
      ? 0x80
      : (uint8_t)(0x81 | (left << 4) | (right << 5));
  uint8_t data[] = { status, 0xF0 };
  sendRaw(0x1F6, data, 2);
}

void sendLights(bool mainLights, bool mainBeam, bool rearFog, bool frontFog) {
  uint8_t status = (uint8_t)((mainBeam << 1) | (mainLights << 2) |
                             (frontFog << 5) | (rearFog << 6));
  uint8_t data[] = { status, 0xC0, 0xF7 };
  sendRaw(0x21A, data, 3);
}

void sendSlowFrames() {
  sendLights((lowBeam || parkingLights), highBeam, false, false);

  uint8_t brightness[] = { 253, 0xFF };
  sendRaw(0x202, brightness, 2);

  uint8_t mode[] = {
    (uint8_t)(0xF0 | counter4), 0x00, 0x00, 0x02, 0x11, 0xC0
  };
  sendCRC(0x3A7, mode, 6, 0x4A);

  uint8_t acc[] = {
    (uint8_t)(0xF0 | accCounter), 0x5C, 0x70, 0x00, 0x00
  };
  sendCRC(0x33B, acc, 5, 0x6B);
  accCounter += 4;
  if (accCounter > 0x0E) accCounter -= 0x0F;
}

void sendAlerts() {
  uint8_t alertDoor[] = { 0x40, 0x0F, 0x00, 0x28, 0xFF, 0xFF, 0xFF, 0xFF };
  sendRaw(0x5C0, alertDoor, 8);

  uint8_t alertDSC[] = {
    0x40, 0xD7, 0x00, (uint8_t)(tractionActive ? 0x29 : 0x28),
    0xFF, 0xFF, 0xFF, 0xFF
  };
  sendRaw(0x5C0, alertDSC, 8);
}

void updateFast() {
  // Keep the known-good 100 ms cadence and shared BMW counter for speed/RPM
  // and supporting frames. Needle interpolation is still calculated at 50 Hz.
  sendIgnition();
  sendSpeed(smoothSpeedKmh);
  sendRPM(smoothRpmValue);
  sendGear();
  sendBasicFrames();
  sendFuel();
  sendDistanceFrames();
  // Hazard mode forces both indicators on together; cluster handles the flash.
  sendBlinkers(leftBlinker || hazardLights, rightBlinker || hazardLights);
  sendAlerts();

  messageCount++;
  if (messageCount >= 254) messageCount = 0;

  counter4++;
  if (counter4 >= 14) counter4 = 0;
}

// ---------------------------------------------------------------------------
// Serial JSON parsing. Supports SimHub's action:10 message and manual test cmds.
// ---------------------------------------------------------------------------
bool getJsonToken(const char *json, const char *key, char *out, size_t outSize) {
  if (!json || !key || !out || outSize < 2) return false;

  char pattern[40];
  snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  const char *p = strstr(json, pattern);
  if (!p) return false;
  p = strchr(p + strlen(pattern), ':');
  if (!p) return false;
  p++;
  while (*p && isspace((unsigned char)*p)) p++;

  bool quoted = (*p == '\"');
  if (quoted) p++;

  size_t i = 0;
  while (*p && i < outSize - 1) {
    if (quoted) {
      if (*p == '\"') break;
    } else {
      if (*p == ',' || *p == '}' || isspace((unsigned char)*p)) break;
    }
    out[i++] = *p++;
  }
  out[i] = '\0';
  return i > 0;
}

long getJsonLong(const char *json, const char *key, long fallback) {
  char token[40];
  if (!getJsonToken(json, key, token, sizeof(token))) return fallback;
  if (token[0] == 't' || token[0] == 'T') return 1;
  if (token[0] == 'f' || token[0] == 'F') return 0;
  char *endPtr = nullptr;
  long result = strtol(token, &endPtr, 10);
  return (endPtr == token) ? fallback : result;
}

void setGearFromText(const char *text) {
  if (!text || !text[0]) return;
  char first = (char)toupper((unsigned char)text[0]);

  if (first == 'P') { gear = 'P'; return; }
  if (first == 'R' || first == '-') { gear = 'R'; return; }
  if (first == 'N') { gear = 'N'; return; }
  if (first == 'D') { gear = 'D'; return; }

  char *endPtr = nullptr;
  long number = strtol(text, &endPtr, 10);
  if (endPtr != text) {
    if (number < 0) gear = 'R';
    else if (number == 0) gear = 'N';
    else gear = 'D'; // ETS2 forward gears are represented as D on this cluster
  }
}

void processJsonMessage(const char *line) {
  long action = getJsonLong(line, "action", 10);
  if (action != 10) return;

  targetSpeedKmh = constrain((int)getJsonLong(line, "spe", targetSpeedKmh), 0, 260);
  targetRpmValue = constrain((int)getJsonLong(line, "rpm", targetRpmValue), 0, 6000);

  char gearText[24];
  if (getJsonToken(line, "gea", gearText, sizeof(gearText))) setGearFromText(gearText);

  leftBlinker = getJsonLong(line, "lft", leftBlinker ? 1 : 0) != 0;
  rightBlinker = getJsonLong(line, "rit", rightBlinker ? 1 : 0) != 0;
  hazardLights = getJsonLong(line, "haz", hazardLights ? 1 : 0) != 0;

  // Only replace the gauge value when the packet actually contains fuel.
  // This avoids silently forcing the sender's default (50%) when the field is absent.
  char fuelToken[24];
  if (getJsonToken(line, "fuel", fuelToken, sizeof(fuelToken))) {
    char *fuelEnd = nullptr;
    long parsedFuel = strtol(fuelToken, &fuelEnd, 10);
    if (fuelEnd != fuelToken) fuelPercent = constrain((int)parsedFuel, 0, 100);
  }

  long parsedHours = getJsonLong(line, "hh", -1);
  long parsedMinutes = getJsonLong(line, "mm", -1);
  if (parsedHours >= 0 && parsedHours <= 23 &&
      parsedMinutes >= 0 && parsedMinutes <= 59) {
    clockHours = (int)parsedHours;
    clockMinutes = (int)parsedMinutes;
    clockTimeReceived = true;
  }

  handbrake = getJsonLong(line, "hnb", handbrake ? 1 : 0) != 0;
  lowBeam = getJsonLong(line, "low", lowBeam ? 1 : 0) != 0;
  parkingLights = getJsonLong(line, "par", parkingLights ? 1 : 0) != 0;
  highBeam = getJsonLong(line, "high", highBeam ? 1 : 0) != 0;
  tractionActive = getJsonLong(line, "tra", tractionActive ? 1 : 0) != 0;
  gamePaused = getJsonLong(line, "pau", 0) != 0;
  gameRunning = getJsonLong(line, "run", 1) != 0;

  telemetryReceived = true;
  lastTelemetryTime = millis();
  manualMode = false;
}

void processManualCommand(char *line) {
  if (!line || !line[0]) return;
  manualMode = true;
  char key = (char)toupper((unsigned char)line[0]);
  const char *value = line + 1;
  long number = atol(value);

  switch (key) {
    case 'S': targetSpeedKmh = constrain((int)number, 0, 260); break;
    case 'R': targetRpmValue = constrain((int)number, 0, 6000); break;
    case 'G': setGearFromText(value); break;
    case 'H': handbrake = (number != 0); break;
    case 'I': ignition = (number != 0); break;
    case 'L': leftBlinker = (number != 0); break;
    case 'Q': rightBlinker = (number != 0); break;
    case 'F': fuelPercent = constrain((int)number, 0, 100); break;
  }
}

void processSerialLine(char *line) {
  while (*line && isspace((unsigned char)*line)) line++;
  if (!*line) return;
  if (*line == '{') processJsonMessage(line);
  else processManualCommand(line);
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;

    if (c == '\n') {
      if (!serialOverflow) {
        serialBuffer[serialIndex] = '\0';
        processSerialLine(serialBuffer);
      }
      serialIndex = 0;
      serialOverflow = false;
      continue;
    }

    if (serialOverflow) continue;
    if (serialIndex < sizeof(serialBuffer) - 1) {
      serialBuffer[serialIndex++] = c;
    } else {
      serialIndex = 0;
      serialOverflow = true;
    }
  }
}

void resetLiveSignals() {
  leftBlinker = false;
  rightBlinker = false;
  hazardLights = false;
  lowBeam = false;
  parkingLights = false;
  highBeam = false;
  handbrake = false;
  tractionActive = false;
  gear = 'N';
}

void updateNeedles(uint32_t now) {
  // Вызывается из loop каждые 20 мс вместе с updateFast()
  lastNeedleUpdate = now;

  bool fresh = telemetryReceived && (now - lastTelemetryTime <= TELEMETRY_TIMEOUT_MS);
  bool active = manualMode || fresh;
  float wantedSpeed = (active && !gamePaused) ? (float)targetSpeedKmh : 0.0f;
  float wantedRpm = (active && !gamePaused) ? (float)targetRpmValue : 0.0f;

  smoothSpeedKmh += (wantedSpeed - smoothSpeedKmh) * SPEED_NEEDLE_EASING;
  smoothRpmValue += (wantedRpm - smoothRpmValue) * RPM_NEEDLE_EASING;

  if (wantedSpeed == 0 && smoothSpeedKmh < 0.3f) smoothSpeedKmh = 0;
  if (wantedRpm == 0 && smoothRpmValue < 8.0f) smoothRpmValue = 0;

  speedKmh = (int)(smoothSpeedKmh + 0.5f);
  rpmValue = (int)(smoothRpmValue + 0.5f);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.setTimeout(10);
  SPI.begin();

  while (CAN.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ) != CAN_OK) {
    delay(500);
  }
  CAN.setMode(MCP_NORMAL);
  delay(300);
}

void loop() {
  readSerial();
  uint32_t now = millis();

  bool fresh = telemetryReceived && (now - lastTelemetryTime <= TELEMETRY_TIMEOUT_MS);
  if (!manualMode && !fresh) {
    targetSpeedKmh = 0;
    targetRpmValue = 0;
    resetLiveSignals();
  }

  // Быстрые кадры (включая скорость 0x1A1 и обороты 0x0F3) — 50 Гц, каждые 20 мс,
  // как в оригинальном CarCluster. Раньше было 100 мс -> стрелка тахометра шла ступеньками.
  if (now - lastFastUpdate >= 20) {
    lastFastUpdate = now;
    updateNeedles(now);
    updateFast();
  }

  if (now - lastSlowUpdate >= 500) {
    lastSlowUpdate = now;
    sendSlowFrames();
  }

  if (now - lastClockSend >= 1000) {
    lastClockSend = now;
    sendClusterClock();
  }
}

