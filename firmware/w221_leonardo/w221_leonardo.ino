// Mercedes-Benz W221 (S-Class) instrument cluster controller — Arduino Leonardo + MCP2515
//
// Ported from r00li/CarCluster (MercedesW221Cluster, GPL-3.0) to the same hardware
// and SimHub JSON protocol as the F10 Leonardo firmware.
//
// Hardware:
//   Arduino Leonardo -> MCP2515 (8 MHz crystal, 500 kbit/s):
//     VCC -> 5V, GND -> GND, CS -> D10,
//     SCK -> ICSP-3 (D15), MISO -> ICSP-1 (D14), MOSI -> ICSP-4 (D16)
//   Mercedes W221 cluster (CAN F bus):
//     pins 1, 2, 3, 9 -> GND
//     pins 4, 5      -> +12V
//     pin 12         -> CAN-L (MCP2515 CANL)
//     pin 13         -> CAN-H (MCP2515 CANH)
//   120 ohm CAN termination is REQUIRED on the MCP2515 side (enable the jumper).
//
// Telemetry:
//   SimHub -> Custom Serial Devices (115200, JSON action:10) — the same
//   simhub/custom_serial_message.js as for the F10 sketch is used.
//
// Manual test commands via Serial Monitor (115200, newline):
//   S120 (speed), R3000 (rpm), GP/GR/GN/GD/GM3 (gear P/R/N/D/M3..M7),
//   F50 (fuel %), T90 (coolant °C), E20 (outside °C), H1/H0 (handbrake),
//   D1/D0 (door open), L1/Q1 (blinkers), K / K1..K5 (steering buttons:
//   1 up, 2 down, 3 left, 4 right, 5/OK), I1/I0 (ignition)
//
// License: GPL-3.0. Based on r00li/CarCluster.

#include <SPI.h>
#include <mcp_can.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

constexpr uint8_t CAN_CS = 10;

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t TELEMETRY_TIMEOUT_MS = 1500;
constexpr float SPEED_NEEDLE_EASING = 0.22f;
constexpr float RPM_NEEDLE_EASING = 0.08f;
constexpr int MAX_RPM_VALUE = 6000;
constexpr int MAX_SPEED_VALUE = 260;

MCP_CAN CAN(CAN_CS);

int coolantTemp = 90;
int fuelPercent = 50;
int outsideTemp = 20;
uint8_t driveMode = 2; // 1 Traction, 2 Comfort, 4 Sport, 5 Sport+, 6 DSC off, 7 Eco

int targetSpeedKmh = 0;
int targetRpmValue = 0;
float smoothSpeedKmh = 0.0f;
float smoothRpmValue = 0.0f;
int speedKmh = 0;
int rpmValue = 0;

char gear = 'P';       // P/R/N/D/M
uint8_t gearIndex = 0; // M1..M7
bool ignition = true;
bool handbrake = false;
bool leftBlinker = false;
bool rightBlinker = false;
bool hazardLights = false;
bool highBeam = false;
bool tractionActive = false;
uint8_t doorMask = 0;
bool gameRunning = false;
bool gamePaused = false;
bool telemetryReceived = false;
bool manualMode = false;

uint8_t count = 0;
uint8_t buttonEvent = 0;

uint32_t lastNeedleUpdate = 0;
uint32_t lastFastUpdate = 0;
uint32_t lastTelemetryTime = 0;

char serialBuffer[420];
size_t serialIndex = 0;
bool serialOverflow = false;

// ---------------------------------------------------------------------------
// W221 CAN frames (from CarCluster MercedesW221Cluster)
// ---------------------------------------------------------------------------
void sendRaw(uint16_t id, const uint8_t *data, uint8_t len) {
  CAN.sendMsgBuf(id, 0, len, (uint8_t *)data);
}

void sendIgnition() {
  // Byte 0: 0xC2 = ACC, 0xCC = ignition, 0x07 = crank, 0xCF = off
  uint8_t ignitionBuff[] = {
    (uint8_t)(ignition ? 0xCC : 0xCF), 0x80, 0xCF, 0xAD, 0xAA, 0x07, 0x10, 0x55
  };
  sendRaw(0x001, ignitionBuff, 8);

  // Key status (no key errors)
  uint8_t keyBuff[] = { 0x00, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
  sendRaw(0x2F8, keyBuff, 8);
}

void sendBasicDriveParameters(int speed, int rpm) {
  // RPM: 0x105
  uint32_t tempRPM = (uint32_t)rpm * 384UL / 100UL; // rpm * 3.84
  uint8_t rpmH = (uint8_t)((tempRPM >> 8) & 0xFF);
  uint8_t rpmVal = (uint8_t)((uint32_t)rpmH * 27UL / 100UL); // rpmH * 0.27
  uint8_t rpmBuff[] = { rpmVal, rpmVal, 0x7F, 0x00, 0x00, 0xC9, 0x63, 0x1A };
  sendRaw(0x105, rpmBuff, 8);

  // Speed: 0x203 (all 8 bytes = speedH * 0.125)
  uint32_t speedTmp = (uint32_t)((float)speed / 0.0072f);
  uint8_t speedH = (uint8_t)((speedTmp >> 8) & 0xFF);
  uint8_t spd = (uint8_t)(speedH / 8);
  uint8_t speedBuff[8];
  memset(speedBuff, spd, sizeof(speedBuff));
  sendRaw(0x203, speedBuff, 8);
}

uint8_t gearCodeForW221() {
  if (gear == 'P') return 0x50;
  if (gear == 'R') return 0x52;
  if (gear == 'N') return 0x4E;
  if (gear == 'M' && gearIndex >= 1 && gearIndex <= 7) return gearIndex;
  return 0x44; // D
}

uint8_t driveModeByteForW221() {
  // Auto = 65, Comfort = 67, Eco = 69, Eco+ = 71, M = 77, Sport = 83, Sport+ = 84
  switch (driveMode) {
    case 4: return 83; // Sport
    case 5: return 84; // Sport+
    case 6: return 77; // M / DSC off
    case 7: return 69; // Eco Pro
    default: return 67; // Comfort
  }
}

void sendGear() {
  uint8_t gc = gearCodeForW221();
  uint8_t transmission1[] = { gc, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, count };
  sendRaw(0x0F3, transmission1, 8);
  sendRaw(0x2F5, transmission1, 8);

  uint8_t driveModeFrame[] = {
    gc, driveModeByteForW221(), 0x00, 0x00, 0x00, 0x01, 0x00, count
  };
  sendRaw(0x2F3, driveModeFrame, 8);
}

void sendCoolantTemperature(int temperature) {
  uint8_t scaled = (uint8_t)map(constrain(temperature, 40, 120), 40, 120, 77, 161);
  uint8_t coolantTempBuffer[] = {
    scaled, 0xF0, 0x96, 0x80, 0x48, 0x1A, 0x8F, 0x09
  };
  sendRaw(0x30D, coolantTempBuffer, 8);
}

void sendBlinkers(bool left, bool right) {
  uint8_t indicators = (left && right) ? 250 : (left ? 100 : (right ? 150 : 0));
  uint8_t blinkerBuffer[] = { indicators, 0xC8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
  sendRaw(0x029, blinkerBuffer, 8);
}

void sendFuel(int fuelPercentage) {
  int fuela = 0;
  int fuelb = 0;
  int p = constrain(fuelPercentage, 0, 100);
  if (p > 40) {
    fuela = 0;
    fuelb = 210 - (int)((p - 40) * 3.166f);
  } else {
    fuelb = 210;
    fuela = (int)((p - 40) * -5.25f);
  }
  uint8_t fuelBuffer[] = { (uint8_t)fuela, (uint8_t)fuelb, 0, 0, 0, 0, 0, 0 };
  sendRaw(0x0F8, fuelBuffer, 8);
}

void sendAbs(bool absOn, bool tractionOn) {
  uint8_t absBuffer[] = {
    0x00, 0x00, (uint8_t)((tractionOn ? 1 : 0) | ((absOn ? 1 : 0) << 2)),
    0x00, 0x00, 0x00, 0x00, 0x00
  };
  sendRaw(0x247, absBuffer, 8);
}

void sendStatusMessages(bool doorOpen, bool beamHigh, int outdoorTemp) {
  int t = constrain(outdoorTemp, -40, 87);
  uint8_t temp = (uint8_t)((t + 40) * 2);
  uint8_t statusBuffer[] = {
    (uint8_t)(doorOpen ? 2 : 0), 0x00, 0x00, (uint8_t)(beamHigh ? 1 : 0),
    0x00, temp, 0x00, 0x00
  };
  sendRaw(0x139, statusBuffer, 8);
}

void sendParkingBrake(bool parkingBrake) {
  uint8_t parkBrakeBuff[] = {
    0x00, (uint8_t)(parkingBrake ? 0x04 : 0x00), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
  };
  sendRaw(0x17A, parkBrakeBuff, 8);
}

void sendOthers() {
  uint8_t zeros[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };

  sendRaw(0x005, zeros, 8); // Traction
  sendRaw(0x375, zeros, 8); // Airbag
  sendRaw(0x378, zeros, 8); // Distronic

  uint8_t glowPlug[] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10 };
  sendRaw(0x33D, glowPlug, 8);

  sendRaw(0x340, zeros, 8); // Power steering

  uint8_t tpms[] = { 0x00, 0x00, 0x00, 0x20, 0x40, 0x40, 0x40, 0x40 };
  sendRaw(0x2FF, tpms, 8);

  sendRaw(0x206, zeros, 8);
  sendRaw(0x208, zeros, 8);
  sendRaw(0x30E, zeros, 8);
  sendRaw(0x379, zeros, 8);
  sendRaw(0x2FA, zeros, 8);
}

void sendSteeringWheelControls(uint8_t button) {
  uint8_t buttonCommand[] = { 0, 0, 0, 0, 0, 0, 0, 0 };
  switch (button) {
    case 1: buttonCommand[4] = 0x01; break; // Up
    case 2: buttonCommand[4] = 0x02; break; // Down
    case 3: buttonCommand[4] = 0x08; break; // Left
    case 4: buttonCommand[4] = 0x04; break; // Right
    case 5: buttonCommand[5] = 0x48; break; // OK
    default: break;
  }
  sendRaw(0x045, buttonCommand, 8);
}

void updateFast() {
  sendIgnition();
  sendBasicDriveParameters(speedKmh, rpmValue);
  sendGear();
  sendCoolantTemperature(coolantTemp);
  sendBlinkers(leftBlinker || hazardLights, rightBlinker || hazardLights);
  sendFuel(fuelPercent);
  sendAbs(false, tractionActive);
  sendStatusMessages(doorMask != 0, highBeam, outsideTemp);
  sendParkingBrake(handbrake);
  sendOthers();
  sendSteeringWheelControls(buttonEvent);
  buttonEvent = 0;

  count++;
  if (count >= 254) count = 0;
}

// ---------------------------------------------------------------------------
// Serial JSON parsing (same protocol as the F10 Leonardo sketch)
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

  if (first == 'P') { gear = 'P'; gearIndex = 0; return; }
  if (first == 'R' || first == '-') { gear = 'R'; gearIndex = 0; return; }
  if (first == 'N') { gear = 'N'; gearIndex = 0; return; }
  if (first == 'D') { gear = 'D'; gearIndex = 0; return; }
  if (first == 'M') {
    gear = 'M';
    long n = strtol(text + 1, nullptr, 10);
    gearIndex = (n >= 1 && n <= 7) ? (uint8_t)n : 0;
    return;
  }

  char *endPtr = nullptr;
  long number = strtol(text, &endPtr, 10);
  if (endPtr != text) {
    if (number < 0) { gear = 'R'; gearIndex = 0; }
    else if (number == 0) { gear = 'N'; gearIndex = 0; }
    else { gear = 'D'; gearIndex = 0; }
  }
}

uint8_t normalizeDriveMode(int mode) {
  if (mode == 1 || mode == 2 || mode == 4 || mode == 5 || mode == 6 || mode == 7) {
    return (uint8_t)mode;
  }
  return 2;
}

void processJsonMessage(const char *line) {
  long action = getJsonLong(line, "action", 10);
  if (action != 10) return;

  targetSpeedKmh = constrain((int)getJsonLong(line, "spe", targetSpeedKmh), 0, MAX_SPEED_VALUE);
  targetRpmValue = constrain((int)getJsonLong(line, "rpm", targetRpmValue), 0, MAX_RPM_VALUE);

  char gearText[24];
  if (getJsonToken(line, "gea", gearText, sizeof(gearText))) setGearFromText(gearText);
  long parsedGix = getJsonLong(line, "gix", -1);
  if (parsedGix >= 0 && parsedGix <= 8) gearIndex = (uint8_t)parsedGix;

  leftBlinker = getJsonLong(line, "lft", leftBlinker ? 1 : 0) != 0;
  rightBlinker = getJsonLong(line, "rit", rightBlinker ? 1 : 0) != 0;
  hazardLights = getJsonLong(line, "haz", hazardLights ? 1 : 0) != 0;

  char fuelToken[24];
  if (getJsonToken(line, "fuel", fuelToken, sizeof(fuelToken))) {
    char *fuelEnd = nullptr;
    long parsedFuel = strtol(fuelToken, &fuelEnd, 10);
    if (fuelEnd != fuelToken) fuelPercent = constrain((int)parsedFuel, 0, 100);
  }

  coolantTemp = constrain((int)getJsonLong(line, "ct", coolantTemp), 0, 200);
  outsideTemp = constrain((int)getJsonLong(line, "oat", outsideTemp), -40, 87);
  driveMode = normalizeDriveMode((int)getJsonLong(line, "drm", driveMode));

  handbrake = getJsonLong(line, "hnb", handbrake ? 1 : 0) != 0;
  highBeam = getJsonLong(line, "high", highBeam ? 1 : 0) != 0;
  tractionActive = getJsonLong(line, "tra", tractionActive ? 1 : 0) != 0;
  doorMask = (uint8_t)getJsonLong(line, "dor", doorMask);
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
    case 'S': targetSpeedKmh = constrain((int)number, 0, MAX_SPEED_VALUE); break;
    case 'R': targetRpmValue = constrain((int)number, 0, MAX_RPM_VALUE); break;
    case 'G': setGearFromText(value); break;
    case 'F': fuelPercent = constrain((int)number, 0, 100); break;
    case 'T': coolantTemp = constrain((int)number, 0, 200); break;
    case 'E': outsideTemp = constrain((int)number, -40, 87); break;
    case 'H': handbrake = (number != 0); break;
    case 'I': ignition = (number != 0); break;
    case 'L': leftBlinker = (number != 0); break;
    case 'Q': rightBlinker = (number != 0); break;
    case 'D': doorMask = (number != 0) ? 1 : 0; break;
    case 'K': buttonEvent = (number >= 1 && number <= 5) ? (uint8_t)number : 5; break;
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
  highBeam = false;
  handbrake = false;
  tractionActive = false;
  gear = 'N';
  gearIndex = 0;
}

void updateNeedles(uint32_t now) {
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

  if (now - lastNeedleUpdate >= 20) {
    updateNeedles(now);
  }

  if (now - lastFastUpdate >= 100) {
    lastFastUpdate = now;
    updateFast();
  }
}
