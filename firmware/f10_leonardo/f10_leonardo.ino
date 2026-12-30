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
//   S120 (speed), R3000 (rpm), GD / GP / GR / GN / GD5 / GS4 / GM3 (gear),
//   F50 (fuel %), T90 (coolant °C), O90 (oil °C), E20 (outside °C),
//   B100 (brightness 0..100), M2 (drive mode 1..7), H1/H0 (handbrake),
//   V80 (overspeed limit km/h, 0 = off),
//   I1/I0 (ignition), L1/Q1 (blinkers), K (BC button on steering wheel),
//   Y<lang> (cluster language byte, e.g. Y14 = Russian, Y2 = English UK, Y3 = English US),
//   C<id> / X<id> (show / clear CC-ID warning, e.g. C39, C58, C139, C215),
//   A (return to automatic warnings)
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
constexpr float SPEED_NEEDLE_EASING = 0.22f;
constexpr float RPM_NEEDLE_EASING = 0.08f;
constexpr bool ENABLE_EXPERIMENTAL_CLOCK_FRAME = true; // CAN ID 0x39E
constexpr int MAX_RPM_VALUE = 6000;
constexpr int MAX_SPEED_VALUE = 260;
// 0x291 byte 0 language: 0x02 English UK, 0x03 English US, 0x04 Spanish,
// 0x0E Russian, 0x12 Polish. Can be changed live with manual command Y<num>.
constexpr uint8_t CLUSTER_LANGUAGE_DEFAULT = 0x0E;

MCP_CAN CAN(CAN_CS);

// Gauge values
int coolantTemp = 90;
int oilTemp = 90;
int fuelPercent = 50;
int outsideTemp = 20;
uint8_t brightness = 100;
uint8_t driveMode = 2; // 1 Traction, 2 Comfort, 4 Sport, 5 Sport+, 6 DSC off, 7 Eco Pro
uint8_t clusterLanguage = CLUSTER_LANGUAGE_DEFAULT;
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

char gear = 'P';      // P/R/N/D/S/M shown by the cluster
uint8_t gearIndex = 0; // forward gear 1..8 (D5, S4, M3...)
bool ignition = true;
bool handbrake = false;
bool leftBlinker = false;
bool rightBlinker = false;
bool hazardLights = false;
bool lowBeam = false;
bool parkingLights = false;
bool highBeam = false;
bool frontFog = false;
bool rearFog = false;
bool tractionActive = false;
bool engineLight = false;    // yellow check engine (ETS2 damage warning, >= 15 %)
bool engineCritical = false; // red check / stop engine (ETS2 critical damage, >= 50 %)
int speedLimitKmh = 80;      // overspeed warning threshold (CC-ID 62), 0 = off
bool cruiseActive = false;   // cruise control engaged (CC-ID 69)
bool trailerAttached = false; // trailer coupled (CC-ID 153)
uint8_t doorMask = 0; // bit0 FL, bit1 FR, bit2 RL, bit3 RR
uint8_t tireMask = 0; // bit0 FL, bit1 FR, bit2 RL, bit3 RR
bool gameRunning = false;
bool gamePaused = false;
bool telemetryReceived = false;
bool manualMode = false;
bool manualAlertMode = false;

uint8_t counter4 = 0;
uint8_t messageCount = 0;
uint8_t accCounter = 0;
uint16_t distanceCounter = 0;
float distanceAccumulator = 0.0f;

// Alert state tracking (send CC-ID frames on change)
uint8_t lastDoorMask = 0;
uint8_t lastTireMask = 0;
bool lastNeutral = false;
bool lastAutoHold = false;
bool lastPressBrake = false;
bool lastEngineStopped = false;
bool lastOverspeed = false;
bool lastEngineLight = false;
bool lastEngineCritical = false;
bool lastCruise = false;
bool lastTrailer = false;
bool lastGearbox103 = false;
bool lastGearbox104 = false;
bool lastGearbox105 = false;
uint32_t zeroSpeedStart = 0;

// Steering wheel BC button
bool buttonPending = false;
bool buttonPressed = false;
uint32_t buttonPressTime = 0;

uint32_t lastNeedleUpdate = 0;
uint32_t lastFastUpdate = 0;
uint32_t lastSlowUpdate = 0;
uint32_t lastTelemetryTime = 0;
uint32_t lastClockSend = 0;

char serialBuffer[420];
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

// CC-ID warning frame: active=0x29 shows, 0x28 clears.
void sendAlert(uint8_t ccId, bool active) {
  uint8_t msg[8] = { 0x40, ccId, 0x00, (uint8_t)(active ? 0x29 : 0x28),
                     0xFF, 0xFF, 0xFF, 0xFF };
  sendRaw(0x5C0, msg, 8);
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
  if (s > MAX_SPEED_VALUE) s = MAX_SPEED_VALUE;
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
  else if (gear == 'N') gearCode = 1;
  else if (gear == 'M' && gearIndex >= 1 && gearIndex <= 9) gearCode = gearIndex + 4;

  uint8_t data[] = {
    (uint8_t)(0x60 | counter4), rpmScaled, 0xC0, 0xF0,
    gearCode, 0xFF, 0xFF
  };
  sendCRC(0x0F3, data, 7, 0x7A);
}

void sendGear() {
  uint8_t selectedGear = 0x80;
  switch (gear) {
    case 'P': selectedGear = 0x20; break;
    case 'R': selectedGear = 0x40; break;
    case 'N': selectedGear = 0x60; break;
    case 'D': selectedGear = 0x80; break;
    case 'S': selectedGear = 0x81; break;
    case 'M': selectedGear = 0x82; break;
    default:  selectedGear = 0x60; break;
  }
  uint8_t first = (uint8_t)(counter4 & 0x0F);
  if ((gear == 'D' || gear == 'S' || gear == 'M') && gearIndex >= 1 && gearIndex <= 8) {
    first = (uint8_t)((gearIndex << 4) | (counter4 & 0x0F));
  }
  uint8_t data[] = { first, selectedGear, 0xFC, 0xFF };
  sendCRC(0x3FD, data, 4, 0xD6);
}

void sendBasicFrames() {
  uint8_t data4[] = { (uint8_t)(0xF0 | counter4), 0xFE, 0xFF, 0x14 };
  sendCRC(0x36E, data4, 4, 0xD8);

  uint8_t absSecondary[8];
  memset(absSecondary, counter4, sizeof(absSecondary));
  sendRaw(0xB6E, absSecondary, 8);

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
    (uint8_t)(constrain(oilTemp, 0, 200) + 50), 0x05, 0x89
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

// Extra gateway/chassis keep-alive frames (from CarCluster-F10-Enhanced)
// needed for standalone cluster operation (no real car modules on the bus).
void sendKeepAliveFrames() {
  uint8_t cnt = counter4;
  uint8_t c = counter4;

  uint8_t vehicleStatus[8] = {
    0xFF, 0xFF, 0xC0, 0xFF, 0xFF, 0xFF, 0xF0,
    (uint8_t)((messageCount & 1) ? 0xFD : 0xFC)
  };
  sendRaw(0x3A0, vehicleStatus, 8);

  uint8_t bodyController[8] = { 0x00, messageCount, 0, 0, 0, 0, 0, 0 };
  sendRaw(0xB68, bodyController, 8);

  uint8_t gatewayFrame[2] = { 0x79, 0x20 };
  sendRaw(0x381, gatewayFrame, 2);

  uint8_t icmFrame[8] = {
    (uint8_t)(0xF0 | cnt), 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00
  };
  sendRaw(0x130, icmFrame, 8);

  uint8_t steeringAngleFrame[8] = {
    (uint8_t)(0xF0 | cnt), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
  };
  sendRaw(0x0C4, steeringAngleFrame, 8);

  uint8_t wheelSpeedFrame[8] = {
    (uint8_t)(0xF0 | cnt), 0x10, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00
  };
  sendRaw(0x0AA, wheelSpeedFrame, 8);

  uint8_t batteryFrame[8] = {
    (uint8_t)(0xF0 | cnt), 0x64, 0x64, 0x64, 0x64, 0x64, 0x64, 0x64
  };
  sendRaw(0x3D0, batteryFrame, 8);

  uint8_t ahb[8];
  memset(ahb, highBeam ? 0x02 : 0x01, sizeof(ahb));
  sendRaw(0x36A, ahb, 8);

  // 0x30B (Auto Start/Stop keep-alive) is intentionally NOT sent:
  // on F20 clusters it lights the crossed-out "A START/STOP" icon and
  // hides the drive mode (COMFORT+) in the display. F10 does not need it.

  (void)c;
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

void sendClusterClock() {
  if (!ENABLE_EXPERIMENTAL_CLOCK_FRAME || !clockTimeReceived) return;

  const uint8_t data[] = {
    (uint8_t)constrain(clockHours, 0, 23),
    (uint8_t)constrain(clockMinutes, 0, 59),
    0x00, 0x01, 0x01, 0xDF, 0x07, 0xF2
  };
  sendRaw(0x39E, data, 8);
}

void sendOutsideTemperature() {
  int t = constrain(outsideTemp, -40, 87);
  uint8_t tempByte = (uint8_t)((t * 2) + 80);
  uint8_t data[2] = { tempByte, 0xFF };
  sendRaw(0x2CA, data, 2);
}

void sendLanguageAndUnits() {
  // byte0: language, byte1: 0x12 = Celsius, byte2: 0x59 = metric (km, l/100km)
  uint8_t frame[8] = { clusterLanguage, 18, 89, 0x00, 0x00, 0x00, 0x00, 0x00 };
  sendRaw(0x291, frame, 8);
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

  // BMW 0x2BB "distance vehicle": 16-bit counter with 1 cm resolution
  // (100 000 counts per km). Called at 50 Hz:
  //   increment = speed[km/h] * (100000 / 3600) / 50 = speed * 0.5555556
  // This makes the trip/odometer advance exactly with real distance driven.
  distanceAccumulator += smoothSpeedKmh * 0.5555556f;
  if (distanceAccumulator >= 1.0f) {
    uint16_t add = (uint16_t)distanceAccumulator;
    distanceAccumulator -= (float)add;
    distanceCounter += add;
  }
}

void sendBlinkers(bool left, bool right) {
  uint8_t status = (!left && !right)
      ? 0x80
      : (uint8_t)(0x81 | (left << 4) | (right << 5));
  uint8_t data[] = { status, 0xF0 };
  sendRaw(0x1F6, data, 2);
}

void sendLights(bool mainLights, bool mainBeam, bool rFog, bool fFog) {
  if (mainBeam) mainLights = true;
  uint8_t status = (uint8_t)((mainBeam << 1) | (mainLights << 2) |
                             (fFog << 5) | (rFog << 6));
  uint8_t data[] = { status, 0xC0, 0xF7 };
  sendRaw(0x21A, data, 3);
}

void sendBacklightBrightness(uint8_t percent) {
  if (percent > 100) percent = 100;
  uint8_t mapped = (uint8_t)map(percent, 0, 100, 0, 253);
  uint8_t data[] = { mapped, 0xFF };
  sendRaw(0x202, data, 2);
}

uint8_t normalizeDriveMode(int mode) {
  if (mode == 1 || mode == 2 || mode == 4 || mode == 5 || mode == 6 || mode == 7) {
    return (uint8_t)mode;
  }
  return 2;
}

void sendDriveMode() {
  uint8_t mode[] = {
    (uint8_t)(0xF0 | counter4), 0x00, 0x00, normalizeDriveMode(driveMode), 0x11, 0xC0
  };
  sendCRC(0x3A7, mode, 6, 0x4A);
}

void sendSlowFrames() {
  sendLights((lowBeam || parkingLights), highBeam, rearFog, frontFog);
  sendBacklightBrightness(brightness);
  sendDriveMode();

  uint8_t acc[] = {
    (uint8_t)(0xF0 | accCounter), 0x5C, 0x70, 0x00, 0x00
  };
  sendCRC(0x33B, acc, 5, 0x6B);
  accCounter += 4;
  if (accCounter > 0x0E) accCounter -= 0x0F;
}

// ---------------------------------------------------------------------------
// Warning / check-control messages (CAN ID 0x5C0, CC-IDs)
// ---------------------------------------------------------------------------
const uint8_t DOOR_CC_IDS[4] = { 15, 14, 16, 17 }; // FL, FR, RL, RR
const uint8_t TIRE_CC_IDS[4] = { 139, 143, 141, 140 }; // FL, FR, RL, RR

bool isFresh() {
  return telemetryReceived && (millis() - lastTelemetryTime <= TELEMETRY_TIMEOUT_MS);
}

bool isLive() {
  return manualMode || isFresh();
}

bool isDrivingContext() {
  return manualMode || (isFresh() && !gamePaused);
}

void updateAlerts() {
  if (manualAlertMode) return;

  // Doors
  if (doorMask != lastDoorMask) {
    for (uint8_t i = 0; i < 4; i++) {
      bool was = (lastDoorMask >> i) & 1;
      bool now = (doorMask >> i) & 1;
      if (was != now) sendAlert(DOOR_CC_IDS[i], now);
    }
    lastDoorMask = doorMask;
  }

  // TPMS per wheel + global warning
  if (tireMask != lastTireMask) {
    for (uint8_t i = 0; i < 4; i++) {
      bool was = (lastTireMask >> i) & 1;
      bool now = (tireMask >> i) & 1;
      if (was != now) sendAlert(TIRE_CC_IDS[i], now);
    }
    sendAlert(142, tireMask != 0);
    lastTireMask = tireMask;
  }

  // 215 DSC / traction intervention (kept refreshed every cycle)
  sendAlert(215, tractionActive);

  // Neutral (N) indicators: 0x178 and CC-ID 169 / 203
  bool neutralNow = ignition && gear == 'N';
  if (neutralNow) {
    uint8_t neutralPayload[] = { (uint8_t)(0xF0 | counter4), 0x60, 0xFC, 0xFF };
    sendCRC(0x178, neutralPayload, 4, 0x5A);
  }
  if (neutralNow || lastNeutral) {
    sendAlert(169, neutralNow);
    sendAlert(203, neutralNow);
  }
  lastNeutral = neutralNow;

  bool driving = isDrivingContext();
  uint32_t nowMs = millis();

  // CC-ID 53: Auto Hold text on the cluster display after 2 s at standstill
  bool wantAutoHold = false;
  if (driving && ignition && speedKmh == 0 && smoothSpeedKmh < 0.3f) {
    if (zeroSpeedStart == 0) zeroSpeedStart = nowMs;
    if (nowMs - zeroSpeedStart >= 2000) wantAutoHold = true;
  } else {
    zeroSpeedStart = 0;
  }
  if (wantAutoHold) {
    sendAlert(53, true);
    lastAutoHold = true;
  } else if (lastAutoHold) {
    sendAlert(53, false);
    lastAutoHold = false;
  }

  // CC-ID 40: Press brake to start (ignition on, engine not running)
  bool pressBrake = driving && ignition && rpmValue < 10;
  if (pressBrake != lastPressBrake) {
    sendAlert(40, pressBrake);
    lastPressBrake = pressBrake;
  }

  // CC-ID 21: engine stopped warning with hysteresis
  // (CC-ID 30 is reserved for the red critical-damage check engine warning)
  bool engineStoppedNow = lastEngineStopped;
  if (driving && ignition) {
    if (rpmValue < 50) engineStoppedNow = true;
    else if (rpmValue > 150) engineStoppedNow = false;
  } else {
    engineStoppedNow = false;
  }
  if (engineStoppedNow != lastEngineStopped) {
    sendAlert(21, engineStoppedNow);
    lastEngineStopped = engineStoppedNow;
  }

  // CC-ID 62: vehicle speed limit exceeded (threshold from ETS2 road limit or 80 km/h)
  bool overspeed = driving && speedLimitKmh > 0 && speedKmh > speedLimitKmh;
  if (overspeed != lastOverspeed) {
    sendAlert(62, overspeed);
    lastOverspeed = overspeed;
  }

  // CC-ID 69: cruise control engaged
  bool cruiseNow = cruiseActive;
  if (cruiseNow != lastCruise) {
    sendAlert(69, cruiseNow);
    lastCruise = cruiseNow;
  }

  // CC-ID 153: trailer attached
  bool trailerNow = isLive() && trailerAttached;
  if (trailerNow != lastTrailer) {
    sendAlert(153, trailerNow);
    lastTrailer = trailerNow;
  }

  // CC-ID 34: yellow check engine (confirmed on the real F10 cluster)
  bool cel = engineLight;
  if (cel != lastEngineLight) {
    sendAlert(34, cel);
    lastEngineLight = cel;
  }

  // CC-ID 30: red "Engine Problem, Stop Engine" (ETS2 critical damage >= 50 %)
  bool celRed = engineCritical;
  if (celRed != lastEngineCritical) {
    sendAlert(30, celRed);
    lastEngineCritical = celRed;
  }

  // CC-ID 39: coolant / oil overheat (kept refreshed every cycle)
  sendAlert(39, ignition && (oilTemp > 130 || coolantTemp > 115));

  // CC-ID 103 / 104 / 105: gearbox / oil temperature warnings
  bool g103 = ignition && oilTemp > 120 && rpmValue > 3500;
  if (g103 != lastGearbox103) { sendAlert(103, g103); lastGearbox103 = g103; }
  bool g104 = ignition && oilTemp > 130 && speedKmh > 80;
  if (g104 != lastGearbox104) { sendAlert(104, g104); lastGearbox104 = g104; }
  bool g105 = ignition && oilTemp > 140;
  if (g105 != lastGearbox105) { sendAlert(105, g105); lastGearbox105 = g105; }
}

void updateFast() {
  sendIgnition();
  sendSpeed(smoothSpeedKmh);
  sendRPM(smoothRpmValue);
  sendGear();
  sendBasicFrames();
  sendKeepAliveFrames();
  sendFuel();
  sendDistanceFrames();
  // Hazard mode forces both indicators on together; cluster handles the flash.
  sendBlinkers(leftBlinker || hazardLights, rightBlinker || hazardLights);
  updateAlerts();

  messageCount++;
  if (messageCount >= 254) messageCount = 0;

  counter4++;
  if (counter4 >= 14) counter4 = 0;
}

void serviceButton(uint32_t now) {
  if (!buttonPending) return;
  if (!buttonPressed) {
    uint8_t pressFrame[2] = { 0x4C, 0xFF };
    sendRaw(0x1EE, pressFrame, 2);
    buttonPressed = true;
    buttonPressTime = now;
  } else if (now - buttonPressTime >= 40) {
    uint8_t releaseFrame[2] = { 0x00, 0xFF };
    sendRaw(0x1EE, releaseFrame, 2);
    buttonPending = false;
    buttonPressed = false;
  }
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

  if (first == 'P') { gear = 'P'; gearIndex = 0; return; }
  if (first == 'R' || first == '-') { gear = 'R'; gearIndex = 0; return; }
  if (first == 'N') { gear = 'N'; gearIndex = 0; return; }
  if (first == 'D' || first == 'S' || first == 'M') {
    gear = first;
    long n = strtol(text + 1, nullptr, 10);
    gearIndex = (n >= 1 && n <= 8) ? (uint8_t)n : 0;
    return;
  }

  char *endPtr = nullptr;
  long number = strtol(text, &endPtr, 10);
  if (endPtr != text) {
    if (number < 0) { gear = 'R'; gearIndex = 0; }
    else if (number == 0) { gear = 'N'; gearIndex = 0; }
    else { gear = 'D'; gearIndex = (number <= 8) ? (uint8_t)number : 0; }
  }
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
  oilTemp = constrain((int)getJsonLong(line, "ot", oilTemp), 0, 200);
  outsideTemp = constrain((int)getJsonLong(line, "oat", outsideTemp), -40, 87);
  brightness = (uint8_t)constrain((int)getJsonLong(line, "brt", brightness), 0, 100);
  driveMode = normalizeDriveMode((int)getJsonLong(line, "drm", driveMode));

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
  frontFog = getJsonLong(line, "fogf", frontFog ? 1 : 0) != 0;
  rearFog = getJsonLong(line, "fogr", rearFog ? 1 : 0) != 0;
  tractionActive = getJsonLong(line, "tra", tractionActive ? 1 : 0) != 0;
  engineLight = getJsonLong(line, "cel", engineLight ? 1 : 0) != 0;
  engineCritical = getJsonLong(line, "celr", engineCritical ? 1 : 0) != 0;
  speedLimitKmh = constrain((int)getJsonLong(line, "lim", speedLimitKmh), 0, 200);
  cruiseActive = getJsonLong(line, "cru", cruiseActive ? 1 : 0) != 0;
  trailerAttached = getJsonLong(line, "trl", trailerAttached ? 1 : 0) != 0;
  doorMask = (uint8_t)getJsonLong(line, "dor", doorMask);
  tireMask = (uint8_t)getJsonLong(line, "tir", tireMask);
  gamePaused = getJsonLong(line, "pau", 0) != 0;
  gameRunning = getJsonLong(line, "run", 1) != 0;

  telemetryReceived = true;
  lastTelemetryTime = millis();
  manualMode = false;
  manualAlertMode = false;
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
    case 'H': handbrake = (number != 0); break;
    case 'I': ignition = (number != 0); break;
    case 'L': leftBlinker = (number != 0); break;
    case 'Q': rightBlinker = (number != 0); break;
    case 'F': fuelPercent = constrain((int)number, 0, 100); break;
    case 'T': coolantTemp = constrain((int)number, 0, 200); break;
    case 'O': oilTemp = constrain((int)number, 0, 200); break;
    case 'E': outsideTemp = constrain((int)number, -40, 87); break;
    case 'B': brightness = (uint8_t)constrain((int)number, 0, 100); break;
    case 'M': driveMode = normalizeDriveMode((int)number); break;
    case 'V': speedLimitKmh = constrain((int)number, 0, 200); break;
    case 'Y':
      clusterLanguage = (uint8_t)constrain((int)number, 0, 255);
      sendLanguageAndUnits();
      break;
    case 'K': buttonPending = true; buttonPressed = false; break;
    case 'C':
    case 'X': {
      long id = atol(value);
      if (id >= 0 && id <= 255) {
        manualAlertMode = true;
        sendAlert((uint8_t)id, key == 'C');
      }
      break;
    }
    case 'A': manualAlertMode = false; break;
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
  frontFog = false;
  rearFog = false;
  handbrake = false;
  tractionActive = false;
  cruiseActive = false;
  trailerAttached = false;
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

  // Быстрые кадры (включая скорость 0x1A1 и обороты 0x0F3) — 50 Гц, каждые 20 мс.
  if (now - lastFastUpdate >= 20) {
    lastFastUpdate = now;
    updateNeedles(now);
    updateFast();
  }

  serviceButton(now);

  if (now - lastSlowUpdate >= 500) {
    lastSlowUpdate = now;
    sendSlowFrames();
  }

  if (now - lastClockSend >= 1000) {
    lastClockSend = now;
    sendClusterClock();
    sendOutsideTemperature();
    sendLanguageAndUnits();
  }
}
