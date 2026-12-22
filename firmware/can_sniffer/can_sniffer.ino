// CAN sniffer for BMW F10 bench bus — Arduino Leonardo + MCP2515
//
// Prints every CAN frame received on the bus to the USB Serial Monitor.
// Use it to check whether a module (head unit, display, iDrive knob, cluster)
// is transmitting anything at all.
//
// Wiring (same as f10_leonardo):
//   Leonardo -> MCP2515: VCC=5V, GND=GND, CS=D10,
//                        SCK=ICSP-3 (D15), MISO=ICSP-1 (D14), MOSI=ICSP-4 (D16)
//   MCP2515 CANH -> bus CAN-H, CANL -> bus CAN-L
//   MCP2515: 8 MHz crystal, bus 500 kbit/s
//
// Library: MCP_CAN by coryjfowler (v1.5.1).
// Arduino IDE: Tools -> Board -> Arduino Leonardo, open Serial Monitor at 115200.
//
// Note: the sniffer does not transmit data frames, but it runs in normal mode
// and acknowledges valid frames on the bus (like any CAN node).

#include <SPI.h>
#include <mcp_can.h>
#include <stdio.h>

constexpr uint8_t CAN_CS = 10;
MCP_CAN CAN(CAN_CS);

constexpr uint8_t MAX_IDS = 24;
struct IdCount {
  uint32_t id;
  uint16_t count;
};
IdCount seen[MAX_IDS];
uint8_t seenCount = 0;
uint16_t seenOverflow = 0;

uint32_t framesTotal = 0;
uint32_t framesSecond = 0;
uint32_t lastSecond = 0;

void addSeen(uint32_t id) {
  for (uint8_t i = 0; i < seenCount; i++) {
    if (seen[i].id == id) {
      if (seen[i].count < 65535) seen[i].count++;
      return;
    }
  }
  if (seenCount < MAX_IDS) {
    seen[seenCount].id = id;
    seen[seenCount].count = 1;
    seenCount++;
  } else {
    seenOverflow++;
  }
}

void printFrame(uint32_t ms, uint32_t id, uint8_t len, const uint8_t *buf) {
  char line[64];
  int n = snprintf(line, sizeof(line), "%lu  %03lX  %u  ",
                   (unsigned long)ms, (unsigned long)id, (unsigned int)len);
  if (n < 0) return;
  if (n > (int)sizeof(line)) n = sizeof(line);

  for (uint8_t i = 0; i < len && i < 8; i++) {
    if (n + 4 >= (int)sizeof(line)) break;
    n += snprintf(line + n, sizeof(line) - n, "%02X ", buf[i]);
  }
  if (n < (int)sizeof(line) - 1) line[n++] = '\n';
  Serial.write((const uint8_t *)line, n);
}

void printSummary() {
  Serial.print(F("# "));
  Serial.print(framesSecond);
  Serial.print(F(" frames/s, total "));
  Serial.print(framesTotal);
  Serial.print(F(" | IDs:"));
  for (uint8_t i = 0; i < seenCount; i++) {
    Serial.print(' ');
    if (seen[i].id < 0x100) Serial.print('0');
    if (seen[i].id < 0x1000) Serial.print('0');
    Serial.print(seen[i].id, HEX);
    Serial.print('x');
    Serial.print(seen[i].count);
  }
  if (seenOverflow) {
    Serial.print(F(" +"));
    Serial.print(seenOverflow);
    Serial.print(F(" more"));
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println(F("BMW F10 CAN sniffer — Arduino Leonardo + MCP2515"));
  Serial.println(F("Bus: CAN 500 kbit/s, MCP2515 8 MHz"));
  Serial.println(F("Format: time_ms  ID  DLC  DATA"));

  SPI.begin();
  while (CAN.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ) != CAN_OK) {
    Serial.println(F("MCP2515 init failed, retrying..."));
    delay(500);
  }
  CAN.setMode(MCP_NORMAL);
  Serial.println(F("MCP2515 OK, listening. If nothing appears below, no frames are on the bus."));
  lastSecond = millis();
}

void loop() {
  if (CAN.checkReceive() == CAN_MSGAVAIL) {
    uint32_t id = 0;
    uint8_t ext = 0;
    uint8_t len = 0;
    uint8_t buf[8];
    CAN.readMsgBuf(&id, &ext, &len, buf);
    if (len > 8) len = 8;

    framesTotal++;
    framesSecond++;
    addSeen(id);
    printFrame(millis(), id, len, buf);
  }

  uint32_t now = millis();
  if (now - lastSecond >= 1000) {
    lastSecond = now;
    printSummary();
    framesSecond = 0;
    seenCount = 0;
    seenOverflow = 0;
  }
}
