// ADXL345 accelerometer -> ESP32 -> BLE notify -> Raspberry Pi   (node 1, "TSN-ACU")
// v3: same packet and UUIDs as before, plus truth pulse, random window length, status output.
//
// Wiring:
//   ADXL345 SDA  -> GPIO23        ADXL345 SCL -> GPIO22
//   ADXL345 INT2 -> GPIO27        (activity interrupt = knock timestamp)
//   ADXL345 INT1 -> GPIO13        (not used by this sketch; can stay connected)
//   ADXL345 VCC  -> 3V3           ADXL345 GND -> GND
//   (CS -> 3V3 for I2C mode, SDO -> GND for address 0x53, if your board has these pins)
//   Truth pulse: Pi GPIO17 (pin 11) -> GPIO33, Pi GND -> GND (evaluation only)
//
// What it does:
//   1. ADXL345 at 3200 Hz, activity interrupt on INT2 (a knock). The first INT2 rising edge
//      in each window is timestamped with the ESP32 microsecond clock -> t_edge_us, trigger = 1.
//   2. One 33-byte packet per window (40-60 ms, random length, so the send times do not
//      line up with the BLE connection events). Same format as the sound node.
//   3. Truth pulse on GPIO33 -> one extra packet with trigger = 2 (evaluation only).
//   4. Serial: "raw,level,trigger" per window, plus a status line every 5 s
//      (connected or not, packets sent) so you can see whether the Pi is getting data.
//
// Board package: "esp32" by Espressif, version 3.x. Board: ESP32 Dev Module.

#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#if defined(CONFIG_BLUEDROID_ENABLED)
#include <BLE2902.h>  // Bluedroid needs this for notifications. NimBLE adds it itself.
#endif
#include "esp_timer.h"
#include <math.h>

// ---- Pins ---------------------------------------------------------------
const int SDA_PIN   = 23;
const int SCL_PIN   = 22;
const int INT2_PIN  = 27;   // ADXL345 activity interrupt
const int TRUTH_PIN = 33;   // truth pulse from the Pi (evaluation only)

// ---- ADXL345 registers --------------------------------------------------
const uint8_t REG_DEVID       = 0x00;
const uint8_t REG_THRESH_ACT  = 0x24;
const uint8_t REG_ACT_INACT   = 0x27;
const uint8_t REG_BW_RATE     = 0x2C;
const uint8_t REG_POWER_CTL   = 0x2D;
const uint8_t REG_INT_ENABLE  = 0x2E;
const uint8_t REG_INT_MAP     = 0x2F;
const uint8_t REG_INT_SOURCE  = 0x30;
const uint8_t REG_DATA_FORMAT = 0x31;
const uint8_t REG_DATAX0      = 0x32;

// ---- Settings -------------------------------------------------------------
// Knock threshold, 62.5 mg per step: 0x08 = 0.5 g. Lower (e.g. 0x05 = 0.31 g) if soft
// knocks are missed; raise if it triggers without a knock.
const uint8_t THRESH_ACT_VAL   = 0x08;
const int     WINDOW_MS        = 50;   // mean window length = mean packet period
const int     WINDOW_JITTER_MS = 10;   // window length is WINDOW_MS +/- this (0 = fixed)
const int     READ_EVERY_MS    = 5;    // X/Y/Z read interval for the level value

// ---- BLE (same names/UUIDs as ble_rx.py expects) --------------------------
const char* BLE_DEVICE_NAME = "TSN-ACU";
#define SERVICE_UUID   "CA89474F-D5F8-44BB-8926-DD4B58A44E2D"
#define DATA_CHAR_UUID "0E76AAE8-1EE4-456A-9708-DE09E78F4BCA"

const uint8_t PACKET_VERSION = 1;
const uint8_t NODE_ID        = 1;     // 1 = ACU (ADXL345), 2 = sound (KY-037)

// Same 33-byte packet as the sound node. Little-endian, no padding.
// Python: struct.unpack('<BBHQQQHHB', data)
struct __attribute__((packed)) SensorPacket {
  uint8_t  version;
  uint8_t  node_id;
  uint16_t seq;        // +1 per packet, wraps at 65535. Gaps = lost packets.
  uint64_t t_edge_us;  // ESP32 clock at the first INT2 edge in this window. 0 = none.
  uint64_t t_peak_us;  // ESP32 clock at the largest |a| sample in this window
  uint64_t tx_us;      // ESP32 clock just before sending
  uint16_t raw;        // |a| in mg
  uint16_t level;      // peak-to-peak |a| in this window, mg
  uint8_t  trigger;    // 1 = activity edge in this window, 2 = truth-pulse packet
};
static_assert(sizeof(SensorPacket) == 33, "SensorPacket must be 33 bytes");

// ---- State ------------------------------------------------------------------
BLECharacteristic* dataChar = nullptr;
volatile bool clientConnected = false;
bool wasConnected = false;
uint16_t seq = 0;
uint32_t packetsSent = 0;
uint32_t lastStatusMs = 0;
uint8_t  addr = 0;

// Interrupt timestamps. A 64-bit value is not atomic on the ESP32, so a spinlock protects them.
portMUX_TYPE tsMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint64_t firstEdgeUs = 0;
volatile uint64_t truthUs = 0;

void IRAM_ATTR onInt2() {
  uint64_t now = (uint64_t)esp_timer_get_time();
  portENTER_CRITICAL_ISR(&tsMux);
  if (firstEdgeUs == 0) firstEdgeUs = now;
  portEXIT_CRITICAL_ISR(&tsMux);
}

void IRAM_ATTR onTruthPulse() {
  uint64_t now = (uint64_t)esp_timer_get_time();
  portENTER_CRITICAL_ISR(&tsMux);
  if (truthUs == 0) truthUs = now;
  portEXIT_CRITICAL_ISR(&tsMux);
}

// Return the stored time (0 if none) and clear it.
uint64_t takeEdge() {
  portENTER_CRITICAL(&tsMux);
  uint64_t t = firstEdgeUs;
  firstEdgeUs = 0;
  portEXIT_CRITICAL(&tsMux);
  return t;
}

uint64_t takeTruth() {
  portENTER_CRITICAL(&tsMux);
  uint64_t t = truthUs;
  truthUs = 0;
  portEXIT_CRITICAL(&tsMux);
  return t;
}

// ---- ADXL345 ------------------------------------------------------------------
bool probe(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t readReg(uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0;
}

// |a| in g, or a negative value if the read failed.
float readMagnitude() {
  Wire.beginTransmission(addr);
  Wire.write(REG_DATAX0);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, (uint8_t)6);
  if (Wire.available() != 6) return -1.0f;
  int16_t x = Wire.read() | (Wire.read() << 8);
  int16_t y = Wire.read() | (Wire.read() << 8);
  int16_t z = Wire.read() | (Wire.read() << 8);
  const float S = 0.0039f;  // g per LSB in full-resolution mode
  return sqrtf((x * S) * (x * S) + (y * S) * (y * S) + (z * S) * (z * S));
}

uint16_t toMilliG(float g) {
  long v = lroundf(g * 1000.0f);
  if (v < 0) v = 0;
  if (v > 65535) v = 65535;
  return (uint16_t)v;
}

void setupAdxl() {
  if (probe(0x53)) addr = 0x53;
  else if (probe(0x1D)) addr = 0x1D;
  else {
    Serial.println("# ERROR: no ADXL345 found on I2C (check SDA=23, SCL=22, power). Halting.");
    while (true) delay(1000);
  }
  uint8_t id = readReg(REG_DEVID);
  Serial.printf("# ADXL345 at 0x%02X, DEVID 0x%02X (expected 0xE5)\n", addr, id);
  if (id != 0xE5) {
    Serial.println("# ERROR: wrong device ID. Halting.");
    while (true) delay(1000);
  }
  writeReg(REG_POWER_CTL, 0x00);           // standby while configuring
  writeReg(REG_DATA_FORMAT, 0x08);         // full resolution, +/-2 g, active-high interrupts
  writeReg(REG_BW_RATE, 0x0F);             // 3200 Hz: activity checked every 0.3 ms (100 Hz = up to 10 ms late)
  writeReg(REG_THRESH_ACT, THRESH_ACT_VAL);
  writeReg(REG_ACT_INACT, 0xF0);           // activity: ac-coupled, X/Y/Z enabled
  writeReg(REG_INT_MAP, 0x10);             // activity -> INT2
  writeReg(REG_INT_ENABLE, 0x10);          // activity only (no 3200/s data-ready interrupts)
  writeReg(REG_POWER_CTL, 0x08);           // measure
  readReg(REG_INT_SOURCE);                 // clear anything latched during setup
}

// ---- BLE ----------------------------------------------------------------------
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override    { clientConnected = true; }
  void onDisconnect(BLEServer*) override { clientConnected = false; }
};

void setupBle() {
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(247);  // the 33-byte packet needs more than the default 20-byte payload

  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService* service = server->createService(SERVICE_UUID);
  dataChar = service->createCharacteristic(
      DATA_CHAR_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
#if defined(CONFIG_BLUEDROID_ENABLED)
  dataChar->addDescriptor(new BLE2902());
#endif
  service->start();

  // Name in the advertising packet (every scanner sees it); service UUID in the scan response.
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  BLEAdvertisementData advData;
  advData.setFlags(0x06);
  advData.setName(BLE_DEVICE_NAME);
  adv->setAdvertisementData(advData);
  BLEAdvertisementData scanData;
  scanData.setCompleteServices(BLEUUID(SERVICE_UUID));
  adv->setScanResponseData(scanData);
  BLEDevice::startAdvertising();
}

void notifyPacket(SensorPacket& pkt) {
  pkt.tx_us = (uint64_t)esp_timer_get_time();  // last, as close to send as possible
  dataChar->setValue((uint8_t*)&pkt, sizeof(pkt));
  dataChar->notify();
  packetsSent++;
}

// ---- Setup / loop -------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n# adxl345_esp32_ble v3 starting");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  setupAdxl();

  pinMode(INT2_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(INT2_PIN), onInt2, RISING);
  pinMode(TRUTH_PIN, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(TRUTH_PIN), onTruthPulse, RISING);
  takeEdge();
  takeTruth();

  setupBle();
  randomSeed((uint32_t)esp_timer_get_time());
  Serial.printf("# advertising as %s, MAC %s, THRESH_ACT 0x%02X (%.0f mg)\n", BLE_DEVICE_NAME,
                BLEDevice::getAddress().toString().c_str(), THRESH_ACT_VAL, THRESH_ACT_VAL * 62.5f);
  Serial.println("raw,level,trigger");
}

void loop() {
  if (wasConnected && !clientConnected) {
    BLEDevice::startAdvertising();  // so the Pi can reconnect
    Serial.println("# Pi disconnected, advertising again");
  }
  if (!wasConnected && clientConnected) Serial.println("# Pi connected");
  wasConnected = clientConnected;

  // ---- One window: read |a| every READ_EVERY_MS for the level value ----
  long jitterUs = WINDOW_JITTER_MS > 0
      ? random(-WINDOW_JITTER_MS * 1000L, WINDOW_JITTER_MS * 1000L + 1) : 0;
  uint64_t windowUs = (uint64_t)(WINDOW_MS * 1000L + jitterUs);
  uint64_t start = (uint64_t)esp_timer_get_time();
  float mag = -1.0f, magMin = 1e9f, magMax = -1.0f;
  uint64_t tPeak = start;
  uint64_t nextRead = start;
  while (true) {
    uint64_t now = (uint64_t)esp_timer_get_time();
    if (now - start >= windowUs) break;
    if (now >= nextRead) {
      nextRead = now + READ_EVERY_MS * 1000ULL;
      float m = readMagnitude();
      if (m >= 0) {
        mag = m;
        if (m > magMax) { magMax = m; tPeak = (uint64_t)esp_timer_get_time(); }
        if (m < magMin) magMin = m;
      }
    }
  }

  uint64_t tEdge = takeEdge();
  // The activity flag is latched: INT2 stays high until INT_SOURCE is read. Clear it after a
  // knock, and also if INT2 is high with no timestamp (missed edge or stuck high).
  if (tEdge != 0 || digitalRead(INT2_PIN) == HIGH) readReg(REG_INT_SOURCE);
  uint8_t trigger = (tEdge != 0) ? 1 : 0;

  SensorPacket pkt = {};
  pkt.version   = PACKET_VERSION;
  pkt.node_id   = NODE_ID;
  pkt.t_edge_us = tEdge;
  pkt.t_peak_us = tPeak;
  pkt.raw       = toMilliG(mag < 0 ? 0 : mag);
  pkt.level     = (magMax >= magMin) ? toMilliG(magMax - magMin) : 0;
  pkt.trigger   = trigger;
  if (clientConnected) {
    pkt.seq = seq++;
    notifyPacket(pkt);
  }

  // Truth pulse: one extra packet, trigger = 2, pulse time in t_edge_us.
  uint64_t tTruth = takeTruth();
  if (tTruth != 0) {
    Serial.println("# truth pulse");
    if (clientConnected) {
      SensorPacket tp = {};
      tp.version   = PACKET_VERSION;
      tp.node_id   = NODE_ID;
      tp.seq       = seq++;
      tp.t_edge_us = tTruth;
      tp.trigger   = 2;
      notifyPacket(tp);
    }
  }

  Serial.printf("%u,%u,%u\n", pkt.raw, pkt.level, pkt.trigger);

  if (millis() - lastStatusMs >= 5000) {
    lastStatusMs = millis();
    Serial.printf("# status: %s, %lu packets sent\n",
                  clientConnected ? "connected to Pi" : "NOT connected (advertising)",
                  (unsigned long)packetsSent);
  }
}