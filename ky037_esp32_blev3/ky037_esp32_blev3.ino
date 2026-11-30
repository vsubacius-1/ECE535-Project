// KY-037 sound sensor -> ESP32 -> BLE notify -> Raspberry Pi
// v4: knock detection from the ANALOG output (AO), not the DO comparator.
//
// Wiring:
//   KY-037 AO  -> GPIO34 (ADC1; ADC2 pins such as GPIO27 fail to read while the radio is on)
//   KY-037 +   -> 3V3   (NOT 5 V: AO would then exceed the 3.3 V ADC input limit)
//   KY-037 G   -> GND
//   KY-037 DO  -> not used (can stay disconnected)
//   Truth pulse: Pi GPIO17 (pin 11) -> GPIO33, Pi GND -> GND (evaluation only)
//
// Set the KY-037 potentiometer so that AO rests mid-range: the serial line shows
// "base" (resting AO level); aim for about 1000-3000.
//
// What it does:
//   1. Samples AO continuously. Each window (40-60 ms, random length) gives one packet.
//   2. Knock onset: the first of CONFIRM_SAMPLES samples in a row that deviate from the
//      resting level by more than THRESH_K x noise (and at least MIN_DEV counts), after
//      HOLDOFF_MS of quiet. Single-sample ADC spikes are ignored.
//      Its esp_timer time goes in t_edge_us, trigger = 1. Same packet as v3, so the Pi
//      side (ble_rx.py, sync.py) does not change.
//   3. Random window length (WINDOW_JITTER_MS): keeps the send times from lining up with
//      the BLE connection events, which the packet-timing sync needs. Sampling never stops.
//   4. Truth pulse on GPIO33 -> extra packet with trigger = 2 (same as v3).
//
// After changing to this sketch, re-run the bias calibration (sync.py --calibrate-bias):
// the detection delay is different from the DO comparator's.
//
// Board package: "esp32" by Espressif, version 3.x. Board: ESP32 Dev Module.

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#if defined(CONFIG_BLUEDROID_ENABLED)
#include <BLE2902.h>  // Bluedroid needs this for notifications. NimBLE adds it itself.
#endif
#include "esp_timer.h"

// ---- Pins ---------------------------------------------------------------
const int ANALOG_PIN = 34;   // AO, ADC1 (input-only pin)
const int TRUTH_PIN  = 33;   // truth pulse from the Pi (evaluation only)

// ---- Windows and level ---------------------------------------------------
const int   WINDOW_MS        = 50;    // mean window length = mean packet period
const int   WINDOW_JITTER_MS = 10;    // window length is WINDOW_MS +/- this (0 = fixed)
const float GAIN             = 8.0;   // "level" amplification (level is only for display/weights)
const int   CALIBRATION_MS   = 1500;  // keep it quiet at startup

// ---- Knock detection (tune these with the serial output) ------------------
const float    THRESH_K   = 6.0;      // trigger at THRESH_K x noise above/below the resting level
const int      MIN_DEV    = 120;       // ... but never below this many ADC counts
const uint32_t HOLDOFF_MS = 250;      // a new knock needs this much quiet before it (= sync.py holdoff_ms)
const int      CONFIRM_SAMPLES = 3;   // loud samples in a row needed: single ADC spikes are ignored
const float    TRACK      = 0.0002f;  // how fast the resting level/noise follow slow changes (per sample)
const bool     DEBUG_KNOCKS = true;   // print one line per detected knock

// ---- BLE ----------------------------------------------------------------
const char* BLE_DEVICE_NAME = "TSN-Sound";
#define SERVICE_UUID   "CA89474F-D5F8-44BB-8926-DD4B58A44E2D"
#define DATA_CHAR_UUID "0E76AAE8-1EE4-456A-9708-DE09E78F4BCA"

const uint8_t PACKET_VERSION = 1;
const uint8_t NODE_ID        = 2;     // 1 = ACU (ADXL345), 2 = sound (KY-037)

// One notification per window. Little-endian, no padding.
// Python: struct.unpack('<BBHQQQHHB', data)
struct __attribute__((packed)) SoundPacket {
  uint8_t  version;    // PACKET_VERSION
  uint8_t  node_id;    // NODE_ID
  uint16_t seq;        // +1 per packet, wraps at 65535. Gaps = lost packets.
  uint64_t t_edge_us;  // ESP32 clock at the knock onset in this window. 0 = none.
  uint64_t t_peak_us;  // ESP32 clock at the loudest AO sample in this window
  uint64_t tx_us;      // ESP32 clock just before sending. Pi uses it for delay/drift.
  uint16_t raw;        // last AO reading, 0-4095
  uint16_t level;      // noise-subtracted, amplified peak-to-peak, 0-4095
  uint8_t  trigger;    // 1 = knock onset in this window, 2 = truth-pulse packet
};
static_assert(sizeof(SoundPacket) == 33, "SoundPacket must be 33 bytes");

// Result of one sampling window. Defined here, before any function, because the Arduino
// IDE inserts its auto-generated function prototypes above the first function.
struct WindowResult {
  int      p2p;        // peak-to-peak AO in the window
  int      lastRaw;
  uint64_t tPeakUs;    // time of the largest deviation
  uint64_t tEdgeUs;    // knock onset, 0 = none
  float    edgeDev;    // deviation at the onset sample (debug)
  float    maxDev;     // largest |AO - base| in the window (debug: compare with thr)
  uint32_t spikes;     // single loud samples that were ignored (debug)
  uint32_t samples;
  uint32_t maxGapUs;   // longest time between two samples (BLE stack pauses)
};
WindowResult sampleWindow(uint32_t windowUs, bool detect);

BLECharacteristic* dataChar = nullptr;
volatile bool clientConnected = false;
bool wasConnected = false;
uint16_t seq = 0;

// ---- Detector state (kept between windows) --------------------------------
float    baseline   = 2048.0f;  // resting AO level
float    noise      = 5.0f;     // mean |AO - baseline| when quiet
int      noiseFloor = 0;        // peak-to-peak of background noise in one window (for "level")
uint64_t lastLoudUs = 0;        // time of the latest confirmed-loud sample
int      loudRun    = 0;        // loud samples in a row so far (kept across windows)
uint64_t loudRunStartUs = 0;    // time of the first sample of that run = knock onset

// ---- Truth pulse (evaluation only) --------------------------------------
portMUX_TYPE truthMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint64_t truthUs = 0;

void IRAM_ATTR onTruthPulse() {
  uint64_t now = (uint64_t)esp_timer_get_time();
  portENTER_CRITICAL_ISR(&truthMux);
  if (truthUs == 0) truthUs = now;
  portEXIT_CRITICAL_ISR(&truthMux);
}

uint64_t takeTruth() {
  portENTER_CRITICAL(&truthMux);
  uint64_t t = truthUs;
  truthUs = 0;
  portEXIT_CRITICAL(&truthMux);
  return t;
}

// ---- BLE connection state -----------------------------------------------
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override    { clientConnected = true; }
  void onDisconnect(BLEServer*) override { clientConnected = false; }
};

// ---- Sampling + detection ---------------------------------------------------
// detect = false during startup calibration (only learns baseline/noise).
WindowResult sampleWindow(uint32_t windowUs, bool detect) {
  WindowResult r = {0, 0, 0, 0, 0.0f, 0.0f, 0, 0, 0};
  int vMax = 0, vMin = 4095;
  float bestDev = -1.0f;
  uint64_t start = (uint64_t)esp_timer_get_time();
  uint64_t prev = start;
  while (true) {
    int v = analogRead(ANALOG_PIN);
    uint64_t now = (uint64_t)esp_timer_get_time();
    if (now - start >= windowUs) break;
    r.samples++;
    if (now - prev > r.maxGapUs) r.maxGapUs = (uint32_t)(now - prev);
    prev = now;
    r.lastRaw = v;
    if (v > vMax) vMax = v;
    if (v < vMin) vMin = v;

    float dev = fabsf((float)v - baseline);
    if (dev > bestDev) { bestDev = dev; r.tPeakUs = now; }
    if (dev > r.maxDev) r.maxDev = dev;

    float thr = fmaxf(THRESH_K * noise, (float)MIN_DEV);
    if (detect && dev > thr) {
      if (loudRun == 0) loudRunStartUs = now;
      loudRun++;
      if (loudRun == CONFIRM_SAMPLES) {
        // A real sound, not an ADC spike. Onset = first sample of the run, if the
        // HOLDOFF_MS before it were quiet. A ringing knock counts once.
        if (r.tEdgeUs == 0 && loudRunStartUs - lastLoudUs > (uint64_t)HOLDOFF_MS * 1000) {
          r.tEdgeUs = loudRunStartUs;
          r.edgeDev = dev;
        }
      }
      if (loudRun >= CONFIRM_SAMPLES) lastLoudUs = now;
    } else {
      if (detect && loudRun > 0 && loudRun < CONFIRM_SAMPLES) r.spikes++;
      loudRun = 0;
      // Quiet sample: follow slow changes of the resting level and the noise.
      baseline += ((float)v - baseline) * TRACK;
      noise    += (dev - noise) * TRACK;
      if (noise < 1.0f) noise = 1.0f;  // ADC steps: never let the threshold collapse
    }
  }
  r.p2p = (vMax >= vMin) ? vMax - vMin : 0;
  return r;
}

void calibrate() {
  // First guess of the resting level, then let the tracker settle on quiet data.
  long sum = 0;
  for (int i = 0; i < 200; i++) sum += analogRead(ANALOG_PIN);
  baseline = sum / 200.0f;
  noise = 5.0f;
  int worst = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < (unsigned long)CALIBRATION_MS) {
    WindowResult r = sampleWindow(WINDOW_MS * 1000UL, false);  // learns baseline and noise
    if (r.p2p > worst) worst = r.p2p;
  }
  noiseFloor = worst;
}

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

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  BLEAdvertisementData advData;
  advData.setFlags(0x06);  // general discoverable, BLE only
  advData.setName(BLE_DEVICE_NAME);
  adv->setAdvertisementData(advData);
  BLEAdvertisementData scanData;
  scanData.setCompleteServices(BLEUUID(SERVICE_UUID));
  adv->setScanResponseData(scanData);
  BLEDevice::startAdvertising();
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n# ky037_esp32_ble v4 (AO knock detection), calibrating (keep quiet)");
  analogReadResolution(12);                        // 0-4095
  analogSetPinAttenuation(ANALOG_PIN, ADC_11db);   // full 0-3.3 V range

  calibrate();

  pinMode(TRUTH_PIN, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(TRUTH_PIN), onTruthPulse, RISING);
  takeTruth();

  setupBle();
  randomSeed((uint32_t)esp_timer_get_time() ^ (uint32_t)analogRead(ANALOG_PIN));

  Serial.printf("# base=%.0f noise=%.1f thr=%.0f noiseFloor=%d, advertising as %s, MAC %s\n",
                baseline, noise, fmaxf(THRESH_K * noise, (float)MIN_DEV), noiseFloor,
                BLE_DEVICE_NAME, BLEDevice::getAddress().toString().c_str());
  if (baseline < 300 || baseline > 3800) {
    Serial.println("# WARNING: AO rests near the end of the ADC range. Turn the KY-037 pot "
                   "until base is about 1000-3000.");
  }
  Serial.println("raw,level,trigger,base,thr,maxdev,spikes");
}

void sendPacket(uint64_t tEdge, uint64_t tPeak, int raw, int level, uint8_t trigger) {
  SoundPacket pkt;
  pkt.version   = PACKET_VERSION;
  pkt.node_id   = NODE_ID;
  pkt.seq       = seq++;
  pkt.t_edge_us = tEdge;
  pkt.t_peak_us = tPeak;
  pkt.raw       = (uint16_t)raw;
  pkt.level     = (uint16_t)level;
  pkt.trigger   = trigger;
  pkt.tx_us     = (uint64_t)esp_timer_get_time();  // last, as close to send as possible
  dataChar->setValue((uint8_t*)&pkt, sizeof(pkt));
  dataChar->notify();
}

void loop() {
  if (wasConnected && !clientConnected) {
    BLEDevice::startAdvertising();
    Serial.println("# Pi disconnected, advertising again");
  }
  if (!wasConnected && clientConnected) {
    Serial.println("# Pi connected");
  }
  wasConnected = clientConnected;

  long jitter = WINDOW_JITTER_MS > 0 ? random(-WINDOW_JITTER_MS * 1000L, WINDOW_JITTER_MS * 1000L + 1) : 0;
  WindowResult r = sampleWindow((uint32_t)(WINDOW_MS * 1000L + jitter), true);

  int level = (int)(max(0, r.p2p - noiseFloor) * GAIN);
  if (level > 4095) level = 4095;
  uint8_t trigger = (r.tEdgeUs != 0) ? 1 : 0;

  if (clientConnected) {
    sendPacket(r.tEdgeUs, r.tPeakUs, r.lastRaw, level, trigger);
  }

  // Truth pulse: one extra packet, trigger = 2, pulse time in t_edge_us.
  uint64_t tTruth = takeTruth();
  if (tTruth != 0 && clientConnected) {
    SoundPacket tp = {};
    tp.version   = PACKET_VERSION;
    tp.node_id   = NODE_ID;
    tp.seq       = seq++;
    tp.t_edge_us = tTruth;
    tp.trigger   = 2;
    tp.tx_us     = (uint64_t)esp_timer_get_time();
    dataChar->setValue((uint8_t*)&tp, sizeof(tp));
    dataChar->notify();
  }
  if (tTruth != 0) Serial.println("# truth pulse");

  if (DEBUG_KNOCKS && trigger) {
    Serial.printf("# knock: dev=%.0f (thr %.0f), p2p=%d, %lu samples in window, max gap %lu us\n",
                  r.edgeDev, fmaxf(THRESH_K * noise, (float)MIN_DEV), r.p2p,
                  (unsigned long)r.samples, (unsigned long)r.maxGapUs);
  }
  Serial.printf("%d,%d,%d,%.0f,%.0f,%.0f,%lu\n", r.lastRaw, level, trigger, baseline,
                fmaxf(THRESH_K * noise, (float)MIN_DEV), r.maxDev, (unsigned long)r.spikes);
}