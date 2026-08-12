// LapSight Cardputer-Adv companion - bring-up milestone.
//
// Verifies every peripheral on serial, receives real ATGM336H-6N NMEA on
// UART1 (G15 RX / G13 TX, 115200) and advertises BLE as "LapSight-Cardputer"
// (new companion device name; the phone app filter change is tracked in the
// separate app repository). The LS1 control/telemetry protocol is added in a
// later iteration; this milestone only proves the hardware and link layers.
//
// Hardware (verified against docs.m5stack.com, 2026-08-10):
//   Cardputer-Adv (K132-Adv), Stamp-S3A = ESP32-S3FN8, 8 MB flash, no PSRAM.
//   Cap LoRa868 / Cap LoRa-1262 GNSS: ATGM336H-6N @ AT6668, UART 115200 8N1.
//   GNSS UART pins G15 (RX) / G13 (TX) come from the official M5Stack example.
//   microSD: CS=G12 MOSI=G14 CLK=G40 MISO=G39 (official example pins).

#include <M5Cardputer.h>
#include <SPI.h>
#include <SD.h>
#include <TinyGPSPlus.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

#define GNSS_RX 15
#define GNSS_TX 13
#define GNSS_BAUD 115200

#define SD_CS 12
#define SD_MOSI 14
#define SD_SCK 40
#define SD_MISO 39

// Cap LoRa park pins: the SX1262 shares the SD SPI bus (G40/G14/G39). Even
// unconfigured it can load or drive the bus, so park NSS/RST before SD init.
#define LORA_NSS 5
#define LORA_RST 3
#define LORA_IRQ 4
#define LORA_BUSY 6

#define BATTERY_ADC_PIN 10

#define BLE_DEVICE_NAME "LapSight-Cardputer"
// Nordic UART Service compatible GATT - same UUIDs as the helmet HUD.
#define BLE_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_RX_UUID "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_TX_UUID "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

HardwareSerial GnssSerial(1);
TinyGPSPlus gps;
BLEServer *bleServer = nullptr;
BLECharacteristic *bleTxCharacteristic = nullptr;
volatile bool bleConnected = false;

bool sdOK = false;
bool imuOK = false;
bool speakerOK = false;
uint32_t gnssByteCount = 0;
uint32_t lastGnssByteMs = 0;
uint32_t lastKeyMs = 0;
char lastKeyText[32] = "NO KEY YET";

class BleServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) override {
    bleConnected = true;
    Serial.println("[BLE] Phone connected");
  }
  void onDisconnect(BLEServer *server) override {
    bleConnected = false;
    Serial.println("[BLE] Phone disconnected; advertising resumes");
  }
};

class BleRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    String value = characteristic->getValue();
    value.trim();
    Serial.printf("[BLE] RX %u bytes: %s\n",
                  (unsigned int)value.length(), value.c_str());
    // LS1 command dispatch arrives with the protocol iteration.
  }
};

// LapSight dark racing-instrument palette (same values as the helmet HUD).
constexpr uint16_t HUD_BG = 0x0021;      // #05070A
constexpr uint16_t HUD_SURFACE = 0x10A4; // #101722
constexpr uint16_t HUD_BORDER = 0x1947;  // #24303D
constexpr uint16_t HUD_PRIMARY = 0x671F; // #62E3FF
constexpr uint16_t HUD_TEXT = 0xEF9F;    // #EAF2FA
constexpr uint16_t HUD_MUTED = 0x9D57;   // #9AA8B8
constexpr uint16_t HUD_READY = 0x8FF3;   // #8CFF9B
constexpr uint16_t HUD_CAUTION = 0xFE8C; // #FFD166
constexpr uint16_t HUD_ERROR = 0xFB4D;   // #FF6B6B

char lineCache[5][32] = {{'\0'}, {'\0'}, {'\0'}, {'\0'}, {'\0'}};

// Vertical layout for the 135x240 portrait canvas: line 0 is the big status
// (size 2, 26 px pitch), lines 1-4 are the detail rows (size 1, 16 px pitch).
constexpr int16_t DETAIL_LINE_Y = 54;

void drawStatusLine(uint8_t lineIndex, const char *text, uint16_t color,
                    uint8_t textSize) {
  if (lineIndex >= 5) return;
  if (strcmp(lineCache[lineIndex], text) == 0) return;
  strncpy(lineCache[lineIndex], text, sizeof(lineCache[lineIndex]) - 1);
  lineCache[lineIndex][sizeof(lineCache[lineIndex]) - 1] = '\0';
  const int16_t y = lineIndex == 0 ? 28 : DETAIL_LINE_Y + (int16_t)(lineIndex - 1) * 16;
  const int16_t clearHeight = textSize >= 2 ? 24 : 14;
  M5Cardputer.Display.fillRect(0, y - 6, M5Cardputer.Display.width(),
                               clearHeight, HUD_BG);
  M5Cardputer.Display.setTextColor(color);
  M5Cardputer.Display.setTextSize(textSize);
  M5Cardputer.Display.drawString(text, 4, y);
}

void drawHeader() {
  M5Cardputer.Display.fillRect(0, 0, M5Cardputer.Display.width(), 22, HUD_SURFACE);
  M5Cardputer.Display.drawFastHLine(0, 21, M5Cardputer.Display.width(), HUD_BORDER);
  M5Cardputer.Display.setTextColor(HUD_PRIMARY);
  M5Cardputer.Display.setTextSize(1);
  M5Cardputer.Display.drawString("LAPSIGHT", 4, 6);
  M5Cardputer.Display.setTextColor(bleConnected ? HUD_READY : HUD_TEXT);
  M5Cardputer.Display.drawRightString(bleConnected ? "LINK" : "ADV",
                                      M5Cardputer.Display.width() - 4, 6);
}

void drawFooter() {
  M5Cardputer.Display.fillRect(0, M5Cardputer.Display.height() - 16,
                               M5Cardputer.Display.width(), 16, HUD_SURFACE);
  M5Cardputer.Display.drawFastHLine(0, M5Cardputer.Display.height() - 17,
                                    M5Cardputer.Display.width(), HUD_BORDER);
  M5Cardputer.Display.setTextColor(HUD_MUTED);
  M5Cardputer.Display.setTextSize(1);
  M5Cardputer.Display.drawString("ATGM336H 115200", 4,
                                 M5Cardputer.Display.height() - 12);
}

void initSd() {
  Serial.println("[SD] Initializing SPI: CS=12 MOSI=14 SCK=40 MISO=39");
  Serial.println("[SD] Parking Cap LoRa NSS/RST first (shared SPI bus)");
  pinMode(LORA_NSS, OUTPUT);
  digitalWrite(LORA_NSS, HIGH);
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, HIGH);
  pinMode(LORA_IRQ, INPUT);
  pinMode(LORA_BUSY, INPUT);
  pinMode(SD_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH);
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  // Retry at lower clocks: the Cap SPI traces load the shared bus.
  const uint32_t speeds[] = { 25000000UL, 4000000UL, 400000UL };
  bool mounted = false;
  for (const uint32_t speed : speeds) {
    if (SD.begin(SD_CS, SPI, speed)) {
      mounted = true;
      Serial.printf("[SD] Mounted at %lu Hz\n", (unsigned long)speed);
      break;
    }
    Serial.printf("[SD] Mount failed at %lu Hz\n", (unsigned long)speed);
    SD.end();
    delay(50);
  }
  if (!mounted) {
    Serial.println("[SD] Init failed; continuing without SD");
    Serial.println("[SD] Check FAT32 format (<=32GB MBR), card seating, and "
                   "Cap SPI bus loading");
    return;
  }
  const uint8_t cardType = SD.cardType();
  if (cardType == CARD_NONE) {
    Serial.println("[SD] Interface responded but no card detected");
    SD.end();
    return;
  }
  Serial.printf("[SD] Card type=%u sizeMB=%llu\n", cardType,
                (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));
  File file = SD.open("/bringup.txt", FILE_APPEND);
  if (!file) {
    Serial.println("[SD] Open /bringup.txt failed");
    SD.end();
    return;
  }
  const size_t written = file.println("LapSight Cardputer companion: SD write OK");
  file.close();
  if (written == 0) {
    Serial.println("[SD] Write returned zero bytes");
    SD.end();
    return;
  }
  File verifyFile = SD.open("/bringup.txt", FILE_READ);
  if (!verifyFile) {
    Serial.println("[SD] Reopen /bringup.txt failed");
    SD.end();
    return;
  }
  Serial.printf("[SD] Write/reopen test OK: /bringup.txt size=%u bytes\n",
                (unsigned int)verifyFile.size());
  verifyFile.close();
  sdOK = true;
}

void initImu() {
  imuOK = M5.Imu.init();
  Serial.printf("[IMU] BMI270 init %s\n", imuOK ? "OK" : "FAILED (continuing)");
  if (imuOK) {
    float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    M5.Imu.getAccel(&ax, &ay, &az);
    M5.Imu.getGyro(&gx, &gy, &gz);
    Serial.printf("[IMU] accel x=%.2f y=%.2f z=%.2f gyro x=%.1f y=%.1f z=%.1f\n",
                  ax, ay, az, gx, gy, gz);
  }
}

void initSpeaker() {
  speakerOK = M5.Speaker.begin();
  Serial.printf("[AUDIO] ES8311 speaker init %s\n",
                speakerOK ? "OK" : "FAILED (continuing)");
  if (speakerOK) {
    M5.Speaker.tone(880, 100);
    Serial.println("[AUDIO] Tone 880 Hz / 100 ms played");
  }
}

void initGnss() {
  Serial.println("[GNSS] UART1 RX=15 TX=13 115200 8N1 (Cap ATGM336H-6N)");
  GnssSerial.begin(GNSS_BAUD, SERIAL_8N1, GNSS_RX, GNSS_TX);
}

void initBle() {
  Serial.printf("[BLE] Initializing NUS server as %s\n", BLE_DEVICE_NAME);
  BLEDevice::init(BLE_DEVICE_NAME);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new BleServerCallbacks());
  BLEService *service = bleServer->createService(BLE_SERVICE_UUID);
  BLECharacteristic *rxCharacteristic =
    service->createCharacteristic(BLE_RX_UUID, BLECharacteristic::PROPERTY_WRITE_NR);
  rxCharacteristic->setCallbacks(new BleRxCallbacks());
  bleTxCharacteristic =
    service->createCharacteristic(BLE_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  // NimBLE adds the CCCD (0x2902) descriptor automatically for notify
  // characteristics, so it is not added manually.
  service->start();
  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(BLE_SERVICE_UUID);
  advertising->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("[BLE] Advertising started");
}

void updateKeyboard() {
  if (!M5Cardputer.Keyboard.isChange()) return;
  if (!M5Cardputer.Keyboard.isPressed()) return;
  auto state = M5Cardputer.Keyboard.keysState();
  for (auto key : state.word) {
    snprintf(lastKeyText, sizeof(lastKeyText), "KEY '%c'", key);
    lastKeyMs = millis();
    Serial.printf("[KEY] '%c'\n", key);
  }
  if (state.fn) Serial.println("[KEY] FN");
  if (state.shift) Serial.println("[KEY] SHIFT");
  if (state.ctrl) Serial.println("[KEY] CTRL");
  if (state.alt) Serial.println("[KEY] ALT");
}

void updateGnss() {
  while (GnssSerial.available()) {
    const char c = (char)GnssSerial.read();
    ++gnssByteCount;
    lastGnssByteMs = millis();
    gps.encode(c);
  }
}

void printStatus(uint32_t now) {
  const bool fix = gps.location.isValid();
  Serial.printf("[STATUS] %s bytes=%lu fix=%s sats=%lu speed=%.1fkm/h "
                "ck_ok=%lu ck_fail=%lu ble=%s sd=%s imu=%s heap=%lu\n",
                fix ? "FIX" : "NOFIX", (unsigned long)gnssByteCount,
                fix ? "yes" : "no",
                (unsigned long)(gps.satellites.isValid() ? gps.satellites.value() : 0),
                gps.speed.isValid() ? gps.speed.kmph() : 0.0,
                (unsigned long)gps.passedChecksum(),
                (unsigned long)gps.failedChecksum(),
                bleConnected ? "LINK" : "ADV",
                sdOK ? "OK" : "FAIL", imuOK ? "OK" : "FAIL",
                (unsigned long)ESP.getFreeHeap());
}

void drawStatus(uint32_t now) {
  drawHeader();
  drawFooter();
  char line[32];
  const unsigned long sats =
    (unsigned long)(gps.satellites.isValid() ? gps.satellites.value() : 0);
  const unsigned long checksumFails = (unsigned long)gps.failedChecksum();
  if (gnssByteCount == 0) {
    drawStatusLine(0, "NO NMEA", HUD_ERROR, 2);
  } else if (gps.location.isValid()) {
    snprintf(line, sizeof(line), "FIX %luSAT", sats);
    drawStatusLine(0, line, HUD_READY, 2);
  } else if (checksumFails > gps.passedChecksum()) {
    drawStatusLine(0, "BAD DATA", HUD_ERROR, 2);
  } else {
    snprintf(line, sizeof(line), "NOFIX %luSAT", sats);
    drawStatusLine(0, line, HUD_CAUTION, 2);
  }
  if (gnssByteCount > 0 && now - lastGnssByteMs > 10000) {
    drawStatusLine(0, "UART STALL", HUD_ERROR, 2);
  }
  snprintf(line, sizeof(line), "SD %s   IMU %s",
           sdOK ? "OK" : "FAIL", imuOK ? "OK" : "FAIL");
  drawStatusLine(1, line, (sdOK && imuOK) ? HUD_TEXT : HUD_CAUTION, 1);
  snprintf(line, sizeof(line), "BATT %d%%   HEAP %luK",
           (int)M5.Power.getBatteryLevel(),
           (unsigned long)(ESP.getFreeHeap() / 1024));
  drawStatusLine(2, line, HUD_TEXT, 1);
  snprintf(line, sizeof(line), "NMEA %lu  CKF %lu",
           (unsigned long)gnssByteCount, checksumFails);
  drawStatusLine(3, line, checksumFails == 0 ? HUD_TEXT : HUD_CAUTION, 1);
  if (now - lastKeyMs < 3000) {
    drawStatusLine(4, lastKeyText, HUD_PRIMARY, 1);
  } else {
    snprintf(line, sizeof(line), "SPEED %.0f KMH",
             gps.speed.isValid() ? gps.speed.kmph() : 0.0);
    drawStatusLine(4, line, HUD_TEXT, 1);
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n===== LapSight Cardputer-Adv companion bring-up =====");
  Serial.printf("[CHIP] %s, flash=%lluMB, cores=%u, freq=%uMHz\n",
                ESP.getChipModel(),
                (unsigned long long)(ESP.getFlashChipSize() / (1024ULL * 1024ULL)),
                (unsigned int)ESP.getChipCores(), (unsigned int)ESP.getCpuFreqMHz());

  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  // M5GFX auto-detect sets rotation 1 (135x240 portrait) for the Cardputer-Adv;
  // keeping it prevents the 90-degree offset caused by forcing rotation 0.
  M5Cardputer.Display.setRotation(1);
  M5Cardputer.Display.fillScreen(HUD_BG);
  M5Cardputer.Display.setTextDatum(top_left);
  M5Cardputer.Display.setTextColor(HUD_TEXT);
  M5Cardputer.Display.setTextSize(1);
  Serial.printf("[DISPLAY] ST7789V2 %dx%d init OK\n",
                (int)M5Cardputer.Display.width(), (int)M5Cardputer.Display.height());

  initSd();
  initImu();
  initSpeaker();
  initGnss();
  initBle();

  drawHeader();
  Serial.println("===== Bring-up complete; running =====");
}

void loop() {
  M5Cardputer.update();
  updateKeyboard();
  updateGnss();

  static uint32_t lastStatusMs = 0;
  const uint32_t now = millis();
  if (now - lastStatusMs >= 1000) {
    lastStatusMs = now;
    printStatus(now);
    drawStatus(now);
  }
  delay(1);
}
