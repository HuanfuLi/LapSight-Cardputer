// LapSight Cardputer-Adv companion firmware - full HUD-feature port.
//
// Ports the helmet HUD MVP (firmware/integrated_hud_test) to the
// Cardputer-Adv + Cap GNSS (ATGM336H-6N @ AT6668):
//   - LS1 BLE protocol (NUS): state snapshot, commands, telemetry,
//     marking/timing log transfer, CourseBundle upload
//   - Authoritative timing engine: sectors, laps, live delta, pause/resume,
//     point-to-point and reverse courses
//   - SD logging with recovery index and chunked BLE download
//   - 135x240 portrait UI with keyboard navigation
//
// Differences from the HUD firmware:
//   - GNSS: Serial1 G15 RX / G13 TX 115200 (official Cap example pins)
//   - No RTCM relay: the ATGM336H has no RTK correction input
//   - No PQTMEPE: ATGM336H outputs standard NMEA only (RMC/GGA forwarded)
//   - No PSRAM: marking buffer reduced 36000 -> 8000 points (64 KB SRAM)
//   - IMU: BMI270 via M5.Imu; audio: ES8311 speaker via M5.Speaker
//   - Input: 56-key keyboard (space=mark, enter=timing, arrows/tab=page,
//     n/p=page, r/h/c/d=shortcuts, esc=stop)
//   - BLE device name: LapSight-Cardputer (app filter updated separately)
//
// Build: powershell -File compile.ps1 (deps via fetch_libs.ps1).

#include <M5Cardputer.h>
#include <SPI.h>
#include <SD.h>
#include <TinyGPSPlus.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <cfloat>

// Set to 1 for bench testing without the Cap GNSS. Keep this fallback
// available until the real ATGM336H path has completed field testing.
#ifndef USE_FAKE_GPS
#define USE_FAKE_GPS 0
#endif
#ifndef FAKE_GPS_AUTO_TIMING
#define FAKE_GPS_AUTO_TIMING 0
#endif
#ifndef FAKE_GPS_POINT_TO_POINT
#define FAKE_GPS_POINT_TO_POINT 0
#endif
#define FAKE_GPS_AUTO_SESSION_MS 38000UL

#define GNSS_RX 15
#define GNSS_TX 13
#define GNSS_BAUD 115200

// Cap LoRa park pins: the SX1262 shares the SD SPI bus (G40/G14/G39).
#define LORA_NSS 5
#define LORA_RST 3
#define LORA_IRQ 4
#define LORA_BUSY 6

#define SD_CS 12
#define SD_MOSI 14
#define SD_SCK 40
#define SD_MISO 39

#define BLE_DEVICE_NAME "LapSight-Cardputer"
#define BLE_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_RX_UUID "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_TX_UUID "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_NMEA_SENTENCE_BYTES 128
#define BLE_TX_QUEUE_BYTES 2048
#define BLE_NOTIFY_PAYLOAD_BYTES 20
#define BLE_NOTIFY_INTERVAL_MS 6

#define GPS_RX_BUFFER_BYTES 4096
#define LOG_BUFFER_BYTES 2048
#define LOG_FLUSH_INTERVAL_MS 1000
#define LOG_SYNC_INTERVAL_MS 5000

#define KEY_LONG_PRESS_MS 1200

// No PSRAM on the Cardputer-Adv: 8000 points x 8 bytes = 64 KB SRAM.
#define MAX_MARKING_POINTS 8000
#define SINGLE_PASS_CLOSURE_METERS 50.0f
#define MIN_CIRCUIT_PATH_METERS 100.0f
#define MIN_CIRCUIT_RADIUS_METERS 20.0f

#define BATTERY_ADC_PIN 10

struct GpsSample {
  bool valid;
  uint32_t satellites;
  double latitude;
  double longitude;
  double speedKmh;
  double hdop;
};

struct MotionSample {
  bool valid;
  float ax;
  float ay;
  float az;
  float gx;
  float gy;
  float gz;
};

struct BuzzerStep {
  uint16_t frequencyHz;
  uint16_t durationMs;
  uint16_t gapAfterMs;
};

enum HudPage : uint8_t {
  HUD_PAGE_RACE = 0,
  HUD_PAGE_GLANCE = 1,
  HUD_PAGE_HISTORY = 2,
  HUD_PAGE_COURSE = 3,
  HUD_PAGE_DIAGNOSTICS = 4,
  HUD_PAGE_COUNT = 5,
};

struct PendingLogRow {
  uint32_t elapsedMs;
  uint32_t utcDate;
  uint32_t utcTime;
  GpsSample gps;
  MotionSample motion;
  uint32_t lapNumber;
  uint32_t lapElapsedMs;
};

struct MarkingPoint {
  float xMeters;
  float yMeters;
};

struct CoursePoint {
  double latitude;
  double longitude;
};

// ---------------- palette and UI layout ----------------

constexpr uint16_t HUD_BG = 0x0021;      // #05070A
constexpr uint16_t HUD_SURFACE = 0x10A4; // #101722
constexpr uint16_t HUD_BORDER = 0x1947;  // #24303D
constexpr uint16_t HUD_PRIMARY = 0x671F; // #62E3FF
constexpr uint16_t HUD_TEXT = 0xEF9F;    // #EAF2FA
constexpr uint16_t HUD_MUTED = 0x9D57;   // #9AA8B8
constexpr uint16_t HUD_READY = 0x8FF3;   // #8CFF9B
constexpr uint16_t HUD_CAUTION = 0xFE8C; // #FFD166
constexpr uint16_t HUD_ERROR = 0xFB4D;   // #FF6B6B

constexpr int16_t SCREEN_W = 240;
constexpr int16_t SCREEN_H = 135;
constexpr int16_t HEADER_H = 22;
constexpr int16_t FOOTER_H = 14;

// ---------------- global state ----------------

// Always resolve through the live M5Cardputer display object.
#define display M5Cardputer.Display
TinyGPSPlus gps;
HardwareSerial GnssSerial(1);

bool sdOK = false;
bool imuOK = false;
bool speakerOK = false;
uint32_t gnssByteCount = 0;
uint32_t lastGnssByteMs = 0;
volatile bool rmcEpochSeen = false;
uint32_t pvtEpochCount = 0;
uint32_t pvtRatePerSecond = 0;

BLEServer *bleServer = nullptr;
BLECharacteristic *bleTxCharacteristic = nullptr;
volatile bool bleConnected = false;
enum HudRemoteCommand : uint8_t {
  HUD_COMMAND_STATE_REQUEST = 0,
  HUD_COMMAND_MARK_START = 1,
  HUD_COMMAND_MARK_STOP = 2,
  HUD_COMMAND_MARK_LOG_META = 3,
  HUD_COMMAND_MARK_LOG_READ = 4,
  HUD_COMMAND_COURSE_BEGIN = 5,
  HUD_COMMAND_COURSE_DATA = 6,
  HUD_COMMAND_COURSE_COMMIT = 7,
  HUD_COMMAND_COURSE_CLEAR = 8,
  HUD_COMMAND_TIMING_START = 9,
  HUD_COMMAND_TIMING_PAUSE = 10,
  HUD_COMMAND_TIMING_RESUME = 11,
  HUD_COMMAND_TIMING_STOP = 12,
  HUD_COMMAND_TIMING_LOG_META = 13,
  HUD_COMMAND_TIMING_LOG_READ = 14,
  HUD_COMMAND_TIMING_LOG_ACK = 15,
  HUD_COMMAND_DISPLAY_PAGE = 16,
};
constexpr uint16_t HUD_TRANSFER_CHUNK_MAX_BYTES = 96;
struct HudRemoteRequest {
  HudRemoteCommand command;
  uint32_t offset;
  uint32_t sessionId;
  uint16_t length;
  uint32_t crc32;
  uint8_t data[HUD_TRANSFER_CHUNK_MAX_BYTES];
};
constexpr uint8_t HUD_COMMAND_QUEUE_SIZE = 8;
constexpr uint16_t HUD_LOG_CHUNK_MAX_BYTES = HUD_TRANSFER_CHUNK_MAX_BYTES;
HudRemoteRequest hudCommandQueue[HUD_COMMAND_QUEUE_SIZE];
volatile uint8_t hudCommandQueueHead = 0;
volatile uint8_t hudCommandQueueTail = 0;
portMUX_TYPE hudCommandMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool bleStateSnapshotRequested = false;
char bleNmeaSentence[BLE_NMEA_SENTENCE_BYTES];
size_t bleNmeaSentenceLength = 0;
bool bleNmeaSentenceOverflow = false;
uint8_t bleTxQueue[BLE_TX_QUEUE_BYTES];
size_t bleTxQueueHead = 0;
size_t bleTxQueueTail = 0;
uint32_t bleNmeaSentences = 0;
uint32_t bleNmeaBytes = 0;
uint32_t bleNmeaDropped = 0;
uint32_t bleStatusFrames = 0;
uint32_t bleStatusDropped = 0;
uint32_t lastBleNotifyMs = 0;

MotionSample motion = {};
constexpr uint8_t BUZZER_QUEUE_SIZE = 8;
BuzzerStep buzzerQueue[BUZZER_QUEUE_SIZE];
uint8_t buzzerQueueHead = 0;
uint8_t buzzerQueueTail = 0;
bool buzzerToneActive = false;
uint32_t buzzerToneEndMs = 0;
uint32_t buzzerReadyMs = 0;
uint16_t buzzerActiveGapMs = 0;

HudPage hudPage = HUD_PAGE_RACE;
bool sessionActive = false;
bool logFileOpen = false;
bool logWriteError = false;
uint32_t sessionStartMs = 0;
uint32_t lapStartMs = 0;
uint32_t currentLap = 0;
uint32_t lastLapMs = 0;
uint32_t bestLapMs = 0;
uint32_t completedLaps = 0;
uint32_t lapHistoryMs[6] = {};
uint8_t lapHistoryCount = 0;
uint32_t logRows = 0;
uint32_t lastLogFlushMs = 0;
uint32_t lastLogSyncMs = 0;
uint32_t lastQueuedUtcDate = UINT32_MAX;
uint32_t lastQueuedUtcTime = UINT32_MAX;
char activeLogPath[16] = "";
char logBuffer[LOG_BUFFER_BYTES];
size_t logBufferUsed = 0;
File logFile;
File bleLogFile;
uint32_t activeLogByteCount = 0;
uint32_t activeLogCrcState = 0xFFFFFFFFUL;
uint32_t completedLogByteCount = 0;
uint32_t completedLogCrc32 = 0;

constexpr char TIMING_INDEX_PATH[] = "/TLAST.IDX";
constexpr char TIMING_INDEX_TEMP_PATH[] = "/TLAST.TMP";
File timingLogFile;
File timingBleLogFile;
char timingLogPath[16] = "";
uint32_t timingLogSessionId = 0;
uint32_t timingLogByteCount = 0;
uint32_t timingLogCrcState = 0xFFFFFFFFUL;
uint32_t timingLogLastCheckpointMs = 0;
bool timingLogWriteError = false;
bool timingResultAvailable = false;
bool timingResultComplete = false;
uint32_t timingResultSessionId = 0;
uint32_t timingResultByteCount = 0;
uint32_t timingResultCrc32 = 0;
uint32_t timingResultDurationMs = 0;
uint32_t timingResultLaps = 0;
uint32_t timingResultBestLapMs = 0;
char timingResultPath[16] = "";
char timingLogProfileToken[96] = "-";
char timingLogRevisionToken[96] = "-";
char timingLogGeometryToken[96] = "-";
char timingResultProfileToken[96] = "-";
char timingResultRevisionToken[96] = "-";
char timingResultGeometryToken[96] = "-";
char timingLogDirection = 'R';
char timingResultDirection = 'R';

constexpr char COURSE_TEMP_PATH[] = "/COURSE.TMP";
constexpr char COURSE_ACTIVE_PATH[] = "/COURSE.LS1";
constexpr uint32_t COURSE_MAX_BYTES = 64UL * 1024UL;
constexpr uint16_t COURSE_MAX_POINTS = 512;
File courseUploadFile;
bool courseUploadActive = false;
uint32_t courseExpectedBytes = 0;
uint32_t courseExpectedCrc32 = 0;
uint32_t courseReceivedBytes = 0;
uint32_t courseUploadCrcState = 0xFFFFFFFFUL;
CoursePoint coursePoints[COURSE_MAX_POINTS];
uint16_t coursePointCount = 0;
bool courseLoaded = false;
bool courseClosed = true;
bool courseReverse = false;
bool coursePointToPoint = false;
CoursePoint courseStartFinish[2] = {};
CoursePoint courseFinish[2] = {};
bool courseFinishAvailable = false;
char courseProfileToken[96] = "-";
char courseRevisionToken[96] = "-";
char courseGeometryToken[96] = "-";
CoursePoint courseBoundaries[5][2] = {};
uint8_t courseBoundaryCount = 0;
uint16_t courseStartTangentIndex = 0;
uint16_t courseFinishTangentIndex = 0;
double courseStartProgressIndex = 0.0;
double courseFinishProgressIndex = 0.0;
uint16_t courseBoundaryTangentIndex[5] = {};
bool courseDirty = true;
bool timingActive = false;
bool timingPaused = false;
bool timingLapArmed = false;
bool timingPreviousFixValid = false;
GpsSample timingPreviousFix = {};
uint32_t timingSessionStartMs = 0;
uint32_t timingLapStartMs = 0;
uint32_t timingLastCrossingMs = 0;
uint32_t timingPausedAtMs = 0;
uint32_t timingSessionPausedMs = 0;
uint32_t timingLapPausedMs = 0;
uint8_t timingNextBoundaryIndex = 0;
uint32_t timingSectorStartMs = 0;
uint32_t timingSectorPausedMs = 0;
uint32_t timingLastSectorMs = 0;
uint32_t timingBestSectorMs[6] = {};
constexpr uint8_t TIMING_REFERENCE_BINS = 64;
uint32_t timingCurrentLapBins[TIMING_REFERENCE_BINS] = {};
uint32_t timingBestLapBins[TIMING_REFERENCE_BINS] = {};
uint8_t timingLastProgressBin = 0;
int32_t timingLiveDeltaMs = 0;
bool timingLiveDeltaValid = false;
uint32_t glancePurpleUntilMs = 0;

constexpr uint8_t LOG_QUEUE_SIZE = 32;
PendingLogRow logQueue[LOG_QUEUE_SIZE];
uint8_t logQueueHead = 0;
uint8_t logQueueTail = 0;
uint32_t droppedLogRows = 0;

MarkingPoint *markingPoints = nullptr;
uint32_t markingPointCount = 0;
uint32_t detectedMarkingLoops = 0;
bool markingReferenceReady = false;
bool markingResultAvailable = false;
bool markingPointOverflow = false;
bool markingOriginValid = false;
double markingOriginLatitude = 0.0;
double markingOriginLongitude = 0.0;
uint32_t lastLoopEstimateMs = 0;
float markingPathDistanceMeters = 0.0f;
float markingMaxRadiusMeters = 0.0f;

bool queueTone(uint16_t frequencyHz, uint16_t durationMs, uint16_t gapAfterMs = 0);
GpsSample getGpsSample();
bool enqueueBleBytes(const char *data, size_t length, bool statusFrame = false);
uint32_t updateCrc32(uint32_t crc, const uint8_t *data, size_t length);
bool loadCourseBundle(const char *path);
void drawFrame();

// ---------------- speaker tone queue (ES8311 via M5.Speaker) ----------------

bool queueTone(uint16_t frequencyHz, uint16_t durationMs, uint16_t gapAfterMs) {
  const uint8_t nextTail = (uint8_t)((buzzerQueueTail + 1) % BUZZER_QUEUE_SIZE);
  if (nextTail == buzzerQueueHead) {
    Serial.println("[SPEAKER] Queue full; tone dropped");
    return false;
  }
  buzzerQueue[buzzerQueueTail] = {frequencyHz, durationMs, gapAfterMs};
  buzzerQueueTail = nextTail;
  return true;
}

void serviceTone(uint32_t now) {
  if (buzzerToneActive && (int32_t)(now - buzzerToneEndMs) >= 0) {
    buzzerToneActive = false;
    buzzerReadyMs = now + buzzerActiveGapMs;
  }
  if (!buzzerToneActive && buzzerQueueHead != buzzerQueueTail &&
      (int32_t)(now - buzzerReadyMs) >= 0) {
    const BuzzerStep step = buzzerQueue[buzzerQueueHead];
    buzzerQueueHead = (uint8_t)((buzzerQueueHead + 1) % BUZZER_QUEUE_SIZE);
    buzzerToneActive = true;
    buzzerToneEndMs = now + step.durationMs;
    buzzerActiveGapMs = step.gapAfterMs;
    M5.Speaker.tone(step.frequencyHz, step.durationMs);
  }
}

// ---------------- BLE callbacks and command queue ----------------

bool enqueueHudCommandFromBle(const HudRemoteRequest &request) {
  bool queued = false;
  portENTER_CRITICAL(&hudCommandMux);
  const uint8_t nextTail = (uint8_t)((hudCommandQueueTail + 1) % HUD_COMMAND_QUEUE_SIZE);
  if (nextTail != hudCommandQueueHead) {
    hudCommandQueue[hudCommandQueueTail] = request;
    hudCommandQueueTail = nextTail;
    queued = true;
  }
  portEXIT_CRITICAL(&hudCommandMux);
  return queued;
}

size_t decodeBase64(const char *text, uint8_t *output, size_t capacity) {
  const size_t length = strlen(text);
  if (length == 0 || length % 4 != 0) return 0;
  size_t target = 0;
  for (size_t source = 0; source < length; source += 4) {
    uint8_t values[4] = {};
    uint8_t padding = 0;
    for (uint8_t index = 0; index < 4; ++index) {
      const char c = text[source + index];
      if (c >= 'A' && c <= 'Z') values[index] = c - 'A';
      else if (c >= 'a' && c <= 'z') values[index] = c - 'a' + 26;
      else if (c >= '0' && c <= '9') values[index] = c - '0' + 52;
      else if (c == '+') values[index] = 62;
      else if (c == '/') values[index] = 63;
      else if (c == '=' && source + 4 == length && index >= 2) {
        values[index] = 0;
        ++padding;
      } else return 0;
    }
    if (padding > 2 || target + 3 - padding > capacity) return 0;
    const uint32_t packed = ((uint32_t)values[0] << 18) |
      ((uint32_t)values[1] << 12) | ((uint32_t)values[2] << 6) | values[3];
    output[target++] = (uint8_t)(packed >> 16);
    if (padding < 2) output[target++] = (uint8_t)(packed >> 8);
    if (padding == 0) output[target++] = (uint8_t)packed;
  }
  return target;
}

class HudBleServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) override {
    bleConnected = true;
    bleStateSnapshotRequested = true;
    Serial.println("[BLE] Phone connected");
  }
  void onDisconnect(BLEServer *server) override {
    bleConnected = false;
    Serial.println("[BLE] Phone disconnected; session continues and advertising resumes");
  }
};

class HudBleRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    String value = characteristic->getValue();
    value.trim();
    HudRemoteRequest request = {};
    request.command = HUD_COMMAND_STATE_REQUEST;
    uint32_t offset = 0;
    uint32_t length = 0;
    unsigned long parsedCrc = 0;
    int consumed = 0;
    if (value == "LS1,C,STATE_REQUEST") request.command = HUD_COMMAND_STATE_REQUEST;
    else if (value == "LS1,C,MARK_START") request.command = HUD_COMMAND_MARK_START;
    else if (value == "LS1,C,MARK_STOP") request.command = HUD_COMMAND_MARK_STOP;
    else if (value == "LS1,C,TIMING_START") request.command = HUD_COMMAND_TIMING_START;
    else if (value == "LS1,C,TIMING_PAUSE") request.command = HUD_COMMAND_TIMING_PAUSE;
    else if (value == "LS1,C,TIMING_RESUME") request.command = HUD_COMMAND_TIMING_RESUME;
    else if (value == "LS1,C,TIMING_STOP") request.command = HUD_COMMAND_TIMING_STOP;
    else if (value == "LS1,C,TIMING_LOG_META") request.command = HUD_COMMAND_TIMING_LOG_META;
    else if (value == "LS1,C,DISPLAY_PAGE,RACE") {
      request.command = HUD_COMMAND_DISPLAY_PAGE;
      request.offset = HUD_PAGE_RACE;
    } else if (value == "LS1,C,DISPLAY_PAGE,GLANCE") {
      request.command = HUD_COMMAND_DISPLAY_PAGE;
      request.offset = HUD_PAGE_GLANCE;
    } else if (value == "LS1,C,DISPLAY_PAGE,HISTORY") {
      request.command = HUD_COMMAND_DISPLAY_PAGE;
      request.offset = HUD_PAGE_HISTORY;
    } else if (value == "LS1,C,DISPLAY_PAGE,COURSE") {
      request.command = HUD_COMMAND_DISPLAY_PAGE;
      request.offset = HUD_PAGE_COURSE;
    } else if (value == "LS1,C,DISPLAY_PAGE,DIAGNOSTICS") {
      request.command = HUD_COMMAND_DISPLAY_PAGE;
      request.offset = HUD_PAGE_DIAGNOSTICS;
    } else if (sscanf(value.c_str(), "LS1,C,TIMING_LOG_READ,%lu,%lu,%lu", &request.sessionId,
                      &offset, &length) == 3 && length > 0 && length <= HUD_LOG_CHUNK_MAX_BYTES) {
      request.command = HUD_COMMAND_TIMING_LOG_READ;
      request.offset = offset;
      request.length = (uint16_t)length;
    } else if (sscanf(value.c_str(), "LS1,C,TIMING_LOG_ACK,%lu,%lx%n", &request.sessionId,
                      &parsedCrc, &consumed) == 2 && consumed == (int)value.length()) {
      request.command = HUD_COMMAND_TIMING_LOG_ACK;
      request.crc32 = (uint32_t)parsedCrc;
    } else if (value == "LS1,C,MARK_LOG_META") request.command = HUD_COMMAND_MARK_LOG_META;
    else if (sscanf(value.c_str(), "LS1,C,MARK_LOG_READ,%lu,%lu", &offset, &length) == 2 &&
             length > 0 && length <= HUD_LOG_CHUNK_MAX_BYTES) {
      request.command = HUD_COMMAND_MARK_LOG_READ;
      request.offset = offset;
      request.length = (uint16_t)length;
    } else if (sscanf(value.c_str(), "LS1,C,COURSE_BEGIN,%lu,%lx%n",
                      &length, &parsedCrc, &consumed) == 2 &&
               consumed == (int)value.length() && length > 0 && length <= COURSE_MAX_BYTES) {
      request.command = HUD_COMMAND_COURSE_BEGIN;
      request.offset = length;
      request.crc32 = (uint32_t)parsedCrc;
    } else if (value == "LS1,C,COURSE_COMMIT") {
      request.command = HUD_COMMAND_COURSE_COMMIT;
    } else if (value == "LS1,C,COURSE_CLEAR") {
      request.command = HUD_COMMAND_COURSE_CLEAR;
    } else if (sscanf(value.c_str(), "LS1,C,COURSE_DATA,%lu,%lu,%lx,%n",
                      &offset, &length, &parsedCrc, &consumed) == 3 &&
               length > 0 && length <= HUD_TRANSFER_CHUNK_MAX_BYTES) {
      const size_t decoded = decodeBase64(value.c_str() + consumed, request.data, sizeof(request.data));
      const uint32_t chunkCrc = decoded > 0 ?
        (updateCrc32(0xFFFFFFFFUL, request.data, decoded) ^ 0xFFFFFFFFUL) : 0;
      if (decoded != length || chunkCrc != (uint32_t)parsedCrc) {
        Serial.println("[BLE] Rejected COURSE_DATA length/CRC");
        return;
      }
      request.command = HUD_COMMAND_COURSE_DATA;
      request.offset = offset;
      request.length = (uint16_t)decoded;
      request.crc32 = chunkCrc;
    } else {
      Serial.print("[BLE] Ignored RX command: ");
      Serial.println(value);
      return;
    }
    if (!enqueueHudCommandFromBle(request)) {
      Serial.println("[BLE] Command queue full; command dropped");
    }
  }
};

// ---------------- marking session ----------------

void initMarkingPointBuffer() {
  markingPoints = (MarkingPoint *)malloc(sizeof(MarkingPoint) * MAX_MARKING_POINTS);
  Serial.print("[MARKING] SRAM point buffer ");
  if (markingPoints != nullptr) {
    Serial.print("OK capacity=");
    Serial.println(MAX_MARKING_POINTS);
  } else {
    Serial.println("FAILED; raw CSV remains available but onboard loop detection is disabled");
  }
}

void captureMarkingPoint(const GpsSample &sample) {
  if (!sessionActive || !sample.valid || markingPoints == nullptr) return;
  if (!markingOriginValid) {
    markingOriginLatitude = sample.latitude;
    markingOriginLongitude = sample.longitude;
    markingOriginValid = true;
  }
  if (markingPointCount >= MAX_MARKING_POINTS) {
    markingPointOverflow = true;
    return;
  }
  const double latitudeRadians = markingOriginLatitude * DEG_TO_RAD;
  const double metersPerLongitudeDegree = 111320.0 * cos(latitudeRadians);
  const MarkingPoint nextPoint = {
    (float)((sample.longitude - markingOriginLongitude) * metersPerLongitudeDegree),
    (float)((sample.latitude - markingOriginLatitude) * 111320.0)
  };
  if (markingPointCount > 0) {
    const float dx = nextPoint.xMeters - markingPoints[markingPointCount - 1].xMeters;
    const float dy = nextPoint.yMeters - markingPoints[markingPointCount - 1].yMeters;
    const float segmentMeters = sqrtf(dx * dx + dy * dy);
    if (segmentMeters <= 100.0f) markingPathDistanceMeters += segmentMeters;
  }
  markingMaxRadiusMeters = max(
    markingMaxRadiusMeters,
    sqrtf(nextPoint.xMeters * nextPoint.xMeters + nextPoint.yMeters * nextPoint.yMeters)
  );
  markingPoints[markingPointCount++] = nextPoint;
}

uint32_t estimateCompletedMarkingLoops() {
  if (markingPoints == nullptr || markingPointCount < 3) return 0;
  double centerX = 0.0;
  double centerY = 0.0;
  for (uint32_t i = 0; i < markingPointCount; ++i) {
    centerX += markingPoints[i].xMeters;
    centerY += markingPoints[i].yMeters;
  }
  centerX /= markingPointCount;
  centerY /= markingPointCount;

  double accumulatedAngle = 0.0;
  double previousAngle = atan2(markingPoints[0].yMeters - centerY,
                               markingPoints[0].xMeters - centerX);
  for (uint32_t i = 1; i < markingPointCount; ++i) {
    const double angle = atan2(markingPoints[i].yMeters - centerY,
                               markingPoints[i].xMeters - centerX);
    double delta = angle - previousAngle;
    while (delta > PI) delta -= 2.0 * PI;
    while (delta < -PI) delta += 2.0 * PI;
    accumulatedAngle += delta;
    previousAngle = angle;
  }
  return (uint32_t)floor(fabs(accumulatedAngle) / (2.0 * PI));
}

bool hasSinglePassClosure() {
  if (markingPoints == nullptr || markingPointCount < 12) return false;
  const float dx = markingPoints[markingPointCount - 1].xMeters - markingPoints[0].xMeters;
  const float dy = markingPoints[markingPointCount - 1].yMeters - markingPoints[0].yMeters;
  return sqrtf(dx * dx + dy * dy) <= SINGLE_PASS_CLOSURE_METERS;
}

void updateMarkingReadiness(uint32_t now, bool force = false) {
  if (!sessionActive && !force) return;
  if (!force && now - lastLoopEstimateMs < 2000) return;
  lastLoopEstimateMs = now;
  const bool wasReady = markingReferenceReady;
  detectedMarkingLoops = estimateCompletedMarkingLoops();
  const bool hasMeaningfulMovement =
    markingPathDistanceMeters >= MIN_CIRCUIT_PATH_METERS &&
    markingMaxRadiusMeters >= MIN_CIRCUIT_RADIUS_METERS;
  markingReferenceReady = hasMeaningfulMovement &&
    (detectedMarkingLoops >= 1 || hasSinglePassClosure());
  if (!wasReady && markingReferenceReady) {
    Serial.print("[MARKING] One complete circuit detected; stop is now save-ready loops=");
    Serial.println(detectedMarkingLoops > 0 ? detectedMarkingLoops : 1);
    queueTone(2600, 100);
  }
}

// ---------------- logging ----------------

void markLogFailure(const char *message) {
  if (!logWriteError) {
    Serial.print("[LOGGER] ERROR: ");
    Serial.println(message);
    queueTone(650, 180, 80);
    queueTone(650, 180, 80);
    queueTone(650, 180);
  }
  logWriteError = true;
  logFileOpen = false;
  if (logFile) logFile.close();
}

uint32_t updateCrc32(uint32_t crc, const uint8_t *data, size_t length) {
  for (size_t index = 0; index < length; ++index) {
    crc ^= data[index];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ (0xEDB88320UL & (uint32_t)-(int32_t)(crc & 1));
    }
  }
  return crc;
}

void recordLogBytes(const char *text, size_t length) {
  activeLogCrcState = updateCrc32(
    activeLogCrcState, reinterpret_cast<const uint8_t *>(text), length
  );
  activeLogByteCount += (uint32_t)length;
}

bool appendLogText(const char *text, size_t length) {
  if (!logFileOpen) return false;
  if (length >= LOG_BUFFER_BYTES) {
    if (!flushLogBuffer(false)) return false;
    const size_t written = logFile.write((const uint8_t *)text, length);
    if (written != length) {
      markLogFailure("oversized row write failed");
      return false;
    }
    recordLogBytes(text, length);
    return true;
  }
  if (logBufferUsed + length > LOG_BUFFER_BYTES && !flushLogBuffer(false)) return false;
  memcpy(logBuffer + logBufferUsed, text, length);
  logBufferUsed += length;
  recordLogBytes(text, length);
  return true;
}

bool flushLogBuffer(bool syncToCard) {
  if (!logFileOpen) {
    logBufferUsed = 0;
    return false;
  }
  if (logBufferUsed > 0) {
    const size_t written = logFile.write((const uint8_t *)logBuffer, logBufferUsed);
    if (written != logBufferUsed) {
      logBufferUsed = 0;
      markLogFailure("short SD write");
      return false;
    }
    logBufferUsed = 0;
  }
  if (syncToCard) logFile.flush();
  return true;
}

bool appendLogRow(const PendingLogRow &row, const char *event) {
  char line[320];
  const int length = snprintf(
    line, sizeof(line),
    "%lu,%08lu,%09lu,%.7f,%.7f,%.3f,%lu,%.2f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%lu,%lu,%s\n",
    (unsigned long)row.elapsedMs,
    (unsigned long)row.utcDate,
    (unsigned long)row.utcTime,
    row.gps.latitude,
    row.gps.longitude,
    row.gps.speedKmh,
    (unsigned long)row.gps.satellites,
    row.gps.hdop,
    row.motion.ax,
    row.motion.ay,
    row.motion.az,
    row.motion.gx,
    row.motion.gy,
    row.motion.gz,
    (unsigned long)row.lapNumber,
    (unsigned long)row.lapElapsedMs,
    event
  );
  if (length <= 0 || (size_t)length >= sizeof(line)) {
    markLogFailure("CSV row formatting failed");
    return false;
  }
  if (!appendLogText(line, (size_t)length)) return false;
  ++logRows;
  return true;
}

PendingLogRow captureLogRow(uint32_t now) {
  PendingLogRow row = {};
  row.elapsedMs = sessionActive ? now - sessionStartMs : 0;
  row.utcDate = gps.date.isValid() ? gps.date.value() : 0;
  row.utcTime = gps.time.isValid() ? gps.time.value() : 0;
  row.gps = getGpsSample();
  row.motion = motion;
  row.lapNumber = detectedMarkingLoops;
  row.lapElapsedMs = sessionActive ? now - sessionStartMs : 0;
  return row;
}

void appendLogEvent(const char *event, uint32_t now) {
  if (!logFileOpen) return;
  appendLogRow(captureLogRow(now), event);
}

bool enqueueLogFix(uint32_t now) {
  if (!sessionActive) return false;
  const PendingLogRow capturedRow = captureLogRow(now);
  captureMarkingPoint(capturedRow.gps);
  if (!logFileOpen) return false;
  const uint8_t nextTail = (uint8_t)((logQueueTail + 1) % LOG_QUEUE_SIZE);
  if (nextTail == logQueueHead) {
    ++droppedLogRows;
    return false;
  }
  logQueue[logQueueTail] = capturedRow;
  logQueueTail = nextTail;
  return true;
}

bool openNextLogFile() {
  activeLogPath[0] = '\0';
  for (uint16_t index = 1; index <= 9999; ++index) {
    char candidate[16];
    snprintf(candidate, sizeof(candidate), "/LS%04u.CSV", index);
    if (SD.exists(candidate)) continue;
    logFile = SD.open(candidate, FILE_WRITE);
    if (!logFile) return false;
    strncpy(activeLogPath, candidate, sizeof(activeLogPath) - 1);
    activeLogPath[sizeof(activeLogPath) - 1] = '\0';
    return true;
  }
  return false;
}

void startSession(uint32_t now) {
  if (bleLogFile) bleLogFile.close();
  sessionActive = true;
  sessionStartMs = now;
  lapStartMs = now;
  currentLap = 1;
  lastLapMs = 0;
  bestLapMs = 0;
  completedLaps = 0;
  lapHistoryCount = 0;
  memset(lapHistoryMs, 0, sizeof(lapHistoryMs));
  logRows = 0;
  droppedLogRows = 0;
  logBufferUsed = 0;
  activeLogByteCount = 0;
  activeLogCrcState = 0xFFFFFFFFUL;
  completedLogByteCount = 0;
  completedLogCrc32 = 0;
  logQueueHead = logQueueTail = 0;
  logWriteError = false;
  logFileOpen = false;
  lastQueuedUtcDate = UINT32_MAX;
  lastQueuedUtcTime = UINT32_MAX;
  markingPointCount = 0;
  detectedMarkingLoops = 0;
  markingReferenceReady = false;
  markingResultAvailable = false;
  markingPointOverflow = false;
  markingOriginValid = false;
  lastLoopEstimateMs = now;
  markingPathDistanceMeters = 0.0f;
  markingMaxRadiusMeters = 0.0f;

  if (sdOK && openNextLogFile()) {
    logFileOpen = true;
    const char *header = "elapsed_ms,utc_date,utc_time,latitude,longitude,speed_kmh,satellites,hdop,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,detected_loops,marking_elapsed_ms,event\n";
    appendLogText(header, strlen(header));
    appendLogEvent("TRACK_MARK_START", now);
    flushLogBuffer(true);
    lastLogFlushMs = now;
    lastLogSyncMs = now;
    Serial.print("[MARKING] Continuous capture started log=");
    Serial.println(activeLogPath);
    queueTone(2600, 180, 250);
    queueTone(1000, 220);
  } else {
    Serial.println("[MARKING] Started without SD logging");
    logWriteError = true;
    queueTone(650, 180, 80);
    queueTone(650, 180);
  }
}

void stopSession(uint32_t now) {
  if (!sessionActive) return;
  updateMarkingReadiness(now, true);
  while (logQueueHead != logQueueTail && logFileOpen) {
    appendLogRow(logQueue[logQueueHead], "");
    logQueueHead = (uint8_t)((logQueueHead + 1) % LOG_QUEUE_SIZE);
  }
  appendLogEvent(markingReferenceReady ? "TRACK_MARK_STOP_READY" : "TRACK_MARK_STOP_NOT_READY", now);
  const bool finalFlushOk = flushLogBuffer(true);
  if (logFile) logFile.close();
  logFileOpen = false;
  if (finalFlushOk && !logWriteError) {
    completedLogByteCount = activeLogByteCount;
    completedLogCrc32 = activeLogCrcState ^ 0xFFFFFFFFUL;
  } else {
    completedLogByteCount = 0;
    completedLogCrc32 = 0;
  }
  sessionActive = false;
  markingResultAvailable = true;
  Serial.print("[MARKING] Stopped result=");
  Serial.print(markingReferenceReady ? "READY" : "NOT_READY");
  Serial.print(" loops=");
  Serial.print(detectedMarkingLoops);
  Serial.print(" points=");
  Serial.print(markingPointCount);
  Serial.print(" path_m=");
  Serial.print(markingPathDistanceMeters, 1);
  Serial.print(" rows=");
  Serial.print(logRows);
  Serial.print(" file=");
  Serial.println(activeLogPath[0] ? activeLogPath : "NONE");
  queueTone(1400, 100, 70);
  queueTone(2200, 140);
}

// ---------------- BLE transfer helpers ----------------

bool dequeueHudCommand(HudRemoteRequest &request) {
  bool available = false;
  portENTER_CRITICAL(&hudCommandMux);
  if (hudCommandQueueHead != hudCommandQueueTail) {
    request = hudCommandQueue[hudCommandQueueHead];
    hudCommandQueueHead = (uint8_t)((hudCommandQueueHead + 1) % HUD_COMMAND_QUEUE_SIZE);
    available = true;
  }
  portEXIT_CRITICAL(&hudCommandMux);
  return available;
}

void sendHudControlFrame(const char *frame) {
  if (!bleConnected || frame == nullptr) return;
  enqueueBleBytes(frame, strlen(frame), true);
}

void sendHudAcknowledgement(const char *command, const char *result) {
  char frame[72];
  snprintf(frame, sizeof(frame), "LS1,A,%s,%s\n", command, result);
  sendHudControlFrame(frame);
}

void sendHudError(const char *command, const char *reason) {
  char frame[96];
  snprintf(frame, sizeof(frame), "LS1,E,%s,%s\n", command, reason);
  sendHudControlFrame(frame);
}

size_t encodeBase64(const uint8_t *data, size_t length, char *output, size_t capacity) {
  static const char alphabet[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  const size_t required = 4 * ((length + 2) / 3);
  if (capacity <= required) return 0;
  size_t source = 0;
  size_t target = 0;
  while (source < length) {
    const uint32_t a = source < length ? data[source++] : 0;
    const uint32_t b = source < length ? data[source++] : 0;
    const uint32_t c = source < length ? data[source++] : 0;
    const uint32_t packed = (a << 16) | (b << 8) | c;
    output[target++] = alphabet[(packed >> 18) & 0x3F];
    output[target++] = alphabet[(packed >> 12) & 0x3F];
    output[target++] = alphabet[(packed >> 6) & 0x3F];
    output[target++] = alphabet[packed & 0x3F];
  }
  const size_t remainder = length % 3;
  if (remainder > 0) {
    output[required - 1] = '=';
    if (remainder == 1) output[required - 2] = '=';
  }
  output[required] = '\0';
  return required;
}

void sendHudLogMetadata() {
  if (sessionActive) {
    sendHudError("MARK_LOG_META", "SESSION_ACTIVE");
    return;
  }
  if (!markingResultAvailable || activeLogPath[0] == '\0' || completedLogByteCount == 0) {
    sendHudError("MARK_LOG_META", "NO_COMPLETED_LOG");
    return;
  }
  char frame[96];
  snprintf(frame, sizeof(frame), "LS1,L,META,%lu,%08lX,%s\n",
           (unsigned long)completedLogByteCount,
           (unsigned long)completedLogCrc32,
           activeLogPath);
  sendHudControlFrame(frame);
}

void sendHudLogChunk(uint32_t offset, uint16_t requestedLength) {
  if (sessionActive || !markingResultAvailable || completedLogByteCount == 0) {
    sendHudError("MARK_LOG_READ", "NO_COMPLETED_LOG");
    return;
  }
  if (offset >= completedLogByteCount) {
    sendHudError("MARK_LOG_READ", "OFFSET_RANGE");
    return;
  }
  if (!bleLogFile) {
    bleLogFile = SD.open(activeLogPath, FILE_READ);
    if (!bleLogFile) {
      sendHudError("MARK_LOG_READ", "OPEN_FAILED");
      return;
    }
  }
  if (bleLogFile.position() != offset && !bleLogFile.seek(offset)) {
    sendHudError("MARK_LOG_READ", "SEEK_FAILED");
    return;
  }
  const uint32_t remaining = completedLogByteCount - offset;
  const size_t length = min((uint32_t)requestedLength, remaining);
  uint8_t bytes[HUD_LOG_CHUNK_MAX_BYTES];
  const size_t readLength = bleLogFile.read(bytes, length);
  if (readLength != length) {
    sendHudError("MARK_LOG_READ", "SHORT_READ");
    return;
  }
  const uint32_t chunkCrc = updateCrc32(0xFFFFFFFFUL, bytes, readLength) ^ 0xFFFFFFFFUL;
  char encoded[4 * ((HUD_LOG_CHUNK_MAX_BYTES + 2) / 3) + 1];
  if (encodeBase64(bytes, readLength, encoded, sizeof(encoded)) == 0) {
    sendHudError("MARK_LOG_READ", "ENCODE_FAILED");
    return;
  }
  char frame[220];
  snprintf(frame, sizeof(frame), "LS1,L,DATA,%lu,%u,%08lX,%s\n",
           (unsigned long)offset,
           (unsigned int)readLength,
           (unsigned long)chunkCrc,
           encoded);
  sendHudControlFrame(frame);
}

uint32_t hudTimingElapsed(uint32_t now) {
  const uint32_t effectiveNow = timingPaused ? timingPausedAtMs : now;
  return timingActive ? effectiveNow - timingSessionStartMs - timingSessionPausedMs : timingResultDurationMs;
}

// ---------------- timing log ----------------

bool appendTimingLogText(const char *text) {
  if (!timingLogFile || timingLogWriteError) return false;
  const size_t length = strlen(text);
  if (timingLogFile.write(reinterpret_cast<const uint8_t *>(text), length) != length) {
    timingLogWriteError = true;
    Serial.println("[TIMING LOG] ERROR: short SD write; timing continues without logging");
    timingLogFile.close();
    return false;
  }
  timingLogCrcState = updateCrc32(
    timingLogCrcState, reinterpret_cast<const uint8_t *>(text), length
  );
  timingLogByteCount += (uint32_t)length;
  return true;
}

bool openNextTimingLogFile() {
  timingLogPath[0] = '\0';
  timingLogSessionId = 0;
  for (uint16_t index = 1; index <= 9999; ++index) {
    char candidate[16];
    snprintf(candidate, sizeof(candidate), "/TR%04u.CSV", index);
    if (SD.exists(candidate)) continue;
    timingLogFile = SD.open(candidate, FILE_WRITE);
    if (!timingLogFile) return false;
    timingLogSessionId = index;
    strncpy(timingLogPath, candidate, sizeof(timingLogPath) - 1);
    timingLogPath[sizeof(timingLogPath) - 1] = '\0';
    return true;
  }
  return false;
}

bool writeTimingResultIndex(uint32_t now, bool complete) {
  if (!sdOK || timingLogPath[0] == '\0' || timingLogByteCount == 0) return false;
  if (timingLogFile) timingLogFile.flush();
  const uint32_t durationMs = hudTimingElapsed(now);
  const uint32_t crc32 = timingLogCrcState ^ 0xFFFFFFFFUL;
  char record[480];
  const int length = snprintf(
    record, sizeof(record), "LSRI,1,%lu,%lu,%08lX,%lu,%lu,%lu,%u,%s,%s,%s,%s,%c\n",
    (unsigned long)timingLogSessionId,
    (unsigned long)timingLogByteCount,
    (unsigned long)crc32,
    (unsigned long)durationMs,
    (unsigned long)completedLaps,
    (unsigned long)bestLapMs,
    complete ? 1 : 0,
    timingLogPath,
    timingLogProfileToken,
    timingLogRevisionToken,
    timingLogGeometryToken,
    timingLogDirection
  );
  if (length <= 0 || (size_t)length >= sizeof(record)) return false;
  SD.remove(TIMING_INDEX_TEMP_PATH);
  File indexFile = SD.open(TIMING_INDEX_TEMP_PATH, FILE_WRITE);
  if (!indexFile) return false;
  const bool writeOk = indexFile.write(reinterpret_cast<const uint8_t *>(record), length) == (size_t)length;
  indexFile.flush();
  indexFile.close();
  if (!writeOk) {
    SD.remove(TIMING_INDEX_TEMP_PATH);
    return false;
  }
  SD.remove(TIMING_INDEX_PATH);
  if (!SD.rename(TIMING_INDEX_TEMP_PATH, TIMING_INDEX_PATH)) return false;

  timingResultAvailable = true;
  timingResultComplete = complete;
  timingResultSessionId = timingLogSessionId;
  timingResultByteCount = timingLogByteCount;
  timingResultCrc32 = crc32;
  timingResultDurationMs = durationMs;
  timingResultLaps = completedLaps;
  timingResultBestLapMs = bestLapMs;
  strncpy(timingResultPath, timingLogPath, sizeof(timingResultPath) - 1);
  timingResultPath[sizeof(timingResultPath) - 1] = '\0';
  strncpy(timingResultProfileToken, timingLogProfileToken, sizeof(timingResultProfileToken) - 1);
  strncpy(timingResultRevisionToken, timingLogRevisionToken, sizeof(timingResultRevisionToken) - 1);
  strncpy(timingResultGeometryToken, timingLogGeometryToken, sizeof(timingResultGeometryToken) - 1);
  timingResultProfileToken[sizeof(timingResultProfileToken) - 1] = '\0';
  timingResultRevisionToken[sizeof(timingResultRevisionToken) - 1] = '\0';
  timingResultGeometryToken[sizeof(timingResultGeometryToken) - 1] = '\0';
  timingResultDirection = timingLogDirection;
  timingLogLastCheckpointMs = now;
  return true;
}

bool loadTimingResultIndex() {
  timingResultAvailable = false;
  File indexFile = SD.open(TIMING_INDEX_PATH, FILE_READ);
  if (!indexFile) return false;
  String record = indexFile.readStringUntil('\n');
  indexFile.close();
  unsigned long sessionId = 0;
  unsigned long sizeBytes = 0;
  unsigned long crc32 = 0;
  unsigned long durationMs = 0;
  unsigned long laps = 0;
  unsigned long bestLap = 0;
  unsigned int complete = 0;
  char path[16] = "";
  char profileToken[96] = "";
  char revisionToken[96] = "";
  char geometryToken[96] = "";
  char direction = 0;
  if (sscanf(record.c_str(), "LSRI,1,%lu,%lu,%lx,%lu,%lu,%lu,%u,%15[^,],%95[^,],%95[^,],%95[^,],%c",
             &sessionId, &sizeBytes, &crc32, &durationMs, &laps, &bestLap, &complete,
             path, profileToken, revisionToken, geometryToken, &direction) != 12 ||
      sessionId == 0 || sizeBytes == 0 || complete > 1 || path[0] != '/' || strstr(path, "..") != nullptr) {
    return false;
  }
  if (direction != 'R' && direction != 'V') return false;
  File resultFile = SD.open(path, FILE_READ);
  if (!resultFile) return false;
  const bool sizeValid = resultFile.size() >= sizeBytes;
  resultFile.close();
  if (!sizeValid) return false;
  timingResultAvailable = true;
  timingResultComplete = complete != 0;
  timingResultSessionId = (uint32_t)sessionId;
  timingResultByteCount = (uint32_t)sizeBytes;
  timingResultCrc32 = (uint32_t)crc32;
  timingResultDurationMs = (uint32_t)durationMs;
  timingResultLaps = (uint32_t)laps;
  timingResultBestLapMs = (uint32_t)bestLap;
  strncpy(timingResultPath, path, sizeof(timingResultPath) - 1);
  timingResultPath[sizeof(timingResultPath) - 1] = '\0';
  strncpy(timingResultProfileToken, profileToken, sizeof(timingResultProfileToken) - 1);
  strncpy(timingResultRevisionToken, revisionToken, sizeof(timingResultRevisionToken) - 1);
  strncpy(timingResultGeometryToken, geometryToken, sizeof(timingResultGeometryToken) - 1);
  timingResultProfileToken[sizeof(timingResultProfileToken) - 1] = '\0';
  timingResultRevisionToken[sizeof(timingResultRevisionToken) - 1] = '\0';
  timingResultGeometryToken[sizeof(timingResultGeometryToken) - 1] = '\0';
  timingResultDirection = direction;
  return true;
}

void beginTimingLog(uint32_t now) {
  if (timingBleLogFile) timingBleLogFile.close();
  if (timingLogFile) timingLogFile.close();
  timingLogWriteError = false;
  timingLogByteCount = 0;
  timingLogCrcState = 0xFFFFFFFFUL;
  strncpy(timingLogProfileToken, courseProfileToken, sizeof(timingLogProfileToken) - 1);
  strncpy(timingLogRevisionToken, courseRevisionToken, sizeof(timingLogRevisionToken) - 1);
  strncpy(timingLogGeometryToken, courseGeometryToken, sizeof(timingLogGeometryToken) - 1);
  timingLogProfileToken[sizeof(timingLogProfileToken) - 1] = '\0';
  timingLogRevisionToken[sizeof(timingLogRevisionToken) - 1] = '\0';
  timingLogGeometryToken[sizeof(timingLogGeometryToken) - 1] = '\0';
  timingLogDirection = courseReverse ? 'V' : 'R';
  if (!sdOK || !openNextTimingLogFile()) {
    timingLogWriteError = true;
    Serial.println("[TIMING LOG] Init failed; authoritative timing remains active");
    return;
  }
  appendTimingLogText("record_type,session_elapsed_ms,lap_number,lap_elapsed_ms,sector_number,duration_ms,best_ms,delta_ms,latitude,longitude,speed_kmh,satellites,hdop\n");
  appendTimingLogText("START,0,1,0,0,0,0,N,N,N,N,N,N\n");
  if (!writeTimingResultIndex(now, false)) {
    Serial.println("[TIMING LOG] Initial recovery index write failed");
  }
  Serial.print("[TIMING LOG] Started session=");
  Serial.print(timingLogSessionId);
  Serial.print(" path=");
  Serial.println(timingLogPath);
}

void appendTimingLifecycleEvent(const char *event, uint32_t now) {
  char line[128];
  snprintf(line, sizeof(line), "%s,%lu,%lu,%lu,%u,0,%lu,N,N,N,N,N,N\n",
           event,
           (unsigned long)hudTimingElapsed(now),
           (unsigned long)currentLap,
           (unsigned long)(timingLapArmed ? now - timingLapStartMs - timingLapPausedMs : 0),
           (unsigned int)(timingNextBoundaryIndex + 1),
           (unsigned long)bestLapMs);
  appendTimingLogText(line);
}

void appendTimingFix(const GpsSample &sample, uint32_t now) {
  if (!sample.valid || !timingActive || timingPaused) return;
  char delta[16];
  if (timingLiveDeltaValid) snprintf(delta, sizeof(delta), "%+ld", (long)timingLiveDeltaMs);
  else strcpy(delta, "N");
  char line[192];
  snprintf(line, sizeof(line), "FIX,%lu,%lu,%lu,%u,0,%lu,%s,%.7f,%.7f,%.3f,%lu,%.2f\n",
           (unsigned long)hudTimingElapsed(now),
           (unsigned long)currentLap,
           (unsigned long)(timingLapArmed ? now - timingLapStartMs - timingLapPausedMs : 0),
           (unsigned int)(timingNextBoundaryIndex + 1),
           (unsigned long)bestLapMs,
           delta,
           sample.latitude,
           sample.longitude,
           sample.speedKmh,
           (unsigned long)sample.satellites,
           sample.hdop);
  appendTimingLogText(line);
}

void appendTimingSectorEvent(uint8_t sectorIndex, uint32_t durationMs,
                             uint32_t bestMs, const char *delta, uint32_t now) {
  char line[144];
  snprintf(line, sizeof(line), "SECTOR,%lu,%lu,%lu,%u,%lu,%lu,%s,N,N,N,N,N\n",
           (unsigned long)hudTimingElapsed(now),
           (unsigned long)currentLap,
           (unsigned long)(timingLapArmed ? now - timingLapStartMs - timingLapPausedMs : 0),
           (unsigned int)(sectorIndex + 1),
           (unsigned long)durationMs,
           (unsigned long)bestMs,
           delta);
  appendTimingLogText(line);
}

void appendTimingLapEvent(uint32_t lapNumber, uint32_t durationMs, uint32_t bestMs, uint32_t now) {
  char line[128];
  snprintf(line, sizeof(line), "LAP,%lu,%lu,%lu,0,%lu,%lu,N,N,N,N,N,N\n",
           (unsigned long)hudTimingElapsed(now),
           (unsigned long)lapNumber,
           (unsigned long)durationMs,
           (unsigned long)durationMs,
           (unsigned long)bestMs);
  appendTimingLogText(line);
}

void serviceTimingLog(uint32_t now) {
  if (!timingActive || !timingLogFile || timingLogWriteError) return;
  if (now - timingLogLastCheckpointMs >= LOG_SYNC_INTERVAL_MS && !writeTimingResultIndex(now, false)) {
    timingLogLastCheckpointMs = now;
    Serial.println("[TIMING LOG] Recovery checkpoint failed");
  }
}

void sendHudTimingLogMetadata() {
  if (timingActive) {
    sendHudError("TIMING_LOG_META", "SESSION_ACTIVE");
    return;
  }
  if (!timingResultAvailable || timingResultByteCount == 0 || timingResultPath[0] == '\0') {
    sendHudError("TIMING_LOG_META", "NO_RESULT");
    return;
  }
  char frame[480];
  snprintf(frame, sizeof(frame), "LS1,R,META,%lu,%lu,%08lX,%u,%lu,%lu,%lu,%s,%s,%s,%s,%c\n",
           (unsigned long)timingResultSessionId,
           (unsigned long)timingResultByteCount,
           (unsigned long)timingResultCrc32,
           timingResultComplete ? 1 : 0,
           (unsigned long)timingResultDurationMs,
           (unsigned long)timingResultLaps,
           (unsigned long)timingResultBestLapMs,
           timingResultPath,
           timingResultProfileToken,
           timingResultRevisionToken,
           timingResultGeometryToken,
           timingResultDirection);
  sendHudControlFrame(frame);
}

void sendHudTimingLogChunk(uint32_t sessionId, uint32_t offset, uint16_t requestedLength) {
  if (timingActive || !timingResultAvailable || sessionId != timingResultSessionId) {
    sendHudError("TIMING_LOG_READ", timingActive ? "SESSION_ACTIVE" : "RESULT_CHANGED");
    return;
  }
  if (offset >= timingResultByteCount) {
    sendHudError("TIMING_LOG_READ", "OFFSET_RANGE");
    return;
  }
  if (!timingBleLogFile) {
    timingBleLogFile = SD.open(timingResultPath, FILE_READ);
    if (!timingBleLogFile) {
      sendHudError("TIMING_LOG_READ", "OPEN_FAILED");
      return;
    }
  }
  if (timingBleLogFile.position() != offset && !timingBleLogFile.seek(offset)) {
    sendHudError("TIMING_LOG_READ", "SEEK_FAILED");
    return;
  }
  const size_t length = min((uint32_t)requestedLength, timingResultByteCount - offset);
  uint8_t bytes[HUD_LOG_CHUNK_MAX_BYTES];
  if (timingBleLogFile.read(bytes, length) != length) {
    sendHudError("TIMING_LOG_READ", "SHORT_READ");
    return;
  }
  const uint32_t chunkCrc = updateCrc32(0xFFFFFFFFUL, bytes, length) ^ 0xFFFFFFFFUL;
  char encoded[4 * ((HUD_LOG_CHUNK_MAX_BYTES + 2) / 3) + 1];
  if (encodeBase64(bytes, length, encoded, sizeof(encoded)) == 0) {
    sendHudError("TIMING_LOG_READ", "ENCODE_FAILED");
    return;
  }
  char frame[224];
  snprintf(frame, sizeof(frame), "LS1,R,DATA,%lu,%lu,%u,%08lX,%s\n",
           (unsigned long)sessionId,
           (unsigned long)offset,
           (unsigned int)length,
           (unsigned long)chunkCrc,
           encoded);
  sendHudControlFrame(frame);
}

void acknowledgeHudTimingLog(uint32_t sessionId, uint32_t crc32) {
  if (!timingResultAvailable || sessionId != timingResultSessionId || crc32 != timingResultCrc32) {
    sendHudError("TIMING_LOG_ACK", "RESULT_CHANGED");
    return;
  }
  if (timingBleLogFile) timingBleLogFile.close();
  SD.remove(TIMING_INDEX_TEMP_PATH);
  if (!SD.remove(TIMING_INDEX_PATH) && SD.exists(TIMING_INDEX_PATH)) {
    sendHudError("TIMING_LOG_ACK", "INDEX_REMOVE_FAILED");
    return;
  }
  timingResultAvailable = false;
  sendHudAcknowledgement("TIMING_LOG_ACK", "OK");
  Serial.print("[TIMING LOG] Phone persisted session=");
  Serial.print(sessionId);
  Serial.println("; recovery pointer cleared, CSV retained");
}

// ---------------- course bundle ----------------

void sendHudCourseProgress() {
  char frame[48];
  snprintf(frame, sizeof(frame), "LS1,U,COURSE,%lu\n", (unsigned long)courseReceivedBytes);
  sendHudControlFrame(frame);
}

void beginHudCourseUpload(uint32_t sizeBytes, uint32_t expectedCrc) {
  if (!sdOK) {
    sendHudError("COURSE_BEGIN", "SD_UNAVAILABLE");
    return;
  }
  if (sessionActive || timingActive) {
    sendHudError("COURSE_BEGIN", "SESSION_ACTIVE");
    return;
  }
  if (courseUploadActive && courseExpectedBytes == sizeBytes && courseExpectedCrc32 == expectedCrc) {
    sendHudCourseProgress();
    return;
  }
  if (courseUploadFile) courseUploadFile.close();
  courseUploadActive = false;
  SD.remove(COURSE_TEMP_PATH);
  courseUploadFile = SD.open(COURSE_TEMP_PATH, FILE_WRITE);
  if (!courseUploadFile) {
    sendHudError("COURSE_BEGIN", "OPEN_FAILED");
    return;
  }
  courseExpectedBytes = sizeBytes;
  courseExpectedCrc32 = expectedCrc;
  courseReceivedBytes = 0;
  courseUploadCrcState = 0xFFFFFFFFUL;
  courseUploadActive = true;
  Serial.print("[COURSE] Upload begin bytes=");
  Serial.print(sizeBytes);
  Serial.print(" crc=");
  Serial.println(expectedCrc, HEX);
  sendHudCourseProgress();
}

void writeHudCourseChunk(const HudRemoteRequest &request) {
  if (!courseUploadActive || !courseUploadFile) {
    sendHudError("COURSE_DATA", "NO_UPLOAD");
    return;
  }
  if (request.offset != courseReceivedBytes) {
    sendHudCourseProgress();
    return;
  }
  if (courseReceivedBytes + request.length > courseExpectedBytes) {
    sendHudError("COURSE_DATA", "SIZE_RANGE");
    return;
  }
  const size_t written = courseUploadFile.write(request.data, request.length);
  if (written != request.length) {
    sendHudError("COURSE_DATA", "WRITE_FAILED");
    courseUploadFile.close();
    courseUploadActive = false;
    return;
  }
  courseUploadCrcState = updateCrc32(courseUploadCrcState, request.data, request.length);
  courseReceivedBytes += request.length;
  sendHudCourseProgress();
}

double projectCourseProgressIndex(const CoursePoint &point, uint16_t *closestSegment = nullptr) {
  const double longitudeScale = cos(point.latitude * DEG_TO_RAD);
  double closestDistanceSquared = DBL_MAX;
  double closestProgress = 0.0;
  const uint16_t segmentCount = courseClosed ? coursePointCount : coursePointCount - 1;
  for (uint16_t index = 0; index < segmentCount; ++index) {
    const uint16_t next = (index + 1) % coursePointCount;
    const double ax = (coursePoints[index].longitude - point.longitude) * longitudeScale;
    const double ay = coursePoints[index].latitude - point.latitude;
    const double dx = (coursePoints[next].longitude - coursePoints[index].longitude) * longitudeScale;
    const double dy = coursePoints[next].latitude - coursePoints[index].latitude;
    const double lengthSquared = dx * dx + dy * dy;
    double fraction = lengthSquared > 0.0 ? -(ax * dx + ay * dy) / lengthSquared : 0.0;
    fraction = max(0.0, min(1.0, fraction));
    const double projectedX = ax + fraction * dx;
    const double projectedY = ay + fraction * dy;
    const double distanceSquared = projectedX * projectedX + projectedY * projectedY;
    if (distanceSquared < closestDistanceSquared) {
      closestDistanceSquared = distanceSquared;
      closestProgress = index + fraction;
      if (closestSegment != nullptr) *closestSegment = index;
    }
  }
  return closestProgress;
}

uint16_t findCourseTangentIndex(const CoursePoint line[2]) {
  const CoursePoint midpoint = {
    (line[0].latitude + line[1].latitude) * 0.5,
    (line[0].longitude + line[1].longitude) * 0.5,
  };
  uint16_t segment = 0;
  projectCourseProgressIndex(midpoint, &segment);
  return segment;
}

void loadFakeBenchCourse() {
#if USE_FAKE_GPS
  strcpy(courseProfileToken, "-");
  strcpy(courseRevisionToken, "-");
  strcpy(courseGeometryToken, "-");
  constexpr double centerLatitude = 34.052235;
  constexpr double centerLongitude = -118.243683;
#if FAKE_GPS_POINT_TO_POINT
  constexpr uint16_t pointCount = 8;
  for (uint16_t index = 0; index < pointCount; ++index) {
    const double fraction = index / (double)(pointCount - 1);
    coursePoints[index] = {
      centerLatitude + 0.00008 * sin(fraction * TWO_PI),
      centerLongitude - 0.0005 + fraction * 0.001,
    };
  }
  coursePointCount = pointCount;
  courseClosed = false;
  courseReverse = false;
  coursePointToPoint = true;
  courseFinishAvailable = true;
  courseBoundaryCount = 1;
  courseStartFinish[0] = {centerLatitude - 0.00016, centerLongitude - 0.0005};
  courseStartFinish[1] = {centerLatitude + 0.00016, centerLongitude - 0.0005};
  courseFinish[0] = {centerLatitude - 0.00016, centerLongitude + 0.0005};
  courseFinish[1] = {centerLatitude + 0.00016, centerLongitude + 0.0005};
  courseBoundaries[0][0] = {centerLatitude - 0.00016, centerLongitude};
  courseBoundaries[0][1] = {centerLatitude + 0.00016, centerLongitude};
#else
  constexpr double radiusDegrees = 0.00045;
  constexpr uint16_t pointCount = 8;
  for (uint16_t index = 0; index < pointCount; ++index) {
    const double angle = index * TWO_PI / pointCount;
    coursePoints[index] = {
      centerLatitude + radiusDegrees * sin(angle),
      centerLongitude + radiusDegrees * cos(angle) / cos(centerLatitude * DEG_TO_RAD),
    };
  }
  coursePointCount = pointCount;
  courseClosed = true;
  courseReverse = false;
  coursePointToPoint = false;
  courseFinishAvailable = false;
  courseBoundaryCount = 1;
  const double longitudeRadius = radiusDegrees / cos(centerLatitude * DEG_TO_RAD);
  courseStartFinish[0] = {centerLatitude, centerLongitude + longitudeRadius - 0.00012};
  courseStartFinish[1] = {centerLatitude, centerLongitude + longitudeRadius + 0.00012};
  courseBoundaries[0][0] = {centerLatitude, centerLongitude - longitudeRadius - 0.00012};
  courseBoundaries[0][1] = {centerLatitude, centerLongitude - longitudeRadius + 0.00012};
#endif
  courseStartTangentIndex = findCourseTangentIndex(courseStartFinish);
  const CoursePoint startMidpoint = {
    (courseStartFinish[0].latitude + courseStartFinish[1].latitude) * 0.5,
    (courseStartFinish[0].longitude + courseStartFinish[1].longitude) * 0.5,
  };
  courseStartProgressIndex = projectCourseProgressIndex(startMidpoint);
#if FAKE_GPS_POINT_TO_POINT
  courseFinishTangentIndex = findCourseTangentIndex(courseFinish);
  const CoursePoint finishMidpoint = {
    (courseFinish[0].latitude + courseFinish[1].latitude) * 0.5,
    (courseFinish[0].longitude + courseFinish[1].longitude) * 0.5,
  };
  courseFinishProgressIndex = projectCourseProgressIndex(finishMidpoint);
#endif
  courseBoundaryTangentIndex[0] = findCourseTangentIndex(courseBoundaries[0]);
  courseLoaded = true;
  Serial.println(FAKE_GPS_POINT_TO_POINT ?
    "[COURSE] Deterministic fake point-to-point course loaded" :
    "[COURSE] Deterministic fake circuit loaded (8 points, 2 sectors)");
#endif
}

bool loadCourseBundle(const char *path) {
  File file = SD.open(path, FILE_READ);
  if (!file) return false;
  const String header = file.readStringUntil('\n');
  char direction = 0;
  char topology = 0;
  char profileToken[96] = "";
  char revisionToken[96] = "";
  char geometryToken[96] = "";
  unsigned int closed = 0;
  unsigned int declaredPoints = 0;
  unsigned int declaredBoundaries = 0;
  const int headerFields = sscanf(
    header.c_str(), "LSCB,1,%95[^,],%95[^,],%95[^,],%*[^,],%c,%c,%u,%u,%u",
    profileToken, revisionToken, geometryToken,
    &direction, &topology, &closed, &declaredPoints, &declaredBoundaries
  );
  if (headerFields != 8 || (direction != 'R' && direction != 'V') ||
      (topology != 'C' && topology != 'P') || closed > 1 ||
      declaredPoints < 2 || declaredPoints > COURSE_MAX_POINTS) {
    file.close();
    return false;
  }

  uint16_t parsedPoints = 0;
  bool startFinishFound = false;
  bool finishFound = false;
  uint8_t parsedBoundaries = 0;
  while (file.available()) {
    String line = file.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) continue;
    if (line.startsWith("P,")) {
      if (parsedPoints >= declaredPoints) {
        file.close();
        return false;
      }
      double latitude = 0.0;
      double longitude = 0.0;
      if (sscanf(line.c_str(), "P,%lf,%lf", &latitude, &longitude) != 2 ||
          !isfinite(latitude) || !isfinite(longitude) ||
          latitude < -90.0 || latitude > 90.0 || longitude < -180.0 || longitude > 180.0) {
        file.close();
        return false;
      }
      coursePoints[parsedPoints++] = {latitude, longitude};
    } else if (line.startsWith("S,")) {
      double values[4] = {};
      if (sscanf(line.c_str(), "S,%lf,%lf,%lf,%lf",
                 &values[0], &values[1], &values[2], &values[3]) != 4 ||
          !isfinite(values[0]) || !isfinite(values[1]) ||
          !isfinite(values[2]) || !isfinite(values[3]) ||
          values[0] < -90.0 || values[0] > 90.0 || values[2] < -90.0 || values[2] > 90.0 ||
          values[1] < -180.0 || values[1] > 180.0 || values[3] < -180.0 || values[3] > 180.0) {
        file.close();
        return false;
      }
      courseStartFinish[0] = {values[0], values[1]};
      courseStartFinish[1] = {values[2], values[3]};
      startFinishFound = true;
    } else if (line.startsWith("F,")) {
      double values[4] = {};
      if (sscanf(line.c_str(), "F,%lf,%lf,%lf,%lf",
                 &values[0], &values[1], &values[2], &values[3]) != 4 ||
          !isfinite(values[0]) || !isfinite(values[1]) ||
          !isfinite(values[2]) || !isfinite(values[3]) ||
          values[0] < -90.0 || values[0] > 90.0 || values[2] < -90.0 || values[2] > 90.0 ||
          values[1] < -180.0 || values[1] > 180.0 || values[3] < -180.0 || values[3] > 180.0) {
        file.close();
        return false;
      }
      courseFinish[0] = {values[0], values[1]};
      courseFinish[1] = {values[2], values[3]};
      finishFound = true;
    } else if (line.startsWith("B,")) {
      unsigned int order = 0;
      double values[4] = {};
      if (parsedBoundaries >= 5 ||
          sscanf(line.c_str(), "B,%u,%lf,%lf,%lf,%lf", &order,
                 &values[0], &values[1], &values[2], &values[3]) != 5 ||
          !isfinite(values[0]) || !isfinite(values[1]) ||
          !isfinite(values[2]) || !isfinite(values[3]) ||
          values[0] < -90.0 || values[0] > 90.0 || values[2] < -90.0 || values[2] > 90.0 ||
          values[1] < -180.0 || values[1] > 180.0 || values[3] < -180.0 || values[3] > 180.0) {
        file.close();
        return false;
      }
      courseBoundaries[parsedBoundaries][0] = {values[0], values[1]};
      courseBoundaries[parsedBoundaries][1] = {values[2], values[3]};
      ++parsedBoundaries;
    } else {
      file.close();
      return false;
    }
  }
  file.close();
  if (parsedPoints != declaredPoints || !startFinishFound ||
      parsedBoundaries != declaredBoundaries || (topology == 'P' && !finishFound)) return false;
  coursePointCount = parsedPoints;
  courseClosed = closed != 0;
  courseReverse = direction == 'V';
  coursePointToPoint = topology == 'P';
  courseFinishAvailable = finishFound;
  strncpy(courseProfileToken, profileToken, sizeof(courseProfileToken) - 1);
  strncpy(courseRevisionToken, revisionToken, sizeof(courseRevisionToken) - 1);
  strncpy(courseGeometryToken, geometryToken, sizeof(courseGeometryToken) - 1);
  courseProfileToken[sizeof(courseProfileToken) - 1] = '\0';
  courseRevisionToken[sizeof(courseRevisionToken) - 1] = '\0';
  courseGeometryToken[sizeof(courseGeometryToken) - 1] = '\0';
  courseBoundaryCount = parsedBoundaries;
  courseStartTangentIndex = findCourseTangentIndex(courseStartFinish);
  const CoursePoint startMidpoint = {
    (courseStartFinish[0].latitude + courseStartFinish[1].latitude) * 0.5,
    (courseStartFinish[0].longitude + courseStartFinish[1].longitude) * 0.5,
  };
  courseStartProgressIndex = projectCourseProgressIndex(startMidpoint);
  if (courseFinishAvailable) {
    courseFinishTangentIndex = findCourseTangentIndex(courseFinish);
    const CoursePoint finishMidpoint = {
      (courseFinish[0].latitude + courseFinish[1].latitude) * 0.5,
      (courseFinish[0].longitude + courseFinish[1].longitude) * 0.5,
    };
    courseFinishProgressIndex = projectCourseProgressIndex(finishMidpoint);
    if (coursePointToPoint && courseReverse) courseStartProgressIndex = courseFinishProgressIndex;
  }
  for (uint8_t index = 0; index < courseBoundaryCount; ++index) {
    courseBoundaryTangentIndex[index] = findCourseTangentIndex(courseBoundaries[index]);
  }
  courseLoaded = true;
  Serial.print("[COURSE] Loaded points=");
  Serial.print(coursePointCount);
  Serial.print(" closed=");
  Serial.print(courseClosed ? "YES" : "NO");
  Serial.print(" start-tangent=");
  Serial.println(courseStartTangentIndex);
  return true;
}

void commitHudCourseUpload() {
  if (!courseUploadActive || !courseUploadFile) {
    sendHudError("COURSE_COMMIT", "NO_UPLOAD");
    return;
  }
  courseUploadFile.flush();
  courseUploadFile.close();
  courseUploadActive = false;
  const uint32_t actualCrc = courseUploadCrcState ^ 0xFFFFFFFFUL;
  if (courseReceivedBytes != courseExpectedBytes || actualCrc != courseExpectedCrc32) {
    SD.remove(COURSE_TEMP_PATH);
    sendHudError("COURSE_COMMIT", "SIZE_OR_CRC");
    return;
  }
  if (!loadCourseBundle(COURSE_TEMP_PATH)) {
    SD.remove(COURSE_TEMP_PATH);
    sendHudError("COURSE_COMMIT", "PARSE_FAILED");
    return;
  }
  SD.remove(COURSE_ACTIVE_PATH);
  if (!SD.rename(COURSE_TEMP_PATH, COURSE_ACTIVE_PATH)) {
    courseLoaded = false;
    sendHudError("COURSE_COMMIT", "RENAME_FAILED");
    return;
  }
  Serial.print("[COURSE] Commit OK crc=");
  Serial.println(actualCrc, HEX);
  sendHudAcknowledgement("COURSE_COMMIT", "OK");
  courseDirty = true;
  if (hudPage == HUD_PAGE_COURSE) drawFrame();
}

void clearHudCourse() {
  if (sessionActive || timingActive) {
    sendHudError("COURSE_CLEAR", "SESSION_ACTIVE");
    return;
  }
  if (courseUploadFile) courseUploadFile.close();
  courseUploadActive = false;
  SD.remove(COURSE_TEMP_PATH);
  SD.remove(COURSE_ACTIVE_PATH);
  courseLoaded = false;
  coursePointCount = 0;
  strcpy(courseProfileToken, "-");
  strcpy(courseRevisionToken, "-");
  strcpy(courseGeometryToken, "-");
  sendHudAcknowledgement("COURSE_CLEAR", "OK");
  Serial.println("[COURSE] Cleared active course");
  courseDirty = true;
  if (hudPage == HUD_PAGE_COURSE) drawFrame();
}

// ---------------- timing engine ----------------

void startHudTiming(uint32_t now) {
  if (!courseLoaded) { sendHudError("TIMING_START", "NO_COURSE"); return; }
  if (sessionActive) { sendHudError("TIMING_START", "MARKING_ACTIVE"); return; }
  if (timingActive) { sendHudAcknowledgement("TIMING_START", "ALREADY_ACTIVE"); return; }
  timingActive = true;
  markingResultAvailable = false;
  timingPaused = false;
  timingLapArmed = false;
  timingPreviousFixValid = false;
  timingSessionStartMs = timingLapStartMs = now;
  timingSectorStartMs = now;
  timingLastCrossingMs = 0;
  timingPausedAtMs = timingSessionPausedMs = timingLapPausedMs = timingSectorPausedMs = 0;
  timingNextBoundaryIndex = 0;
  timingLastSectorMs = 0;
  memset(timingBestSectorMs, 0, sizeof(timingBestSectorMs));
  for (uint8_t index = 0; index < TIMING_REFERENCE_BINS; ++index) {
    timingCurrentLapBins[index] = UINT32_MAX;
    timingBestLapBins[index] = UINT32_MAX;
  }
  timingLastProgressBin = 0;
  timingLiveDeltaValid = false;
  currentLap = 1;
  completedLaps = lastLapMs = bestLapMs = 0;
  beginTimingLog(now);
  sendHudAcknowledgement("TIMING_START", "OK");
  bleStateSnapshotRequested = true;
  Serial.println("[TIMING] Started with cached course");
}

void pauseHudTiming(bool pause, uint32_t now) {
  if (!timingActive) {
    sendHudError(pause ? "TIMING_PAUSE" : "TIMING_RESUME", "NOT_ACTIVE");
    return;
  }
  if (pause == timingPaused) {
    sendHudAcknowledgement(pause ? "TIMING_PAUSE" : "TIMING_RESUME", "ALREADY_SET");
    return;
  }
  timingPaused = pause;
  if (pause) {
    timingPausedAtMs = now;
  } else {
    const uint32_t duration = now - timingPausedAtMs;
    timingSessionPausedMs += duration;
    timingLapPausedMs += duration;
    timingSectorPausedMs += duration;
  }
  timingPreviousFixValid = false;
  appendTimingLifecycleEvent(pause ? "PAUSE" : "RESUME", now);
  if (timingLogFile) {
    timingLogFile.flush();
    writeTimingResultIndex(now, false);
  }
  sendHudAcknowledgement(pause ? "TIMING_PAUSE" : "TIMING_RESUME", "OK");
  bleStateSnapshotRequested = true;
}

void finalizeHudTiming(uint32_t now, bool acknowledgeCommand) {
  if (!timingActive) {
    if (acknowledgeCommand) sendHudAcknowledgement("TIMING_STOP", "ALREADY_IDLE");
    return;
  }
  appendTimingLifecycleEvent("STOP", now);
  if (timingLogFile) {
    if (!writeTimingResultIndex(now, true)) {
      Serial.println("[TIMING LOG] Final recovery index write failed");
    }
    timingLogFile.close();
  }
  timingActive = false;
  timingPaused = false;
  timingPreviousFixValid = false;
  if (acknowledgeCommand) sendHudAcknowledgement("TIMING_STOP", "OK");
  bleStateSnapshotRequested = true;
  Serial.println("[TIMING] Stopped");
}

void stopHudTiming(uint32_t now) {
  finalizeHudTiming(now, true);
}

void sendHudStateSnapshot(uint32_t now) {
  const char *phase = sessionActive ? "MARKING" :
    (timingActive ? (timingPaused ? "PAUSED" : "TIMING") :
      (markingResultAvailable ? "REVIEW" : "IDLE"));
  const uint32_t timingNow = timingPaused ? timingPausedAtMs : now;
  const uint32_t elapsedMs = sessionActive ? now - sessionStartMs :
    (timingActive ? timingNow - timingSessionStartMs - timingSessionPausedMs : 0);
  char frame[96];
  const char *page = hudPage == HUD_PAGE_RACE ? "RACE" :
    (hudPage == HUD_PAGE_GLANCE ? "GLANCE" :
      (hudPage == HUD_PAGE_HISTORY ? "HISTORY" :
        (hudPage == HUD_PAGE_COURSE ? "COURSE" : "DIAGNOSTICS")));
  snprintf(frame, sizeof(frame), "LS1,S,%s,%lu,%lu,%lu,%u,0,%s\n",
           phase,
           (unsigned long)elapsedMs,
           (unsigned long)(timingActive ? currentLap : markingPointCount),
           (unsigned long)(timingActive ? completedLaps : detectedMarkingLoops),
           timingActive ? 1 : (markingReferenceReady ? 1 : 0), page);
  sendHudControlFrame(frame);
  if (timingActive) {
    const uint32_t lapElapsedMs = timingLapArmed ?
      timingNow - timingLapStartMs - timingLapPausedMs : 0;
    char delta[16];
    if (timingLiveDeltaValid) snprintf(delta, sizeof(delta), "%+ld", (long)timingLiveDeltaMs);
    else strcpy(delta, "N");
    snprintf(frame, sizeof(frame), "LS1,T,DATA,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%s\n",
             (unsigned long)elapsedMs, (unsigned long)currentLap,
             (unsigned long)lapElapsedMs, (unsigned long)lastLapMs,
             (unsigned long)bestLapMs, timingPaused ? 1 : 0,
             (unsigned int)(timingNextBoundaryIndex + 1),
             (unsigned int)(courseBoundaryCount + 1), delta);
    sendHudControlFrame(frame);
  }
}

void serviceHudRemote(uint32_t now) {
  HudRemoteRequest request;
  while (dequeueHudCommand(request)) {
    if (request.command == HUD_COMMAND_STATE_REQUEST) {
      sendHudAcknowledgement("STATE_REQUEST", "OK");
      if (!timingActive && timingResultAvailable) sendHudTimingLogMetadata();
      bleStateSnapshotRequested = true;
    } else if (request.command == HUD_COMMAND_MARK_START) {
      if (timingActive) {
        sendHudError("MARK_START", "TIMING_ACTIVE");
      } else if (sessionActive) {
        sendHudAcknowledgement("MARK_START", "ALREADY_ACTIVE");
      } else {
        startSession(now);
        sendHudAcknowledgement("MARK_START", "OK");
      }
      bleStateSnapshotRequested = true;
    } else if (request.command == HUD_COMMAND_MARK_STOP) {
      if (!sessionActive) {
        sendHudAcknowledgement("MARK_STOP", "ALREADY_IDLE");
      } else {
        stopSession(now);
        sendHudAcknowledgement("MARK_STOP", "OK");
      }
      bleStateSnapshotRequested = true;
    } else if (request.command == HUD_COMMAND_MARK_LOG_META) {
      sendHudLogMetadata();
    } else if (request.command == HUD_COMMAND_MARK_LOG_READ) {
      sendHudLogChunk(request.offset, request.length);
    } else if (request.command == HUD_COMMAND_COURSE_BEGIN) {
      beginHudCourseUpload(request.offset, request.crc32);
    } else if (request.command == HUD_COMMAND_COURSE_DATA) {
      writeHudCourseChunk(request);
    } else if (request.command == HUD_COMMAND_COURSE_COMMIT) {
      commitHudCourseUpload();
    } else if (request.command == HUD_COMMAND_COURSE_CLEAR) {
      clearHudCourse();
    } else if (request.command == HUD_COMMAND_TIMING_START) {
      startHudTiming(now);
    } else if (request.command == HUD_COMMAND_TIMING_PAUSE) {
      pauseHudTiming(true, now);
    } else if (request.command == HUD_COMMAND_TIMING_RESUME) {
      pauseHudTiming(false, now);
    } else if (request.command == HUD_COMMAND_TIMING_STOP) {
      stopHudTiming(now);
    } else if (request.command == HUD_COMMAND_TIMING_LOG_META) {
      sendHudTimingLogMetadata();
    } else if (request.command == HUD_COMMAND_TIMING_LOG_READ) {
      sendHudTimingLogChunk(request.sessionId, request.offset, request.length);
    } else if (request.command == HUD_COMMAND_TIMING_LOG_ACK) {
      acknowledgeHudTimingLog(request.sessionId, request.crc32);
    } else if (request.command == HUD_COMMAND_DISPLAY_PAGE) {
      if (request.offset >= HUD_PAGE_COUNT) {
        sendHudError("DISPLAY_PAGE", "INVALID_PAGE");
      } else {
        hudPage = (HudPage)request.offset;
        drawFrame();
        sendHudAcknowledgement("DISPLAY_PAGE", "OK");
        bleStateSnapshotRequested = true;
        Serial.print("[HUD] Remote page=");
        Serial.println(hudPage == HUD_PAGE_RACE ? "RACE" :
          (hudPage == HUD_PAGE_HISTORY ? "HISTORY" :
            (hudPage == HUD_PAGE_COURSE ? "COURSE" : "DIAGNOSTICS")));
      }
    }
  }

  static uint32_t lastStateSnapshotMs = 0;
  if (bleConnected && (bleStateSnapshotRequested || now - lastStateSnapshotMs >= 1000)) {
    bleStateSnapshotRequested = false;
    lastStateSnapshotMs = now;
    sendHudStateSnapshot(now);
  }
}

void serviceLogger(uint32_t now) {
  while (logQueueHead != logQueueTail && logFileOpen) {
    appendLogRow(logQueue[logQueueHead], "");
    logQueueHead = (uint8_t)((logQueueHead + 1) % LOG_QUEUE_SIZE);
  }
  if (logFileOpen && now - lastLogFlushMs >= LOG_FLUSH_INTERVAL_MS) {
    lastLogFlushMs = now;
    const bool syncToCard = now - lastLogSyncMs >= LOG_SYNC_INTERVAL_MS;
    if (syncToCard) lastLogSyncMs = now;
    flushLogBuffer(syncToCard);
  }
}

// ---------------- BLE bridge ----------------

void initBleBridge() {
  Serial.print("[BLE] Initializing Nordic UART bridge as ");
  Serial.println(BLE_DEVICE_NAME);
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(247);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new HudBleServerCallbacks());
  bleServer->advertiseOnDisconnect(true);

  BLEService *service = bleServer->createService(BLE_SERVICE_UUID);
  bleTxCharacteristic = service->createCharacteristic(
    BLE_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY
  );
  // NimBLE adds the CCCD (0x2902) automatically for notify characteristics.
  BLECharacteristic *rxCharacteristic = service->createCharacteristic(
    BLE_RX_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  rxCharacteristic->setCallbacks(new HudBleRxCallbacks());
  service->start();

  BLEAdvertising *advertising = bleServer->getAdvertising();
  advertising->addServiceUUID(BLE_SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->start();
  Serial.println("[BLE] Advertising NUS TX notify/RX write; phone link is optional");
}

size_t bleTxQueueUsed() {
  if (bleTxQueueTail >= bleTxQueueHead) return bleTxQueueTail - bleTxQueueHead;
  return BLE_TX_QUEUE_BYTES - bleTxQueueHead + bleTxQueueTail;
}

bool enqueueBleBytes(const char *data, size_t length, bool statusFrame) {
  const size_t freeBytes = BLE_TX_QUEUE_BYTES - 1 - bleTxQueueUsed();
  if (length > freeBytes) {
    if (statusFrame) ++bleStatusDropped;
    else ++bleNmeaDropped;
    return false;
  }
  for (size_t index = 0; index < length; ++index) {
    bleTxQueue[bleTxQueueTail] = (uint8_t)data[index];
    bleTxQueueTail = (bleTxQueueTail + 1) % BLE_TX_QUEUE_BYTES;
  }
  if (statusFrame) ++bleStatusFrames;
  else ++bleNmeaSentences;
  return true;
}

bool shouldForwardNmeaSentence(const char *sentence, size_t length) {
  if (length < 7 || sentence[0] != '$') return false;
  const char *type = sentence + 3;  // Skip '$' and the two-character talker ID.
  return strncmp(type, "RMC", 3) == 0 ||
         strncmp(type, "GGA", 3) == 0 ||
         strncmp(type, "GNS", 3) == 0 ||
         strncmp(type, "GST", 3) == 0;
}

void captureBleNmeaByte(char value) {
  if (value == '$') {
    bleNmeaSentenceLength = 0;
    bleNmeaSentenceOverflow = false;
  }
  if (bleNmeaSentenceLength == 0 && value != '$') return;

  if (bleNmeaSentenceLength < BLE_NMEA_SENTENCE_BYTES) {
    bleNmeaSentence[bleNmeaSentenceLength++] = value;
  } else {
    bleNmeaSentenceOverflow = true;
  }

  if (value != '\n') return;
  // Every completed RMC sentence marks one new GNSS PVT epoch, regardless of
  // the UTC timestamp resolution (hhmmss granularity would otherwise collapse
  // all 10 Hz fixes into one "new fix" per second).
  if (bleNmeaSentenceLength >= 7 && bleNmeaSentence[0] == '$' &&
      strncmp(bleNmeaSentence + 3, "RMC", 3) == 0) {
    rmcEpochSeen = true;
  }
  if (bleConnected && !bleNmeaSentenceOverflow &&
      shouldForwardNmeaSentence(bleNmeaSentence, bleNmeaSentenceLength)) {
    enqueueBleBytes(bleNmeaSentence, bleNmeaSentenceLength);
  }
  bleNmeaSentenceLength = 0;
  bleNmeaSentenceOverflow = false;
}

void serviceBleBridge(uint32_t now) {
  static bool wasConnected = false;
  if (!bleConnected) {
    if (wasConnected) bleTxQueueHead = bleTxQueueTail = 0;
    wasConnected = false;
    return;
  }
  wasConnected = true;
  if (bleTxCharacteristic == nullptr || bleTxQueueHead == bleTxQueueTail ||
      now - lastBleNotifyMs < BLE_NOTIFY_INTERVAL_MS) return;

  uint8_t payload[BLE_NOTIFY_PAYLOAD_BYTES];
  size_t length = 0;
  while (length < sizeof(payload) && bleTxQueueHead != bleTxQueueTail) {
    payload[length++] = bleTxQueue[bleTxQueueHead];
    bleTxQueueHead = (bleTxQueueHead + 1) % BLE_TX_QUEUE_BYTES;
  }
  bleTxCharacteristic->setValue(payload, length);
  bleTxCharacteristic->notify();
  bleNmeaBytes += length;
  lastBleNotifyMs = now;
}

// ---------------- timing fix processing ----------------

double segmentOrientation(const CoursePoint &a, const CoursePoint &b, const CoursePoint &c) {
  return (b.longitude - a.longitude) * (c.latitude - a.latitude) -
    (b.latitude - a.latitude) * (c.longitude - a.longitude);
}

bool timingCrossedLine(const GpsSample &previous, const GpsSample &current,
                       const CoursePoint line[2], uint16_t tangentIndex) {
  const CoursePoint movementA = {previous.latitude, previous.longitude};
  const CoursePoint movementB = {current.latitude, current.longitude};
  const double first = segmentOrientation(movementA, movementB, line[0]);
  const double second = segmentOrientation(movementA, movementB, line[1]);
  const double third = segmentOrientation(line[0], line[1], movementA);
  const double fourth = segmentOrientation(line[0], line[1], movementB);
  const bool intersects = ((first > 0) != (second > 0)) && ((third > 0) != (fourth > 0));
  const uint16_t tangentAIndex = tangentIndex;
  uint16_t tangentBIndex = tangentAIndex + 1;
  if (tangentBIndex >= coursePointCount) {
    tangentBIndex = courseClosed ? 0 : tangentAIndex - 1;
  }
  const double latitudeRadians = current.latitude * DEG_TO_RAD;
  const double movementLongitude = (current.longitude - previous.longitude) * cos(latitudeRadians);
  const double movementLatitude = current.latitude - previous.latitude;
  double courseLongitude = (coursePoints[tangentBIndex].longitude - coursePoints[tangentAIndex].longitude) *
    cos(latitudeRadians);
  double courseLatitude = coursePoints[tangentBIndex].latitude - coursePoints[tangentAIndex].latitude;
  if (!courseClosed && tangentBIndex < tangentAIndex) {
    courseLongitude = -courseLongitude;
    courseLatitude = -courseLatitude;
  }
  const double directionDot = movementLongitude * courseLongitude + movementLatitude * courseLatitude;
  return intersects && (courseReverse ? directionDot < 0.0 : directionDot > 0.0);
}

void completeHudSector(uint8_t sectorIndex, uint32_t durationMs, uint32_t now) {
  const uint32_t previousBest = timingBestSectorMs[sectorIndex];
  if (previousBest == 0 || durationMs < previousBest) timingBestSectorMs[sectorIndex] = durationMs;
  timingLastSectorMs = durationMs;
  char delta[16];
  if (previousBest == 0) strcpy(delta, "N");
  else snprintf(delta, sizeof(delta), "%+ld", (long)durationMs - (long)previousBest);
  char frame[96];
  snprintf(frame, sizeof(frame), "LS1,T,SECTOR,%lu,%u,%lu,%lu,%s\n",
           (unsigned long)currentLap, (unsigned int)(sectorIndex + 1),
           (unsigned long)durationMs, (unsigned long)timingBestSectorMs[sectorIndex], delta);
  sendHudControlFrame(frame);
  appendTimingSectorEvent(sectorIndex, durationMs, timingBestSectorMs[sectorIndex], delta, now);
  Serial.print("[TIMING] Sector ");
  Serial.print(sectorIndex + 1);
  Serial.print(" ms=");
  Serial.println(durationMs);
}

void resetHudLapProgress() {
  for (uint8_t index = 0; index < TIMING_REFERENCE_BINS; ++index) {
    timingCurrentLapBins[index] = UINT32_MAX;
  }
  timingCurrentLapBins[0] = 0;
  timingLastProgressBin = 0;
  timingLiveDeltaValid = false;
}

void updateHudLapProgress(const GpsSample &sample, uint32_t lapElapsedMs) {
  if (!timingLapArmed || coursePointCount < 2) return;
  const CoursePoint fix = {sample.latitude, sample.longitude};
  const double pathLength = courseClosed ? coursePointCount : coursePointCount - 1;
  const double sampleProgress = projectCourseProgressIndex(fix);
  double logicalProgress = courseReverse ?
    courseStartProgressIndex - sampleProgress : sampleProgress - courseStartProgressIndex;
  if (courseClosed) {
    while (logicalProgress < 0.0) logicalProgress += pathLength;
    while (logicalProgress >= pathLength) logicalProgress -= pathLength;
  } else {
    logicalProgress = max(0.0, min(pathLength, logicalProgress));
  }
  const double scaledProgress = logicalProgress * (TIMING_REFERENCE_BINS - 1) / pathLength;
  const uint32_t rawProgressBin = (uint32_t)scaledProgress;
  const uint8_t progressBin = rawProgressBin >= TIMING_REFERENCE_BINS ?
    TIMING_REFERENCE_BINS - 1 : (uint8_t)rawProgressBin;
  if (progressBin < timingLastProgressBin || progressBin > timingLastProgressBin + 20) return;
  if (progressBin > timingLastProgressBin) {
    const uint32_t previousTime = timingCurrentLapBins[timingLastProgressBin];
    const uint8_t span = progressBin - timingLastProgressBin;
    for (uint8_t step = 1; step <= span; ++step) {
      timingCurrentLapBins[timingLastProgressBin + step] = previousTime +
        (uint32_t)(((uint64_t)(lapElapsedMs - previousTime) * step) / span);
    }
    timingLastProgressBin = progressBin;
  }
  const uint8_t lowerBin = progressBin;
  const uint8_t upperBin = lowerBin + 1 >= TIMING_REFERENCE_BINS ?
    TIMING_REFERENCE_BINS - 1 : lowerBin + 1;
  if (timingBestLapBins[lowerBin] == UINT32_MAX || timingBestLapBins[upperBin] == UINT32_MAX) {
    timingLiveDeltaValid = false;
    return;
  }
  const double fraction = scaledProgress - lowerBin;
  const uint32_t referenceTime = timingBestLapBins[lowerBin] + (uint32_t)(
    (timingBestLapBins[upperBin] - timingBestLapBins[lowerBin]) * fraction);
  timingLiveDeltaMs = (int32_t)lapElapsedMs - (int32_t)referenceTime;
  timingLiveDeltaValid = true;
}

void finishHudLapProgress(uint32_t lapDurationMs, bool newBest) {
  const uint32_t previousTime = timingCurrentLapBins[timingLastProgressBin];
  const uint8_t span = (TIMING_REFERENCE_BINS - 1) - timingLastProgressBin;
  for (uint8_t step = 1; step <= span; ++step) {
    timingCurrentLapBins[timingLastProgressBin + step] = previousTime +
      (uint32_t)(((uint64_t)(lapDurationMs - previousTime) * step) / span);
  }
  if (newBest) {
    memcpy(timingBestLapBins, timingCurrentLapBins, sizeof(timingBestLapBins));
  }
  resetHudLapProgress();
}

const CoursePoint *activeTimingStartLine() {
  return coursePointToPoint && courseReverse ? courseFinish : courseStartFinish;
}

uint16_t activeTimingStartTangentIndex() {
  return coursePointToPoint && courseReverse ? courseFinishTangentIndex : courseStartTangentIndex;
}

const CoursePoint *activeTimingFinishLine() {
  return coursePointToPoint && courseReverse ? courseStartFinish : courseFinish;
}

uint16_t activeTimingFinishTangentIndex() {
  return coursePointToPoint && courseReverse ? courseStartTangentIndex : courseFinishTangentIndex;
}

uint8_t physicalBoundaryIndex(uint8_t travelOrderIndex) {
  return courseReverse ? courseBoundaryCount - 1 - travelOrderIndex : travelOrderIndex;
}

void recordCompletedHudLap(uint32_t now, bool startNextLap) {
  lastLapMs = now - timingLapStartMs - timingLapPausedMs;
  if (timingNextBoundaryIndex == courseBoundaryCount) {
    completeHudSector(courseBoundaryCount, now - timingSectorStartMs - timingSectorPausedMs, now);
  } else {
    Serial.println("[TIMING] Finish crossed with missing sector boundaries");
  }
  ++completedLaps;
  const bool newBest = bestLapMs == 0 || lastLapMs < bestLapMs;
  finishHudLapProgress(lastLapMs, newBest);
  if (newBest) {
    bestLapMs = lastLapMs;
    glancePurpleUntilMs = now + 4000;  // motorsport purple flash on the glance page
  }
  appendTimingLapEvent(completedLaps, lastLapMs, bestLapMs, now);
  char frame[80];
  snprintf(frame, sizeof(frame), "LS1,T,LAP,%lu,%lu,%lu\n",
           (unsigned long)completedLaps, (unsigned long)lastLapMs, (unsigned long)bestLapMs);
  sendHudControlFrame(frame);
  bleStateSnapshotRequested = true;
  queueTone(2500, 140);
  Serial.print("[TIMING] Lap complete ms=");
  Serial.println(lastLapMs);
  if (startNextLap) {
    ++currentLap;
    timingLapStartMs = now;
    timingSectorStartMs = now;
    timingLapPausedMs = timingSectorPausedMs = 0;
    timingNextBoundaryIndex = 0;
  }
}

void serviceHudTimingFix(const GpsSample &sample, uint32_t now) {
  if (!timingActive || timingPaused || !sample.valid) {
    timingPreviousFixValid = false;
    return;
  }
  if (sample.speedKmh < 3.0) {
    appendTimingFix(sample, now);
    timingPreviousFixValid = false;
    return;
  }
  if (timingPreviousFixValid && timingLapArmed && timingNextBoundaryIndex < courseBoundaryCount &&
      timingCrossedLine(timingPreviousFix, sample,
                        courseBoundaries[physicalBoundaryIndex(timingNextBoundaryIndex)],
                        courseBoundaryTangentIndex[physicalBoundaryIndex(timingNextBoundaryIndex)])) {
    const uint32_t sectorDuration = now - timingSectorStartMs - timingSectorPausedMs;
    completeHudSector(timingNextBoundaryIndex, sectorDuration, now);
    ++timingNextBoundaryIndex;
    timingSectorStartMs = now;
    timingSectorPausedMs = 0;
    bleStateSnapshotRequested = true;
  }
  if (timingPreviousFixValid && !timingLapArmed &&
      timingCrossedLine(timingPreviousFix, sample,
                        activeTimingStartLine(), activeTimingStartTangentIndex()) &&
      (timingLastCrossingMs == 0 || now - timingLastCrossingMs >= 5000)) {
    timingLastCrossingMs = now;
    timingLapArmed = true;
    timingLapStartMs = now;
    timingSectorStartMs = now;
    timingLapPausedMs = timingSectorPausedMs = 0;
    timingNextBoundaryIndex = 0;
    resetHudLapProgress();
    Serial.println(coursePointToPoint ? "[TIMING] Point-to-point start armed" : "[TIMING] Start/finish armed");
  } else if (timingPreviousFixValid && timingLapArmed && coursePointToPoint &&
             timingCrossedLine(timingPreviousFix, sample,
                               activeTimingFinishLine(), activeTimingFinishTangentIndex()) &&
             now - timingLastCrossingMs >= 5000) {
    timingLastCrossingMs = now;
    recordCompletedHudLap(now, false);
    appendTimingFix(sample, now);
    finalizeHudTiming(now, false);
    return;
  } else if (timingPreviousFixValid && timingLapArmed && !coursePointToPoint &&
             timingCrossedLine(timingPreviousFix, sample,
                               courseStartFinish, courseStartTangentIndex) &&
             now - timingLastCrossingMs >= 5000) {
    timingLastCrossingMs = now;
    recordCompletedHudLap(now, true);
  }
  if (timingLapArmed) {
    updateHudLapProgress(sample, now - timingLapStartMs - timingLapPausedMs);
  }
  timingPreviousFix = sample;
  timingPreviousFixValid = true;
  appendTimingFix(sample, now);
}

// ---------------- GNSS ----------------

// CASIC CASTXT config commands: XOR checksum over chars between '$' and '*'.
uint8_t casicChecksum(const char *payload) {
  uint8_t sum = 0;
  for (const char *p = payload; *p != '\0'; ++p) sum ^= (uint8_t)*p;
  return sum;
}

void sendCasicConfig(const char *payload) {
  GnssSerial.print('$');
  GnssSerial.print(payload);
  GnssSerial.printf("*%02X\r\n", (unsigned int)casicChecksum(payload));
}

GpsSample getGpsSample() {
#if USE_FAKE_GPS
  const double seconds = millis() / 1000.0;
#if FAKE_GPS_POINT_TO_POINT
  constexpr double centerLatitude = 34.052235;
  constexpr double centerLongitude = -118.243683;
  const double progress = max(0.0, min(1.0, (seconds - 6.0) / 14.0));
  GpsSample sample;
  sample.valid = true;
  sample.satellites = 12;
  sample.latitude = centerLatitude + 0.00008 * sin(progress * TWO_PI);
  sample.longitude = centerLongitude - 0.0006 + progress * 0.0012;
  sample.speedKmh = progress > 0.0 && progress < 1.0 ? 50.0 : 0.0;
  sample.hdop = 0.80;
  return sample;
#else
  const double angle = fmod(seconds, 12.0) * TWO_PI / 12.0;
  constexpr double centerLatitude = 34.052235;
  constexpr double centerLongitude = -118.243683;
  constexpr double radiusDegrees = 0.00045;
  GpsSample sample;
  sample.valid = true;
  sample.satellites = 12;
  sample.latitude = centerLatitude + radiusDegrees * sin(angle);
  sample.longitude = centerLongitude + radiusDegrees * cos(angle) /
    cos(centerLatitude * DEG_TO_RAD);
  sample.speedKmh = 50.0;
  sample.hdop = 0.80;
  return sample;
#endif
#else
  GpsSample sample;
  sample.valid = gps.location.isValid();
  sample.satellites = gps.satellites.isValid() ? gps.satellites.value() : 0;
  sample.latitude = sample.valid ? gps.location.lat() : 0.0;
  sample.longitude = sample.valid ? gps.location.lng() : 0.0;
  sample.speedKmh = gps.speed.isValid() ? gps.speed.kmph() : 0.0;
  sample.hdop = gps.hdop.isValid() ? gps.hdop.hdop() : 99.99;
  return sample;
#endif
}

void serviceRealGps() {
  while (GnssSerial.available()) {
    const char c = (char)GnssSerial.read();
    ++gnssByteCount;
    lastGnssByteMs = millis();
    captureBleNmeaByte(c);
    if (gps.encode(c) && rmcEpochSeen) {
      rmcEpochSeen = false;
      if (gps.location.isValid() && gps.time.isValid()) {
        // Count and feed every unique PVT epoch (10 Hz after unlock); the
        // timing engine benefits from the finer crossing resolution.
        ++pvtEpochCount;
        serviceHudTimingFix(getGpsSample(), millis());
        // SD logging stays at one row per UTC second (schema is 1 Hz oriented).
        const uint32_t utcDate = gps.date.isValid() ? gps.date.value() : 0;
        const uint32_t utcTime = gps.time.value();
        if (utcDate != lastQueuedUtcDate || utcTime != lastQueuedUtcTime) {
          lastQueuedUtcDate = utcDate;
          lastQueuedUtcTime = utcTime;
          enqueueLogFix(millis());
        }
      }
    }
  }
}

// ---------------- keyboard input ----------------

bool spaceHeld = false;
bool lastSpacePressed = false;
bool spaceLongHandled = false;
uint32_t spacePressedAtMs = 0;

// Quick-glance page backgrounds (LapSight semantics, matching app/HUD):
// green = ahead of the best-lap reference, red = behind, purple = a new best
// lap was just set (motorsport purple), black = no live delta available.
constexpr uint16_t GLANCE_BG_AHEAD = 0x0360;   // dark green
constexpr uint16_t GLANCE_BG_BEHIND = 0x6800;  // dark red
constexpr uint16_t GLANCE_BG_BEST = 0x4810;    // dark purple
constexpr uint16_t GLANCE_BG_STANDBY = HUD_BG; // black

void changePage(int8_t direction) {
  hudPage = (HudPage)((((int8_t)hudPage + direction) % HUD_PAGE_COUNT + HUD_PAGE_COUNT) % HUD_PAGE_COUNT);
  drawFrame();
  queueTone(1400, 80, 70);
  queueTone(1800, 80);
  bleStateSnapshotRequested = true;
  Serial.print("[HUD] Page=");
  Serial.println(hudPage == HUD_PAGE_RACE ? "RACE" :
    (hudPage == HUD_PAGE_GLANCE ? "GLANCE" :
      (hudPage == HUD_PAGE_HISTORY ? "HISTORY" :
        (hudPage == HUD_PAGE_COURSE ? "COURSE" : "DIAGNOSTICS"))));
}

void handleSpaceAction(bool longPress, uint32_t now) {
  if (longPress) {
    if (timingActive) stopHudTiming(now);
    else if (sessionActive) stopSession(now);
    else if (courseLoaded) startHudTiming(now);
    else startSession(now);
  } else {
    if (timingActive) pauseHudTiming(!timingPaused, now);
    else if (sessionActive) {
      Serial.println("[MARKING] Short SPACE has no lap meaning during continuous track capture");
      queueTone(1100, 80);
    } else {
      queueTone(1100, 80);
    }
  }
}

void handleKeyboard(uint32_t now) {
  const auto state = M5Cardputer.Keyboard.keysState();

  static std::vector<char> lastWord;
  if (state.word != lastWord) {
    lastWord = state.word;
    for (auto key : state.word) {
      if (key == 'n') changePage(1);
      else if (key == 'p') changePage(-1);
      else if (key == 'r') { hudPage = HUD_PAGE_RACE; drawFrame(); bleStateSnapshotRequested = true; }
      else if (key == 'h') { hudPage = HUD_PAGE_HISTORY; drawFrame(); bleStateSnapshotRequested = true; }
      else if (key == 'c') { hudPage = HUD_PAGE_COURSE; drawFrame(); bleStateSnapshotRequested = true; }
      else if (key == 'd') { hudPage = HUD_PAGE_DIAGNOSTICS; drawFrame(); bleStateSnapshotRequested = true; }
      else if (key == 'g') { hudPage = HUD_PAGE_GLANCE; drawFrame(); bleStateSnapshotRequested = true; }
      // The Cardputer has no dedicated arrows/ESC: they are FN-layer combos.
      // The printed arrow/esc legends sit on ` , . / ; keys, so treat the
      // bare keys as arrows too (no text entry exists on this device).
      else if (key == ',') changePage(-1);
      else if (key == '/') changePage(1);
      else if (key == ';') {
        if (!timingActive && !sessionActive && courseLoaded) startHudTiming(now);
        else queueTone(1000, 100);
      } else if (key == '.') {
        if (timingActive) stopHudTiming(now);
        else if (sessionActive) stopSession(now);
      } else if (key == '`') {
        if (timingActive) stopHudTiming(now);
        else if (sessionActive) stopSession(now);
        else queueTone(800, 80);
      }
      Serial.printf("[KEY] '%c'\n", key);
    }
  }

  // Dedicated key booleans: act on rising edges only so held keys never repeat.
  static bool lastEsc = false;
  static bool lastEnter = false;
  static bool lastTab = false;
  static bool lastRight = false;
  static bool lastLeft = false;
  static bool lastUp = false;
  static bool lastDown = false;
  if (state.esc && !lastEsc) {
    Serial.println("[KEY] ESC");
    if (timingActive) stopHudTiming(now);
    else if (sessionActive) stopSession(now);
    else queueTone(800, 80);
  }
  if (state.enter && !lastEnter) {
    Serial.println("[KEY] ENTER");
    if (!timingActive && !sessionActive && courseLoaded) startHudTiming(now);
    else queueTone(1000, 100);
  }
  if (state.tab && !lastTab) {
    Serial.println("[KEY] TAB");
    changePage(1);
  }
  if (state.right && !lastRight) changePage(1);
  if (state.left && !lastLeft) changePage(-1);
  if (state.up && !lastUp) {
    Serial.println("[KEY] UP");
    if (!timingActive && !sessionActive && courseLoaded) startHudTiming(now);
  }
  if (state.down && !lastDown) {
    Serial.println("[KEY] DOWN");
    if (timingActive) stopHudTiming(now);
    else if (sessionActive) stopSession(now);
  }
  lastEsc = state.esc;
  lastEnter = state.enter;
  lastTab = state.tab;
  lastRight = state.right;
  lastLeft = state.left;
  lastUp = state.up;
  lastDown = state.down;

  // SPACE: edge-detected press/release with long-press semantics.
  if (state.space && !lastSpacePressed) {
    lastSpacePressed = true;
    spaceHeld = true;
    spaceLongHandled = false;
    spacePressedAtMs = now;
  }
  if (spaceHeld && !spaceLongHandled && now - spacePressedAtMs >= KEY_LONG_PRESS_MS) {
    spaceLongHandled = true;
    Serial.println("[KEY] SPACE long press");
    handleSpaceAction(true, now);
  }
  if (!state.space && lastSpacePressed) {
    lastSpacePressed = false;
    spaceHeld = false;
    if (!spaceLongHandled) {
      Serial.println("[KEY] SPACE short press");
      handleSpaceAction(false, now);
    }
  }
}

// ---------------- UI (240x135 landscape canvas) ----------------

void drawHeader(const char *pageName) {
  display.fillRect(0, 0, SCREEN_W, HEADER_H, HUD_SURFACE);
  display.drawFastHLine(0, HEADER_H - 1, SCREEN_W, HUD_BORDER);
  display.setTextColor(HUD_PRIMARY);
  display.setTextSize(1);
  display.drawString("LAPSIGHT", 4, 5);
  display.setTextColor(HUD_MUTED);
  display.drawString(pageName, 62, 5);
  display.setTextColor(bleConnected ? HUD_READY : HUD_TEXT);
  display.drawRightString(bleConnected ? "LINK" : "ADV", SCREEN_W - 4, 5);
}

void drawFooter() {
  display.fillRect(0, SCREEN_H - FOOTER_H, SCREEN_W, FOOTER_H, HUD_SURFACE);
  display.drawFastHLine(0, SCREEN_H - FOOTER_H - 1, SCREEN_W, HUD_BORDER);
  display.setTextColor(HUD_MUTED);
  display.setTextSize(1);
  display.drawString("SPC=MARK ENT=TIME ESC=STOP R/H/C/D", 4, SCREEN_H - 11);
}

void formatLapTime(uint32_t elapsedMs, char *output, size_t outputSize) {
  const uint32_t minutes = elapsedMs / 60000UL;
  const uint32_t seconds = (elapsedMs / 1000UL) % 60UL;
  const uint32_t tenths = (elapsedMs / 100UL) % 10UL;
  snprintf(output, outputSize, "%lu:%02lu.%lu",
           (unsigned long)minutes, (unsigned long)seconds, (unsigned long)tenths);
}

// Quick-glance page: state word on top, huge live delta below, and nothing
// else. The background color carries the racing semantic (app/HUD language):
// green = ahead of the best lap, red = behind, purple = new best just set,
// black = no live delta (idle / marking / awaiting start). Full-screen fills
// happen only on state/color transitions; value updates repaint one region.
void drawGlancePage(const GpsSample &sample, uint32_t now, bool force) {
  static uint16_t lastBg = UINT16_MAX;
  static char lastState[12] = "";
  static char lastHero[16] = "";
  static uint16_t lastHeroColor = HUD_TEXT;

  uint16_t bg = GLANCE_BG_STANDBY;
  const char *state = "STANDBY";
  if (timingActive) state = timingPaused ? "PAUSED" : "TIMING";
  else if (sessionActive) state = "MARKING";
  else if (courseLoaded) state = "READY";
  if (timingActive && timingLapArmed && timingLiveDeltaValid) {
    if (now < glancePurpleUntilMs) bg = GLANCE_BG_BEST;
    else bg = timingLiveDeltaMs < 0 ? GLANCE_BG_AHEAD : GLANCE_BG_BEHIND;
  }

  if (force || bg != lastBg) {
    lastBg = bg;
    display.fillScreen(bg);
    lastState[0] = lastHero[0] = '\0';
    lastHeroColor = HUD_TEXT;
  }

  if (force || strcmp(state, lastState) != 0) {
    strncpy(lastState, state, sizeof(lastState));
    display.fillRect(0, 0, SCREEN_W, 30, bg);
    display.setTextColor(HUD_TEXT);
    display.setTextSize(3);
    display.drawString(state, 8, 6);
  }

  char hero[16];
  uint16_t heroColor = HUD_TEXT;
  if (timingActive && timingLapArmed && timingLiveDeltaValid) {
    snprintf(hero, sizeof(hero), "%+.2fs", (double)timingLiveDeltaMs / 1000.0);
    heroColor = timingLiveDeltaMs < 0 ? HUD_READY : HUD_ERROR;
  } else if (sessionActive) {
    const uint32_t elapsed = now - sessionStartMs;
    const uint32_t minutes = elapsed / 60000UL;
    const uint32_t seconds = (elapsed / 1000UL) % 60UL;
    if (minutes >= 10) snprintf(hero, sizeof(hero), "%lu:%02lu",
                                (unsigned long)minutes, (unsigned long)seconds);
    else snprintf(hero, sizeof(hero), "%lu:%02lu.%lu",
                  (unsigned long)minutes, (unsigned long)seconds,
                  (unsigned long)((elapsed / 100UL) % 10UL));
    heroColor = HUD_TEXT;
  } else if (timingActive) {
    snprintf(hero, sizeof(hero), "AWAIT");
    heroColor = HUD_MUTED;
  } else {
    snprintf(hero, sizeof(hero), "----");
    heroColor = HUD_MUTED;
  }
  if (force || strcmp(hero, lastHero) != 0 || heroColor != lastHeroColor) {
    strncpy(lastHero, hero, sizeof(lastHero));
    lastHeroColor = heroColor;
    display.fillRect(0, 40, SCREEN_W, 48, bg);
    display.setTextSize(6);
    display.setTextColor(heroColor);
    display.drawString(hero, 8, 40);
  }
}

void drawRacePage(const GpsSample &sample, uint32_t now, bool force) {
  static char lastHeader[16] = "";
  static char lastSpeed[8] = "";
  static char lastState[16] = "";
  static char lastElapsed[12] = "";
  static char lastDetail[48] = "";
  static char lastFooter[28] = "";
  static bool lastBleState = false;
  if (force) {
    lastHeader[0] = lastSpeed[0] = lastState[0] = '\0';
    lastElapsed[0] = lastDetail[0] = lastFooter[0] = '\0';
    lastBleState = !bleConnected;
    drawHeader("RACE");
    drawFooter();
    display.fillRect(108, 40, SCREEN_W - 116, 48, HUD_SURFACE);
    display.drawRoundRect(108, 40, SCREEN_W - 116, 48, 5, HUD_BORDER);
  }

  char line[28];
  snprintf(line, sizeof(line), "%s %luSAT", sample.valid ? "FIX" : "NOFIX",
           (unsigned long)sample.satellites);
  if (force || strcmp(line, lastHeader) != 0) {
    strncpy(lastHeader, line, sizeof(lastHeader));
    display.fillRect(4, 24, 160, 16, HUD_BG);
    display.setTextColor(sample.valid ? HUD_READY : HUD_CAUTION);
    display.setTextSize(2);
    display.drawString(line, 4, 24);
  }
  if (force || lastBleState != bleConnected) {
    lastBleState = bleConnected;
    display.fillRect(168, 24, 72, 16, HUD_BG);
    display.setTextColor(bleConnected ? HUD_READY : HUD_MUTED);
    display.setTextSize(1);
    display.drawRightString(bleConnected ? "BLE LINK" : "BLE ADV", SCREEN_W - 8, 28);
  }

  snprintf(line, sizeof(line), "%.0f", sample.valid ? sample.speedKmh : 0.0);
  if (force || strcmp(line, lastSpeed) != 0) {
    strncpy(lastSpeed, line, sizeof(lastSpeed));
    display.fillRect(0, 40, 104, 44, HUD_BG);
    display.setTextColor(sample.valid ? HUD_TEXT : HUD_MUTED);
    display.setTextSize(4);
    display.drawString(line, 8, 44);
    display.setTextSize(1);
    display.setTextColor(HUD_MUTED);
    display.drawString("km/h", 8, 78);
  }

  const char *state = sessionActive ? "MARKING" :
    (timingActive ? (timingPaused ? "PAUSED" : "TIMING") : "IDLE");
  if (force || strcmp(state, lastState) != 0) {
    strncpy(lastState, state, sizeof(lastState));
    lastElapsed[0] = '\0';
    display.fillRect(114, 42, SCREEN_W - 126, 16, HUD_SURFACE);
    display.setTextSize(2);
    display.setTextColor(timingPaused ? HUD_CAUTION : HUD_PRIMARY);
    display.drawString(state, 114, 42);
  }

  char lapLine[16];
  if (timingActive) {
    const uint32_t timingNow = timingPaused ? timingPausedAtMs : now;
    const uint32_t lapElapsed = timingLapArmed ?
      timingNow - timingLapStartMs - timingLapPausedMs : 0;
    char elapsed[12];
    formatLapTime(lapElapsed, elapsed, sizeof(elapsed));
    if (timingLapArmed) snprintf(lapLine, sizeof(lapLine), "L%s", elapsed);
    else snprintf(lapLine, sizeof(lapLine), "--:--.-");
  } else if (sessionActive) {
    char elapsed[12];
    formatLapTime(now - sessionStartMs, elapsed, sizeof(elapsed));
    snprintf(lapLine, sizeof(lapLine), "%s", elapsed);
  } else {
    snprintf(lapLine, sizeof(lapLine), "--:--.-");
  }
  if (force || strcmp(lapLine, lastElapsed) != 0) {
    strncpy(lastElapsed, lapLine, sizeof(lastElapsed));
    display.fillRect(112, 58, SCREEN_W - 120, 24, HUD_SURFACE);
    display.setTextColor(HUD_TEXT);
    display.setTextSize(2);
    display.drawString(lapLine, 112, 60);
  }

  char detailLine[48];
  if (timingActive) {
    char delta[16];
    if (timingLiveDeltaValid) snprintf(delta, sizeof(delta), "%+ld", (long)timingLiveDeltaMs);
    else strcpy(delta, "N");
    char best[12];
    formatLapTime(bestLapMs, best, sizeof(best));
    snprintf(detailLine, sizeof(detailLine), "L%lu %s D %s B %s",
             (unsigned long)completedLaps, timingLapArmed ? "ARMED" : "AWAIT",
             delta, best);
  } else if (sessionActive) {
    snprintf(detailLine, sizeof(detailLine), "%lu LOOP %lu PT",
             (unsigned long)detectedMarkingLoops, (unsigned long)markingPointCount);
  } else {
    snprintf(detailLine, sizeof(detailLine), "%s",
             courseLoaded ? "COURSE READY" : "NO COURSE");
  }
  if (force || strcmp(detailLine, lastDetail) != 0) {
    strncpy(lastDetail, detailLine, sizeof(lastDetail));
    display.fillRect(4, 92, SCREEN_W - 8, 14, HUD_BG);
    display.setTextColor(timingActive ? HUD_MUTED :
      (sessionActive ? HUD_MUTED : (courseLoaded ? HUD_READY : HUD_CAUTION)));
    display.setTextSize(1);
    display.drawString(detailLine, 4, 92);
  }

  const char *logState = logWriteError ? "LOG ERR" : (logFileOpen ? "REC" : "SD OK");
  snprintf(line, sizeof(line), "GPS %s %s %s", sample.valid ? "OK" : "WAIT",
           logState, bleConnected ? "PHONE" : "SOLO");
  if (force || strcmp(line, lastFooter) != 0) {
    strncpy(lastFooter, line, sizeof(lastFooter));
    display.fillRect(4, 108, SCREEN_W - 8, 12, HUD_BG);
    display.setTextColor(HUD_MUTED);
    display.setTextSize(1);
    display.drawString(line, 4, 108);
  }
}

void drawHistoryPage(bool force) {
  static char lastState[24] = "";
  static char lastLoops[24] = "";
  static char lastDistance[24] = "";
  static char lastPoints[24] = "";
  if (force) {
    lastState[0] = lastLoops[0] = lastDistance[0] = lastPoints[0] = '\0';
    drawHeader("CAPTURE");
    drawFooter();
    display.fillRect(8, 30, SCREEN_W - 16, 26, HUD_SURFACE);
    display.drawRoundRect(8, 30, SCREEN_W - 16, 26, 5, HUD_BORDER);
  }
  const char *state = sessionActive ? "RECORDING" :
    (!markingResultAvailable ? "NO CAPTURE" :
      (markingReferenceReady ? "READY TO SAVE" : "DRIVE MORE"));
  char line[28];
  snprintf(line, sizeof(line), "%s", state);
  if (force || strcmp(line, lastState) != 0) {
    strncpy(lastState, line, sizeof(lastState));
    display.fillRect(14, 34, SCREEN_W - 28, 20, HUD_SURFACE);
    display.setTextColor(sessionActive ? HUD_ERROR :
      (markingReferenceReady ? HUD_READY : HUD_CAUTION));
    display.setTextSize(2);
    display.drawString(line, 14, 34);
  }
  snprintf(line, sizeof(line), "LOOPS   %lu", (unsigned long)detectedMarkingLoops);
  if (force || strcmp(line, lastLoops) != 0) {
    strncpy(lastLoops, line, sizeof(lastLoops));
    display.fillRect(10, 66, SCREEN_W - 20, 14, HUD_BG);
    display.setTextColor(HUD_TEXT);
    display.setTextSize(1);
    display.drawString(line, 10, 66);
  }
  snprintf(line, sizeof(line), "DIST    %.0f m", markingPathDistanceMeters);
  if (force || strcmp(line, lastDistance) != 0) {
    strncpy(lastDistance, line, sizeof(lastDistance));
    display.fillRect(10, 82, SCREEN_W - 20, 14, HUD_BG);
    display.setTextColor(HUD_TEXT);
    display.setTextSize(1);
    display.drawString(line, 10, 82);
  }
  snprintf(line, sizeof(line), "POINTS  %lu", (unsigned long)markingPointCount);
  if (force || strcmp(line, lastPoints) != 0) {
    strncpy(lastPoints, line, sizeof(lastPoints));
    display.fillRect(10, 98, SCREEN_W - 20, 14, HUD_BG);
    display.setTextColor(HUD_TEXT);
    display.setTextSize(1);
    display.drawString(line, 10, 98);
  }
}

void drawCoursePage() {
  // The map is the only heavy draw: redraw on course change (courseDirty is
  // set by any page switch away/toward COURSE and by commit/clear) or on
  // point-count change. drawFrame clears the body first, so an empty
  // re-entry is impossible. Header/footer ride along so the COURSE page
  // never repaints anything on idle 500 ms ticks.
  static uint16_t lastDrawnPoints = UINT16_MAX;
  const bool mapNeeded = courseDirty || lastDrawnPoints != coursePointCount;
  if (!mapNeeded) return;
  lastDrawnPoints = coursePointCount;
  courseDirty = false;
  drawHeader("COURSE");
  drawFooter();
  display.fillRect(0, 24, SCREEN_W, SCREEN_H - 24 - FOOTER_H, HUD_BG);
  char line[28];
  if (!courseLoaded || coursePointCount < 2) {
    display.setTextColor(HUD_CAUTION);
    display.setTextSize(2);
    display.drawString("NO COURSE", 70, 40);
    display.setTextSize(1);
    display.setTextColor(HUD_MUTED);
    display.drawString("SAVE / SELECT IN APP", 66, 66);
    return;
  }
  double minLatitude = coursePoints[0].latitude;
  double maxLatitude = coursePoints[0].latitude;
  double minLongitude = coursePoints[0].longitude;
  double maxLongitude = coursePoints[0].longitude;
  for (uint16_t index = 1; index < coursePointCount; ++index) {
    minLatitude = min(minLatitude, coursePoints[index].latitude);
    maxLatitude = max(maxLatitude, coursePoints[index].latitude);
    minLongitude = min(minLongitude, coursePoints[index].longitude);
    maxLongitude = max(maxLongitude, coursePoints[index].longitude);
  }
  const double latitudeSpan = max(maxLatitude - minLatitude, 0.0000001);
  const double longitudeSpan = max(maxLongitude - minLongitude, 0.0000001);
  const double scale = min(216.0 / longitudeSpan, 68.0 / latitudeSpan);
  const double usedWidth = longitudeSpan * scale;
  const double usedHeight = latitudeSpan * scale;
  const int16_t originX = 12 + (int16_t)((216.0 - usedWidth) / 2.0);
  const int16_t originY = 32 + (int16_t)((68.0 - usedHeight) / 2.0);
  auto projectX = [&](const CoursePoint &point) -> int16_t {
    return originX + (int16_t)((point.longitude - minLongitude) * scale);
  };
  auto projectY = [&](const CoursePoint &point) -> int16_t {
    return originY + (int16_t)((maxLatitude - point.latitude) * scale);
  };
  for (uint16_t index = 1; index < coursePointCount; ++index) {
    display.drawLine(projectX(coursePoints[index - 1]), projectY(coursePoints[index - 1]),
                     projectX(coursePoints[index]), projectY(coursePoints[index]), HUD_PRIMARY);
  }
  if (courseClosed) {
    display.drawLine(projectX(coursePoints[coursePointCount - 1]), projectY(coursePoints[coursePointCount - 1]),
                     projectX(coursePoints[0]), projectY(coursePoints[0]), HUD_PRIMARY);
  }
  display.drawLine(projectX(courseStartFinish[0]), projectY(courseStartFinish[0]),
                   projectX(courseStartFinish[1]), projectY(courseStartFinish[1]), HUD_READY);
  if (courseFinishAvailable) {
    display.drawLine(projectX(courseFinish[0]), projectY(courseFinish[0]),
                     projectX(courseFinish[1]), projectY(courseFinish[1]), HUD_CAUTION);
  }
  for (uint8_t index = 0; index < courseBoundaryCount; ++index) {
    display.drawLine(projectX(courseBoundaries[index][0]), projectY(courseBoundaries[index][0]),
                     projectX(courseBoundaries[index][1]), projectY(courseBoundaries[index][1]), HUD_MUTED);
  }
  display.fillCircle(projectX(coursePoints[0]), projectY(coursePoints[0]), 3, HUD_READY);
  snprintf(line, sizeof(line), "%u POINTS CRC OK", (unsigned int)coursePointCount);
  display.fillRect(8, 104, SCREEN_W - 16, 14, HUD_SURFACE);
  display.setTextColor(HUD_READY);
  display.setTextSize(1);
  display.drawString(line, 14, 106);
}

void drawDiagnosticsPage(const GpsSample &sample, bool force) {
  static char lastLines[6][28] = {{'\0'}, {'\0'}, {'\0'}, {'\0'}, {'\0'}, {'\0'}};
  if (force) {
    for (uint8_t i = 0; i < 6; ++i) lastLines[i][0] = '\0';
    drawHeader("SYS");
    drawFooter();
  }
  const char *values[6];
  char built[6][28];
  snprintf(built[0], sizeof(built[0]), "GPS %s %luSAT BLE %s",
           sample.valid ? "FIX" : "NOFIX", (unsigned long)sample.satellites,
           bleConnected ? "LINK" : "ADV");
  snprintf(built[1], sizeof(built[1]), "IMU %s SD %s", imuOK ? "OK" : "FAIL",
           sdOK ? "OK" : "FAIL");
  snprintf(built[2], sizeof(built[2]), "NMEA %lu CKF %lu", (unsigned long)gnssByteCount,
           (unsigned long)gps.failedChecksum());
  snprintf(built[3], sizeof(built[3]), "HEAP %luK BATT %d%%",
           (unsigned long)(ESP.getFreeHeap() / 1024), (int)M5.Power.getBatteryLevel());
  snprintf(built[4], sizeof(built[4]), "TIMING %s COURSE %s",
           timingActive ? (timingPaused ? "PAUSED" : "ACTIVE") :
           (timingResultAvailable ? "RESULT" : "IDLE"),
           courseLoaded ? "LOADED" : "NONE");
  snprintf(built[5], sizeof(built[5]), "PVT %luHz  MARK %luPT %luLP",
           (unsigned long)pvtRatePerSecond,
           (unsigned long)markingPointCount, (unsigned long)detectedMarkingLoops);
  values[0] = built[0];
  values[1] = built[1];
  values[2] = built[2];
  values[3] = built[3];
  values[4] = built[4];
  values[5] = built[5];
  const uint16_t rowColors[6] = {
    sample.valid ? HUD_READY : HUD_CAUTION,
    (imuOK && sdOK) ? HUD_READY : HUD_ERROR,
    HUD_TEXT, HUD_TEXT, HUD_TEXT, HUD_TEXT
  };
  const int16_t rowY[6] = { 28, 44, 60, 76, 92, 108 };
  for (uint8_t i = 0; i < 6; ++i) {
    if (force || strcmp(values[i], lastLines[i]) != 0) {
      strncpy(lastLines[i], values[i], sizeof(lastLines[i]));
      display.fillRect(8, rowY[i], SCREEN_W - 16, 14, HUD_BG);
      display.setTextColor(rowColors[i]);
      display.setTextSize(1);
      display.drawString(values[i], 8, rowY[i]);
    }
  }
}

void drawFrame() {
  // drawFrame only runs on page changes (keys, BLE page command, course
  // commit/clear), never on idle ticks, so the course map always needs a
  // redraw here. The gating inside drawCoursePage only stops the 500 ms
  // tick from repainting it.
  courseDirty = true;
  // Clear the body so no content from the previous page survives the switch,
  // then repaint the full target page synchronously.
  display.fillRect(0, HEADER_H, SCREEN_W, SCREEN_H - HEADER_H - FOOTER_H, HUD_BG);
  const GpsSample sample = getGpsSample();
  const uint32_t now = millis();
  if (hudPage == HUD_PAGE_RACE) drawRacePage(sample, now, true);
  else if (hudPage == HUD_PAGE_GLANCE) drawGlancePage(sample, now, true);
  else if (hudPage == HUD_PAGE_HISTORY) drawHistoryPage(true);
  else if (hudPage == HUD_PAGE_COURSE) drawCoursePage();
  else drawDiagnosticsPage(sample, true);
}

// Periodic 500 ms refresh: repaint only changed numeric regions (HUD-style),
// never the whole screen, so there is no periodic clear/reflash flicker.
void drawStatus(const GpsSample &sample, uint32_t now) {
  if (hudPage == HUD_PAGE_RACE) drawRacePage(sample, now, false);
  else if (hudPage == HUD_PAGE_GLANCE) drawGlancePage(sample, now, false);
  else if (hudPage == HUD_PAGE_HISTORY) drawHistoryPage(false);
  else if (hudPage == HUD_PAGE_COURSE) drawCoursePage();
  else drawDiagnosticsPage(sample, false);
}

// ---------------- setup / loop ----------------

bool initSd() {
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
    return false;
  }
  const uint8_t cardType = SD.cardType();
  if (cardType == CARD_NONE) {
    Serial.println("[SD] Interface responded but no card detected");
    SD.end();
    return false;
  }
  Serial.printf("[SD] Card type=%u sizeMB=%llu\n", cardType,
                (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));
  File file = SD.open("/bringup.txt", FILE_APPEND);
  if (!file) {
    Serial.println("[SD] Open /bringup.txt failed");
    SD.end();
    return false;
  }
  const size_t written = file.println("LapSight Cardputer companion: SD write OK");
  file.close();
  if (written == 0) {
    Serial.println("[SD] Write returned zero bytes");
    SD.end();
    return false;
  }
  Serial.println("[SD] Write/reopen test OK");
  return true;
}

void printStatus(const GpsSample &sample, uint32_t now) {
  Serial.printf("[STATUS] gps_mode=%s valid=%d sats=%lu hdop=%.2f speed_kmh=%.1f "
                "lat=%.6f lon=%.6f nmea_bytes=%lu checksum_fail=%lu imu=%d sd=%d "
                "pvt_rate=%luHz ble=%d ble_sent=%lu ble_bytes=%lu ble_dropped=%lu "
                "ble_status=%lu session=%d lap=%lu log=%d rows=%lu dropped=%lu "
                "mark_points=%lu mark_loops=%lu mark_ready=%d course=%d timing=%d "
                "heap=%lu\n",
                USE_FAKE_GPS ? "FAKE" : "REAL",
                sample.valid, (unsigned long)sample.satellites, sample.hdop,
                sample.speedKmh, sample.latitude, sample.longitude,
                (unsigned long)gnssByteCount, (unsigned long)gps.failedChecksum(),
                imuOK ? 1 : 0, sdOK ? 1 : 0,
                (unsigned long)pvtRatePerSecond, bleConnected ? 1 : 0,
                (unsigned long)bleNmeaSentences, (unsigned long)bleNmeaBytes,
                (unsigned long)bleNmeaDropped, (unsigned long)bleStatusFrames,
                sessionActive ? 1 : 0, (unsigned long)currentLap,
                logFileOpen ? 1 : 0, (unsigned long)logRows,
                (unsigned long)droppedLogRows, (unsigned long)markingPointCount,
                (unsigned long)detectedMarkingLoops, markingReferenceReady ? 1 : 0,
                courseLoaded ? 1 : 0, timingActive ? 1 : 0,
                (unsigned long)ESP.getFreeHeap());
}

void setup() {
  Serial.begin(115200);
  // USB CDC writes must never block the main loop: with no host reading,
  // a full CDC TX buffer would stall every task (keys, tones, GNSS).
  Serial.setTxTimeoutMs(0);
  delay(300);
  Serial.println("\n===== LapSight Cardputer-Adv companion =====");
  Serial.printf("[CHIP] %s, flash=%lluMB, cores=%u, freq=%uMHz\n",
                ESP.getChipModel(),
                (unsigned long long)(ESP.getFlashChipSize() / (1024ULL * 1024ULL)),
                (unsigned int)ESP.getChipCores(), (unsigned int)ESP.getCpuFreqMHz());

  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  // M5GFX auto-detect configures this panel as 135x240 with rotation 1 as the
  // board default, producing the 240x135 landscape canvas that matches the
  // visible screen orientation. Keep rotation 1; rotation 0 renders 90 deg off.
  M5Cardputer.Display.setRotation(1);
  display.fillScreen(HUD_BG);
  display.setTextDatum(top_left);
  display.setTextColor(HUD_TEXT);
  display.setTextSize(1);
  Serial.printf("[DISPLAY] ST7789V2 %dx%d init OK\n",
                (int)display.width(), (int)display.height());

  sdOK = initSd();
  if (sdOK) {
    Serial.println(loadCourseBundle(COURSE_ACTIVE_PATH) ?
      "[COURSE] Cached bundle init complete" : "[COURSE] No valid cached bundle");
#if USE_FAKE_GPS
    if (!courseLoaded) loadFakeBenchCourse();
#endif
    if (loadTimingResultIndex()) {
      Serial.print("[TIMING LOG] Recovery index loaded session=");
      Serial.print(timingResultSessionId);
      Serial.print(" complete=");
      Serial.print(timingResultComplete ? "YES" : "NO");
      Serial.print(" bytes=");
      Serial.println(timingResultByteCount);
    } else {
      Serial.println("[TIMING LOG] No valid recovery index");
    }
  }

  imuOK = M5.Imu.init();
  Serial.printf("[IMU] BMI270 init %s\n", imuOK ? "OK" : "FAILED (continuing)");
  if (imuOK) {
    float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    M5.Imu.getAccel(&ax, &ay, &az);
    M5.Imu.getGyro(&gx, &gy, &gz);
    Serial.printf("[IMU] accel x=%.2f y=%.2f z=%.2f gyro x=%.1f y=%.1f z=%.1f\n",
                  ax, ay, az, gx, gy, gz);
  }

  speakerOK = M5.Speaker.begin();
  Serial.printf("[AUDIO] ES8311 speaker init %s\n", speakerOK ? "OK" : "FAILED (continuing)");
  if (speakerOK) {
    M5.Speaker.tone(880, 100);
    Serial.println("[AUDIO] Tone 880 Hz / 100 ms played");
  }

  initMarkingPointBuffer();
  initBleBridge();

#if USE_FAKE_GPS
  Serial.println("[GNSS] Fake GPS provider selected");
#else
  GnssSerial.setRxBufferSize(GPS_RX_BUFFER_BYTES);
  GnssSerial.begin(GNSS_BAUD, SERIAL_8N1, GNSS_RX, GNSS_TX);
  Serial.println("[GNSS] Real ATGM336H provider: RX=G15 TX=G13 115200 8N1, RX buffer=4096");
  // ATGM336H-6N datasheet: default 1 Hz, max 10 Hz. Unlock 10 Hz, trim the
  // NMEA output to GGA/GSA/RMC so the 115200 link stays well under capacity,
  // then persist to the module flash (CASIC protocol spec: PCAS02/PCAS03/PCAS00).
  delay(500);
  sendCasicConfig("PCAS02,100");                 // 100 ms fix interval = 10 Hz
  sendCasicConfig("PCAS03,1,0,1,0,1,0,0,0,0,0,0,0,0,0");  // GGA/GSA/RMC only
  sendCasicConfig("PCAS00");                     // persist to flash
  Serial.println("[GNSS] Configured 10 Hz + trimmed sentences (GGA/GSA/RMC), persisted to flash");
#endif

  drawFrame();
  Serial.println("[KEYS] SPACE=mark (hold=start/stop timing or marking; short=pause/resume)");
  Serial.println("[KEYS] ENTER=start timing w/ course; ESC=stop session; UP/DOWN=start/stop;");
  Serial.println("[KEYS] TAB/RIGHT/N=next page; LEFT/P=prev; R/H/C/D=direct page");
  Serial.println("===== Running =====");
}

void loop() {
#if !USE_FAKE_GPS
  serviceRealGps();
#endif

  const uint32_t now = millis();
  static uint32_t lastMotionMs = 0;
  static uint32_t lastDrawMs = 0;
  static uint32_t lastStatusMs = 0;
#if USE_FAKE_GPS
  static uint32_t lastFakeLogMs = 0;
  static uint32_t lastFakeTimingMs = 0;
#endif

  M5Cardputer.update();
  handleKeyboard(now);
  serviceTone(now);
  serviceHudRemote(now);
#if USE_FAKE_GPS && FAKE_GPS_AUTO_TIMING
  static bool fakeTimingStarted = false;
  static uint32_t fakeTimingStartedAtMs = 0;
  static bool fakeTimingStopped = false;
  if (!fakeTimingStarted && courseLoaded && now >= 5000) {
    fakeTimingStarted = true;
    fakeTimingStartedAtMs = now;
    startHudTiming(now);
  }
  if (fakeTimingStarted && !fakeTimingStopped && timingActive &&
      now - fakeTimingStartedAtMs >= FAKE_GPS_AUTO_SESSION_MS) {
    fakeTimingStopped = true;
    stopHudTiming(now);
  }
#endif
  serviceBleBridge(now);

  if (now - lastMotionMs >= 20) {
    lastMotionMs = now;
    if (imuOK) {
      float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
      M5.Imu.getAccel(&ax, &ay, &az);
      M5.Imu.getGyro(&gx, &gy, &gz);
      motion.valid = true;
      motion.ax = ax;
      motion.ay = ay;
      motion.az = az;
      motion.gx = gx;
      motion.gy = gy;
      motion.gz = gz;
    }
  }

#if USE_FAKE_GPS
  if (sessionActive && now - lastFakeLogMs >= 100) {
    lastFakeLogMs = now;
    enqueueLogFix(now);
  }
  if (timingActive && now - lastFakeTimingMs >= 100) {
    lastFakeTimingMs = now;
    serviceHudTimingFix(getGpsSample(), now);
  }
#endif

  serviceLogger(now);
  serviceTimingLog(now);
  updateMarkingReadiness(now);

  if (now - lastDrawMs >= 500) {
    lastDrawMs = now;
    drawStatus(getGpsSample(), now);
  }

  if (now - lastStatusMs >= 1000) {
    lastStatusMs = now;
    pvtRatePerSecond = pvtEpochCount;
    pvtEpochCount = 0;
    printStatus(getGpsSample(), now);
#if !USE_FAKE_GPS
    if (gnssByteCount == 0 && now > 5000) {
      Serial.println("[GNSS] No bytes: check Cap seated and antenna exposure");
    }
#endif
  }
}
