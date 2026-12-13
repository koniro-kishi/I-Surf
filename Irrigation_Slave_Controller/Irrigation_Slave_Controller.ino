#include <WiFi.h>
#include <esp_now.h>
#include <esp_mac.h>
#include <esp_wifi.h>
#include <string.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <vector>
#include <algorithm>
#include <esp_timer.h>
#include <time.h>
#include <stdarg.h>
#include <OneWire.h>
#include <DallasTemperature.h>

/* === DEFINITIONS === */

#define DEFAULT_SLAVE_CHANNEL 1
#define SLAVE_TYPE "Irrigation"

// Intervals of function/usecase call
#define DEBUG_INT 10000      // 10 secs
#define SEARCH_INT 1000      // ms; dwell time per channel while searching master
#define REQ_INT 15000        // ms; 3x master POLL_INTERVAL (5000)
#define NEW_INT 2000         // ms; interval of reading all sensors (newSlaveState)
#define SENSOR_DEBUG   // enable raw/state sensor lines on each NEW_INT (for calibration)
// #define LOG_DEBUG      // enable raw ESP-NOW packets, JSON payloads, and each search channel

// pins
#define pin_WaterPump 26
#define pin_FertPump 27
#define pin_WaterUS_Echo 18
#define pin_WaterUS_Trig 5
#define pin_FertUS_Echo 4
#define pin_FertUS_Trig 19
#define pin_FertTemp 23
#define pin_FertPH 39
#define pin_FertTDS 34
#define pin_SoilMoist 33
#define pin_SoilPH 32

// Relay module polarity: this 2-channel module is ACTIVE-LOW (relay energizes when the pin is LOW)
#define RELAY_ACTIVE_LOW  true
#define RELAY_ON_LEVEL    (RELAY_ACTIVE_LOW ? LOW : HIGH)
#define RELAY_OFF_LEVEL   (RELAY_ACTIVE_LOW ? HIGH : LOW)

// Environment constantas
#define SCOUNT 30            // TDS sample points (median filter)
#define SOUND_SPEED 0.034    // cm/us
#define reservoirDepth 60    // cm, sensor to reservoir bottom (dummy)
#define TEMP_MIN        0.0f   // C; outside these constraint is invalid
#define TEMP_MAX        60.0f
#define TEMP_RESOLUTION 10     // bit; ~190 ms, 0.25 C
#define TDS_TEMP_DEFAULT 25.0

// ESP-NOW
#define READING_PACKET_MAX  250   // batas payload ESP-NOW
#define READING_HEADER_SIZE 24    // srcAddr(6)+msgType(1)+slaveID(1)+slaveType(16)
#define REPORT_BUFFER_SIZE  (READING_PACKET_MAX - READING_HEADER_SIZE)  // 226

// Schedule (NVS)
#define NVS_SCHEDULE_NAMESPACE "saved_schedules"   // 15 karakter = batas NVS
#define SECONDS_PER_DAY        86400UL
#define FERT_CYCLE_DAYS          4        // Pump selection by day: day % FERT_CYCLE_DAYS == 0 -> fertigation, otherwise water (1 fert + 3 water)         
static_assert(sizeof(NVS_SCHEDULE_NAMESPACE) - 1 <= 15, "NVS namespace max 15 chars");

// Time sync
#define TIME_RESYNC_THRESHOLD_MS 2000     // epoch baru diterapkan hanya jika selisih >= ini
#define MIN_VALID_EPOCH          1700000000UL   // samakan dengan master
#define WIB_OFFSET_S             25200L   // UTC+7, tanpa DST
#define HM(h, m) ((uint32_t)(h) * 3600UL + (uint32_t)(m) * 60UL)


/* === MESSAGE TYPES ==== */

#define MSG_SEARCH_MASTER   0
#define MSG_MASTER_CONFIRM  1
#define MSG_MASTER_REQUEST  2
#define MSG_SLAVE_READING   3
#define MSG_MASTER_COMMAND      4
#define MSG_SLAVE_COMMAND_ACK   5
#define MSG_SLAVE_COMMAND_STAT  6

#define COMMAND_BUFFER_SIZE     64

// cmdType
#define CMD_TIMED_INSTANT   1
#define CMD_INSTANT_CHANGE  2
#define CMD_DEACTIVATION    3
// cmdStatus (dipakai di slave_command_stat)
#define CMD_ST_DONE         3
#define CMD_ST_FAILED       4

// Commands
#define ON_LIMIT_IRR_MS      60000UL    // TEST value; production 120000UL; 2 min
#define OFF_TIME_IRR_MS      60000UL    // TEST value; production 1800000UL; 30 min
#define CMD_DEDUP_N          8
#define CMD_DEDUP_WINDOW_MS  30000UL     // same cmdID within this window = retry, not a new command
#define CMD_QUEUE_DEPTH      4
#define STAT_REPEAT          3           // stat is sent blindly this many times
#define STAT_GAP_MS          500
#define STAT_JOBS            4

// Config push (master -> slave)
#define MSG_MASTER_CONFIG       7
#define MSG_SLAVE_CONFIG_ACK    8
#define MSG_SLAVE_CONFIG_STAT   9
#define CONFIG_BUFFER_SIZE      200
#define CFG_QUEUE_DEPTH         2

// Schedule storage marker (NVS). 'cnt' is written LAST; a mismatch means the list is damaged.
#define NVS_META_NAMESPACE      "sched_meta"
#define SCHED_CNT_WRITING       0xFFFFFFFFUL
#define MAX_SCHEDULES           8
#define MSG_SLAVE_CONFIG_SYNC   10
#define MSG_MASTER_SYNC_REPLY   11

// slave_config_sync.state
#define SYNC_ST_OK        0
#define SYNC_ST_FRESH     1
#define SYNC_ST_CORRUPT   2
// master_sync_reply.verdict
#define SYNC_V_ACCEPTED   0
#define SYNC_V_NO_DATA    1

#define SYNC_INT_MS             20000UL   // report again if the master has not answered

// Logger: one line "<time> [TAG   ] message". Prototypes allow use anywhere in the sketch.
void slog(const char *tag, const char *fmt, ...)  __attribute__((format(printf, 2, 3)));
void slogw(const char *tag, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

#ifdef LOG_DEBUG
  #define slogd(tag, ...) slog(tag, __VA_ARGS__)
#else
  #define slogd(tag, ...) ((void)0)
#endif

/* === STRUCTS === */

// 0. Slave searching for a master
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];     
  uint8_t msgType;
  char slaveType[16];            
} search_master;

// 1. Master confirming slave is searching for master
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];     
  uint8_t msgType;
  uint8_t slaveID;
  uint8_t channel;                
} master_confirm;

// 2. Master requesting slave for reading reports
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];  
  uint8_t msgType;
  uint8_t dstAddr[6];
  uint8_t slaveID;
  char slaveType[16];
  uint32_t reqTime;          // master millis() when polling
  float   airTemp;           // misting air temperature relayed by master (C)
  uint8_t airTempValid;      // 1 = airTemp usable
  uint32_t epoch;            // UTC epoch (second) from NTP; 0 = master time is invalid
} master_request;
static_assert(sizeof(master_request) == 43, "master_request size mismatch");

// 3. Slave reading report
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];
  uint8_t msgType;
  uint8_t slaveID;
  char slaveType[16];
  char reportBuffer[REPORT_BUFFER_SIZE];   // serialized JSON, null-terminated
} slave_reading;

static_assert(offsetof(slave_reading, reportBuffer) == READING_HEADER_SIZE, "header size mismatch");
static_assert(sizeof(slave_reading) == READING_PACKET_MAX, "slave_reading must be 250 bytes");

// 4. Master sends a command to a slave
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];
  uint8_t msgType;
  uint8_t dstAddr[6];
  uint8_t slaveID;
  uint8_t cmdID;
  uint8_t cmdType;
  char commandBuffer[COMMAND_BUFFER_SIZE];   // serialized JSON, null-terminated
} master_command;
static_assert(sizeof(master_command) == 16 + COMMAND_BUFFER_SIZE, "master_command size mismatch");

// 5. Slave confirms it received a command (commandBuffer empty)
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];
  uint8_t msgType;
  uint8_t cmdID;
  uint8_t cmdType;
  char commandBuffer[COMMAND_BUFFER_SIZE];
} slave_command_ack;
static_assert(sizeof(slave_command_ack) == 9 + COMMAND_BUFFER_SIZE, "slave_command_ack size mismatch");

// 6. Slave reports the outcome (commandBuffer: {} or {"reason":"rejected"|"interrupted"})
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];
  uint8_t msgType;
  uint8_t cmdID;
  uint8_t cmdType;
  char commandBuffer[COMMAND_BUFFER_SIZE];
  uint8_t cmdStatus;                         // CMD_ST_DONE or CMD_ST_FAILED
} slave_command_stat;
static_assert(sizeof(slave_command_stat) == 10 + COMMAND_BUFFER_SIZE, "slave_command_stat size mismatch");

// 7. Master sends a configuration snapshot to a slave
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];
  uint8_t msgType;
  uint8_t dstAddr[6];
  uint8_t slaveID;
  uint8_t cfgID;
  char configBuffer[CONFIG_BUFFER_SIZE];   // serialized JSON, null-terminated
} master_config;
static_assert(sizeof(master_config) == 15 + CONFIG_BUFFER_SIZE, "master_config size mismatch");

// 8. Slave confirms it received a configuration
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];
  uint8_t msgType;
  uint8_t cfgID;
} slave_config_ack;
static_assert(sizeof(slave_config_ack) == 8, "slave_config_ack size mismatch");

// 9. Slave reports the outcome
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];
  uint8_t msgType;
  uint8_t cfgID;
  uint8_t cfgStatus;                       // CMD_ST_DONE or CMD_ST_FAILED (rejected)
} slave_config_stat;
static_assert(sizeof(slave_config_stat) == 9, "slave_config_stat size mismatch");

// 10. Slave reports its configuration state after registering (repeated until the master answers)
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];
  uint8_t msgType;
  uint8_t slaveID;
  uint8_t state;                           // SYNC_ST_*
  char configBuffer[CONFIG_BUFFER_SIZE];   // configuration JSON; empty when CORRUPT
} slave_config_sync;
static_assert(sizeof(slave_config_sync) == 9 + CONFIG_BUFFER_SIZE, "slave_config_sync size mismatch");

// 11. Master answers a sync report (a recovery is a normal master_config push instead)
typedef struct __attribute__((packed)) {
  uint8_t srcAddr[6];
  uint8_t msgType;
  uint8_t dstAddr[6];
  uint8_t slaveID;
  uint8_t verdict;                         // SYNC_V_*
} master_sync_reply;
static_assert(sizeof(master_sync_reply) == 15, "master_sync_reply size mismatch");

// command accepted by the receive callback, executed in loop()
struct PendingCmd {
  uint8_t cmdID;
  uint8_t cmdType;
  char    buffer[COMMAND_BUFFER_SIZE];
};

// configuration accepted by the receive callback, applied in loop()
struct PendingCfg {
  uint8_t cfgID;
  char    buffer[CONFIG_BUFFER_SIZE];
};

// outcome report that is still being (re)sent to the master
struct StatJob {
  bool          used;
  bool          isConfig;      // true = slave_config_stat, false = slave_command_stat
  uint8_t       cmdID, cmdType, status;   // cmdID doubles as cfgID when isConfig
  char          reason[16];
  uint8_t       left;
  unsigned long nextMs;
};

enum class Reservoir : uint8_t { WATER, FERT };
enum class SchedState : uint8_t { OK, FRESH, CORRUPT };

typedef struct {
  float waterLevel;        // 0-1
  float fertLevel;         // 0-1
  float fertTemp;          // C, NAN if the sensor failed
  float soilMoist;         // 0-1
  float soilPH;
  float fertPH;
  float fertTDS;           // ppm
  bool  isPumpOn;          // true if either pump relay is HIGH
  const char *useReservoir = "WATER";   // "WATER" or "FERT"; points to a string literal, safe to copy
} SlaveState;

// Daily schedule. time in sec in day, 0..86400.
typedef struct {
  uint32_t start;   // start time
  uint32_t stop;    // stop time (= start + duration), start < stop <= 86400
} schedule;

// Default schedules, same shape as every other schedule: start and stop in sec-in-day
const schedule defaultSchedules[] = {
  {HM(8, 0),  HM(8, 2)},
  {HM(12, 0), HM(12, 2)},
  {HM(16, 0), HM(16, 2)}
};

const char *reservoirName(Reservoir r) { return r == Reservoir::FERT ? "FERT" : "WATER"; }

std::vector<schedule> schedules;   // sorted ascending on start

/* === GLOBAL VARIABLES === */

uint8_t master_mac[6] = {0};
uint8_t slaveID = 0;

// ESP-NOW
volatile bool master_found = false;     // safely used in the background
volatile bool received_confirm = false;
uint8_t current_scan_channel;
volatile uint8_t active_channel;
unsigned long lastSearchStep = 0;
bool searchStepPending = false;         // true -> next searchMasterStep() runs immediately

bool master_peer_added = false;
volatile unsigned long lastRequestTime = 0;

// Commands
QueueHandle_t cmdQueue = NULL;
QueueHandle_t cfgQueue = NULL;
SchedState    schedState = SchedState::OK;   // CORRUPT = stored list damaged; RAM holds defaults or the last good list
volatile uint8_t syncVerdictPending = 0xFF;   // 0xFF = none; set by the callback, consumed in loop()
bool          syncDone = false;               // true: the master has the same configuration as this slave
unsigned long lastSyncMs = 0;
StatJob statJobs[STAT_JOBS];
bool          isExecutingInstant = false;   // pump on because of a timed_instant command
uint8_t       instantCmdID = 0;
bool          holdOn = false;               // deactivation hold (millis based, lost on reboot)
unsigned long holdUntilMs = 0;

// Sensor instance
OneWire oneWire(pin_FertTemp);
DallasTemperature tempSensor(&oneWire);

// Calibration constants.
// All are PLACEHOLDERS until calibrated (see checklist).
const int   AirValue     = 3500;  // raw ADC (0-4095) in dry air
const int   WaterValue   = 1300;  // raw ADC in water/saturated soil
const float fertPH_V7    = 2.50f; // volt at pH 7 (PH-4502C)
const float fertPH_Slope = 0.18f; // volt per pH unit (V at pH4 minus V at pH7, divided by 3)
const float soilPH_V7    = 2.50f; // PLACEHOLDER, sensor output unknown
const float soilPH_Slope = 0.18f; // PLACEHOLDER
const float tdsK         = 1.0f;  // TDS correction factor (standard solution / reading)
const float default_temp = 25.0f; // default value used if temp sensor faild

const uint16_t tdsGapMs = 40;                 // delay between TDS samples
const unsigned long echoTimeoutUs = 30000;

// Sensor data
// SlaveState slaveState = {0.9f, 0.5f, 0.1f, 0.6f, 0.2f, true, false, true};  // dummy
SlaveState slaveState = {};
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
float tdsTempC;
Reservoir todayReservoir = Reservoir::WATER;   // reservoir chosen for today; written only from loop()

// Dipanggil dari loop() oleh kode pembacaan sensor nanti (belum dipanggil: data dummy)
void updateSlaveState(const SlaveState &s) {
  portENTER_CRITICAL(&stateMux);
  slaveState = s;
  portEXIT_CRITICAL(&stateMux);
}



/* === SENSOR READING === */

float round2(float x) { return roundf(x * 100.0f) / 100.0f; }

// median filter
int getMedianNum(int bArray[], int iFilterLen) {
  int bTab[SCOUNT];
  for (int i = 0; i < iFilterLen; i++) bTab[i] = bArray[i];
  for (int j = 0; j < iFilterLen - 1; j++) {
    for (int i = 0; i < iFilterLen - j - 1; i++) {
      if (bTab[i] > bTab[i + 1]) {
        int t = bTab[i]; bTab[i] = bTab[i + 1]; bTab[i + 1] = t;
      }
    }
  }
  if (iFilterLen & 1) return bTab[(iFilterLen - 1) / 2];
  return (bTab[iFilterLen / 2] + bTab[iFilterLen / 2 - 1]) / 2;
}

// Read a pin 'count' times (gapMs apart), return the median in millivolts
int readMedianMilliVolts(uint8_t pin, int count, uint16_t gapMs) {
  int buf[SCOUNT];
  if (count > SCOUNT) count = SCOUNT;
  if (count < 1) count = 1;
  for (int i = 0; i < count; i++) {
    buf[i] = analogReadMilliVolts(pin);
    if (gapMs > 0 && i < count - 1) delay(gapMs);
  }
  return getMedianNum(buf, count);
}

float phFromMilliVolts(int mV, float v7, float slope) {
  float ph = 7.0f + (v7 - mV / 1000.0f) / slope;
  return constrain(ph, 0.0f, 14.0f);
}

// Returns distance in cm, or -1 when no echo arrived
float readDistanceCm(uint8_t trigPin, uint8_t echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  unsigned long duration = pulseIn(echoPin, HIGH, echoTimeoutUs);
  if (duration == 0) return -1.0f;
  return duration * SOUND_SPEED / 2.0f;
}

// distance (sensor above the water) -> level 0-1; no echo -> 0
float distanceToLevel(float distCm) {
  if (distCm < 0) return 0.0f;
  return constrain(1.0f - distCm / (float)reservoirDepth, 0.0f, 1.0f);
}

// TDS (ppm); returns the median millivolts through medianMv for debugging
float readTDS(int &medianMv, float temp) {
  medianMv = readMedianMilliVolts(pin_FertTDS, SCOUNT, tdsGapMs);
  float voltage = medianMv / 1000.0f;
  float compensationCoefficient = 1.0f + 0.02f * (temp - 25.0f);
  float v = voltage / compensationCoefficient;
  float tds = (133.42f * v * v * v - 255.86f * v * v + 857.39f * v) * 0.5f;
  return tds * tdsK;
}

void relayWrite(uint8_t pin, bool on) { digitalWrite(pin, on ? RELAY_ON_LEVEL : RELAY_OFF_LEVEL); }
bool relayIsOn(uint8_t pin) { return digitalRead(pin) == RELAY_ON_LEVEL; }

// Read all sensors once and return the new state.
// Order: pH first, TDS last (keeps the two probes apart in time).
SlaveState newSlaveState() {
  SlaveState s = {};

  // 1. pH (single read)
  int fertPH_mV = readMedianMilliVolts(pin_FertPH, 1, 0);
  int soilPH_mV = readMedianMilliVolts(pin_SoilPH, 1, 0);
  s.fertPH = round2(phFromMilliVolts(fertPH_mV, fertPH_V7, fertPH_Slope));
  s.soilPH = round2(phFromMilliVolts(soilPH_mV, soilPH_V7, soilPH_Slope));

    // 2. Water temperature. Report NAN jika gagal; TDS use default_temp
  tempSensor.requestTemperatures();
  float readTemp = tempSensor.getTempCByIndex(0);
  bool tempOk = (readTemp != DEVICE_DISCONNECTED_C) && (readTemp != 85.0f) &&
                readTemp >= TEMP_MIN && readTemp <= TEMP_MAX;
  s.fertTemp = tempOk ? round2(readTemp) : NAN;
  tdsTempC = tempOk ? readTemp : default_temp;

  // 2. ultrasonic -> level
  float waterDist = readDistanceCm(pin_WaterUS_Trig, pin_WaterUS_Echo);
  float fertDist  = readDistanceCm(pin_FertUS_Trig, pin_FertUS_Echo);
  s.waterLevel = round2(distanceToLevel(waterDist));
  s.fertLevel  = round2(distanceToLevel(fertDist));

  // 3. soil moisture (raw ADC, calibrated by AirValue/WaterValue)
  int soilRaw = analogRead(pin_SoilMoist);
  s.soilMoist = round2(constrain((float)(AirValue - soilRaw) / (float)(AirValue - WaterValue), 0.0f, 1.0f));

  // 4. pump state (relays active-LOW)
  s.isPumpOn = relayIsOn(pin_WaterPump) || relayIsOn(pin_FertPump);
  s.useReservoir = reservoirName(todayReservoir);

  // 5. TDS last (SCOUNT samples, blocks ~1.2 s)
  int tds_mV = 0;
  s.fertTDS = round2(readTDS(tds_mV, tdsTempC));

#ifdef SENSOR_DEBUG
    slog("SENSOR", "raw fertPH %dmV soilPH %dmV water %.1fcm fert %.1fcm soil %d temp %.1fC tds %dmV",
      fertPH_mV, soilPH_mV, waterDist, fertDist, soilRaw, tdsTempC, tds_mV);
    slog("SENSOR", "state wLvl %.2f fLvl %.2f moist %.2f soilPH %.2f fertPH %.2f TDS %.2f pump %d res %s",
      s.waterLevel, s.fertLevel, s.soilMoist, s.soilPH, s.fertPH, s.fertTDS,
      s.isPumpOn, s.useReservoir);
#endif

  return s;
}

// Pins and safe relay state. Called first in setup().
void initSensorsAndRelays() {
  relayWrite(pin_WaterPump, false);
  relayWrite(pin_FertPump, false);
  pinMode(pin_WaterPump, OUTPUT);
  pinMode(pin_FertPump, OUTPUT);
  relayWrite(pin_WaterPump, false);
  relayWrite(pin_FertPump, false);

  pinMode(pin_WaterUS_Trig, OUTPUT);
  pinMode(pin_WaterUS_Echo, INPUT);
  pinMode(pin_FertUS_Trig, OUTPUT);
  pinMode(pin_FertUS_Echo, INPUT);

  pinMode(pin_FertPH, INPUT);
  pinMode(pin_SoilPH, INPUT);
  pinMode(pin_FertTDS, INPUT);
  pinMode(pin_SoilMoist, INPUT);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  tempSensor.begin();
  tempSensor.setResolution(TEMP_RESOLUTION);
}



/* === UTILITY FUNCTIONS === */

void macToStr(const uint8_t *mac, char *buf) {
  snprintf(buf, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

// Add master as a peer and storing its information
bool addMasterPeer(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) return true;
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, mac, 6);
  peerInfo.channel = 0;
  peerInfo.ifidx = WIFI_IF_STA;
  peerInfo.encrypt = false;

  esp_err_t result = esp_now_add_peer(&peerInfo);
  if (result != ESP_OK) {
    slogw("MASTER", "failed to add peer: %s", esp_err_to_name(result));
    return false;
  }
  return true;
}

// Send unicast message to master
bool sendToMaster(const uint8_t *data, size_t length) {
  if (!master_found) {
    slogw("MASTER", "cannot send: master not found");
    return false;
  }
  esp_err_t result = esp_now_send(master_mac, data, length);
  if (result != ESP_OK) slogw("MASTER", "send failed: %s", esp_err_to_name(result));
  return result == ESP_OK;
}

// Prepare a new search. Does not block and does not send anything.
void startSearch() {
  // drop stale master peer (master may have rebooted on another channel)
  if (esp_now_is_peer_exist(master_mac)) esp_now_del_peer(master_mac);
  memset(master_mac, 0, 6);
  
  tdsTempC = TDS_TEMP_DEFAULT;   // no master -> no misting temperature

  // start from the last known channel when re-searching
  current_scan_channel = (active_channel != 0) ? active_channel : DEFAULT_SLAVE_CHANNEL;
  slog("SEARCH", "looking for master, starting at ch %d", current_scan_channel);
  searchStepPending = true;   // first broadcast runs on the next step
}

// One non-blocking step: broadcast on the current channel, wait SEARCH_INT, then hop.
void searchMasterStep() {
  static const uint8_t broadcastAddress[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

  if (master_found) return;

  if (!searchStepPending) {
    if (millis() - lastSearchStep < SEARCH_INT) return;
    current_scan_channel = (current_scan_channel % 13) + 1;
    if (current_scan_channel == 1) slog("SEARCH", "wrapped to ch 1, still searching");
  }
  searchStepPending = false;
  lastSearchStep = millis();

  search_master searchMessage = {};
  WiFi.macAddress(searchMessage.srcAddr);
  searchMessage.msgType = MSG_SEARCH_MASTER;
  strncpy(searchMessage.slaveType, SLAVE_TYPE, sizeof(searchMessage.slaveType) - 1);

  WiFi.setChannel(current_scan_channel);
  slogd("SEARCH", "broadcast on ch %d", current_scan_channel);
  if (current_scan_channel == 1) slog("SEARCH", "sweep complete, still searching");

  esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *)&searchMessage, sizeof(searchMessage));
  if (result != ESP_OK) slogw("SEARCH", "broadcast failed: %s", esp_err_to_name(result));
}



/* === TIME === */

// Written from ESP-NOW callback (WiFi task), read from loop(): must be protected by mux
portMUX_TYPE timeMux = portMUX_INITIALIZER_UNLOCKED;
int64_t timeOffsetMs = 0;     // epoch_UTC_ms - uptime_ms
bool    timeSynced   = false;

int64_t uptimeMs() { return esp_timer_get_time() / 1000; }

// epoch = UTC from master, rxMs = uptimeMs() when packet is received
void syncTime(uint32_t epoch, int64_t rxMs) {
  if (epoch < MIN_VALID_EPOCH) return;   // master time is invalid

  int64_t newOffset = (int64_t)epoch * 1000 - rxMs;
  bool applied, first;
  int64_t diff;

  portENTER_CRITICAL(&timeMux);
  first = !timeSynced;
  diff = newOffset - timeOffsetMs;
  applied = first || diff >= TIME_RESYNC_THRESHOLD_MS || diff <= -TIME_RESYNC_THRESHOLD_MS;
  if (applied) {
    timeOffsetMs = newOffset;
    timeSynced = true;
  }
  portEXIT_CRITICAL(&timeMux);

  if (applied) {
    if (first) slog("TIME", "first sync from master");
    else slog("TIME", "resync step %lld ms", (long long)diff);
  }
}

// Local WIB epoch (second), -1 if not synced
int64_t getLocalEpoch() {
  portENTER_CRITICAL(&timeMux);
  bool ok = timeSynced;
  int64_t off = timeOffsetMs;
  portEXIT_CRITICAL(&timeMux);
  if (!ok) return -1;
  return (uptimeMs() + off) / 1000 + WIB_OFFSET_S;
}

// sec-in-day WIB (0..86399), -1 if not synced
int32_t getLocalSecondOfDay() {
  int64_t t = getLocalEpoch();
  return t < 0 ? -1 : (int32_t)(t % (int64_t)SECONDS_PER_DAY);
}

// Local day number WIB, -1 if not synced
int32_t getLocalDayNumber() {
  int64_t t = getLocalEpoch();
  return t < 0 ? -1 : (int32_t)(t / (int64_t)SECONDS_PER_DAY);
}



/* === LOGGING === */

void logPrefix(char *buf, size_t len) {
  int64_t t = getLocalEpoch();
  if (t >= 0) {
    uint32_t s = (uint32_t)(t % (int64_t)SECONDS_PER_DAY);
    snprintf(buf, len, "%02lu:%02lu:%02lu",
             (unsigned long)(s / 3600), (unsigned long)((s / 60) % 60), (unsigned long)(s % 60));
  } else {
    snprintf(buf, len, "+%.1fs", (double)uptimeMs() / 1000.0);
  }
}

static void vlog(const char *tag, const char *mark, const char *fmt, va_list ap) {
  char pre[16];
  char msg[200];
  logPrefix(pre, sizeof(pre));
  vsnprintf(msg, sizeof(msg), fmt, ap);
  Serial.printf("%s [%-6s] %s%s\n", pre, tag, mark, msg);
}

void slog(const char *tag, const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vlog(tag, "", fmt, ap);
  va_end(ap);
}

void slogw(const char *tag, const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vlog(tag, "WARN: ", fmt, ap);
  va_end(ap);
}


/* === SCHEDULE === */

// "HH:MM" -> sec-in-day. false if format/range is incorrect.
bool parseScheduleKey(const char *key, uint32_t &startSec) {
  if (strlen(key) != 5 || key[2] != ':' ||
      !isdigit((unsigned char)key[0]) || !isdigit((unsigned char)key[1]) ||
      !isdigit((unsigned char)key[3]) || !isdigit((unsigned char)key[4])) return false;
  int h = (key[0] - '0') * 10 + (key[1] - '0');
  int m = (key[3] - '0') * 10 + (key[4] - '0');
  if (h > 23 || m > 59) return false;
  startSec = (uint32_t)h * 3600UL + (uint32_t)m * 60UL;
  return true;
}

void formatSecondOfDay(uint32_t sec, char *buf, size_t len) {
  snprintf(buf, len, "%02lu:%02lu:%02lu",
           (unsigned long)(sec / 3600), (unsigned long)((sec / 60) % 60), (unsigned long)(sec % 60));
}

// Read all NVS entry to 'out' (unsorted). Invalid entry is skipped and logged.
// Return: number of raw entry in NVS (including the invalid(s) one); 0 = empty namespace.
size_t readScheduleEntries(std::vector<schedule> &out) {
  out.clear();

  Preferences prefs;
  if (!prefs.begin(NVS_SCHEDULE_NAMESPACE, false)) {
    slogw("SCHED", "failed to open NVS namespace");
    return 0;
  }

  size_t entries = 0;
  nvs_iterator_t it = NULL;
  esp_err_t err = nvs_entry_find(NVS_DEFAULT_PART_NAME, NVS_SCHEDULE_NAMESPACE, NVS_TYPE_U32, &it);

  while (err == ESP_OK && it != NULL) {
    nvs_entry_info_t info;
    nvs_entry_info(it, &info);
    entries++;

    uint32_t startSec = 0;
    uint32_t stopSec  = prefs.getUInt(info.key, 0);

    if (!parseScheduleKey(info.key, startSec)) {
      slogw("SCHED", "skip key '%s': invalid key", info.key);
    } else if (stopSec <= startSec || stopSec > SECONDS_PER_DAY) {
      slogw("SCHED", "skip key '%s': invalid stop %lu", info.key, (unsigned long)stopSec);
    } else {
      out.push_back({startSec, stopSec});
    }

    err = nvs_entry_next(&it);   // it = NULL if there is no more entry
  }

  if (it) nvs_release_iterator(it);
  prefs.end();
  return entries;
}

// ascending based on start, remove overlapping schedules, store to 'schedules'
void buildSchedules(std::vector<schedule> &raw) {
  std::sort(raw.begin(), raw.end(),
            [](const schedule &a, const schedule &b) { return a.start < b.start; });

  schedules.clear();
  for (const auto &s : raw) {
    if (!schedules.empty() && s.start < schedules.back().stop) {
      char a[9];
      formatSecondOfDay(s.start, a, sizeof(a));
      slogw("SCHED", "skip %s: overlaps previous schedule", a);
      continue;
    }
    schedules.push_back(s);
  }
}

void printSchedules() {
  slog("SCHED", "%u schedule(s) loaded", (unsigned)schedules.size());
  for (size_t i = 0; i < schedules.size(); i++) {
    char a[9], b[9];
    formatSecondOfDay(schedules[i].start, a, sizeof(a));
    formatSecondOfDay(schedules[i].stop, b, sizeof(b));
        slog("SCHED", "#%u %s-%s (%lu s)", (unsigned)i, a, b,
          (unsigned long)(schedules[i].stop - schedules[i].start));
  }
}

bool metaRead(bool &seeded, uint32_t &cnt) {
  Preferences p;
  if (!p.begin(NVS_META_NAMESPACE, false)) return false;
  seeded = p.getUChar("seeded", 0) == 1;
  cnt = p.getUInt("cnt", SCHED_CNT_WRITING);
  p.end();
  return true;
}

bool metaWrite(uint32_t cnt) {
  Preferences p;
  if (!p.begin(NVS_META_NAMESPACE, false)) return false;
  bool ok = p.putUChar("seeded", 1) != 0 && p.putUInt("cnt", cnt) != 0;
  p.end();
  return ok;
}

// Write a whole list. Order: marker=WRITING, rewrite entries, marker=count (last).
// A power cut in between leaves marker != count -> detected as damaged at the next boot.
bool persistSchedules(const std::vector<schedule> &list) {
  if (!metaWrite(SCHED_CNT_WRITING)) return false;

  Preferences prefs;
  if (!prefs.begin(NVS_SCHEDULE_NAMESPACE, false)) return false;
  prefs.clear();

  bool ok = true;
  for (const auto &s : list) {
    if (s.start % 60 != 0 || s.stop <= s.start || s.stop > SECONDS_PER_DAY) { ok = false; continue; }
    char key[6];   // "HH:MM"
    snprintf(key, sizeof(key), "%02lu:%02lu",
             (unsigned long)(s.start / 3600), (unsigned long)((s.start / 60) % 60));
    if (prefs.putUInt(key, s.stop) == 0) ok = false;
  }
  prefs.end();

  if (!ok) return false;                       // marker stays WRITING
  return metaWrite((uint32_t)list.size());
}

// called once in setup()
void initSchedules() {
  std::vector<schedule> raw;
  size_t entries = readScheduleEntries(raw);   // 'entries' = raw NVS entries, raw.size() = valid ones

  bool seeded = false;
  uint32_t cnt = SCHED_CNT_WRITING;
  bool metaOk = metaRead(seeded, cnt);

  if (metaOk && !seeded) {
    // no marker yet: either a brand new slave (empty NVS) or one flashed before the marker existed
    std::vector<schedule> list;
    if (entries == 0) {
      slog("SCHED", "fresh slave, writing defaults");
      list.assign(defaultSchedules, defaultSchedules + sizeof(defaultSchedules) / sizeof(defaultSchedules[0]));
      schedState = SchedState::FRESH;
    } else {
      slog("SCHED", "existing schedules without marker, adopting them");
      list = raw;
      schedState = SchedState::OK;
    }
    buildSchedules(list);
    if (!persistSchedules(schedules)) slogw("SCHED", "failed to write schedules/marker");
    printSchedules();
    return;
  }

  if (metaOk && cnt != SCHED_CNT_WRITING && entries == cnt && raw.size() == cnt) {
    schedState = SchedState::OK;               // an empty list (cnt = 0) is a valid, deliberate state
    buildSchedules(raw);
    printSchedules();
    return;
  }

  // damaged: run the defaults from RAM only. NOT written: writing them would make the damaged
  // list look healthy and the user's configuration could never be recovered (stage 3c).
  schedState = SchedState::CORRUPT;
  slogw("SCHED", "stored schedules damaged (marker %lu, entries %u, valid %u): defaults in RAM, not saved",
        (unsigned long)cnt, (unsigned)entries, (unsigned)raw.size());
  std::vector<schedule> d(defaultSchedules, defaultSchedules + sizeof(defaultSchedules) / sizeof(defaultSchedules[0]));
  buildSchedules(d);
  printSchedules();
}



/* === SCHEDULE EXECUTION === */

size_t   nextSchedule_i = 0;            // index of the next schedule in 'schedules'
schedule nextSchedule_time = {0, 0};    // copy of schedules[nextSchedule_i]
schedule curSchedule_time  = {0, 0};    // current or most recently executed schedule
bool     nextIsTomorrow = false;        // true: nextSchedule_time = first schedule tomorrow
bool     curScheduleDone = true;        // true: curSchedule_time already executed (or there isnt one)
bool     isExecutingSchedule = false;   // true: pump is being activated (according to schedule)
unsigned long pumpStartMs = 0;
unsigned long pumpRunMs   = 0;
int32_t  lastDayNumber = -1;            // -1: not yet initialized schedule (waiting for valid time)

// Bring nextSchedule_i back to the first daily schedule with start > nowSec. Passed schedule is ignored not removed,
// if no more schedule today: back to 0 and flag it as tomorrow's schedule
void getNextSchedule(uint32_t nowSec) {
  if (schedules.empty()) return;

  while (nextSchedule_i < schedules.size() && schedules[nextSchedule_i].start <= nowSec) {
    nextSchedule_i++;
  }
  if (nextSchedule_i >= schedules.size()) {
    nextSchedule_i = 0;
    nextIsTomorrow = true;
  }
  nextSchedule_time = schedules[nextSchedule_i];
}

uint8_t pumpPin(Reservoir r) { return r == Reservoir::FERT ? pin_FertPump : pin_WaterPump; }

void startPump(unsigned long runMs) {
  // exclusivity guard: both relays LOW first, then only the selected one goes HIGH
  relayWrite(pin_WaterPump, false);   // exclusivity guard
  relayWrite(pin_FertPump, false);
  relayWrite(pumpPin(todayReservoir), true);
  pumpStartMs = millis();
  pumpRunMs = runMs;
  isExecutingSchedule = true;
  curScheduleDone = true;     // this schedule is already executed dont execute it again
  char a[9], b[9];
  formatSecondOfDay(curSchedule_time.start, a, sizeof(a));
  formatSecondOfDay(curSchedule_time.stop, b, sizeof(b));
  slog("PUMP", "%s ON for %lu s (schedule %s-%s)", reservoirName(todayReservoir), runMs / 1000UL, a, b);
}

void stopPump(const char *reason) {
  relayWrite(pin_WaterPump, false);
  relayWrite(pin_FertPump, false);
  isExecutingSchedule = false;
  slog("PUMP", "OFF (%s)", reason);
}

bool holdActive() { return holdOn && (long)(millis() - holdUntilMs) < 0; }

// Send one stat now, repeats are sent by maintainStat()
void sendStat(uint8_t cmdID, uint8_t cmdType, uint8_t status, const char *reason) {
  for (auto &j : statJobs) {
    if (j.used) continue;
    j = {};
    j.used = true;
    j.cmdID = cmdID; j.cmdType = cmdType; j.status = status;
    if (reason) strncpy(j.reason, reason, sizeof(j.reason) - 1);
    j.left = STAT_REPEAT;
    j.nextMs = millis();
    return;
  }
  slogw("CMD", "stat queue full, #%u report dropped", cmdID);
}

// Config outcome; repeats are sent by maintainStat()
void sendCfgStat(uint8_t cfgID, uint8_t status) {
  for (auto &j : statJobs) {
    if (j.used) continue;
    j = {};
    j.used = true;
    j.isConfig = true;
    j.cmdID = cfgID;
    j.status = status;
    j.left = STAT_REPEAT;
    j.nextMs = millis();
    return;
  }
  slogw("CFG", "stat queue full, #%u report dropped", cfgID);
}

// Called in each loop() iteration
void maintainStat() {
  unsigned long now = millis();
  for (auto &j : statJobs) {
    if (!j.used || (long)(now - j.nextMs) < 0) continue;

    if (j.isConfig) {
      slave_config_stat s = {};
      WiFi.macAddress(s.srcAddr);
      s.msgType = MSG_SLAVE_CONFIG_STAT;
      s.cfgID = j.cmdID;
      s.cfgStatus = j.status;
      sendToMaster((uint8_t *)&s, sizeof(s));
    } else {
      slave_command_stat s = {};
      WiFi.macAddress(s.srcAddr);
      s.msgType = MSG_SLAVE_COMMAND_STAT;
      s.cmdID = j.cmdID;
      s.cmdType = j.cmdType;
      if (j.reason[0]) snprintf(s.commandBuffer, sizeof(s.commandBuffer), "{\"reason\":\"%s\"}", j.reason);
      s.cmdStatus = j.status;
      sendToMaster((uint8_t *)&s, sizeof(s));
    }

    if (--j.left == 0) j.used = false;
    else j.nextMs = now + STAT_GAP_MS;
  }
}

// End of a timed_instant run: completed = ran the full ON_LIMIT
void stopInstantPump(bool completed, const char *reason) {
  relayWrite(pin_WaterPump, false);
  relayWrite(pin_FertPump, false);
  isExecutingInstant = false;
  slog("PUMP", "OFF (instant: %s)", reason);
  if (instantCmdID != 0) {
    sendStat(instantCmdID, CMD_TIMED_INSTANT, completed ? CMD_ST_DONE : CMD_ST_FAILED,
             completed ? nullptr : "interrupted");
    instantCmdID = 0;
  }
}

void startInstantPump(uint8_t cmdID) {
  relayWrite(pin_WaterPump, false);   // exclusivity guard
  relayWrite(pin_FertPump, false);
  relayWrite(pumpPin(todayReservoir), true);
  pumpStartMs = millis();
  pumpRunMs = ON_LIMIT_IRR_MS;
  isExecutingInstant = true;
  instantCmdID = cmdID;
  slog("PUMP", "%s ON for %lu s (instant #%u)", reservoirName(todayReservoir), ON_LIMIT_IRR_MS / 1000UL, cmdID);
}

void rejectCmd(const PendingCmd &c, const char *why) {
  slogw("CMD", "#%u type %u rejected: %s", c.cmdID, c.cmdType, why);
  sendStat(c.cmdID, c.cmdType, CMD_ST_FAILED, "rejected");
}

// Execute one accepted command. Runs in loop() only (never in the WiFi callback).
void executeCommand(const PendingCmd &c) {
  JsonDocument d;
  deserializeJson(d, c.buffer);

  switch (c.cmdType) {
    case CMD_TIMED_INSTANT:
      if (strcmp(d["actuator"] | "", "pump") != 0) { rejectCmd(c, "bad actuator"); break; }
      if (isExecutingInstant) { rejectCmd(c, "instant run already active"); break; }
      if (isExecutingSchedule) {
        // instant takes over; the interrupted schedule counts as executed (curScheduleDone is already true)
        isExecutingSchedule = false;
        slog("PUMP", "schedule run taken over by instant command");
      }
      startInstantPump(c.cmdID);   // runs even during a hold; the hold keeps blocking schedules
      break;

    case CMD_DEACTIVATION:
      holdOn = true;
      holdUntilMs = millis() + OFF_TIME_IRR_MS;
      slog("PUMP", "hold for %lu s (deactivation #%u)", OFF_TIME_IRR_MS / 1000UL, c.cmdID);
      if (isExecutingInstant) stopInstantPump(false, "deactivation");
      if (isExecutingSchedule) {
        stopPump("deactivation");
        curScheduleDone = false;   // may resume after the hold if still inside its window
      }
      sendStat(c.cmdID, c.cmdType, CMD_ST_DONE, nullptr);   // done = applied now, not when the hold ends
      break;

    case CMD_INSTANT_CHANGE: {
      const char *r = d["reservoir"] | "";
      if (strcmp(r, "water") == 0) todayReservoir = Reservoir::WATER;
      else if (strcmp(r, "fert") == 0) todayReservoir = Reservoir::FERT;
      else { rejectCmd(c, "bad reservoir"); break; }
      slog("SCHED", "reservoir set to %s for the rest of the day (applies from next activation)",
           reservoirName(todayReservoir));
      sendStat(c.cmdID, c.cmdType, CMD_ST_DONE, nullptr);
      break;
    }

    default:
      rejectCmd(c, "unknown type");
      break;
  }
}

void processCommands() {
  PendingCmd c;
  while (xQueueReceive(cmdQueue, &c, 0) == pdTRUE) executeCommand(c);
}

// Reservoir for a local day number (WIB, >= 0). Pure function of the day: a reboot never shifts the cycle.
Reservoir getReservoirForDay(int32_t day) {
  return (day % FERT_CYCLE_DAYS == 0) ? Reservoir::FERT : Reservoir::WATER;
}

// Called first time of valid time and each day change
void resyncSchedules(int32_t day, uint32_t nowSec) {
  if (isExecutingSchedule) stopPump("new day");   // make sure the previous day's schedule has stopped

  todayReservoir = getReservoirForDay(day);
  slog("SCHED", "day %ld: %s pump today", (long)day, reservoirName(todayReservoir));

  nextSchedule_i = 0;
  nextIsTomorrow = false;
  getNextSchedule(nowSec);

  // slave turns on or synced mid schedule: that schedule is still executed as long as its remaining time
  curSchedule_time = {0, 0};
  curScheduleDone = true;
  for (const auto &s : schedules) {
    if (s.start <= nowSec && nowSec < s.stop) {
      curSchedule_time = s;
      curScheduleDone = false;
      break;
    }
  }
}

// Called in each loop() iteration
void maintainSchedule() {
  // Stop is based on millis(): keep running even if clock shift or not synced
  if (holdOn && !holdActive()) { holdOn = false; slog("PUMP", "hold ended"); }
  if ((isExecutingSchedule || isExecutingInstant) && millis() - pumpStartMs >= pumpRunMs) {
    if (isExecutingInstant) stopInstantPump(true, "duration reached");
    else stopPump("duration reached");
  }

  if (schedules.empty()) return;

  int64_t t = getLocalEpoch();
  if (t < 0) return;                      // not synced: pump will not be activated
  int32_t  day    = (int32_t)(t / (int64_t)SECONDS_PER_DAY);
  uint32_t nowSec = (uint32_t)(t % (int64_t)SECONDS_PER_DAY);

  if (lastDayNumber >= 0 && day < lastDayNumber) return;   // past mid night the clock moves backward
  if (lastDayNumber < 0 || day > lastDayNumber) {
    lastDayNumber = day;
    resyncSchedules(day, nowSec);
  }

  // 1. next schedule start time has been passed
  if (!nextIsTomorrow && nowSec >= nextSchedule_time.start) {
    if (isExecutingSchedule) stopPump("next schedule reached");
    curSchedule_time = nextSchedule_time;
    curScheduleDone = false;
    getNextSchedule(nowSec);
  }

  // 2. active pump on interval [start, stop)
  if (!isExecutingSchedule
      && !isExecutingInstant && !holdActive()
      && !curScheduleDone &&
      nowSec >= curSchedule_time.start && nowSec < curSchedule_time.stop) {
    startPump((unsigned long)(curSchedule_time.stop - nowSec) * 1000UL);
  }
}

// "24:00" is only valid as a stop time
bool parseStopKey(const char *s, uint32_t &stopSec) {
  if (strcmp(s, "24:00") == 0) { stopSec = SECONDS_PER_DAY; return true; }
  return parseScheduleKey(s, stopSec);
}

// {"HH:MM":"HH:MM"|"24:00"} -> 'out' (sorted). No key = empty list. false if anything is invalid.
bool parseScheduleConfig(JsonVariant sch, std::vector<schedule> &out) {
  out.clear();
  if (sch.isNull()) return true;
  if (!sch.is<JsonObject>()) return false;

  for (JsonPair kv : sch.as<JsonObject>()) {
    if (out.size() >= MAX_SCHEDULES) return false;
    if (!kv.value().is<const char *>()) return false;
    uint32_t start, stop;
    if (!parseScheduleKey(kv.key().c_str(), start)) return false;
    if (!parseStopKey(kv.value().as<const char *>(), stop)) return false;
    if (stop <= start) return false;
    out.push_back({start, stop});
  }

  std::sort(out.begin(), out.end(),
            [](const schedule &a, const schedule &b) { return a.start < b.start; });
  for (size_t i = 1; i < out.size(); i++) {
    if (out[i].start < out[i - 1].stop) return false;   // overlap (touching is allowed)
  }
  return true;
}

bool sameSchedules(const std::vector<schedule> &a, const std::vector<schedule> &b) {
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); i++) {
    if (a[i].start != b[i].start || a[i].stop != b[i].stop) return false;
  }
  return true;
}

// After the list changed. Unlike resyncSchedules() this keeps today's reservoir, does not stop the pump
// unless nothing covers "now", and does not re-arm a schedule that already ran or was taken over.
void reindexSchedules() {
  int64_t t = getLocalEpoch();
  if (t < 0 || lastDayNumber < 0) return;   // not initialised yet: the first resync will use the new list
  uint32_t nowSec = (uint32_t)(t % (int64_t)SECONDS_PER_DAY);

  const schedule *covering = nullptr;
  for (const auto &s : schedules) {
    if (s.start <= nowSec && nowSec < s.stop) { covering = &s; break; }
  }

  // 1. a schedule-driven run follows the new list
  if (isExecutingSchedule) {
    if (covering == nullptr) {
      stopPump("schedule removed");
    } else if (covering->start != curSchedule_time.start || covering->stop != curSchedule_time.stop) {
      curSchedule_time = *covering;
      pumpStartMs = millis();
      pumpRunMs = (unsigned long)(covering->stop - nowSec) * 1000UL;
      slog("PUMP", "running schedule changed, now ends in %lu s", pumpRunMs / 1000UL);
    }
  }

  // 2. next schedule
  nextSchedule_i = 0;
  nextIsTomorrow = false;
  nextSchedule_time = {0, 0};
  getNextSchedule(nowSec);                  // returns early (leaving {0,0}) when the list is empty

  // 3. current schedule, only when no schedule run is active
  if (!isExecutingSchedule) {
    if (covering == nullptr) {
      curSchedule_time = {0, 0};
      curScheduleDone = true;
    } else if (covering->start != curSchedule_time.start || covering->stop != curSchedule_time.stop) {
      curSchedule_time = *covering;
      curScheduleDone = false;              // a schedule that covers this moment runs for its remaining time
    }
    // identical: keep curScheduleDone (already executed, held, or taken over by an instant run)
  }
}

void rejectCfg(const PendingCfg &c, const char *why) {
  slogw("CFG", "#%u rejected: %s", c.cfgID, why);
  sendCfgStat(c.cfgID, CMD_ST_FAILED);
}

// Runs in loop() only (never in the WiFi callback).
void applyConfig(const PendingCfg &c) {
  JsonDocument d;
  if (deserializeJson(d, c.buffer)) { rejectCfg(c, "bad JSON"); return; }

  std::vector<schedule> next;
  if (!parseScheduleConfig(d["schedules"], next)) { rejectCfg(c, "invalid schedules"); return; }

  if (sameSchedules(next, schedules) && schedState == SchedState::OK) {
    slog("CFG", "#%u identical to the active list, nothing written", c.cfgID);
  } else {
    if (!persistSchedules(next)) {
      schedState = SchedState::CORRUPT;     // NVS marker stays WRITING; RAM list is unchanged
      rejectCfg(c, "NVS write failed");
      return;
    }
    schedules = next;
    schedState = SchedState::OK;
    reindexSchedules();
    slog("CFG", "#%u applied", c.cfgID);
    printSchedules();
  }
  syncDone = true;      // any applied configuration (edit or recovery) makes the pending report moot
  sendCfgStat(c.cfgID, CMD_ST_DONE);
}

void processConfigs() {
  PendingCfg c;
  while (xQueueReceive(cfgQueue, &c, 0) == pdTRUE) applyConfig(c);
}

// sec-in-day -> "HH:MM" (86400 -> "24:00")
void formatHM(uint32_t sec, char *buf, size_t len) {
  snprintf(buf, len, "%02lu:%02lu", (unsigned long)(sec / 3600), (unsigned long)((sec / 60) % 60));
}

// {"schedules":{"HH:MM":"HH:MM"}}, or {} for an empty list. Returns 0 if it does not fit.
size_t serializeScheduleConfig(char *buf, size_t cap) {
  JsonDocument d;
  JsonObject root = d.to<JsonObject>();
  if (!schedules.empty()) {
    JsonObject o = root["schedules"].to<JsonObject>();
    for (const auto &s : schedules) {
      char a[6], b[6];
      formatHM(s.start, a, sizeof(a));
      formatHM(s.stop, b, sizeof(b));
      o[String(a)] = String(b);
    }
  }
  if (measureJson(d) >= cap) return 0;
  return serializeJson(d, buf, cap);
}

void sendConfigSync() {
  slave_config_sync p = {};
  WiFi.macAddress(p.srcAddr);
  p.msgType = MSG_SLAVE_CONFIG_SYNC;
  p.slaveID = slaveID;

  if (schedState == SchedState::CORRUPT) {
    p.state = SYNC_ST_CORRUPT;                       // no configuration: it cannot be trusted
  } else {
    p.state = (schedState == SchedState::FRESH) ? SYNC_ST_FRESH : SYNC_ST_OK;
    if (serializeScheduleConfig(p.configBuffer, sizeof(p.configBuffer)) == 0) {
      slogw("SYNC", "configuration does not fit the report, not sent");
      return;
    }
  }
  bool ok = sendToMaster((uint8_t *)&p, sizeof(p));
  slog("SYNC", "report (state %u) -> master: %s %s", p.state, ok ? "sent" : "FAILED", p.configBuffer);
}

// Called in each loop() iteration
void maintainSync() {
  uint8_t v = syncVerdictPending;
  if (v != 0xFF) {
    syncVerdictPending = 0xFF;
    if (v == SYNC_V_ACCEPTED) {
      syncDone = true;
      slog("SYNC", "database matches this slave");
    } else if (v == SYNC_V_NO_DATA && schedState == SchedState::CORRUPT) {
      // nothing to recover from: adopt the defaults AND save them, then report again
      std::vector<schedule> old = schedules;
      std::vector<schedule> d(defaultSchedules,
                              defaultSchedules + sizeof(defaultSchedules) / sizeof(defaultSchedules[0]));
      buildSchedules(d);
      if (persistSchedules(schedules)) {
        schedState = SchedState::FRESH;
        reindexSchedules();
        syncDone = false;
        lastSyncMs = millis() - SYNC_INT_MS;          // report right away
        slog("SYNC", "nothing in the database: defaults saved");
        printSchedules();
      } else {
        schedules = old;
        slogw("SYNC", "failed to save the defaults, will ask again");
      }
    }
  }

  if (!master_found || syncDone) return;
  if (millis() - lastSyncMs < SYNC_INT_MS) return;
  lastSyncMs = millis();
  sendConfigSync();
}

void printStatus() {
  char mac[18] = "none";
  if (master_found) macToStr(master_mac, mac);

  char nxt[24] = "-";
  if (lastDayNumber >= 0 && !schedules.empty()) {
    uint32_t s = nextSchedule_time.start;
    snprintf(nxt, sizeof(nxt), "%02lu:%02lu%s", (unsigned long)(s / 3600),
             (unsigned long)((s / 60) % 60), nextIsTomorrow ? " (tomorrow)" : "");
  }

  uint8_t pri;
  wifi_second_chan_t sec;
  esp_wifi_get_channel(&pri, &sec);

  slog("STATUS", "master %s | id %d | ch %d | next %s | pump %s (%s)",
    mac, slaveID, pri, nxt, (isExecutingSchedule || isExecutingInstant) ? "ON" : "OFF", reservoirName(todayReservoir));

  SlaveState s;
  portENTER_CRITICAL(&stateMux);
  s = slaveState;
  portEXIT_CRITICAL(&stateMux);

  slog("SENSOR", "wLvl %.2f fLvl %.2f moist %.2f soilPH %.2f fertPH %.2f TDS %.1f | pump %d res %s",
    s.waterLevel, s.fertLevel, s.soilMoist, s.soilPH, s.fertPH, s.fertTDS,
    s.isPumpOn, s.useReservoir);
  if (schedState == SchedState::CORRUPT) slogw("SCHED", "stored schedules damaged: not saved, waiting for a new configuration");
}



/* =====================================================
   MESSAGE HANDLERS
   ===================================================== */

// When master send a confirmation message that this slave is registered by it
void onMasterConfirm(const uint8_t *incomingData, int len, const uint8_t *senderMac) {
  if (len != sizeof(master_confirm)) {
    slogw("MASTER", "invalid master_confirm size: %d (expected %u)", len, (unsigned)sizeof(master_confirm));
    return;
  }

  master_confirm confirmMessage;
  memcpy(&confirmMessage, incomingData, sizeof(confirmMessage));

  memcpy(master_mac, senderMac, 6);
  slaveID = confirmMessage.slaveID;
  active_channel = confirmMessage.channel;

  // Adding the master to ESP-NOW peer table
  if (!addMasterPeer(master_mac)) {
    slogw("MASTER", "failed to register master");
    return;
  }

  lastRequestTime = millis();   // grace period after (re)registration
  master_found = true;
  received_confirm = true;

  char mac[18];
  macToStr(master_mac, mac);
  slog("MASTER", "registered %s | slave ID %d | ch %d", mac, slaveID, active_channel);
}

// When master is polling for reading reports
void onMasterRequest( const uint8_t *incomingData, int len) {
  int64_t rxMs = uptimeMs();

  // Check if the message type is incorrectly assigned to the data
  // So it is actually not a master_request data
  if (len != sizeof(master_request)) {
    slogw("REQ", "invalid master_request size: %d (expected %u)", len, (unsigned)sizeof(master_request));
    return;
  }

  // reset the timer for request
  lastRequestTime = millis();

  // create request message
  master_request request;

  memcpy(&request, incomingData, sizeof(request));
  syncTime(request.epoch, rxMs);
  uint32_t reqTime = request.reqTime;

  // consistent snapshot of the last state (not guaranted to be the actual latest / current)
  SlaveState s;
  portENTER_CRITICAL(&stateMux);
  s = slaveState;
  portEXIT_CRITICAL(&stateMux);

  // create reading report message
  slave_reading reading = {};
  WiFi.macAddress(reading.srcAddr);
  reading.msgType = MSG_SLAVE_READING;
  reading.slaveID = slaveID;
  strncpy(reading.slaveType,SLAVE_TYPE,sizeof(reading.slaveType) - 1);

  // create json report
  JsonDocument report;
  report["reqTime"]         = reqTime;
  report["slaveID"]         = slaveID;
  report["waterLevel"]      = s.waterLevel;
  report["fertLevel"]       = s.fertLevel;
  report["soilMoist"]       = s.soilMoist;
  report["soilPH"]          = s.soilPH;
  report["fertPH"]          = s.fertPH;
  report["fertTemp"]        = s.fertTemp;
  report["fertTDS"]         = s.fertTDS;
  report["isPumpOn"]     = s.isPumpOn;
  report["useReservoir"] = s.useReservoir;

  size_t jsonLen = measureJson(report);
  if (report.overflowed() || jsonLen >= sizeof(reading.reportBuffer)) {
    slogw("REQ", "report too large: %u/%u B, not sent",
          (unsigned)jsonLen, (unsigned)(sizeof(reading.reportBuffer) - 1));
    return;
  }
  serializeJson(report, reading.reportBuffer, sizeof(reading.reportBuffer));

  // send the created message by unicast
  // header + JSON + '\0'
  size_t packetLen = READING_HEADER_SIZE + jsonLen + 1;
  bool sent = sendToMaster((uint8_t *)&reading, packetLen);
  slog("REQ", "#%lu -> %s, %u B", (unsigned long)reqTime,
       sent ? "reading sent" : "SEND FAILED", (unsigned)packetLen);
  slogd("REQ", "payload %s", reading.reportBuffer);
}

void sendCommandAck(uint8_t cmdID, uint8_t cmdType) {
  slave_command_ack a = {};
  WiFi.macAddress(a.srcAddr);
  a.msgType = MSG_SLAVE_COMMAND_ACK;
  a.cmdID = cmdID;
  a.cmdType = cmdType;
  sendToMaster((uint8_t *)&a, sizeof(a));
}

// WiFi task: validate, de-duplicate, enqueue, ack. Execution happens in loop().
// Acking here (not in loop) matters: loop() can be blocked ~1.5 s by the sensor read.
void onMasterCommand(const uint8_t *incomingData, int len, const uint8_t *senderMac) {
  if (len != sizeof(master_command)) {
    slogw("CMD", "invalid master_command size: %d (expected %u)", len, (unsigned)sizeof(master_command));
    return;
  }
  if (!master_found || memcmp(senderMac, master_mac, 6) != 0) {
    slogw("CMD", "command from unknown sender ignored");
    return;
  }

  master_command m;
  memcpy(&m, incomingData, sizeof(m));
  m.commandBuffer[sizeof(m.commandBuffer) - 1] = '\0';

  uint8_t self[6];
  WiFi.macAddress(self);
  if (memcmp(m.dstAddr, self, 6) != 0 || m.slaveID != slaveID) {
    slogw("CMD", "command not addressed to this slave");
    return;
  }

  // only touched from this callback, so no lock is needed
  static bool          seenUsed[CMD_DEDUP_N] = {};
  static uint8_t       seenId[CMD_DEDUP_N]   = {};
  static unsigned long seenMs[CMD_DEDUP_N]   = {};
  static uint8_t       seenNext = 0;

  unsigned long now = millis();
  for (uint8_t i = 0; i < CMD_DEDUP_N; i++) {
    if (seenUsed[i] && seenId[i] == m.cmdID && now - seenMs[i] < CMD_DEDUP_WINDOW_MS) {
      slogd("CMD", "#%u duplicate, ack re-sent", m.cmdID);
      sendCommandAck(m.cmdID, m.cmdType);
      return;
    }
  }

  PendingCmd p = {};
  p.cmdID = m.cmdID;
  p.cmdType = m.cmdType;
  memcpy(p.buffer, m.commandBuffer, sizeof(p.buffer));
  if (xQueueSend(cmdQueue, &p, 0) != pdTRUE) {
    slogw("CMD", "queue full, #%u not acked (master will retry)", m.cmdID);
    return;
  }

  seenUsed[seenNext] = true;
  seenId[seenNext] = m.cmdID;
  seenMs[seenNext] = now;
  seenNext = (seenNext + 1) % CMD_DEDUP_N;

  slog("CMD", "#%u type %u accepted", m.cmdID, m.cmdType);
  sendCommandAck(m.cmdID, m.cmdType);
}

void sendConfigAck(uint8_t cfgID) {
  slave_config_ack a = {};
  WiFi.macAddress(a.srcAddr);
  a.msgType = MSG_SLAVE_CONFIG_ACK;
  a.cfgID = cfgID;
  sendToMaster((uint8_t *)&a, sizeof(a));
}

// WiFi task: validate, de-duplicate, enqueue, ack. Applying happens in loop().
void onMasterConfig(const uint8_t *incomingData, int len, const uint8_t *senderMac) {
  if (len != sizeof(master_config)) {
    slogw("CFG", "invalid master_config size: %d (expected %u)", len, (unsigned)sizeof(master_config));
    return;
  }
  if (!master_found || memcmp(senderMac, master_mac, 6) != 0) {
    slogw("CFG", "config from unknown sender ignored");
    return;
  }

  const master_config *m = (const master_config *)incomingData;   // packed struct of bytes, safe to read in place
  uint8_t self[6];
  WiFi.macAddress(self);
  if (memcmp(m->dstAddr, self, 6) != 0 || m->slaveID != slaveID) {
    slogw("CFG", "config not addressed to this slave");
    return;
  }

  // only touched from this callback, so no lock is needed
  static bool          seenUsed[CMD_DEDUP_N] = {};
  static uint8_t       seenId[CMD_DEDUP_N]   = {};
  static unsigned long seenMs[CMD_DEDUP_N]   = {};
  static uint8_t       seenNext = 0;

  uint8_t cfgID = m->cfgID;
  unsigned long now = millis();
  for (uint8_t i = 0; i < CMD_DEDUP_N; i++) {
    if (seenUsed[i] && seenId[i] == cfgID && now - seenMs[i] < CMD_DEDUP_WINDOW_MS) {
      slogd("CFG", "#%u duplicate, ack re-sent", cfgID);
      sendConfigAck(cfgID);
      return;
    }
  }

  PendingCfg p = {};
  p.cfgID = cfgID;
  memcpy(p.buffer, m->configBuffer, sizeof(p.buffer) - 1);   // last byte stays '\0'
  if (xQueueSend(cfgQueue, &p, 0) != pdTRUE) {
    slogw("CFG", "queue full, #%u not acked (master will retry)", cfgID);
    return;
  }

  seenUsed[seenNext] = true;
  seenId[seenNext] = cfgID;
  seenMs[seenNext] = now;
  seenNext = (seenNext + 1) % CMD_DEDUP_N;

  slog("CFG", "#%u accepted", cfgID);
  sendConfigAck(cfgID);
}

void onMasterSyncReply(const uint8_t *incomingData, int len, const uint8_t *senderMac) {
  if (len != sizeof(master_sync_reply)) {
    slogw("SYNC", "invalid master_sync_reply size: %d", len);
    return;
  }
  if (!master_found || memcmp(senderMac, master_mac, 6) != 0) return;

  const master_sync_reply *r = (const master_sync_reply *)incomingData;
  uint8_t self[6];
  WiFi.macAddress(self);
  if (memcmp(r->dstAddr, self, 6) != 0 || r->slaveID != slaveID) return;

  syncVerdictPending = r->verdict;
}

/* =====================================================
   ESP-NOW RECEIVE CALLBACK
   ===================================================== */

void onDataRecv( const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  if (len < 7) {
    slogw("NOW", "packet too short (%d B)", len);
    return;
  }

  uint8_t msgType;
  memcpy(&msgType, incomingData + 6, sizeof(msgType));
  slogd("NOW", "rx type %d, %d B from " MACSTR, msgType, len, MAC2STR(info->src_addr));

  switch (msgType) {
    case MSG_MASTER_CONFIRM:
      onMasterConfirm(incomingData, len, info->src_addr);
      break;

    case MSG_MASTER_REQUEST:
      onMasterRequest(incomingData, len);
      break;

    case MSG_MASTER_COMMAND:
      onMasterCommand(incomingData, len, info->src_addr);
      break;

    case MSG_MASTER_CONFIG:
      onMasterConfig(incomingData, len, info->src_addr);
      break;

    case MSG_MASTER_SYNC_REPLY:
      onMasterSyncReply(incomingData, len, info->src_addr);
      break;
    // add new message handler here

    default:
      slogw("NOW", "unknown message type %d", msgType);
      break;
  }
}

/* =====================================================
   SETUP
   ===================================================== */

void setup() {
  Serial.begin(115200);
  initSensorsAndRelays();
  delay(1000);

  slog("BOOT", "irrigation slave starting");

  schedules.reserve(8);
  initSchedules();

  WiFi.mode(WIFI_STA);

  WiFi.disconnect();

  delay(100);

  // Set default channel
  esp_wifi_set_channel(DEFAULT_SLAVE_CHANNEL, WIFI_SECOND_CHAN_NONE);

  // Initialize ESP-NOW
  esp_err_t result = esp_now_init();

  if (result != ESP_OK) {
    slogw("BOOT", "ESP-NOW init failed: %s", esp_err_to_name(result));

    while (true) {
      delay(1000);
    }
  }

  cmdQueue = xQueueCreate(CMD_QUEUE_DEPTH, sizeof(PendingCmd));
  if (cmdQueue == NULL) {
    slogw("BOOT", "failed to create command queue");
    while (true) delay(1000);
  }

  cfgQueue = xQueueCreate(CFG_QUEUE_DEPTH, sizeof(PendingCfg));
  if (cfgQueue == NULL) {
    slogw("BOOT", "failed to create config queue");
    while (true) delay(1000);
  }

  // Register native receive callback
  result = esp_now_register_recv_cb(onDataRecv);

  if (result != ESP_OK) {
    slogw("BOOT", "failed to register recv callback: %s", esp_err_to_name(result));

    while (true) {
      delay(1000);
    }
  }

  /*
     Broadcast peer needed for sending broadcast
  */

  // broadcast address that is FF:FF:FF:FF:FF:FF:FF
  uint8_t broadcastAddress[] = {
    0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF
  };

  // create the peer
  esp_now_peer_info_t broadcastPeer = {};

  memcpy(broadcastPeer.peer_addr, broadcastAddress, 6);

  broadcastPeer.channel = 0;
  broadcastPeer.ifidx = WIFI_IF_STA;
  broadcastPeer.encrypt = false;

  // adding the broadcast peer to ESP-NOW peer table
  result = esp_now_add_peer(&broadcastPeer);

  if (result != ESP_OK && result != ESP_ERR_ESPNOW_EXIST) {
    slogw("BOOT", "failed to add broadcast peer: %s", esp_err_to_name(result));
  }

  uint8_t m[6];
  char mac[18];
  WiFi.macAddress(m);
  macToStr(m, mac);
  slog("BOOT", "MAC %s | ch %d | ESP-NOW ready", mac, DEFAULT_SLAVE_CHANNEL);

  // Search for master runs non-blocking from loop().
  startSearch();
}

/* =====================================================
   LOOP
   ===================================================== */

void loop() {
  // Master confirmation is set by the WiFi callback; move the radio to its channel.
  if (received_confirm) {
    received_confirm = false;
    esp_wifi_set_channel(active_channel, WIFI_SECOND_CHAN_NONE);
    current_scan_channel = active_channel;
    lastRequestTime = millis();
    syncDone = false;                                // report again after every (re)registration
    lastSyncMs = millis() - SYNC_INT_MS + 2000;      // first report ~2 s after registering
    slogd("MASTER", "radio synced to master channel %d", active_channel);
  }

  if (master_found) {
    // master was registered but no request arrives: master/router may have rebooted
    if (millis() - lastRequestTime >= REQ_INT) {
      slogw("MASTER", "no request for %d s, searching again", REQ_INT / 1000);
      master_found = false;
      startSearch();
    }
  } else {
    searchMasterStep();
  }

  maintainSchedule();
  processCommands();
  processConfigs();
  maintainSync();
  maintainStat();

  // read all sensors every NEW_INT and publish the snapshot
  static unsigned long lastNewState = 0;
  static bool firstState = true;
  if (firstState || millis() - lastNewState >= NEW_INT) {
    firstState = false;
    lastNewState = millis();                 // start-to-start period (read takes ~1.3 s)
    SlaveState s = newSlaveState();
    updateSlaveState(s);
  }

  static unsigned long lastDebug = 0;

  if (millis() - lastDebug >= DEBUG_INT) {
    lastDebug = millis();
    printStatus();
  }

  delay(100);
}