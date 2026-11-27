#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <esp_now.h>
#include <esp_mac.h>
#include <esp_wifi.h>
#include <LiquidCrystal_I2C.h>
#include <string.h>
#include <vector>
#include <LittleFS.h>
#include <Preferences.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <time.h>
#include <ArduinoJson.h>
#include <algorithm>
#include <freertos/semphr.h>
#include <Wire.h>
#include <RTClib.h>
#include <esp_sntp.h>
#include <sys/time.h>

/* =====================================================
   CONFIGURATION
   ===================================================== */

// softAP Credential
#define apSSID "I-Surf Setup"
#define apPassword "saya-berselancar"
#define WIFI_INTERFACE WIFI_IF_STA
#define TRY_CONNECT_WINDOW 15000    // 15 sec; master trying to connect to a network
#define SOFTAP_WINDOW      300000   // 5 min; master running softAP
#define OFFLINE_CHANNEL    1        // identical to DEFAULT_SLAVE_CHANNEL in slave code

// previously connected credential
#define NVS_SLAVE_NAMESPACE "saved_slave"
#define NVS_CRED_NAMESPACE "saved_cred"

// intervals of action
#define STAT_INTERVAL 10000         // 10 sec; master prints its state
#define POLL_INTERVAL 5000          // 5 sec; master sent polling request to slaves
#define WIFI_RET_INTERVAL    120000 // 2 min between wifi retry attempt (state FAILED)

// fallback when state FAILED
#define WIFI_RET_TRY_WINDOW   10000  // 10 detik per percobaan retry
#define WIFI_RET_LIMIT           10  // percobaan gagal berturut-turut (termasuk saat boot)
#define SOFTAP_RET_WINDOW    300000  // 5 menit ON, 5 menit OFF (state NO_REGISTERED)

// Firebase connection
#define ENV_PATH            "/.env"
#define COLLECT_TIMEOUT     2000    // ms; time limit of waiting reply from latest request sent
#define CLOUD_HTTP_TIMEOUT  5000    // ms
#define CLOUD_TASK_STACK    12288   // byte; check with log stack bellow
#define SIGNIN_RETRY_MS     30000   // delay after HTTP 401 (failed or denied connection)
#define SIGNIN_BAD_CRED_MS  300000  // delay after HTTP 400 (wrong credential or configuration)
#define TOKEN_MARGIN_S      300     // login again after 5 min before token expires

// Command path (RTDB -> master)
#define CMD_TASK_TICK_MS        100       // ms; cloudTask wake-up when no upload is pending
#define CMD_POLL_INTERVAL       2000      // ms; poll "waiting" commands of every saved slave
#define CMD_STALE_MS            300000    // 5 min; older waiting command -> failed(stale), same as dashboard
#define CMD_BOOT_GRACE_MS       60000     // wait for slaves to re-register after master boot
#define CMD_TABLE_MAX           8         // in-flight or not-yet-synced commands
#define CMD_STATUS_RETRY_MS     5000      // retry gap of a failed status update
#define CMD_STATUS_MAX_AGE_MS   600000    // 10 min; an unsynced status update is dropped
#define CMD_INFLIGHT_MAX_MS     600000    // 10 min; no report from slave -> failed(slave_timeout)
#define CMD_FLUSH_PER_STEP      2         // status updates sent per cloudTask step
#define CMD_KEY_LEN             24        // push-key (20 chars) + '\0'
// #define DUMMY_COMMAND_FLOW                // OFF: real slaves now report sent/done
// #define DUMMY_SENT_MS           2000      // dummy: transferring -> sent
// #define DUMMY_DONE_MS           3000      // dummy: sent -> done
#define CMD_ACK_TIMEOUT_MS      1500      // ms; resend gap when no ack
#define CMD_SEND_MAX            3         // total sends (1 + 2 retries), then failed(slave_no_ack)
#define CMD_REPLY_QUEUE_DEPTH   10

// Communication between slave
#define MIST_TEMP_MAX_AGE   3            // cycles; relayed misting temperature stays valid this long
#define DUMMY_MISTING                    // comment out when the real misting slave exists
#define DUMMY_MIST_TEMP     28.0f        // dummy misting air temperature (C)
#define MIN_VALID_EPOCH     1700000000UL // clock counts as set by NTP after Nov 2023

// RTC DS1307 (cold-boot fallback)
#define RTC_MAGIC_ADDR          0      // NVRAM offset (0..55)
#define RTC_MAGIC_0             0xA5
#define RTC_MAGIC_1             0x5A
#define RTC_RESYNC_THRESHOLD_S  2      // write RTC only if |NTP - RTC| >= this

// History aggregation
#define HIST_BUCKET_MIN      1     // bucket length (minutes), aligned to wall clock
#define HIST_CLOSE_GRACE_S   5     // seconds after bucket end before it is closed (late replies)
#define HIST_MAX_SLAVES      8
#define HIST_MAX_FIELDS      12    // distinct JSON keys per slave
#define HIST_KEY_LEN         16    // incl. '\0'
#define HISTORY_QUEUE_MAX    180   // aggregated records kept per slave (RAM ring); oldest dropped when full

#define HIST_BUCKET_S        (HIST_BUCKET_MIN * 60UL)
#define HIST_MAX_SAMPLES     (HIST_BUCKET_S * 1000UL / POLL_INTERVAL + 3)   // polling cycles per bucket + margin
static_assert(HIST_BUCKET_MIN >= 1 && HIST_BUCKET_MIN <= 10,
              "HIST_BUCKET_MIN > 10 needs a RAM review (sample buffers grow with it)");

#define HIST_UPLOAD_BATCH     10      // records per PATCH (one slave per request)
#define HIST_UPLOAD_MAX_FAIL  5       // consecutive HTTP 4xx before the head record(s) are dropped
#define HIST_RETRY_MS         15000   // wait after a failed upload
#define HIST_REC_JSON_MAX     520     // worst-case JSON bytes of one record

/* =====================================================
   MESSAGE TYPES AND SIZE
   ===================================================== */

#define MSG_SEARCH_MASTER       0
#define MSG_MASTER_CONFIRM      1
#define MSG_MASTER_REQUEST      2
#define MSG_SLAVE_READING       3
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

// attribute values
#define CMD_ACT_PUMP        1
#define CMD_RES_WATER       0
#define CMD_RES_FERT        1
// cmdStatus. Order is monotonic: a status can only move to a higher value.
#define CMD_ST_WAITING      0
#define CMD_ST_TRANSFERRING 1
#define CMD_ST_SENT         2
#define CMD_ST_DONE         3
#define CMD_ST_FAILED       4

static const char *const CMD_STATUS_STR[] = {"waiting", "transferring", "sent", "done", "failed"};

// failReason
#define CMD_RS_NONE                 0
#define CMD_RS_STALE                1
#define CMD_RS_MASTER_RESTART       2
#define CMD_RS_SLAVE_NOT_REGISTERED 3
#define CMD_RS_UNSUPPORTED_TYPE     4
#define CMD_RS_SLAVE_TIMEOUT        5
#define CMD_RS_SLAVE_NO_ACK         6
#define CMD_RS_SLAVE_REJECTED       7
#define CMD_RS_SLAVE_INTERRUPTED    8

static const char *const CMD_REASON_STR[] = {"", "stale", "master_restart", "slave_not_registered",
                                             "unsupported_type", "slave_timeout",
                                             "slave_no_ack", "slave_rejected", "slave_interrupted"};

#define READING_PACKET_MAX  250   // batas payload ESP-NOW
#define READING_HEADER_SIZE 24    // srcAddr(6)+msgType(1)+slaveID(1)+slaveType(16)
#define REPORT_BUFFER_SIZE  (READING_PACKET_MAX - READING_HEADER_SIZE)  // 226

/* =====================================================
   DATA STRUCTURES
   ===================================================== */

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
  uint32_t reqTime;          // master millis() when polling, used as polling ID
  float   airTemp;           // misting air temperature relayed by master (C)
  uint8_t airTempValid;      // 1 = airTemp usable, 0 = slave must use its default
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

#define READING_QUEUE_DEPTH 20

// reading queue
struct RxReading {
  uint8_t  srcAddr[6];   // dari info->src_addr, bukan dari isi paket
  uint16_t len;
  slave_reading pkt;
};

// ack / stat packets from slaves, copied in the ESP-NOW callback, handled in loop()
struct RxCmdReply {
  uint8_t srcAddr[6];
  uint8_t len;
  uint8_t data[sizeof(slave_command_stat)];
};
QueueHandle_t cmdReplyQueue = NULL;

// database login
struct CloudConfig {
  String apiKey;
  String dbUrl;
  String email;
  String password;
  bool valid = false;
};
CloudConfig cloudCfg;


typedef struct {
  char     key[HIST_KEY_LEN];
  bool     isBool;
  uint16_t n;                          // samples of this field in the open bucket
  float    v[HIST_MAX_SAMPLES];
} HistField;

typedef struct {
  uint32_t bucketStart;                // epoch UTC (s), start of bucket
  uint16_t n;                          // readings in the bucket
  float    val[HIST_MAX_FIELDS];       // median (number) / fraction true (bool); NAN = no data
} HistRecord;

typedef struct {
  uint8_t     slaveID;                 // 0 = slot unused (IDs start at 1)
  uint8_t     nFields;
  uint32_t    bucketStart;             // epoch of the open bucket
  uint16_t    samples;                 // readings in the open bucket (0 = no open bucket)
  uint32_t    lastCycle;               // cycleCounter of the last counted reading
  HistField   f[HIST_MAX_FIELDS];
  HistRecord *ring;                    // allocated on first closed bucket
  uint16_t    head;                    // next write index
  uint16_t    count;                   // valid records
} HistSlave;

typedef struct {
  bool          used;
  char          key[CMD_KEY_LEN];  // RTDB push-key
  uint8_t       slaveNum;          // numeric ID of "slaveN"
  uint8_t       cmdID;             // 1..255, ID in the ESP-NOW packet (stage 3)
  uint8_t       cmdType;
  uint8_t       attr;              // CMD_ACT_* or CMD_RES_* (stage 3)
  uint8_t       status;            // latest status known by the master
  uint8_t       synced;            // latest status confirmed in RTDB
  uint8_t       reason;
  unsigned long changedMs;         // millis() when status changed
  unsigned long lastTryMs;         // millis() of the last RTDB update attempt
  uint8_t       tries;             // times the command was sent to the slave
  unsigned long lastSendMs;
} CmdEntry;

/* =====================================================
   SLAVE INFORMATION
   ===================================================== */

struct SlaveInfo {
  uint8_t mac[6];
  uint8_t slaveID;
  String slaveType;
};

// because nvs cannot be multilevel, so it is stored as
// key:value --> slaveID(string):macAddr(string)
struct slaveID_to_macAddr {
  uint8_t slaveID;
  uint8_t macAddr[6];
};

std::vector<SlaveInfo> slaves;
std::vector<slaveID_to_macAddr> savedSlaves;

// =====================================================
// GLOBAL VARIABLES
// =====================================================

// Wifi connection variables

WiFiServer server(80);
String routerSSID = "";
String routerPassword = "";

uint8_t active_channel = 0;

enum class WifiState : uint8_t {
  IDLE,
  TRYING,
  RUNNING_SOFTAP,
  CONNECTED,
  FAILED,          // gagal connect ke kredensial tersimpan
  NO_REGISTERED    // softAP_window habis / tidak ada kredensial
};

// volatile: ditulis dari event task WiFi, dibaca dari loop task
volatile WifiState wifiFlag = WifiState::IDLE;

const char* wifiStateName(WifiState s) {
  switch (s) {
    case WifiState::IDLE:           return "IDLE";
    case WifiState::TRYING:         return "TRYING";
    case WifiState::RUNNING_SOFTAP: return "RUNNING_SOFTAP";
    case WifiState::CONNECTED:      return "CONNECTED";
    case WifiState::FAILED:         return "FAILED";
    case WifiState::NO_REGISTERED:  return "NO_REGISTERED";
  }
  return "?";
}

bool hardWifiLost = false;
uint8_t noApFailCount = 0;                 
volatile uint8_t lastDisconnectReason = 0; // 0 = belum ada alasan putus
volatile bool authFailSeen = false;
unsigned long wifiRetryLast = 0;     // akhir percobaan terakhir
unsigned long wifiRetryStart = 0;    // awal percobaan yang sedang berjalan
unsigned long softApPhaseStart = 0;  // awal fase ON/OFF SoftAP
bool softApServerStarted = false;
WifiState lastHandledFlag = WifiState::IDLE;


// time synchronization

const char* ntpServer = "pool.ntp.org";
const char* tzInfo = "WIB-7";     // POSIX TZ:
RTC_DS1307 rtcChip;
bool rtcPresent = false;             // chip answered on I2C
bool rtcTrusted = false;             // marker valid: RTC was set from NTP at least once
volatile bool ntpSynced = false;     // >= 1 SNTP sync since boot
volatile bool ntpSyncEvent = false;  // raised by SNTP callback, consumed in loop()


// read queue
QueueHandle_t readingQueue = NULL;


// Agregate report
JsonDocument aggregate_rep;
enum class CycleState : uint8_t { IDLE, COLLECTING };
CycleState cycleState = CycleState::IDLE;
uint32_t cycleReqTime = 0;
unsigned long cycleSentAt = 0;
size_t cycleExpected = 0;      // number of slave when the cycle start
uint32_t cycleCounter = 0;      // incremented every startCycle()
time_t cycleReqEpoch = 0;       // wall-clock of cycleReqTime; 0 = clock not valid yet

// misting air temperature relayed to slaves (dummy until the misting slave exists)
float mistTemp = 0;
uint32_t mistTempCycle = 0;     // cycleCounter when mistTemp was captured; 0 = never

// Queue for task upload: item = char* in heap
QueueHandle_t cloudQueue = NULL;
static WiFiClientSecure dbClient;          // reused between request (keep-alive)
static String cloudToken;
static unsigned long cloudTokenAt = 0;
static unsigned long cloudTokenTtlMs = 0;
static unsigned long cloudLastFail = 0;
static unsigned long cloudRetryDelay = 0;  // 0 = currently not waiting

static CmdEntry cmdTable[CMD_TABLE_MAX];
static SemaphoreHandle_t cmdMutex = NULL;   // table is shared: cloudTask <-> loop (stage 3)
static uint8_t cmdNextID = 0;

// history upload: loop() -> cloudTask (body) and cloudTask -> loop() (result)
struct HistUpload {
  char    *body;         // malloc'd JSON {"<epoch>":{...},...}; freed by cloudTask
  uint8_t  slaveID;
  uint8_t  count;
  uint32_t lastBucket;   // newest bucketStart contained in body
};
struct HistAck {
  uint8_t  slaveID;
  uint32_t lastBucket;
  bool     ok;
  bool     counts;       // true only for HTTP 4xx (rejected); network errors/timeouts do not count
};
QueueHandle_t historyQueue    = NULL;   // length 1
QueueHandle_t historyAckQueue = NULL;   // length 1


// I2C module

LiquidCrystal_I2C lcd(0x27, 16, 2);

/* =====================================================
   UTILITY FUNCTIONS
   ===================================================== */

String urlDecode(const String& input) {
  String decoded;
  for (size_t i = 0; i < input.length(); i++) {
    if (input[i] == '%') {
      if (i + 2 < input.length()) {
        String hex = input.substring(i + 1, i + 3);
        char c = (char)strtol(hex.c_str(), NULL, 16);
        decoded += c;
        i += 2;
      }
    } else if (input[i] == '+') {
      decoded += ' ';
    } else {
      decoded += input[i];
    }
  }
  return decoded;
}

String getQueryParam(const String& url, const String& param) {
  String search = param + "=";
  int start = url.indexOf(search);
  if (start < 0) return "";
  start += search.length();
  int end = url.indexOf('&', start);
  if (end < 0) end = url.indexOf(' ', start);
  if (end < 0) end = url.length();
  return urlDecode(url.substring(start, end));
}

String getPostValue(const String& body, const String& key) {
  String searchKey = key + "=";
  int start = body.indexOf(searchKey);
  if (start < 0) return "";
  start += searchKey.length();
  int end = body.indexOf('&', start);
  if (end < 0) end = body.length();
  return urlDecode(body.substring(start, end));
}

String htmlEscape(const String& input) {
  String output;
  output.reserve(input.length() + 16);
  for (size_t i = 0; i < input.length(); i++) {
    switch (input[i]) {
      case '&':  output += "&amp;"; break;
      case '<':  output += "&lt;"; break;
      case '>':  output += "&gt;"; break;
      case '"':  output += "&quot;"; break;
      case '\'': output += "&#39;"; break;
      default:   output += input[i]; break;
    }
  }
  return output;
}

String getWiFiIcon(int rssi) {
  if (rssi > -50) return "/wifi-strong.png";
  if (rssi > -60) return "/wifi-good.png";
  if (rssi > -70) return "/wifi-fair.png";
  return "/wifi-weak.png";
}

void sendFile(WiFiClient& client, const char* path, const char* contentType) {
  File file = LittleFS.open(path, "r");
  if (!file) {
    client.println("HTTP/1.1 404 Not Found\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\n404 Not Found");
    return;
  }

  client.println("HTTP/1.1 200 OK");
  client.print("Content-Type: "); client.println(contentType);
  client.print("Content-Length: "); client.println(file.size());
  client.println("Cache-Control: public, max-age=3600");
  client.println("Connection: close\r\n");

  uint8_t buffer[1024];
  while (file.available()) {
    size_t bytesRead = file.read(buffer, sizeof(buffer));
    if (bytesRead > 0) client.write(buffer, bytesRead);
  }
  file.close();
}

// Print mac address as a string
void printMac(const uint8_t *mac) {
  Serial.printf(
    "%02X:%02X:%02X:%02X:%02X:%02X",
    mac[0], mac[1], mac[2],
    mac[3], mac[4], mac[5]
  );
}

bool isTimeValid() {
  return time(nullptr) >= (time_t)MIN_VALID_EPOCH;
}

// Format an epoch as "Monday, October 26 2026 09:32:27" in local time (WIB). false if the clock is not valid.
bool formatTimestamp(time_t t, char *buf, size_t len) {
  if (t < (time_t)MIN_VALID_EPOCH) return false;
  struct tm tmv;
  localtime_r(&t, &tmv);
  strftime(buf, len, "%A, %B %d %Y %H:%M:%S", &tmv);
  return true;
}

// Print "Timestamp: ..." for now. Prints nothing until the clock was set by NTP
// (works offline too, once the clock has been set).
void printTimestamp() {
  char buf[48];
  if (formatTimestamp(time(nullptr), buf, sizeof(buf))) {
    Serial.printf("Timestamp: %s\n", buf);
  }
}

// ---- RTC DS1307 ----
// I2C is only touched from loop() (same as the LCD). The SNTP callback only raises flags.

static void onNtpSync(struct timeval *tv) {   // runs in tcpip task: flags only
  ntpSynced = true;
  ntpSyncEvent = true;
}

static bool rtcMarkerValid() {
  uint8_t m[2] = {0, 0};
  rtcChip.readnvram(m, 2, RTC_MAGIC_ADDR);
  return m[0] == RTC_MAGIC_0 && m[1] == RTC_MAGIC_1;
}

static void rtcWriteMarker() {
  uint8_t m[2] = {RTC_MAGIC_0, RTC_MAGIC_1};
  rtcChip.writenvram(RTC_MAGIC_ADDR, m, 2);
}

// Once in setup(), after lcd.init() and before setupWifi().
// Seeds the system clock from the RTC only if the RTC was set from NTP before.
void initRtc() {
  if (!rtcChip.begin()) {
    Serial.println("RTC: not found. Cold-boot fallback disabled.");
    return;
  }
  rtcPresent = true;

  if (!rtcChip.isrunning() || !rtcMarkerValid()) {
    Serial.println("RTC: not trusted (never set from NTP, or battery lost). Waiting for NTP.");
    return;
  }

  uint32_t t = rtcChip.now().unixtime();   // UTC
  if (t < MIN_VALID_EPOCH) {
    Serial.printf("RTC: invalid epoch %lu. Ignored.\n", (unsigned long)t);
    return;
  }

  rtcTrusted = true;
  struct timeval tv = {(time_t)t, 0};
  settimeofday(&tv, nullptr);
  Serial.printf("RTC: system clock seeded from RTC (epoch %lu)\n", (unsigned long)t);
}

// Every loop(): write RTC after an SNTP sync if marker is missing or drift >= threshold.
void rtcMaintain() {
  if (!ntpSyncEvent) return;
  ntpSyncEvent = false;
  if (!rtcPresent) return;

  time_t now = time(nullptr);
  if (now < (time_t)MIN_VALID_EPOCH) return;

  if (rtcTrusted) {
    int64_t diff = (int64_t)now - (int64_t)rtcChip.now().unixtime();
    if (diff > -RTC_RESYNC_THRESHOLD_S && diff < RTC_RESYNC_THRESHOLD_S) return;
    Serial.printf("RTC: off by %lld s from NTP, adjusting.\n", (long long)diff);
  } else {
    Serial.println("RTC: first set from NTP.");
  }

  rtcChip.adjust(DateTime((uint32_t)now));   // UTC
  rtcWriteMarker();                          // marker last: power loss in between = untrusted
  rtcTrusted = true;
}

const char *timeSourceName() {
  if (ntpSynced) return "NTP";
  if (rtcTrusted && isTimeValid()) return "RTC";
  return "none";
}

// Print one line of string in both serial and LCD
void printSingleLog(const char *text, int duration = 0) {
  Serial.println(text);

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(text);

  if (duration > 0) {
    delay(duration);
    lcd.clear();
  }
}

// Print two line of string in both serial and LCD
void printDoubleLog(
  const char *line1,
  const char *line2,
  int duration = 0
) {
  Serial.println(line1);
  Serial.println(line2);

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print(line1);

  lcd.setCursor(0, 1);
  lcd.print(line2);

  if (duration > 0) {
    delay(duration);
    lcd.clear();
  }
}

// Check if a slave is already in slaves vector
bool isSlaveRegistered(const uint8_t *mac) {
  for (const auto &slave : slaves) {
    if (memcmp(slave.mac, mac, 6) == 0) {
      return true;
    }
  }

  return false;
}

// Add slave as a peer and storing its information
bool addSlavePeer(const uint8_t *mac) {
  // Check if peer is registered in ESP-NOW's peer table
  if (esp_now_is_peer_exist(mac)) {
    Serial.println("Slave peer already exists.");
    return true;
  }

  // Creating a peer instance
  esp_now_peer_info_t peerInfo = {};

  memcpy(peerInfo.peer_addr, mac, 6);
  peerInfo.channel = 0;
  peerInfo.ifidx = WIFI_IF_STA;
  peerInfo.encrypt = false;

  // Adding the peer
  esp_err_t result = esp_now_add_peer(&peerInfo);

  if (result != ESP_OK) {
    Serial.printf(
      "Failed to add Slave peer: %s\n",
      esp_err_to_name(result)
    );

    return false;
  }

  Serial.println("Slave peer added successfully.");

  return true;
}

void enqueueReading(const uint8_t *srcAddr, const uint8_t *data, int len) {
  if (len <= READING_HEADER_SIZE || len > (int)sizeof(slave_reading)) {
    Serial.println("Invalid slave_reading size.");
    return;
  }
  RxReading item;
  memcpy(item.srcAddr, srcAddr, 6);
  item.len = len;
  memset(&item.pkt, 0, sizeof(item.pkt));
  memcpy(&item.pkt, data, len);

  if (xQueueSend(readingQueue, &item, 0) != pdTRUE) {
    Serial.println("Reading queue full. Packet dropped.");
  }
}

void enqueueCmdReply(const uint8_t *srcAddr, const uint8_t *data, int len) {
  if (len <= 7 || len > (int)sizeof(slave_command_stat)) {
    Serial.println("Invalid command reply size.");
    return;
  }
  RxCmdReply item = {};
  memcpy(item.srcAddr, srcAddr, 6);
  item.len = (uint8_t)len;
  memcpy(item.data, data, len);
  if (xQueueSend(cmdReplyQueue, &item, 0) != pdTRUE) {
    Serial.println("Command reply queue full. Packet dropped.");
  }
}

// =====================================================
// NVS SAVED SLAVES
// =====================================================

String macToString(const uint8_t *mac) {
  char buf[18];
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(buf);
}

bool stringToMac(const String &str, uint8_t *mac) {
  unsigned int b[6];
  if (sscanf(str.c_str(), "%2x:%2x:%2x:%2x:%2x:%2x",
             &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) {
    return false;
  }
  for (int i = 0; i < 6; i++) mac[i] = (uint8_t)b[i];
  return true;
}

// Load all saved slaves from NVS into savedSlaves
void exportSavedSlaves() {
  savedSlaves.clear();

  Preferences prefs;
  // read-write so the namespace is created on first boot
  if (!prefs.begin(NVS_SLAVE_NAMESPACE, false)) {
    Serial.println("Failed to open NVS namespace.");
    return;
  }

  nvs_iterator_t it = NULL;
  esp_err_t err = nvs_entry_find(NVS_DEFAULT_PART_NAME, NVS_SLAVE_NAMESPACE, NVS_TYPE_STR, &it);

  while (err == ESP_OK && it != NULL) {
    nvs_entry_info_t info;
    nvs_entry_info(it, &info);

    int id = atoi(info.key);
    String macStr = prefs.getString(info.key, "");

    slaveID_to_macAddr entry = {};
    if (id >= 1 && id <= 255 && stringToMac(macStr, entry.macAddr)) {
      entry.slaveID = (uint8_t)id;
      savedSlaves.push_back(entry);
      Serial.printf("Loaded saved slave #%d: %s\n", id, macStr.c_str());
    } else {
      Serial.printf("Skipping invalid NVS entry: key=%s\n", info.key);
    }

    err = nvs_entry_next(&it);   // sets it = NULL when no more entries
  }

  if (it) nvs_release_iterator(it);
  prefs.end();
}

// Returns saved slaveID for this MAC, or -1 if not saved
int isSlaveSaved(const uint8_t *mac) {
  for (const auto &s : savedSlaves) {
    if (memcmp(s.macAddr, mac, 6) == 0) return s.slaveID;
  }
  return -1;
}

// max(ID) + 1, or -1 if the ID space (uint8_t) is full
int getNextSlaveID() {
  int maxID = 0;
  for (const auto &s : savedSlaves) {
    if (s.slaveID > maxID) maxID = s.slaveID;
  }
  return (maxID >= 255) ? -1 : maxID + 1;
}

// Persist a new slave to NVS and to savedSlaves
bool saveSlave(uint8_t id, const uint8_t *mac) {
  Preferences prefs;
  if (!prefs.begin(NVS_SLAVE_NAMESPACE, false)) return false;

  char key[4];
  snprintf(key, sizeof(key), "%u", id);

  size_t written = prefs.putString(key, macToString(mac));
  prefs.end();

  if (written == 0) return false;

  slaveID_to_macAddr entry = {};
  entry.slaveID = id;
  memcpy(entry.macAddr, mac, 6);
  savedSlaves.push_back(entry);
  return true;
}

// Send master_confirm to a slave
void sendConfirm(const uint8_t *mac, uint8_t id) {
  master_confirm confirmMessage = {};
  WiFi.macAddress(confirmMessage.srcAddr);
  confirmMessage.msgType = MSG_MASTER_CONFIRM;
  confirmMessage.slaveID = id;

  // read current radio channel, not active channel variable that may be expired
  uint8_t pri;
  wifi_second_chan_t sec;
  esp_wifi_get_channel(&pri, &sec);
  confirmMessage.channel = pri;
  active_channel = pri;

  esp_err_t result = esp_now_send(mac, (uint8_t *)&confirmMessage, sizeof(confirmMessage));
  Serial.printf("Confirmation status: %s\n", esp_err_to_name(result));
}

// =====================================================
// PAGE RENDERERS
// =====================================================

void renderIndexPage(WiFiClient& client) {
  File templateFile = LittleFS.open("/index.html", "r");
  if (!templateFile) {
    client.println("HTTP/1.1 500 Internal Error\r\n\r\nFailed to open template");
    return;
  }

  String html = templateFile.readString();
  templateFile.close();

  // Scan networks
  WiFi.scanDelete();
  int n = WiFi.scanNetworks();
  String listHtml = "";

  if (n == 0) {
    listHtml = "<div style=\"text-align:center;\">No networks found</div>";
  } else {
    for (int i = 0; i < n; i++) {
      String networkSSID = WiFi.SSID(i);
      String safeSSID = htmlEscape(networkSSID);
      bool isOpen = (WiFi.encryptionType(i) == WIFI_AUTH_OPEN);
      String icon = getWiFiIcon(WiFi.RSSI(i));

      listHtml += "<div class=\"network-item\">";
      listHtml += "<a class=\"network-link\" href=\"/join?ssid=" + networkSSID + "&open=" + (isOpen ? "true" : "false") + "\">";
      listHtml += "<img class=\"wifi-icon\" src=\"" + icon + "\" alt=\"WiFi\">";
      listHtml += "<span class=\"ssid\">" + safeSSID + "</span>";
      if (!isOpen) {
        listHtml += "<img class=\"lock-icon\" src=\"/locked.png\" alt=\"Locked\">";
      }
      listHtml += "</a></div>";
    }
  }

  html.replace("<!-- NETWORKS_LIST_PLACEHOLDER -->", listHtml);

  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html; charset=UTF-8");
  client.println("Cache-Control: no-cache\r\nConnection: close\r\n");
  client.print(html);

  WiFi.scanDelete();
}

void renderDetailPage(WiFiClient& client, const String& ssid, bool isOpen) {
  File templateFile = LittleFS.open("/join.html", "r");
  if (!templateFile) {
    client.println("HTTP/1.1 500 Internal Error\r\n\r\nFailed to open template");
    return;
  }

  String html = templateFile.readString();
  templateFile.close();

  html.replace("<!-- SSID_PLACEHOLDER -->", htmlEscape(ssid));
  html.replace("<!-- SSID_PLAIN_PLACEHOLDER -->", ssid);
  html.replace("<!-- PASSWORD_CLASS_PLACEHOLDER -->", isOpen ? "hidden" : "");

  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html; charset=UTF-8");
  client.println("Cache-Control: no-cache\r\nConnection: close\r\n");
  client.print(html);
}


// =====================================================
// WIFI MANAGEMENT
// =====================================================

void startSoftAP() {
  Serial.println("Starting SoftAP...");
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(apSSID, apPassword, OFFLINE_CHANNEL);
  Serial.print("AP IP: "); Serial.println(WiFi.softAPIP());
}

void onWiFiEvent(arduino_event_id_t event, arduino_event_info_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP && wifiFlag == WifiState::TRYING) {
    wifiFlag = WifiState::CONNECTED;
    configTzTime(tzInfo, ntpServer);
  }
  else if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    uint8_t reason = info.wifi_sta_disconnected.reason;
    if (reason == WIFI_REASON_ASSOC_LEAVE) return;   // akibat WiFi.disconnect() kita sendiri

    if (wifiFlag == WifiState::TRYING) {
      lastDisconnectReason = reason;
      if (reason == WIFI_REASON_AUTH_FAIL) authFailSeen = true;
    }
    else if (wifiFlag == WifiState::CONNECTED) {
      // koneksi yang sudah berjalan terputus: serahkan ke skema retry FAILED
      Serial.printf("WiFi lost at runtime. Reason: %d\n", reason);
      wifiRetryLast = millis();    // retry pertama setelah WIFI_RET_INTERVAL
      wifiFlag = WifiState::FAILED;
    }
  }
}

// true jika ada SSID tersimpan. SSID kosong = belum ada kredensial.
bool loadCredentials(String &ssid, String &pass) {
  Preferences prefs;
  if (!prefs.begin(NVS_CRED_NAMESPACE, false)) {
    Serial.println("Failed to open credential NVS.");
    return false;
  }
  ssid = prefs.getString("saved_SSID", "");
  pass = prefs.getString("saved_password", "");
  prefs.end();
  return ssid.length() > 0;
}

bool saveCredentials(const String &ssid, const String &pass) {
  Preferences prefs;
  if (!prefs.begin(NVS_CRED_NAMESPACE, false)) return false;

  // hindari tulis flash jika tidak berubah
  if (prefs.getString("saved_SSID", "") != ssid ||
      prefs.getString("saved_password", "") != pass) {
    prefs.putString("saved_SSID", ssid);
    prefs.putString("saved_password", pass);
  }

  // verifikasi lewat read-back, bukan return value putString
  bool ok = (prefs.getString("saved_SSID", "") == ssid) &&
            (prefs.getString("saved_password", "") == pass);
  prefs.end();

  Serial.println(ok ? "Credentials saved." : "Failed to save credentials.");
  return ok;
}

void clearAttemptResult() {
  lastDisconnectReason = 0;
  authFailSeen = false;
}

void eraseCredentials() {
  Preferences prefs;
  if (prefs.begin(NVS_CRED_NAMESPACE, false)) {
    prefs.clear();   // hanya namespace saved_cred
    prefs.end();
    Serial.println("Saved credentials erased.");
  }
  routerSSID = "";
  routerPassword = "";
}

void giveUpOnSavedCredentials() {
  hardWifiLost = true;
  eraseCredentials();
  noApFailCount = 0;
  wifiFlag = WifiState::NO_REGISTERED;
  softApPhaseStart = millis() - SOFTAP_RET_WINDOW;   // fase SoftAP ON langsung
}

// Dipanggil setelah percobaan dengan kredensial TERSIMPAN gagal (boot maupun retry).
// Hasil: FAILED (retry berlanjut) atau NO_REGISTERED (NVS dihapus).
void evaluateSavedCredFailure() {
  Serial.printf("Connect failed. Disconnect reason: %d\n", lastDisconnectReason);

  if (authFailSeen) {
    Serial.println("AUTH_FAIL: wrong password.");
    giveUpOnSavedCredentials();
    return;
  }

  if (lastDisconnectReason == WIFI_REASON_NO_AP_FOUND) {
    noApFailCount++;
    Serial.printf("NO_AP_FOUND %d/%d\n", noApFailCount, WIFI_RET_LIMIT);
    if (noApFailCount >= WIFI_RET_LIMIT) {
      giveUpOnSavedCredentials();
      return;
    }
  }

  wifiFlag = WifiState::FAILED;
  wifiRetryLast = millis();
}

// revertToSoftAP = true  : dipanggil dari SoftAP (gagal -> AP dinyalakan lagi)
// revertToSoftAP = false : dipanggil dari kredensial NVS (gagal -> FAILED)
bool connectToTargetWiFi(bool revertToSoftAP) {
  Serial.println("\nConnecting to: " + routerSSID);
  wifiFlag = WifiState::TRYING;
  clearAttemptResult();

  if (revertToSoftAP) WiFi.softAPdisconnect(true);

  if (routerPassword.length() == 0) WiFi.begin(routerSSID.c_str());
  else WiFi.begin(routerSSID.c_str(), routerPassword.c_str());

  unsigned long start = millis();
  while (wifiFlag == WifiState::TRYING && !authFailSeen &&
         millis() - start < TRY_CONNECT_WINDOW) {
    delay(100);
  }

  if (wifiFlag == WifiState::CONNECTED) {
    Serial.println("Connected! IP: " + WiFi.localIP().toString());
    return true;
  }

  Serial.println("Failed to connect.");
  WiFi.disconnect(false);

  if (revertToSoftAP) {
    Serial.println("Reverting to SoftAP...");
    startSoftAP();
    wifiFlag = WifiState::RUNNING_SOFTAP;
  } else {
    wifiFlag = WifiState::FAILED;
  }
  return false;
}

void runSoftAP() {
  WiFiClient client = server.available();
  if (!client) return;

  unsigned long timeout = millis() + 2000;
  while (!client.available() && millis() < timeout) delay(1);

  if (!client.available()) {
    client.stop();
    return;
  }

  String requestLine = client.readStringUntil('\n');
  requestLine.trim();

  int contentLength = 0;
  while (client.connected()) {
    String line = client.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) break;
    if (line.startsWith("Content-Length:")) contentLength = line.substring(15).toInt();
  }

  String body = "";
  if (contentLength > 0) {
    unsigned long start = millis();
    while (body.length() < contentLength && millis() - start < 3000) {
      while (client.available() && body.length() < contentLength) {
        body += (char)client.read();
      }
    }
  }

  // --- ROUTING ---
  if (requestLine.startsWith("GET /style.css")) {
    sendFile(client, "/style.css", "text/css");
  } 
  else if (requestLine.indexOf(".png") > 0) {
    int startIdx = requestLine.indexOf("GET ") + 4;
    int endIdx = requestLine.indexOf(" HTTP");
    String path = requestLine.substring(startIdx, endIdx);
    sendFile(client, path.c_str(), "image/png");
  } 
  else if (requestLine.startsWith("GET /join")) {
    String ssid = getQueryParam(requestLine, "ssid");
    bool isOpen = (getQueryParam(requestLine, "open") == "true");
    renderDetailPage(client, ssid, isOpen);
  } 
  else if (requestLine.startsWith("POST /connect")) {
    routerSSID = getPostValue(body, "ssid");
    routerPassword = getPostValue(body, "password");

    client.println("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\nConnecting...");
    client.flush();
    delay(100);
    client.stop();

    connectToTargetWiFi(true);
  } 
  else if (requestLine.startsWith("GET / ") || requestLine.startsWith("GET /scan")) {
    renderIndexPage(client);
  } 
  else {
    client.println("HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n404");
  }

  if (client.connected()) client.stop();
}

void restoreOfflineChannel() {
  esp_wifi_set_channel(OFFLINE_CHANNEL, WIFI_SECOND_CHAN_NONE);
  active_channel = OFFLINE_CHANNEL;
}

void stopSoftAP() {
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  restoreOfflineChannel();
}

// Dipanggil sekali saat wifiFlag berubah menjadi CONNECTED di loop()
void onRuntimeConnected() {
  active_channel = WiFi.channel();
  noApFailCount = 0;
  hardWifiLost = false;
  WiFi.setAutoReconnect(true);              // samakan dengan jalur boot online
  saveCredentials(routerSSID, routerPassword);  // no-op jika sama dengan yang tersimpan
  Serial.printf("WiFi connected at runtime. Channel: %d\n", active_channel);
}

void handleWifiRetry() {
  switch (wifiFlag) {

    // --- FAILED: retry ke kredensial tersimpan ---
    case WifiState::FAILED:
      if (millis() - wifiRetryLast < WIFI_RET_INTERVAL) break;

      Serial.printf("WiFi retry to %s (NO_AP_FOUND %d/%d)\n",
                    routerSSID.c_str(), noApFailCount, WIFI_RET_LIMIT);
      clearAttemptResult();
      wifiFlag = WifiState::TRYING;
      wifiRetryStart = millis();
      if (routerPassword.length() == 0) WiFi.begin(routerSSID.c_str());
      else WiFi.begin(routerSSID.c_str(), routerPassword.c_str());
      break;

    // --- TRYING: menunggu event GOT_IP atau timeout ---
    case WifiState::TRYING:
      // percobaan berakhir jika ada alasan putus atau timeout
      if (lastDisconnectReason == 0 &&
          millis() - wifiRetryStart < WIFI_RET_TRY_WINDOW) break;
      if (wifiFlag != WifiState::TRYING) break;   // event GOT_IP masuk di sela-sela

      evaluateSavedCredFailure();   // set flag dulu, supaya event putus berikutnya diabaikan
      WiFi.disconnect(false);
      restoreOfflineChannel();
      break;

    // --- NO_REGISTERED: SoftAP sedang OFF ---
    case WifiState::NO_REGISTERED:
      if (millis() - softApPhaseStart < SOFTAP_RET_WINDOW) break;

      if (!LittleFS.begin(true)) {
        Serial.println("LittleFS mount failed. Skipping SoftAP phase.");
        softApPhaseStart = millis();
        break;
      }
      startSoftAP();
      if (!softApServerStarted) {
        server.begin();
        softApServerStarted = true;
      }
      wifiFlag = WifiState::RUNNING_SOFTAP;
      softApPhaseStart = millis();
      Serial.println("SoftAP phase: ON");
      break;

    // --- RUNNING_SOFTAP: SoftAP sedang ON ---
    case WifiState::RUNNING_SOFTAP:
      runSoftAP();
      if (wifiFlag != WifiState::RUNNING_SOFTAP) break;   // runSoftAP berhasil connect

      if (WiFi.softAPgetStationNum() > 0) {
        softApPhaseStart = millis();                      // perpanjang selama ada klien
      } else if (millis() - softApPhaseStart >= SOFTAP_RET_WINDOW) {
        stopSoftAP();
        wifiFlag = WifiState::NO_REGISTERED;
        softApPhaseStart = millis();
        Serial.println("SoftAP phase: OFF");
      }
      break;

    default:
      break;
  }

  if (wifiFlag == WifiState::CONNECTED && lastHandledFlag != WifiState::CONNECTED) {
    onRuntimeConnected();
  }
  lastHandledFlag = wifiFlag;
}

void setupWifi() {
  WiFi.onEvent(onWiFiEvent);

  // 1. Ada kredensial tersimpan -> coba connect
  String savedSSID, savedPass;
  if (loadCredentials(savedSSID, savedPass)) {
    routerSSID = savedSSID;
    routerPassword = savedPass;
    connectToTargetWiFi(false);   // hasil: CONNECTED atau FAILED
    if (wifiFlag == WifiState::FAILED) {   // kegagalan saat boot dihitung sebagai percobaan ke-1
      evaluateSavedCredFailure();
    }
    return;
  }

  // 2. Tidak ada -> SoftAP
  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS mount failed!");
    wifiFlag = WifiState::NO_REGISTERED;
    return;
  }

  wifiFlag = WifiState::RUNNING_SOFTAP;
  startSoftAP();
  server.begin();
  softApServerStarted = true;
  Serial.println("Web server ready.");

  unsigned long softAPStart = millis();
  while (wifiFlag == WifiState::RUNNING_SOFTAP &&
         millis() - softAPStart < SOFTAP_WINDOW) {
    runSoftAP();
    // perpanjang window selama ada klien terhubung ke AP
    if (WiFi.softAPgetStationNum() > 0) softAPStart = millis();
  }

  if (wifiFlag == WifiState::CONNECTED) {
    saveCredentials(routerSSID, routerPassword);
  } else {
    wifiFlag = WifiState::NO_REGISTERED;
  }
}

// Mode offline: tanpa router, ESP-NOW tetap jalan di channel tetap
void goOffline() {
  WiFi.softAPdisconnect(true);
  WiFi.setAutoReconnect(false);   // cegah radio pindah channel diam-diam
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(false);
  esp_wifi_set_channel(OFFLINE_CHANNEL, WIFI_SECOND_CHAN_NONE);
  active_channel = OFFLINE_CHANNEL;
  Serial.printf("Offline mode, ESP-NOW channel: %d\n", active_channel);
}

/* =====================================================
   SLAVE DISCOVERY
   ===================================================== */

void onDiscSlave(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  // Check if the message type is incorrectly assigned to the data
  // So it is actually not a search_master data
  if (len != sizeof(search_master)) {
    Serial.println("Invalid search_master size.");
    return;
  }

  // Create search message
  search_master searchMessage;

  memcpy(&searchMessage, incomingData, sizeof(searchMessage));

  Serial.println("\n==============================");
  Serial.println("SLAVE DISCOVERY RECEIVED");
  Serial.println("==============================");

  Serial.print("Slave MAC: ");
  printMac(info->src_addr);
  Serial.println();

  Serial.printf(
    "Slave type: %s\n",
    searchMessage.slaveType
  );

  // Already registered in RAM (e.g. slave lost master and re-broadcasted):
  // resend confirmation with the same ID, otherwise the slave waits forever
  for (const auto &s : slaves) {
    if (memcmp(s.mac, info->src_addr, 6) == 0) {
      Serial.println("Slave already registered. Resending confirmation.");
      sendConfirm(s.mac, s.slaveID);
      return;
    }
  }

  // Check NVS list: reuse the saved ID, or allocate a new one
  int savedID = isSlaveSaved(info->src_addr);
  bool isNewSlave = (savedID < 0);
  int assignedID = savedID;

  if (isNewSlave) {
    assignedID = getNextSlaveID();
    if (assignedID < 0) {
      Serial.println("Slave ID space is full.");
      return;
    }
  }

  // Try to add slave as a peer
  if (!addSlavePeer(info->src_addr)) {
    Serial.println("Could not register Slave.");
    return;
  }

  // New slave: persist to NVS (only after the peer was added successfully)
  if (isNewSlave && !saveSlave((uint8_t)assignedID, info->src_addr)) {
    Serial.println("Failed to save slave to NVS.");
    return;
  }

  // Store the information of the slave in RAM
  SlaveInfo newSlave = {};
  memcpy(newSlave.mac, info->src_addr, 6);
  newSlave.slaveID = (uint8_t)assignedID;
  newSlave.slaveType = String(searchMessage.slaveType);
  slaves.push_back(newSlave);

  Serial.printf("Registered Slave #%d (%s)\n", newSlave.slaveID, isNewSlave ? "new" : "saved");
  sendConfirm(newSlave.mac, newSlave.slaveID);
}

/* =====================================================
   SENSOR READING HANDLER
   ===================================================== */

// " (timestamp)" if this reqTime belongs to the current cycle and the clock is valid, else " (n/a)"
void printReqTimeStamp(uint32_t reqTime) {
  char buf[48];
  if (reqTime == cycleReqTime && formatTimestamp(cycleReqEpoch, buf, sizeof(buf))) {
    Serial.printf(" (%s)", buf);
  } else {
    Serial.print(" (n/a)");
  }
}

void onRecvReading(RxReading &rItem) {
  int regID = findSlaveID(rItem.srcAddr);
  if (regID < 0) {
    Serial.println("Reading from unregistered MAC. Dropped.");
    return;
  }

  // jangan percaya terminator dari pengirim
  rItem.pkt.slaveType[sizeof(rItem.pkt.slaveType) - 1] = '\0';
  rItem.pkt.reportBuffer[sizeof(rItem.pkt.reportBuffer) - 1] = '\0';

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, rItem.pkt.reportBuffer);
  if (err) {
    Serial.printf("Invalid report JSON: %s\n", err.c_str());
    return;
  }
  JsonObject obj = doc.as<JsonObject>();

  Serial.println("\n==============================");
  Serial.println("SLAVE READING RECEIVED");
  Serial.println("==============================");
  Serial.printf("Slave type: %s\n", rItem.pkt.slaveType);
  Serial.printf("Slave ID: %d\n", rItem.pkt.slaveID);

  for (JsonPair kv : obj) {
    Serial.print(kv.key().c_str());
    Serial.print(": ");
    serializeJson(kv.value(), Serial);
    if (strcmp(kv.key().c_str(), "reqTime") == 0) {
      printReqTimeStamp(kv.value().as<uint32_t>());
    }
    Serial.println();
  }

  collectReading(regID, obj);

  char line[17];
  snprintf(line, sizeof(line), "Slave #%d", rItem.pkt.slaveID);
  printDoubleLog("Received from:", line);   // tanpa delay
}

void processReadingQueue() {
  RxReading item;
  while (xQueueReceive(readingQueue, &item, 0) == pdTRUE) {
    onRecvReading(item);
  }
}

/* =====================================================
   ESP-NOW RECEIVE CALLBACK
   ===================================================== */

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  Serial.printf("\nReceived data from " MACSTR " | Length: %d\n", MAC2STR(info->src_addr), len);

  // Packet too short for it to be a message from slave
  if (len < 7) {
    Serial.println("Packet too short.");
    return;
  }

  // Get the message type of the incoming message from slave
  uint8_t msgType;
  memcpy(&msgType, incomingData + 6, sizeof(msgType));

  Serial.printf("Message type: %d\n", msgType);

  // Call appropriate handler based on the message type
  switch (msgType) {
    case MSG_SEARCH_MASTER:
      onDiscSlave(info, incomingData, len);
      break;

    case MSG_SLAVE_READING:
      enqueueReading(info->src_addr, incomingData, len);
      break;

    case MSG_SLAVE_COMMAND_ACK:
    case MSG_SLAVE_COMMAND_STAT:
      enqueueCmdReply(info->src_addr, incomingData, len);
      break;

    default:
      Serial.println("Unknown message type.");
      break;
  }
}

// =====================================================
// CLOUD (RTDB lewat REST)
// =====================================================

bool loadCloudConfig() {
  cloudCfg = CloudConfig();

  File f = LittleFS.open(ENV_PATH, "r");
  if (!f) {
    Serial.println("Cloud: " ENV_PATH " not found. Upload disabled.");
    return false;
  }

  bool first = true;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    if (first) {                          // buang BOM UTF-8 jika ada
      if (line.startsWith("\xEF\xBB\xBF")) line.remove(0, 3);
      first = false;
    }
    line.trim();                          // buang \r (CRLF Windows) dan spasi
    if (line.length() == 0 || line[0] == '#') continue;

    int eq = line.indexOf('=');
    if (eq <= 0) continue;
    String key = line.substring(0, eq);   key.trim();
    String val = line.substring(eq + 1);  val.trim();
    if (val.length() >= 2 && val[0] == '"' && val[val.length() - 1] == '"') {
      val = val.substring(1, val.length() - 1);
    }

    if (key == "FIREBASE_API_KEY")          cloudCfg.apiKey = val;
    else if (key == "FIREBASE_DATABASE_URL") cloudCfg.dbUrl = val;
    else if (key == "DEVICE_EMAIL")          cloudCfg.email = val;
    else if (key == "DEVICE_PASSWORD")       cloudCfg.password = val;
  }
  f.close();

  while (cloudCfg.dbUrl.endsWith("/")) cloudCfg.dbUrl.remove(cloudCfg.dbUrl.length() - 1);

  cloudCfg.valid = cloudCfg.apiKey.length() > 0 &&
                   cloudCfg.dbUrl.startsWith("https://") &&
                   cloudCfg.email.length() > 0 &&
                   cloudCfg.password.length() > 0;

  Serial.printf("Cloud: config %s\n", cloudCfg.valid ? "loaded" : "INCOMPLETE. Upload disabled.");
  return cloudCfg.valid;
}

// Login email/password -> idToken. Backoff mencegah login berulang saat kredensial salah.
bool cloudSignIn() {
  if (cloudRetryDelay != 0 && millis() - cloudLastFail < cloudRetryDelay) return false;

  WiFiClientSecure client;
  client.setInsecure();   // TIDAK memverifikasi sertifikat server (keputusan sementara)
  HTTPClient http;
  http.setConnectTimeout(CLOUD_HTTP_TIMEOUT);
  http.setTimeout(CLOUD_HTTP_TIMEOUT);

  String url = String("https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=")
               + cloudCfg.apiKey;
  if (!http.begin(client, url)) {
    cloudLastFail = millis();
    cloudRetryDelay = SIGNIN_RETRY_MS;
    return false;
  }
  http.addHeader("Content-Type", "application/json");

  JsonDocument req;
  req["email"] = cloudCfg.email;
  req["password"] = cloudCfg.password;
  req["returnSecureToken"] = true;
  String body;
  serializeJson(req, body);

  int code = http.POST(body);
  String resp = (code > 0) ? http.getString() : String();
  http.end();

  JsonDocument res;
  if (code == 200 && !deserializeJson(res, resp)) {
    const char *tok = res["idToken"] | "";
    long expiresIn = String(res["expiresIn"] | "3600").toInt();
    if (tok[0] != '\0') {
      cloudToken = tok;
      long ttl = expiresIn - TOKEN_MARGIN_S;
      if (ttl < 60) ttl = 60;
      cloudTokenTtlMs = (unsigned long)ttl * 1000UL;
      cloudTokenAt = millis();
      cloudRetryDelay = 0;
      Serial.println("Cloud: signed in.");
      return true;
    }
  }

  res.clear();
  deserializeJson(res, resp);
  Serial.printf("Cloud: sign-in failed (HTTP %d): %s\n", code, (const char *)(res["error"]["message"] | "-"));
  cloudLastFail = millis();
  cloudRetryDelay = (code == 400) ? SIGNIN_BAD_CRED_MS : SIGNIN_RETRY_MS;
  return false;
}

// PATCH <path>.json. true on HTTP 200/204. httpCode (optional) receives the HTTP status (0 = never sent).
// resetAuthOn401 = true  : /latest. A 401 clears the token and starts the sign-in backoff.
// resetAuthOn401 = false : /history. A 401 can be a rules rejection, so it must not disturb the token or block /latest.
// Generic RTDB REST call. pathQuery starts with "/", e.g. "/latest.json?print=silent".
// Returns the HTTP code, or a negative number on a transport/auth problem.
// 401 handling is the same as before: drop the token and back off.
int cloudHttp(const char *method, const String &pathQuery, const char *body, String *resp) {
  bool tokenOk = cloudToken.length() > 0 && (millis() - cloudTokenAt) < cloudTokenTtlMs;
  if (!tokenOk && !cloudSignIn()) return -1000;

  HTTPClient http;
  http.setConnectTimeout(CLOUD_HTTP_TIMEOUT);
  http.setTimeout(CLOUD_HTTP_TIMEOUT);

  String url = cloudCfg.dbUrl + pathQuery + (pathQuery.indexOf('?') >= 0 ? "&auth=" : "?auth=") + cloudToken;
  if (!http.begin(dbClient, url)) {
    dbClient.stop();
    return -1001;
  }
  http.addHeader("Content-Type", "application/json");

  unsigned long t0 = millis();
  int code = http.sendRequest(method, (uint8_t *)body, body ? strlen(body) : 0);

  // 204/304 have no body and no Content-Length: getString() would block until the server
  // closes the keep-alive connection (~75 s). Never read it.
  if (resp && code > 0 && code != 204 && code != 304) *resp = http.getString();
  http.end();

  unsigned long dt = millis() - t0;
  if (dt > CMD_POLL_INTERVAL) Serial.printf("Cloud: slow request %s %s: %lu ms (HTTP %d)\n", method, pathQuery.c_str(), dt, code);

  if (code < 0) dbClient.stop();   // broken connection -> reopened on the next request
  if (code == 401) {
    // 401 may mean expired token OR denied by rules; do not sign in every cycle
    cloudToken = "";
    cloudLastFail = millis();
    cloudRetryDelay = SIGNIN_RETRY_MS;
  }
  return code;
}

// PATCH /latest.json. true if succeeded.
bool cloudPatchLatest(const char *payload) {
  String err;
  int code = cloudHttp("PATCH", "/latest.json?print=silent", payload, &err);
  if (code == 200 || code == 204) {
    Serial.println("Cloud: PATCH latest succeeded");
    return true;
  }
  Serial.printf("Cloud: PATCH latest failed (HTTP %d) %s\n", code, err.c_str());
  return false;
}

// ---- master -> slave forwarding (runs in loop()) ----

static void sendCommandToSlave(const CmdEntry &c) {
  const uint8_t *mac = nullptr;
  for (const auto &s : slaves) {
    if (s.slaveID == c.slaveNum) { mac = s.mac; break; }
  }
  if (mac == nullptr) {
    reportCommandStatus(c.slaveNum, c.cmdID, CMD_ST_FAILED, CMD_RS_SLAVE_NOT_REGISTERED);
    return;
  }

  master_command m = {};
  WiFi.macAddress(m.srcAddr);
  m.msgType = MSG_MASTER_COMMAND;
  memcpy(m.dstAddr, mac, 6);
  m.slaveID = c.slaveNum;
  m.cmdID = c.cmdID;
  m.cmdType = c.cmdType;

  switch (c.cmdType) {
    case CMD_TIMED_INSTANT:
      snprintf(m.commandBuffer, sizeof(m.commandBuffer), "{\"actuator\":\"pump\"}");
      break;
    case CMD_INSTANT_CHANGE:
      snprintf(m.commandBuffer, sizeof(m.commandBuffer), "{\"reservoir\":\"%s\"}",
               c.attr == CMD_RES_FERT ? "fert" : "water");
      break;
    default:   // CMD_DEACTIVATION: no attributes
      snprintf(m.commandBuffer, sizeof(m.commandBuffer), "{}");
      break;
  }

  esp_err_t r = esp_now_send(mac, (uint8_t *)&m, sizeof(m));
  Serial.printf("Command #%u (type %u) -> slave%u, try %u: %s\n",
                c.cmdID, c.cmdType, c.slaveNum, c.tries, esp_err_to_name(r));
}

// Send (or resend) commands that were not acked yet; give up after CMD_SEND_MAX sends.
void cmdForwardStep() {
  for (int i = 0; i < CMD_TABLE_MAX; i++) {
    CmdEntry snap = {};
    bool send = false;
    bool gaveUp = false;

    xSemaphoreTake(cmdMutex, portMAX_DELAY);
    CmdEntry &e = cmdTable[i];
    if (e.used && e.status == CMD_ST_TRANSFERRING) {
      unsigned long now = millis();
      if (e.tries == 0 || now - e.lastSendMs >= CMD_ACK_TIMEOUT_MS) {
        if (e.tries >= CMD_SEND_MAX) {
          cmdApply(e, CMD_ST_FAILED, CMD_RS_SLAVE_NO_ACK);
          snap = e;
          gaveUp = true;
        } else {
          e.tries++;
          e.lastSendMs = now;
          snap = e;
          send = true;
        }
      }
    }
    xSemaphoreGive(cmdMutex);

    if (gaveUp) Serial.printf("Command #%u: no ack from slave%u -> failed / slave_no_ack\n", snap.cmdID, snap.slaveNum);
    if (send) sendCommandToSlave(snap);
  }
}

// ack -> sent; stat -> done / failed
static void onCmdReply(const RxCmdReply &r) {
  int slaveNum = findSlaveID(r.srcAddr);
  if (slaveNum < 0) {
    Serial.println("Command reply from unregistered MAC. Dropped.");
    return;
  }

  if (r.data[6] == MSG_SLAVE_COMMAND_ACK) {
    if (r.len != sizeof(slave_command_ack)) { Serial.println("Invalid slave_command_ack size."); return; }
    slave_command_ack a;
    memcpy(&a, r.data, sizeof(a));
    if (reportCommandStatus((uint8_t)slaveNum, a.cmdID, CMD_ST_SENT, CMD_RS_NONE)) {
      Serial.printf("Command #%u acked by slave%d\n", a.cmdID, slaveNum);
    }
  }
  else if (r.data[6] == MSG_SLAVE_COMMAND_STAT) {
    if (r.len != sizeof(slave_command_stat)) { Serial.println("Invalid slave_command_stat size."); return; }
    slave_command_stat s;
    memcpy(&s, r.data, sizeof(s));
    s.commandBuffer[sizeof(s.commandBuffer) - 1] = '\0';   // do not trust the sender's terminator

    uint8_t status = CMD_ST_DONE, reason = CMD_RS_NONE;
    if (s.cmdStatus == CMD_ST_FAILED) {
      JsonDocument d;
      deserializeJson(d, s.commandBuffer);
      status = CMD_ST_FAILED;
      reason = (strcmp(d["reason"] | "", "interrupted") == 0) ? CMD_RS_SLAVE_INTERRUPTED
                                                                : CMD_RS_SLAVE_REJECTED;
    } else if (s.cmdStatus != CMD_ST_DONE) {
      Serial.printf("Unknown cmdStatus %u from slave%d\n", s.cmdStatus, slaveNum);
      return;
    }
    // a repeated stat is ignored by reportCommandStatus (status only moves forward);
    // a stat without a preceding ack (lost ack) also works: it implies the ack
    if (reportCommandStatus((uint8_t)slaveNum, s.cmdID, status, reason)) {
      Serial.printf("Command #%u from slave%d: %s%s%s\n", s.cmdID, slaveNum, CMD_STATUS_STR[status],
                    reason ? " / " : "", CMD_REASON_STR[reason]);
    }
  }
}

void processCmdReplyQueue() {
  RxCmdReply item;
  while (xQueueReceive(cmdReplyQueue, &item, 0) == pdTRUE) {
    onCmdReply(item);
  }
}

void cloudTask(void *) {
  dbClient.setInsecure();   // TIDAK memverifikasi sertifikat server (keputusan sementara)
  bool reported = false;

  for (;;) {
    // status updates first: small and time-critical (the dashboard shows them)
    if (wifiFlag == WifiState::CONNECTED) cmdFlushStatus();

    // then wait briefly for an aggregate to upload
    char *payload = nullptr;
    if (xQueueReceive(cloudQueue, &payload, pdMS_TO_TICKS(CMD_TASK_TICK_MS)) == pdTRUE && payload != nullptr) {
      if (wifiFlag == WifiState::CONNECTED && cloudPatchLatest(payload) && !reported) {
        reported = true;
        Serial.printf("Cloud: first upload OK. Task stack free: %u bytes\n",
                      (unsigned)uxTaskGetStackHighWaterMark(NULL));
      }
      free(payload);
    }

    cloudCommandStep();
  }
}

// =====================================================
// COMMANDS (RTDB -> master). Everything here runs in cloudTask,
// except reportCommandStatus() which stage 3 calls from loop().
// =====================================================

// Stage 3 calls this for sent / done / failed. A status only moves forward.
bool reportCommandStatus(uint8_t slaveNum, uint8_t cmdID, uint8_t status, uint8_t reason) {
  if (cmdMutex == NULL) return false;
  bool ok = false;
  xSemaphoreTake(cmdMutex, portMAX_DELAY);
  for (auto &e : cmdTable) {
    if (!e.used || e.cmdID != cmdID || e.slaveNum != slaveNum) continue;
    if (e.status < CMD_ST_DONE && status > e.status) {
      e.status = status;
      e.reason = reason;
      e.changedMs = millis();
      e.lastTryMs = millis() - CMD_STATUS_RETRY_MS;   // due immediately
      ok = true;
    }
    break;
  }
  xSemaphoreGive(cmdMutex);
  return ok;
}

// mutex must be held
static void cmdApply(CmdEntry &e, uint8_t status, uint8_t reason) {
  e.status = status;
  e.reason = reason;
  e.changedMs = millis();
  e.lastTryMs = millis() - CMD_STATUS_RETRY_MS;
}

// mutex must be held. 0 = none free.
static uint8_t cmdAllocID() {
  for (int n = 0; n < 255; n++) {
    cmdNextID = (cmdNextID % 255) + 1;   // 1..255
    bool inUse = false;
    for (const auto &e : cmdTable) {
      if (e.used && e.cmdID == cmdNextID) { inUse = true; break; }
    }
    if (!inUse) return cmdNextID;
  }
  return 0;
}

static bool registeredSlaveType(uint8_t num, String &type) {
  for (const auto &s : slaves) {
    if (s.slaveID == num) { type = s.slaveType; return true; }
  }
  return false;
}

// PATCH /commands/slaveN/<key>: cmdStatus (+ failReason when failed)
static bool cloudPatchStatus(uint8_t slaveNum, const char *key, uint8_t status, uint8_t reason) {
  char path[96];
  snprintf(path, sizeof(path), "/commands/slave%u/%s.json?print=silent", slaveNum, key);

  char body[96];
  if (status == CMD_ST_FAILED && reason != CMD_RS_NONE) {
    snprintf(body, sizeof(body), "{\"cmdStatus\":\"%s\",\"failReason\":\"%s\"}",
             CMD_STATUS_STR[status], CMD_REASON_STR[reason]);
  } else {
    snprintf(body, sizeof(body), "{\"cmdStatus\":\"%s\"}", CMD_STATUS_STR[status]);
  }

  String err;
  int code = cloudHttp("PATCH", path, body, &err);
  if (code == 200 || code == 204) return true;
  Serial.printf("Cloud: command %s status update failed (HTTP %d) %s\n", key, code, err.c_str());
  return false;
}

// Decide what happens to one "waiting" command and put it in the table.
// Called for every command returned by the poll; already-known keys are ignored.
static void cmdIntake(uint8_t slaveNum, const char *key, JsonObject c) {
  if (strlen(key) >= CMD_KEY_LEN) return;

  // 1. parse and validate (before taking the mutex)
  uint8_t type = 0, attr = 0;
  bool valid = true;
  const char *typeStr = c["cmdType"] | "";
  if (strcmp(typeStr, "timed_instant") == 0) {
    type = CMD_TIMED_INSTANT;
    attr = CMD_ACT_PUMP;
    valid = strcmp(c["actuator"] | "", "pump") == 0;
  } else if (strcmp(typeStr, "instant_change") == 0) {
    type = CMD_INSTANT_CHANGE;
    const char *r = c["reservoir"] | "";
    if (strcmp(r, "water") == 0) attr = CMD_RES_WATER;
    else if (strcmp(r, "fert") == 0) attr = CMD_RES_FERT;
    else valid = false;
  } else if (strcmp(typeStr, "deactivation") == 0) {
    type = CMD_DEACTIVATION;
  } else {
    valid = false;
  }

  String slaveType;
  bool registered = registeredSlaveType(slaveNum, slaveType);
  int64_t createdAt = c["createdAt"].as<int64_t>();            // ms epoch (server)
  int64_t nowMs = (int64_t)time(nullptr) * 1000;

  uint8_t status = CMD_ST_TRANSFERRING, reason = CMD_RS_NONE;
  if (!valid || (type == CMD_INSTANT_CHANGE && registered && !slaveType.equalsIgnoreCase("irrigation"))) {
    status = CMD_ST_FAILED;
    reason = CMD_RS_UNSUPPORTED_TYPE;
  } else if (createdAt <= 0 || nowMs - createdAt > CMD_STALE_MS) {
    status = CMD_ST_FAILED;
    reason = CMD_RS_STALE;
  } else if (!registered) {
    if (millis() < CMD_BOOT_GRACE_MS) return;   // slave may still re-register; stay waiting
    status = CMD_ST_FAILED;
    reason = CMD_RS_SLAVE_NOT_REGISTERED;
  }

  // 2. insert into the table
  xSemaphoreTake(cmdMutex, portMAX_DELAY);

  CmdEntry *slot = nullptr;
  bool known = false;
  for (auto &e : cmdTable) {
    if (e.used && strcmp(e.key, key) == 0) { known = true; break; }
    if (!e.used && slot == nullptr) slot = &e;
  }

  if (!known) {
    if (slot == nullptr) {
      Serial.printf("Command table full. %s stays waiting.\n", key);
    } else {
      uint8_t id = (status == CMD_ST_FAILED) ? 0 : cmdAllocID();
      *slot = CmdEntry{};
      slot->used = true;
      strncpy(slot->key, key, CMD_KEY_LEN - 1);
      slot->slaveNum = slaveNum;
      slot->cmdID = id;
      slot->cmdType = type;
      slot->attr = attr;
      slot->synced = CMD_ST_WAITING;     // what RTDB holds right now
      cmdApply(*slot, status, reason);
      Serial.printf("Command %s (slave%u, type %u): %s%s%s\n", key, slaveNum, type,
                    CMD_STATUS_STR[status], reason ? " / " : "", CMD_REASON_STR[reason]);
    }
  }

  xSemaphoreGive(cmdMutex);
}

static int cmpKey(const void *a, const void *b) {
  return strcmp(*(const char *const *)a, *(const char *const *)b);
}

// One GET per saved slave: waiting commands, oldest first.
static void cloudPollWaiting() {
  size_t n = savedSlaves.size();   // elements below n are stable (vector has reserved capacity)
  for (size_t i = 0; i < n; i++) {
    if (wifiFlag != WifiState::CONNECTED) return;
    uint8_t slaveNum = savedSlaves[i].slaveID;

    char path[120];
    snprintf(path, sizeof(path),
             "/commands/slave%u.json?orderBy=%%22cmdStatus%%22&equalTo=%%22waiting%%22&limitToFirst=5",
             slaveNum);

    String resp;
    int code = cloudHttp("GET", path, nullptr, &resp);
    if (code != 200) {
      Serial.printf("Cloud: poll slave%u failed (HTTP %d)\n", slaveNum, code);
      continue;
    }

    JsonDocument doc;
    if (deserializeJson(doc, resp) || !doc.is<JsonObject>()) continue;   // "null" = nothing waiting

    // push-keys sort chronologically; do not rely on JSON member order
    const char *keys[5];
    size_t k = 0;
    for (JsonPair kv : doc.as<JsonObject>()) {
      if (k < 5) keys[k++] = kv.key().c_str();
    }
    qsort(keys, k, sizeof(keys[0]), cmpKey);
    for (size_t j = 0; j < k; j++) {
      cmdIntake(slaveNum, keys[j], doc[keys[j]].as<JsonObject>());
    }
    cmdFlushStatus();   // mark freshly fetched commands right away
  }
}

// Once per boot: commands left transferring/sent in RTDB have no owner anymore.
// Returns true when finished (so waiting commands may be fetched); false -> try again later.
static bool cloudCleanupOrphans() {
  String resp;
  if (cloudHttp("GET", "/commands.json?shallow=true", nullptr, &resp) != 200) return false;

  JsonDocument slavesDoc;
  if (deserializeJson(slavesDoc, resp)) return false;
  if (!slavesDoc.is<JsonObject>()) return true;   // no commands at all

  static const char *const orphanStates[] = {"transferring", "sent"};
  for (JsonPair sp : slavesDoc.as<JsonObject>()) {
    const char *slaveKey = sp.key().c_str();
    if (strncmp(slaveKey, "slave", 5) != 0) continue;
    uint8_t slaveNum = (uint8_t)atoi(slaveKey + 5);
    if (slaveNum == 0) continue;

    for (const char *st : orphanStates) {
      String path = String("/commands/") + slaveKey +
                    ".json?orderBy=%22cmdStatus%22&equalTo=%22" + st + "%22";
      String r;
      if (cloudHttp("GET", path, nullptr, &r) != 200) return false;

      JsonDocument d;
      if (deserializeJson(d, r) || !d.is<JsonObject>()) continue;
      for (JsonPair cp : d.as<JsonObject>()) {
        if (!cloudPatchStatus(slaveNum, cp.key().c_str(), CMD_ST_FAILED, CMD_RS_MASTER_RESTART)) return false;
        Serial.printf("Orphan command %s (slave%u, was %s) -> failed / master_restart\n",
                      cp.key().c_str(), slaveNum, st);
      }
    }
  }
  return true;
}

// Push status differences to RTDB; free finished entries; drop updates that never got through.
static void cmdFlushStatus() {
  int attempts = 0;
  for (int i = 0; i < CMD_TABLE_MAX && attempts < CMD_FLUSH_PER_STEP; i++) {
    CmdEntry snap = {};
    bool need = false;

    xSemaphoreTake(cmdMutex, portMAX_DELAY);
    CmdEntry &e = cmdTable[i];
    if (e.used) {
      unsigned long now = millis();
      if (e.status == e.synced) {
        if (e.status >= CMD_ST_DONE) e.used = false;   // terminal and already in RTDB
      } else if (now - e.changedMs > CMD_STATUS_MAX_AGE_MS) {
        Serial.printf("Command %s: status update dropped (timeout).\n", e.key);
        e.used = false;
      } else if (now - e.lastTryMs >= CMD_STATUS_RETRY_MS) {
        e.lastTryMs = now;
        snap = e;
        need = true;
      }
    }
    xSemaphoreGive(cmdMutex);
    if (!need) continue;

    attempts++;
    if (!cloudPatchStatus(snap.slaveNum, snap.key, snap.status, snap.reason)) continue;

    xSemaphoreTake(cmdMutex, portMAX_DELAY);
    CmdEntry &c = cmdTable[i];
    if (c.used && c.cmdID == snap.cmdID && strcmp(c.key, snap.key) == 0) {
      c.synced = snap.status;   // if status moved on meanwhile, the next flush sends the newer one
      if (c.status == c.synced && c.status >= CMD_ST_DONE) c.used = false;
    }
    xSemaphoreGive(cmdMutex);
    Serial.printf("Command %s -> %s\n", snap.key, CMD_STATUS_STR[snap.status]);
  }
}

// A command that never gets a report from the slave must not occupy the table forever.
static void cmdExpireInflight() {
  xSemaphoreTake(cmdMutex, portMAX_DELAY);
  unsigned long now = millis();
  for (auto &e : cmdTable) {
    if (e.used && e.status < CMD_ST_DONE && e.status == e.synced &&
        now - e.changedMs > CMD_INFLIGHT_MAX_MS) {
      Serial.printf("Command %s: no report from slave. -> failed / slave_timeout\n", e.key);
      cmdApply(e, CMD_ST_FAILED, CMD_RS_SLAVE_TIMEOUT);
    }
  }
  xSemaphoreGive(cmdMutex);
}

#ifdef DUMMY_COMMAND_FLOW
// Stand-in for stage 3: pretend the slave received and executed the command.
static void cmdDummyTick() {
  xSemaphoreTake(cmdMutex, portMAX_DELAY);
  unsigned long now = millis();
  for (auto &e : cmdTable) {
    if (!e.used || e.status != e.synced) continue;   // wait until the previous status is in RTDB
    if (e.status == CMD_ST_TRANSFERRING && now - e.changedMs >= DUMMY_SENT_MS) cmdApply(e, CMD_ST_SENT, CMD_RS_NONE);
    else if (e.status == CMD_ST_SENT && now - e.changedMs >= DUMMY_DONE_MS) cmdApply(e, CMD_ST_DONE, CMD_RS_NONE);
  }
  xSemaphoreGive(cmdMutex);
}
#endif

// One step of the command path; called every cloudTask iteration.
static void cloudCommandStep() {
  if (wifiFlag != WifiState::CONNECTED) return;
  if (!ntpSynced) return;

  static unsigned long lastPoll = 0;
  static bool cleaned = false;
  static bool stackLogged = false;

  cmdExpireInflight();
#ifdef DUMMY_COMMAND_FLOW
  cmdDummyTick();
#endif
  cmdFlushStatus();

  // Age checks need a valid clock. Without it nothing is fetched (commands stay waiting).
  if (!isTimeValid()) return;
  if (millis() - lastPoll < CMD_POLL_INTERVAL) return;
  lastPoll = millis();

  if (!cleaned) {
    cleaned = cloudCleanupOrphans();
    if (!cleaned) return;
    Serial.println("Cloud: orphan command cleanup done.");
  }

  cloudPollWaiting();

  if (!stackLogged) {
    stackLogged = true;
    Serial.printf("Cloud: first command poll done. Task stack free: %u bytes\n",
                  (unsigned)uxTaskGetStackHighWaterMark(NULL));
  }
}


// =====================================================
// HISTORY AGGREGATION (per slave, per wall-clock bucket)
// =====================================================

HistSlave histSlaves[HIST_MAX_SLAVES];  // zero-initialised (static storage)

static float histRound2(float x) { return roundf(x * 100.0f) / 100.0f; }

static float histMedian(float *a, uint16_t n) {
  std::sort(a, a + n);
  return (n & 1) ? a[n / 2] : (a[n / 2 - 1] + a[n / 2]) / 2.0f;
}

static HistSlave *histSlot(uint8_t id) {
  HistSlave *freeSlot = nullptr;
  for (auto &h : histSlaves) {
    if (h.slaveID == id) return &h;
    if (h.slaveID == 0 && freeSlot == nullptr) freeSlot = &h;
  }
  if (freeSlot) freeSlot->slaveID = id;
  return freeSlot;                      // nullptr when all slots are used
}

static HistField *histField(HistSlave &h, const char *key, bool isBool) {
  for (uint8_t i = 0; i < h.nFields; i++) {
    if (strncmp(h.f[i].key, key, HIST_KEY_LEN - 1) == 0) return &h.f[i];
  }
  if (h.nFields >= HIST_MAX_FIELDS) return nullptr;
  HistField &f = h.f[h.nFields++];
  strncpy(f.key, key, HIST_KEY_LEN - 1);
  f.key[HIST_KEY_LEN - 1] = '\0';
  f.isBool = isBool;
  f.n = 0;
  return &f;
}

static void histReset(HistSlave &h) {
  h.samples = 0;
  h.bucketStart = 0;
  for (uint8_t i = 0; i < h.nFields; i++) h.f[i].n = 0;
}

static void histPrint(const HistSlave &h, const HistRecord &r) {
  char ts[48] = "n/a";
  formatTimestamp((time_t)r.bucketStart, ts, sizeof(ts));
  Serial.printf("History: slave%u bucket %s (epoch %lu) n=%u, queued %u/%u\n",
                h.slaveID, ts, (unsigned long)r.bucketStart, r.n,
                h.count, (unsigned)HISTORY_QUEUE_MAX);
  for (uint8_t i = 0; i < h.nFields; i++) {
    if (isnan(r.val[i])) continue;
    Serial.printf("  %s%s: %.2f\n", h.f[i].key, h.f[i].isBool ? "_frac" : "", r.val[i]);
  }
}

// Aggregate the open bucket into one record and push it to the ring
static void histClose(HistSlave &h) {
  if (h.samples == 0) { histReset(h); return; }

  if (h.ring == nullptr) {
    h.ring = (HistRecord *)malloc(sizeof(HistRecord) * HISTORY_QUEUE_MAX);
    if (h.ring == nullptr) {
      Serial.printf("History: slave%u out of memory. Bucket dropped.\n", h.slaveID);
      histReset(h);
      return;
    }
  }

  if (h.count == HISTORY_QUEUE_MAX) {
    Serial.printf("History: slave%u queue full. Oldest record dropped.\n", h.slaveID);
  }

  HistRecord &r = h.ring[h.head];
  r.bucketStart = h.bucketStart;
  r.n = h.samples;
  for (uint8_t i = 0; i < HIST_MAX_FIELDS; i++) r.val[i] = NAN;

  for (uint8_t i = 0; i < h.nFields; i++) {
    HistField &f = h.f[i];
    if (f.n == 0) continue;
    if (f.isBool) {
      float sum = 0;
      for (uint16_t j = 0; j < f.n; j++) sum += f.v[j];
      r.val[i] = histRound2(sum / f.n);
    } else {
      r.val[i] = histRound2(histMedian(f.v, f.n));
    }
  }

  h.head = (h.head + 1) % HISTORY_QUEUE_MAX;
  if (h.count < HISTORY_QUEUE_MAX) h.count++;

  histPrint(h, r);
  histReset(h);
}

// Called from collectReading() for every valid reading of the current cycle
void histAddReading(int id, JsonObject obj) {
  static bool clockWarned = false;
  if (cycleReqEpoch < (time_t)MIN_VALID_EPOCH) {
    if (!clockWarned) {
      Serial.println("History: clock not valid. Readings skipped.");
      clockWarned = true;
    }
    return;
  }
  clockWarned = false;

  HistSlave *h = histSlot((uint8_t)id);
  if (h == nullptr) {
    Serial.println("History: no free slave slot.");
    return;
  }
  if (h->lastCycle == cycleCounter) return;   // duplicate reply in the same cycle

  uint32_t bucket = ((uint32_t)cycleReqEpoch / HIST_BUCKET_S) * HIST_BUCKET_S;

  if (h->samples > 0 && bucket < h->bucketStart) {
    Serial.printf("History: slave%u reading older than open bucket. Ignored.\n", h->slaveID);
    return;
  }
  if (h->samples > 0 && bucket > h->bucketStart) histClose(*h);
  if (h->samples >= HIST_MAX_SAMPLES) {
    Serial.printf("History: slave%u bucket sample overflow. Reading skipped.\n", h->slaveID);
    return;
  }

  if (h->samples == 0) h->bucketStart = bucket;
  h->lastCycle = cycleCounter;
  h->samples++;

  for (JsonPair kv : obj) {
    const char *k = kv.key().c_str();
    if (strcmp(k, "reqTime") == 0 || strcmp(k, "slaveID") == 0) continue;

    JsonVariant v = kv.value();
    bool isBool = v.is<bool>();
    if (!isBool && !v.is<float>()) continue;           // strings / objects are not aggregated

    float x = isBool ? (v.as<bool>() ? 1.0f : 0.0f) : v.as<float>();
    if (!isfinite(x)) continue;

    HistField *f = histField(*h, k, isBool);
    if (f == nullptr) {
      if (h->samples == 1) Serial.printf("History: slave%u field table full. '%s' ignored.\n", h->slaveID, k);
      continue;
    }
    if (f->n < HIST_MAX_SAMPLES) f->v[f->n++] = x;
  }
}

// Called every loop(): close buckets by the clock, so a silent slave does not leave one hanging
void histMaintain() {
  if (!isTimeValid()) return;
  uint32_t now = (uint32_t)time(nullptr);
  for (auto &h : histSlaves) {
    if (h.samples > 0 && now >= h.bucketStart + HIST_BUCKET_S + HIST_CLOSE_GRACE_S) histClose(h);
  }
}

// ---- history upload (runs in loop() context; the HTTP part lives in cloudTask) ----

static bool histAppend(char *buf, size_t cap, size_t &pos, const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  int w = vsnprintf(buf + pos, cap - pos, fmt, ap);
  va_end(ap);
  if (w < 0 || (size_t)w >= cap - pos) return false;
  pos += (size_t)w;
  return true;
}

// Serialise up to maxRec oldest records of one slave as {"<epoch>":{"n":..,"key":..},...}. Caller frees.
static char *histBuildBody(const HistSlave &h, uint16_t maxRec, uint8_t &count, uint32_t &lastBucket) {
  const size_t cap = (size_t)HIST_UPLOAD_BATCH * HIST_REC_JSON_MAX + 8;
  char *buf = (char *)malloc(cap);
  if (buf == nullptr) return nullptr;

  size_t pos = 0;
  histAppend(buf, cap, pos, "{");
  count = 0;

  uint16_t tail = (h.head + HISTORY_QUEUE_MAX - h.count) % HISTORY_QUEUE_MAX;
  uint16_t take = h.count < maxRec ? h.count : maxRec;

  for (uint16_t i = 0; i < take; i++) {
    const HistRecord &r = h.ring[(tail + i) % HISTORY_QUEUE_MAX];
    size_t save = pos;
    bool ok = histAppend(buf, cap, pos, "%s\"%lu\":{\"n\":%u",
                         count ? "," : "", (unsigned long)r.bucketStart, (unsigned)r.n);
    for (uint8_t j = 0; ok && j < h.nFields; j++) {
      if (isnan(r.val[j])) continue;
      ok = histAppend(buf, cap, pos, ",\"%s%s\":%.2f",
                      h.f[j].key, h.f[j].isBool ? "_frac" : "", r.val[j]);
    }
    if (ok) ok = histAppend(buf, cap, pos, "}");
    if (!ok) { pos = save; break; }
    count++;
    lastBucket = r.bucketStart;
  }

  if (count == 0 || !histAppend(buf, cap, pos, "}")) {
    free(buf);
    return nullptr;
  }
  return buf;
}

// Remove records with bucketStart <= upToBucket from the tail (oldest side) of the ring
static void histPop(HistSlave &h, uint32_t upToBucket) {
  while (h.count > 0) {
    uint16_t tail = (h.head + HISTORY_QUEUE_MAX - h.count) % HISTORY_QUEUE_MAX;
    if (h.ring[tail].bucketStart > upToBucket) break;
    h.count--;
  }
}

void histUploadTick() {
  if (historyQueue == NULL || historyAckQueue == NULL) return;

  static bool inFlight = false;
  static uint8_t flightSlot = 0;
  static uint8_t failCount[HIST_MAX_SLAVES] = {0};
  static unsigned long nextTry = 0;
  static uint8_t rr = 0;                      // round robin start

  // 1. result of the previous upload
  HistAck ack;
  if (xQueueReceive(historyAckQueue, &ack, 0) == pdTRUE) {
    inFlight = false;
    HistSlave &h = histSlaves[flightSlot];
    bool drop = false;

    if (ack.ok) {
      failCount[flightSlot] = 0;
      drop = true;
      Serial.printf("History: slave%u uploaded up to %lu, %u left\n", ack.slaveID,
                    (unsigned long)ack.lastBucket, (unsigned)h.count);
    } else {
      nextTry = millis() + HIST_RETRY_MS;
      if (ack.counts && ++failCount[flightSlot] >= HIST_UPLOAD_MAX_FAIL) {
        Serial.printf("History: slave%u rejected %u times. Dropping up to %lu.\n", ack.slaveID,
                      (unsigned)HIST_UPLOAD_MAX_FAIL, (unsigned long)ack.lastBucket);
        failCount[flightSlot] = 0;
        drop = true;
      } else {
        Serial.printf("History: slave%u upload failed (%u/%u). Retry later.\n", ack.slaveID,
                      (unsigned)failCount[flightSlot], (unsigned)HIST_UPLOAD_MAX_FAIL);
      }
    }
    if (drop && h.slaveID == ack.slaveID) histPop(h, ack.lastBucket);
  }

  // 2. start the next upload
  if (inFlight || wifiFlag != WifiState::CONNECTED) return;
  if ((long)(millis() - nextTry) < 0) return;

  for (uint8_t k = 0; k < HIST_MAX_SLAVES; k++) {
    uint8_t s = (rr + k) % HIST_MAX_SLAVES;
    HistSlave &h = histSlaves[s];
    if (h.slaveID == 0 || h.count == 0) continue;

    uint8_t cnt = 0;
    uint32_t last = 0;
    // after 2 rejections, send the oldest record alone to isolate a bad one
    char *body = histBuildBody(h, failCount[s] >= 2 ? 1 : HIST_UPLOAD_BATCH, cnt, last);
    if (body == nullptr) {
      Serial.println("History: could not build upload body (heap?).");
      nextTry = millis() + HIST_RETRY_MS;
      return;
    }

    HistUpload u = {body, h.slaveID, cnt, last};
    if (xQueueSend(historyQueue, &u, 0) != pdTRUE) {
      free(body);
      return;
    }
    inFlight = true;
    flightSlot = s;
    rr = (s + 1) % HIST_MAX_SLAVES;
    return;
  }
}


// =====================================================
// AGREGATE ONE POLLING CYCLE
// =====================================================

// slaveID registered for this mac
int findSlaveID(const uint8_t *mac) {
  for (const auto &s : slaves) {
    if (memcmp(s.mac, mac, 6) == 0) return s.slaveID;
  }
  return -1;
}

void startCycle(uint32_t reqTime) {
  cycleReqTime = reqTime;
  cycleReqEpoch = isTimeValid() ? time(nullptr) : 0;
  cycleCounter++;
  cycleExpected = slaves.size();
  aggregate_rep.clear();
  aggregate_rep["timestamp_req"] = reqTime;
  aggregate_rep["slaves"].to<JsonObject>();
}

// called from onRecvReading() (context loop)
void collectReading(int id, JsonObject obj) {
  if (cycleState != CycleState::COLLECTING) {
    Serial.println("Reading outside collect window. Ignored.");
    return;
  }

  if ((uint32_t)(obj["reqTime"] | 0u) != cycleReqTime) {
    Serial.println("Reading from an older cycle. Ignored.");
    return;
  }

  histAddReading(id, obj);

  String key = "slave" + String(id);
  JsonObject dst = aggregate_rep["slaves"][key].to<JsonObject>();
  for (JsonPair kv : obj) {
    const char *k = kv.key().c_str();
    if (strcmp(k, "reqTime") == 0 || strcmp(k, "slaveID") == 0) continue;   // already in the agregated report
    dst[kv.key()] = kv.value();
  }
}

// Transform aggregate_rep into PATCH body for /latest, then hand it over to the upload task
void queueLatestUpload() {
  JsonDocument patch;
  JsonObject slavesObj = aggregate_rep["slaves"].as<JsonObject>();

  for (JsonPair kv : slavesObj) {
    String key = kv.key().c_str();
    JsonObject s = kv.value().as<JsonObject>();

    if (s["unreachable"] | false) {
      // only touch the flag; last value and old updatedAt remain unchanged
      patch[key + "/unreachable"] = true;
    } else {
      // change this slave node as a whole
      patch[key] = s;
      patch[key]["unreachable"] = false;
      patch[key]["updatedAt"][".sv"] = "timestamp";   // server timestamp (ms epoch)
    }
  }

  size_t n = measureJson(patch);
  char *buf = (char *)malloc(n + 1);
  if (buf == nullptr) {
    Serial.println("Cloud: out of memory. Upload skipped.");
    return;
  }
  serializeJson(patch, buf, n + 1);

  // long queue 1: if the old content not yet taken, remove then overwrite it
  for (int attempt = 0; attempt < 2; attempt++) {
    if (xQueueSend(cloudQueue, &buf, 0) == pdTRUE) return;
    char *old = nullptr;
    if (xQueueReceive(cloudQueue, &old, 0) == pdTRUE) free(old);
  }
  free(buf);
}

// Capture the misting temperature at the end of a cycle; it is relayed in the NEXT cycle's requests.
void updateMistTemp() {
  #ifdef DUMMY_MISTING
    mistTemp = DUMMY_MIST_TEMP;
    mistTempCycle = cycleCounter;
  #else
    // real misting slave: read its temperature key from aggregate_rep["slaves"]
  #endif
}

void finalizeCycle() {
  JsonObject slavesObj = aggregate_rep["slaves"].as<JsonObject>();

  // registered slave that didnt reply -> flag it as unreachable
  for (size_t i = 0; i < cycleExpected && i < slaves.size(); i++) {
    String key = "slave" + String(slaves[i].slaveID);
    if (!slavesObj[key].is<JsonObject>()) {
      slavesObj[key]["unreachable"] = true;
      Serial.printf("Slave #%d did not reply: unreachable.\n", slaves[i].slaveID);
    }
  }

  cycleState = CycleState::IDLE;
  updateMistTemp();

  if (cloudQueue == NULL) return;   // cloud inactive (incomplete config)
  if (wifiFlag == WifiState::CONNECTED) {
    queueLatestUpload();
  } else {
    Serial.println("Offline: aggregate not uploaded.");
  }
}

/* =====================================================
   SETUP
   ===================================================== */

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("\n==============================");
  Serial.println("     MASTER CONTROLLER");
  Serial.println("==============================");

  lcd.init();
  lcd.backlight();

  setenv("TZ", tzInfo, 1);      // WIB also while offline (configTzTime only runs on GOT_IP)
  tzset();
  sntp_set_time_sync_notification_cb(onNtpSync);
  initRtc();

  // false = dont automatically format if mount failed
  if (LittleFS.begin(false)) {
    loadCloudConfig();
  } else {
    Serial.println("LittleFS mount failed. Cloud config not loaded.");
  }

  /*
    WiFi module initialization
  */

  setupWifi();

  if (wifiFlag == WifiState::CONNECTED) {
    printDoubleLog("Connected to Wifi", routerSSID.c_str(), 0);
    active_channel = WiFi.channel();
    Serial.printf("Wi-Fi channel: %d\n", active_channel);
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    goOffline();
    printDoubleLog("Offline mode", wifiStateName(wifiFlag), 0);
  }
  lastHandledFlag = wifiFlag;

  Serial.print("Master MAC: ");
  Serial.println(WiFi.macAddress());

  // jeda untuk koneksi NTP server
  delay(1500);

  /*
     ESP-NOW initialization
  */

  // Initialize the ESP-NOW module
  esp_err_t result = esp_now_init();

  if (result != ESP_OK) {
    Serial.printf("ESP-NOW initialization failed: %s\n", esp_err_to_name(result));

    while (true) {
      delay(1000);
    }
  }

  // Creating slave reading queue
  readingQueue = xQueueCreate(READING_QUEUE_DEPTH, sizeof(RxReading));
  if (readingQueue == NULL) {
    Serial.println("Failed to create reading queue.");
    while (true) delay(1000);
  }

  cmdReplyQueue = xQueueCreate(CMD_REPLY_QUEUE_DEPTH, sizeof(RxCmdReply));
  if (cmdReplyQueue == NULL) {
    Serial.println("Failed to create command reply queue.");
    while (true) delay(1000);
  }

  // Registering callbacks
  result = esp_now_register_recv_cb(onDataRecv);

  if (result != ESP_OK) {
    Serial.printf("Failed to register callback: %s\n", esp_err_to_name(result)
    );

    while (true) {
      delay(1000);
    }
  }

  slaves.reserve(8);        // avoid reallocation while loop() iterates (see note 2)
  savedSlaves.reserve(8);

  exportSavedSlaves();
  Serial.printf("Saved slaves in NVS: %d\n", savedSlaves.size());

  Serial.println("ESP-NOW initialized.");
  Serial.println("Receive callback registered.");

  cmdMutex = xSemaphoreCreateMutex();
  if (cmdMutex == NULL) {
    Serial.println("Failed to create command mutex.");
    while (true) delay(1000);
  }

  if (cloudCfg.valid) {
    cloudQueue      = xQueueCreate(1, sizeof(char *));
    historyQueue    = xQueueCreate(1, sizeof(HistUpload));
    historyAckQueue = xQueueCreate(1, sizeof(HistAck));
    if (cloudQueue == NULL || historyQueue == NULL || historyAckQueue == NULL ||
        xTaskCreate(cloudTask, "cloud", CLOUD_TASK_STACK, NULL, 1, NULL) != pdPASS) {
      Serial.println("Failed to start cloud task. Upload disabled.");
      cloudQueue = NULL;
      historyQueue = NULL;
      historyAckQueue = NULL;
    }
  }

  printSingleLog("Master ready", 2000);

  Serial.println("Setup complete.");
}

/* =====================================================
   LOOP
   ===================================================== */

void loop() {
  processReadingQueue();
  processCmdReplyQueue();

  histMaintain();
  histUploadTick();

  rtcMaintain();

  static unsigned long lastPolling = 0;
  static unsigned long lastStatus = 0;

  /*
     Print status each interval of STAT_INTERVAL secs
  */

  if (millis() - lastStatus >= STAT_INTERVAL) {
    lastStatus = millis();

    Serial.println("\n=== MASTER STATUS ===");
    
    printTimestamp();

    Serial.printf("Time source: %s | RTC: %s\n", timeSourceName(),
              !rtcPresent ? "absent" : (rtcTrusted ? "trusted" : "untrusted"));

    Serial.printf("Registered slaves: %d\n", slaves.size());

    Serial.printf("Mode: %s\n", wifiFlag == WifiState::CONNECTED ? "ONLINE" : "OFFLINE");
    
    Serial.printf("WiFi state: %s\n", wifiStateName(wifiFlag));

    Serial.printf("WiFi retry: %d/%d, hardWifiLost: %s\n",
              noApFailCount, WIFI_RET_LIMIT, hardWifiLost ? "YES" : "NO");

    Serial.printf("Active channel: %d\n", active_channel);

    Serial.printf("Free heap: %u bytes\n", (unsigned)ESP.getFreeHeap());

    for (auto &h : histSlaves) {
      if (h.slaveID != 0) Serial.printf("History queue slave%u: %u/%u\n", h.slaveID, h.count, (unsigned)HISTORY_QUEUE_MAX);
    }
  }

  /*
     Start a new cycle only if the previous cycle has finished
  */

  if (cycleState == CycleState::IDLE && slaves.size() > 0 &&
      millis() - lastPolling >= POLL_INTERVAL) {
    lastPolling = millis();

    Serial.println("\n=== POLLING SLAVES ===");
    printTimestamp();

    startCycle((uint32_t)lastPolling);

    // misting temperature captured at the previous cycle, valid for MIST_TEMP_MAX_AGE cycles
    bool mistValid = (mistTempCycle != 0) && (cycleCounter - mistTempCycle <= MIST_TEMP_MAX_AGE);

    // Poll to each slave
    for (auto &slave : slaves) {
      // create message
      master_request requestMessage = {};
      WiFi.macAddress(requestMessage.srcAddr);
      requestMessage.msgType = MSG_MASTER_REQUEST;
      memcpy(requestMessage.dstAddr, slave.mac, 6);
      requestMessage.slaveID = slave.slaveID;
      strncpy(requestMessage.slaveType, slave.slaveType.c_str(), sizeof(requestMessage.slaveType) - 1);
      requestMessage.reqTime = (uint32_t)lastPolling;   // one timestamp for each polling cycle
      requestMessage.airTemp = mistValid ? mistTemp : 0.0f;
      requestMessage.airTempValid = mistValid ? 1 : 0;
      requestMessage.epoch = isTimeValid() ? (uint32_t)time(nullptr) : 0;

      Serial.printf("Requesting Slave #%d (", slave.slaveID);
      printMac(slave.mac);
      Serial.println(")");

      // try to send unicast request
      esp_err_t result = esp_now_send(slave.mac, (uint8_t *)&requestMessage, sizeof(requestMessage));

      Serial.printf("Request status: %s\n", esp_err_to_name(result));

      delay(100);
    }

    cycleSentAt = millis();
    cycleState = CycleState::COLLECTING;
  }

  /*
     Finish cycle if all slave replied or timeout reached
  */
  
  if (cycleState == CycleState::COLLECTING) {
    JsonObject so = aggregate_rep["slaves"].as<JsonObject>();
    if (so.size() >= cycleExpected || millis() - cycleSentAt >= COLLECT_TIMEOUT) {
      finalizeCycle();
    }
  }

  cmdForwardStep();
  handleWifiRetry();

  delay(10);
}