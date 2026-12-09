#include <Arduino.h>
#include <ESPmDNS.h>
#include <ElegantOTA.h>
#include <FS.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <SD.h>
#include <SPI.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <driver/gpio.h>
#include <driver/twai.h>
#include <esp_sleep.h>
#include <esp_sntp.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <cmath>
#include <initializer_list>
#include <sys/time.h>
#include <time.h>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

extern "C" {
#include "wireguard.h"
#include "wireguardif.h"
#include "wireguard-platform.h"
}

#include "lwip/err.h"
#include "lwip/ip.h"
#include "lwip/netdb.h"
#include "lwip/netif.h"

#include "board_pins.h"
#include "gps_service.h"
#include "kwp_live.h"
#include "rs485_service.h"
#include "signal_store.h"
#include "teltonika_client.h"
#include "power_save_policy.h"

#ifndef JIMNY_CAN_BITRATE
#define JIMNY_CAN_BITRATE 500000
#endif

#ifndef JIMNY_SERIAL_FRAME_OUTPUT
#define JIMNY_SERIAL_FRAME_OUTPUT 0
#endif

#ifndef JIMNY_OBD_POLL_DEFAULT
#define JIMNY_OBD_POLL_DEFAULT 1
#endif

#ifndef BUILD_COMMIT
#define BUILD_COMMIT "unknown"
#endif

namespace {

constexpr uint32_t kSerialBaud = 115200;
constexpr uint32_t kSdFlushIntervalMs = 1000;
constexpr uint32_t kFlashFlushIntervalMs = 4000;
constexpr uint32_t kStatusIntervalMs = 10000;
constexpr uint32_t kWifiConnectTimeoutMs = 12000;
constexpr uint32_t kWifiLossFallbackMs = 30000;
constexpr uint32_t kGpsClockDisciplineIntervalMs = 60000;
constexpr uint32_t kCanActivityTimeoutMs = 10000;
constexpr uint32_t kObdPollIntervalMs = 750;
constexpr uint32_t kObdSleepPollIntervalMs = 60000;
constexpr uint32_t kObdActivityHoldMs = 75000;
constexpr uint32_t kParkedWakeProbeTimeoutMs = 1200;
constexpr uint32_t kParkedWakeIntervalMs = 15UL * 60UL * 1000UL;
constexpr uint32_t kParkedHeartbeatGpsBaseTimeoutMs = 20000;
constexpr uint32_t kParkedHeartbeatGpsMaxTimeoutMs = 45000;
constexpr uint32_t kParkedHeartbeatDeliveryWindowMs = 20000;
constexpr uint64_t kParkedDeepSleepIntervalUs =
    static_cast<uint64_t>(kParkedWakeIntervalMs) * 1000ULL;
constexpr uint32_t kParkedRtcMagic = 0x4A493230;  // JI20
constexpr uint8_t kKwpFuelFullReferenceRaw = 241;
constexpr uint32_t kObdProbeIntervalMs = 100;
constexpr uint32_t kObdProbeFinalSettleMs = 1200;
constexpr uint32_t kLogSummaryIntervalMs = 60000;
constexpr uint32_t kMqttRetryIntervalMs = 10000;
constexpr uint32_t kMqttPublishIntervalMs = 30000;
constexpr uint32_t kWireGuardRetryIntervalMs = 30000;
constexpr uint32_t kOtaProgressTimeoutMs = 30000;
constexpr uint32_t kStorageRetentionCheckMs = 30000;
constexpr uint16_t kDefaultPowerSaveDelayMinutes = 5;
constexpr uint16_t kMaxPowerSaveDelayMinutes = 120;
constexpr uint32_t kParkedCpuMhz = 80;
constexpr size_t kFlashLogRotateBytes = 256 * 1024;
constexpr uint8_t kStorageTrimStartPercent = 80;
constexpr uint8_t kStorageTrimTargetPercent = 75;
constexpr size_t kLineBufferSize = 80;
constexpr size_t kFlashLogBufferSize = 2048;
constexpr char kFirmwareVersion[] = "0.21.0";
constexpr uint32_t kTeltonikaSignalFreshMs = 10000;
constexpr char kOtaUsername[] = "admin";
// HTTP Basic authentication for protected actions and ElegantOTA. Enabled by
// default; build with -D JIMNY_ADMIN_AUTH=0 only for bench commissioning on a
// trusted network.
#ifndef JIMNY_ADMIN_AUTH
#define JIMNY_ADMIN_AUTH 1
#endif
constexpr bool kAdminAuthEnabled = JIMNY_ADMIN_AUTH != 0;
constexpr uint8_t kProbeMode01Pids[] = {0x00, 0x20, 0x40, 0x60,
                                        0x80, 0xA0, 0xC0, 0xE0};
constexpr uint8_t kProbeMode09Pids[] = {0x00, 0x02, 0x04, 0x06, 0x08, 0x0A};
constexpr uint16_t kProbeStandardDids[] = {
    0xF180, 0xF181, 0xF182, 0xF186, 0xF187, 0xF188,
    0xF189, 0xF18A, 0xF18B, 0xF18C, 0xF190, 0xF191,
    0xF192, 0xF193, 0xF194, 0xF195, 0xF197, 0xF19E};
constexpr uint16_t kProbeFunctionalSteps = 17;
constexpr uint16_t kProbePhysicalCoreSteps = 8 * 4;
constexpr uint16_t kProbeExpandedStepsPerEcu = 5 + 18 + 2 + 32 + 256;
constexpr uint16_t kProbeExpandedSteps = 2 * kProbeExpandedStepsPerEcu;
constexpr uint16_t kProbeExtendedSteps = 4;
constexpr uint16_t kObdProbeStepCount =
    kProbeFunctionalSteps + kProbePhysicalCoreSteps +
    kProbeExpandedSteps + kProbeExtendedSteps;
static_assert(kObdProbeStepCount == 679, "Unexpected probe sequence size");
constexpr uint8_t kObdDataPids[] = {
    0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x0A, 0x0B, 0x0C, 0x0D,
    0x0E, 0x0F, 0x10, 0x11, 0x1F, 0x21, 0x2F, 0x31, 0x33, 0x42,
    0x46, 0x49, 0x4A, 0x4C, 0x51, 0x5C, 0x5E};

File log_file;
char flash_log_buffer[kFlashLogBufferSize];
size_t flash_log_buffer_used = 0;
String log_path;
bool sd_mounted = false;
bool flash_mounted = false;
bool logging = false;
uint64_t received_frames = 0;
uint64_t transmitted_frames = 0;
uint64_t obd_responses = 0;
uint64_t obd_tx_failures = 0;
uint64_t can_tx_alert_failures = 0;
uint64_t can_tx_success_alerts = 0;
uint64_t can_tx_idle_alerts = 0;
uint64_t flash_filtered_frames = 0;
uint64_t pruned_log_files = 0;
uint64_t logged_frames = 0;
uint64_t dropped_frames = 0;
uint32_t twai_errors = 0;
uint32_t last_flush_ms = 0;
uint32_t last_log_summary_ms = 0;
uint32_t last_storage_retention_ms = 0;
uint32_t last_status_ms = 0;
String command_buffer;
Preferences preferences;
WebServer server(80);
String wifi_ssid;
String wifi_password;
String device_name;
String service_password;
bool access_point_active = false;
volatile bool ota_in_progress = false;
volatile uint32_t ota_last_progress_ms = 0;
volatile size_t ota_progress_bytes = 0;
volatile size_t ota_progress_total_bytes = 0;
volatile bool can_started = false;
volatile bool can_recovering = false;
bool obd_poll_enabled = JIMNY_OBD_POLL_DEFAULT != 0;
uint8_t obd_pid_index = 0;
uint8_t obd_discovery_pid = 0;
uint8_t obd_discovery_attempts = 0;
bool obd_discovery_complete = false;
uint32_t obd_supported[8] = {};
uint32_t obd_ecu_responses[8] = {};
uint8_t obd_ecu_mask = 0;
uint32_t obd_negative_responses = 0;
uint8_t last_obd_request_pid = 0;
uint32_t last_obd_request_ms = 0;
uint32_t last_obd_latency_ms = 0;
uint32_t last_obd_poll_ms = 0;
uint32_t last_obd_sleep_poll_ms = 0;
uint32_t obd_sleep_wake_polls = 0;
uint32_t obd_sleep_wake_replies = 0;
uint8_t last_obd_response_pid = 0;
uint32_t last_obd_response_ms = 0;
uint16_t obd_engine_rpm = 0;
uint8_t obd_speed_kmh = 0;
int16_t obd_coolant_c = 0;
uint8_t obd_throttle_pct = 0;
uint8_t obd_fuel_pct = 0;
uint8_t obd_engine_load_pct = 0;
bool obd_engine_load_valid = false;
uint16_t obd_map_kpa = 0;
uint16_t obd_maf_cgps = 0;
uint16_t obd_runtime_s = 0;
uint16_t obd_control_voltage_mv = 0;
int16_t obd_intake_c = 0;
int16_t obd_ambient_c = 0;
int16_t obd_oil_c = 0;
uint16_t obd_fuel_rate_cph = 0;
uint8_t obd_dtc_count = 0;
bool obd_mil_on = false;
uint16_t obd_distance_since_clear_km = 0;
uint8_t kwp_speed_engine_kmh = 0;
uint8_t kwp_speed_secondary_kmh = 0;
uint8_t kwp_fuel_level_raw = 0;
int16_t kwp_coolant_candidate_c = 0;
uint8_t kwp_atf_candidate_c = 0;
uint8_t kwp_gear_code = 0;
bool obd_probe_active = false;
bool obd_probe_completed = false;
uint16_t obd_probe_next_step = 0;
uint16_t obd_probe_current_step = UINT16_MAX;
uint32_t obd_probe_last_tx_ms = 0;
uint32_t obd_probe_response_mask = 0;
uint32_t obd_probe_negative_mask = 0;
uint32_t obd_probe_responses = 0;
uint32_t obd_probe_negative_responses = 0;
uint32_t obd_probe_extended_responses = 0;
uint32_t obd_probe_multiframe_responses = 0;
uint32_t obd_probe_flow_controls = 0;
uint8_t obd_probe_last_nrc = 0;
uint32_t obd_probe_last_response_id = 0;
bool obd_probe_last_response_extended = false;
uint8_t obd_probe_last_response_pid = 0;
uint32_t obd_probe_completed_ms = 0;
uint32_t kwp_assumed_signals_applied_ms = 0;
uint32_t wifi_lost_at_ms = 0;
uint32_t wifi_reconnects = 0;
uint32_t last_gps_clock_set_ms = 0;
uint32_t boot_count = 0;
uint32_t last_can_frame_ms = 0;
bool can_frame_seen = false;
bool power_save_active = false;
bool wifi_suspended_for_power_save = false;
bool wifi_max_modem_power_save = false;
bool logging_suspended_for_power_save = false;
uint32_t active_cpu_mhz = 240;
uint32_t power_save_entered_ms = 0;
uint64_t power_save_accumulated_ms = 0;
uint32_t power_save_entries = 0;
uint32_t power_save_delay_ms =
    static_cast<uint32_t>(kDefaultPowerSaveDelayMinutes) * 60UL * 1000UL;
esp_sleep_wakeup_cause_t boot_wakeup_cause = ESP_SLEEP_WAKEUP_UNDEFINED;
bool resumed_from_parked_sleep = false;

struct ParkedRtcState {
  uint32_t magic;
  uint32_t sleep_entries;
  uint32_t timer_wake_probes;
  uint32_t vehicle_wake_replies;
  uint32_t heartbeat_attempts;
  uint32_t heartbeat_persisted;
  uint32_t heartbeat_delivered;
  uint32_t heartbeat_no_fix;
  uint32_t heartbeat_no_wifi;
};

RTC_DATA_ATTR ParkedRtcState parked_rtc_state = {};

QueueHandle_t can_rx_queue = nullptr;
TaskHandle_t can_rx_task_handle = nullptr;
volatile bool can_rx_pause_requested = true;
volatile bool can_rx_task_paused = true;
volatile uint32_t can_rx_task_drops = 0;

SignalStore signal_store;
GpsService gps_service;
Rs485Service rs485_service;
KwpLiveService kwp_live;
Rs485Mode rs485_mode = Rs485Mode::Disabled;
uint32_t rs485_baud = 9600;

WiFiClient mqtt_wifi_client;
PubSubClient mqtt(mqtt_wifi_client);
bool mqtt_enabled = false;
String mqtt_host;
uint16_t mqtt_port = 1883;
String mqtt_user;
String mqtt_password;
String mqtt_base_topic = "jimny/can";
uint32_t last_mqtt_attempt_ms = 0;
uint32_t last_mqtt_publish_ms = 0;
uint64_t mqtt_publish_count = 0;

TeltonikaClient teltonika;
TeltonikaSample current_teltonika_sample;
TeltonikaConfig teltonika_config;

bool wg_enabled = false;
String wg_private_key;
String wg_address;
String wg_peer_public_key;
String wg_endpoint_host;
uint16_t wg_endpoint_port = 51820;
String wg_allowed_ips;
String wg_preshared_key;
uint16_t wg_keepalive = 25;
struct netif wg_netif_struct = {};
struct netif* wg_netif = nullptr;
uint8_t wg_peer_index = WIREGUARDIF_INVALID_INDEX;
uint8_t wg_psk[WIREGUARD_SESSION_KEY_LEN] = {};
bool wg_active = false;
String wg_last_error;
uint32_t last_wg_attempt_ms = 0;

enum class StorageBackend : uint8_t { None, Sd, Flash };
StorageBackend storage_backend = StorageBackend::None;
fs::FS* storage_fs = nullptr;

enum class ClockSource : uint8_t { Uptime, Rtc, Gps, Ntp };
volatile ClockSource clock_source = ClockSource::Uptime;

bool stationConnected();
String activeIp();
void redirectHome();
void canRxTask(void*);
void stopWireGuard();
bool powerSaveIgnitionOffAckObserved();
bool powerSaveIgnitionOffQueuedObserved();

const char* canModeName() {
  if (obd_poll_enabled && kwp_live.sleeping()) return "obd-sleep";
  return obd_poll_enabled ? "obd-poll" : "passive";
}

bool canTransmitEnabled() {
  return obd_poll_enabled;
}

void pauseCanRxTask() {
  can_rx_pause_requested = true;
  if (can_rx_task_handle == nullptr) return;
  const uint32_t deadline = millis() + 100;
  while (!can_rx_task_paused && static_cast<int32_t>(deadline - millis()) > 0) {
    delay(1);
  }
}

void resumeCanRxTask() {
  can_rx_pause_requested = false;
}

twai_timing_config_t canTiming() {
#if JIMNY_CAN_BITRATE == 1000000
  return TWAI_TIMING_CONFIG_1MBITS();
#elif JIMNY_CAN_BITRATE == 500000
  return TWAI_TIMING_CONFIG_500KBITS();
#elif JIMNY_CAN_BITRATE == 250000
  return TWAI_TIMING_CONFIG_250KBITS();
#elif JIMNY_CAN_BITRATE == 125000
  return TWAI_TIMING_CONFIG_125KBITS();
#else
#error "JIMNY_CAN_BITRATE must be 125000, 250000, 500000, or 1000000"
#endif
}

void configureBoard() {
  pinMode(board::kPeripheral5VEnable, OUTPUT);
  digitalWrite(board::kPeripheral5VEnable, HIGH);
  delay(20);  // Let the switched 5 V peripheral rail settle before startup.
  pinMode(board::kCanSpeedMode, OUTPUT);
  digitalWrite(board::kCanSpeedMode, LOW);

  // RS485 begins shut down. Rs485Service enables it only for an active mode.
  pinMode(board::kRs485Enable, OUTPUT);
  digitalWrite(board::kRs485Enable, LOW);
  pinMode(board::kRs485ReceiveEnable, OUTPUT);
  digitalWrite(board::kRs485ReceiveEnable, LOW);

  // WS2812B status: off during the initial CAN activity grace period.
  neopixelWrite(board::kStatusLed, 0, 0, 0);
  Serial.printf("HW: 5V_EN GPIO%d=HIGH CAN_SE GPIO%d=LOW TX GPIO%d RX GPIO%d\n",
                board::kPeripheral5VEnable, board::kCanSpeedMode,
                board::kCanTx, board::kCanRx);
  Serial.printf("HW: RS485 /SHDN GPIO%d=LOW DIR GPIO%d=LOW TX GPIO%d RX GPIO%d; status WS2812 GPIO%d\n",
                board::kRs485Enable, board::kRs485ReceiveEnable,
                board::kRs485Tx, board::kRs485Rx, board::kStatusLed);
}

bool startCan() {
  twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(
      board::kCanTx, board::kCanRx,
      canTransmitEnabled() ? TWAI_MODE_NORMAL : TWAI_MODE_LISTEN_ONLY);
  general.rx_queue_len = 128;
  general.tx_queue_len = canTransmitEnabled() ? 16 : 0;
  general.alerts_enabled = TWAI_ALERT_RX_QUEUE_FULL |
                           TWAI_ALERT_RX_FIFO_OVERRUN |
                           TWAI_ALERT_TX_SUCCESS |
                           TWAI_ALERT_TX_IDLE |
                           TWAI_ALERT_TX_FAILED |
                           TWAI_ALERT_ERR_PASS |
                           TWAI_ALERT_BUS_OFF |
                           TWAI_ALERT_BUS_RECOVERED;

  const twai_timing_config_t timing = canTiming();
  const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  esp_err_t result = twai_driver_install(&general, &timing, &filter);
  if (result != ESP_OK) {
    Serial.printf("ERROR: TWAI install failed: %s\n", esp_err_to_name(result));
    can_started = false;
    return false;
  }

  result = twai_start();
  if (result != ESP_OK) {
    Serial.printf("ERROR: TWAI start failed: %s\n", esp_err_to_name(result));
    twai_driver_uninstall();
    can_started = false;
    return false;
  }

  Serial.printf("CAN: %s, %u bit/s, RX GPIO%d, TX GPIO%d\n",
                canModeName(), JIMNY_CAN_BITRATE, board::kCanRx, board::kCanTx);
  can_started = true;
  kwp_live.reset(millis());
  resumeCanRxTask();
  return true;
}

const char* storageName() {
  switch (storage_backend) {
    case StorageBackend::Sd: return "sd";
    case StorageBackend::Flash: return "flash";
    default: return "none";
  }
}

uint64_t storageTotalBytes() {
  if (storage_backend == StorageBackend::Sd) return SD.totalBytes();
  if (storage_backend == StorageBackend::Flash) return LittleFS.totalBytes();
  return 0;
}

uint64_t storageUsedBytes() {
  if (storage_backend == StorageBackend::Sd) return SD.usedBytes();
  if (storage_backend == StorageBackend::Flash) return LittleFS.usedBytes();
  return 0;
}

uint64_t storageFreeBytes() {
  const uint64_t total = storageTotalBytes();
  const uint64_t used = storageUsedBytes();
  return used < total ? total - used : 0;
}

uint8_t storageUsedPercent() {
  const uint64_t total = storageTotalBytes();
  if (total == 0) return 0;
  return static_cast<uint8_t>(min<uint64_t>(100, storageUsedBytes() * 100ULL / total));
}

const char* clockQualityName() {
  switch (clock_source) {
    case ClockSource::Ntp: return "ntp";
    case ClockSource::Gps: return "gps";
    case ClockSource::Rtc: return "rtc";
    default: return "uptime-only";
  }
}

void onNtpTimeSync(struct timeval*) {
  clock_source = ClockSource::Ntp;
}

bool wallClockSynchronized() {
  // 2024-01-01. Earlier values are boot-relative/default time, not a date.
  return clock_source != ClockSource::Uptime && time(nullptr) >= 1704067200;
}

uint64_t wallClockUnixMs() {
  if (!wallClockSynchronized()) return 0;
  struct timeval now{};
  gettimeofday(&now, nullptr);
  return static_cast<uint64_t>(now.tv_sec) * 1000ULL +
         static_cast<uint64_t>(now.tv_usec / 1000);
}

void serviceClock(uint32_t now) {
  if (clock_source == ClockSource::Ntp || !gps_service.utcValid(now)) return;
  if (clock_source == ClockSource::Gps && last_gps_clock_set_ms != 0 &&
      now - last_gps_clock_set_ms < kGpsClockDisciplineIntervalMs) return;

  const uint64_t utc_ms = gps_service.utcUnixMs();
  struct timeval gps_time{};
  gps_time.tv_sec = static_cast<time_t>(utc_ms / 1000ULL);
  gps_time.tv_usec = static_cast<suseconds_t>((utc_ms % 1000ULL) * 1000ULL);
  if (settimeofday(&gps_time, nullptr) == 0) {
    clock_source = ClockSource::Gps;
    last_gps_clock_set_ms = now;
  }
}

String oldestClosedLog() {
  if (storage_fs == nullptr) return String();
  File root = storage_fs->open("/");
  String oldest;
  for (File entry = root.openNextFile(); entry; entry = root.openNextFile()) {
    String name = entry.name();
    if (!name.startsWith("/")) name = "/" + name;
    if (!entry.isDirectory() && name.startsWith("/jimny-") &&
        name.endsWith(".log") && (!logging || name != log_path) &&
        (oldest.isEmpty() || name.compareTo(oldest) < 0)) {
      oldest = name;
    }
    entry.close();
  }
  root.close();
  return oldest;
}

void pruneOldLogsIfNeeded(bool force_check = false) {
  if (storage_fs == nullptr) return;
  const uint32_t now = millis();
  if (!force_check && now - last_storage_retention_ms < kStorageRetentionCheckMs) return;
  last_storage_retention_ms = now;

  const uint64_t total = storageTotalBytes();
  if (total == 0 || storageUsedBytes() * 100ULL <
                        total * kStorageTrimStartPercent) return;

  Serial.printf("STORAGE: %u%% used; pruning oldest closed logs toward %u%%\n",
                storageUsedPercent(), kStorageTrimTargetPercent);
  while (storageUsedBytes() * 100ULL >= total * kStorageTrimTargetPercent) {
    const String oldest = oldestClosedLog();
    if (oldest.isEmpty()) {
      Serial.println("WARN: retention cannot free more space; no closed logs remain");
      break;
    }
    if (!storage_fs->remove(oldest)) {
      Serial.printf("WARN: retention could not remove %s\n", oldest.c_str());
      break;
    }
    ++pruned_log_files;
    Serial.printf("STORAGE: pruned %s; now %u%% used\n", oldest.c_str(),
                  storageUsedPercent());
  }
}

void unmountStorage() {
  SD.end();
  SPI.end();
  LittleFS.end();
  sd_mounted = false;
  flash_mounted = false;
  storage_backend = StorageBackend::None;
  storage_fs = nullptr;
}

bool mountStorage() {
  if (storage_fs != nullptr) return true;

  SD.end();
  SPI.end();
  delay(20);
  SPI.begin(board::kSdClock, board::kSdMiso, board::kSdMosi,
            board::kSdChipSelect);
  sd_mounted = SD.begin(board::kSdChipSelect, SPI, 10000000);
  if (sd_mounted) {
    storage_backend = StorageBackend::Sd;
    storage_fs = &SD;
    Serial.printf("STORAGE: SD mounted, %llu MB\n",
                  static_cast<unsigned long long>(SD.cardSize() / (1024ULL * 1024ULL)));
    return true;
  }

  SD.end();
  SPI.end();
  Serial.println("STORAGE: no SD card; using onboard flash fallback");
  flash_mounted = LittleFS.begin(true);
  if (!flash_mounted) {
    Serial.println("ERROR: LittleFS mount failed; capture will continue without a file");
    unmountStorage();
    return false;
  }
  storage_backend = StorageBackend::Flash;
  storage_fs = &LittleFS;
  pruneOldLogsIfNeeded(true);
  Serial.printf("STORAGE: LittleFS mounted, %llu KB total, %llu KB free\n",
                static_cast<unsigned long long>(storageTotalBytes() / 1024ULL),
                static_cast<unsigned long long>((storageTotalBytes() - storageUsedBytes()) / 1024ULL));
  return true;
}

String nextLogPath() {
  char candidate[24];
  for (unsigned int index = 1; index <= 9999; ++index) {
    snprintf(candidate, sizeof(candidate), "/jimny-%04u.log", index);
    if (!storage_fs->exists(candidate)) return String(candidate);
  }
  return String();
}

bool flushBufferedLog() {
  if (storage_backend != StorageBackend::Flash || flash_log_buffer_used == 0) {
    return true;
  }
  const size_t pending = flash_log_buffer_used;
  if (log_file.write(reinterpret_cast<const uint8_t*>(flash_log_buffer), pending) !=
      pending) {
    // The filesystem may have accepted a prefix. Drop the RAM copy rather than
    // retrying the whole batch and creating duplicate evidence lines.
    flash_log_buffer_used = 0;
    return false;
  }
  flash_log_buffer_used = 0;
  return true;
}

bool appendLogBytes(const char* data, size_t length) {
  if (storage_backend != StorageBackend::Flash) {
    return log_file.write(reinterpret_cast<const uint8_t*>(data), length) == length;
  }
  if (length > sizeof(flash_log_buffer)) return false;
  if (flash_log_buffer_used + length > sizeof(flash_log_buffer) &&
      !flushBufferedLog()) {
    return false;
  }
  memcpy(flash_log_buffer + flash_log_buffer_used, data, length);
  flash_log_buffer_used += length;
  return true;
}

void stopLogging() {
  if (!logging) return;
  logging = false;
  if (!flushBufferedLog()) {
    Serial.printf("ERROR: %s final buffered write failed\n", storageName());
    ++dropped_frames;
  }
  log_file.flush();
  log_file.close();
  Serial.printf("LOG: stopped %s after %llu frames\n", log_path.c_str(),
                static_cast<unsigned long long>(logged_frames));
}

bool startLogging() {
  if (logging) return true;
  if (!mountStorage()) return false;
  pruneOldLogsIfNeeded(true);

  log_path = nextLogPath();
  if (log_path.isEmpty()) {
    Serial.println("ERROR: no free log filename");
    return false;
  }

  log_file = storage_fs->open(log_path, FILE_WRITE);
  if (!log_file) {
    Serial.printf("ERROR: cannot open %s\n", log_path.c_str());
    return false;
  }

  flash_log_buffer_used = 0;
  log_file.printf("# esp32-jimny raw CAN capture\n");
  log_file.printf("# bitrate=%u mode=%s timestamp=uptime-seconds\n",
                  JIMNY_CAN_BITRATE, canModeName());
  log_file.printf("# format=candump-L\n");
  log_file.printf("# policy=%s\n",
                  storage_backend == StorageBackend::Flash
                      ? "flash-periodic-summary; raw-frames-require-sd"
                      : "full-rx-and-tx");
  log_file.flush();
  logged_frames = 0;
  logging = true;
  last_flush_ms = millis();
  last_log_summary_ms = millis();
  Serial.printf("LOG: recording to %s on %s\n", log_path.c_str(), storageName());
  return true;
}

size_t formatFrame(const twai_message_t& frame, const char* interface_name,
                   char* output, size_t capacity) {
  const double seconds = static_cast<double>(esp_timer_get_time()) / 1000000.0;
  int used = snprintf(output, capacity,
                      frame.extd ? "(%.6f) %s %08lX#" : "(%.6f) %s %03lX#",
                      seconds, interface_name,
                      static_cast<unsigned long>(frame.identifier));
  if (used < 0 || static_cast<size_t>(used) >= capacity) return 0;

  if (frame.rtr) {
    used += snprintf(output + used, capacity - used, "R%u", frame.data_length_code);
  } else {
    const uint8_t length = min<uint8_t>(frame.data_length_code, 8);
    for (uint8_t i = 0; i < length; ++i) {
      used += snprintf(output + used, capacity - used, "%02X", frame.data[i]);
    }
  }

  if (used < 0 || static_cast<size_t>(used + 1) >= capacity) return 0;
  output[used++] = '\n';
  output[used] = '\0';
  return static_cast<size_t>(used);
}

void writeFrame(const twai_message_t& frame, const char* interface_name = "can0") {
  char line[kLineBufferSize];
  const size_t length = formatFrame(frame, interface_name, line, sizeof(line));
  if (length == 0) {
    ++dropped_frames;
    return;
  }

#if JIMNY_SERIAL_FRAME_OUTPUT
  Serial.write(reinterpret_cast<const uint8_t*>(line), length);
#endif

  if (!logging) return;
  if (storage_backend == StorageBackend::Flash) {
    ++flash_filtered_frames;
    return;
  }
  if (!appendLogBytes(line, length)) {
    Serial.printf("ERROR: %s write failed; logging stopped\n", storageName());
    ++dropped_frames;
    stopLogging();
    return;
  }
  ++logged_frames;
}

void serviceLogging() {
  if (!logging) return;
  const uint32_t now = millis();
  const uint32_t flush_interval = storage_backend == StorageBackend::Flash
                                      ? kFlashFlushIntervalMs
                                      : kSdFlushIntervalMs;
  if (now - last_flush_ms >= flush_interval) {
    if (!flushBufferedLog()) {
      Serial.printf("ERROR: %s buffered write failed; logging stopped\n",
                    storageName());
      ++dropped_frames;
      stopLogging();
      return;
    }
    log_file.flush();
    last_flush_ms = now;
  }
  pruneOldLogsIfNeeded();
  if (now - last_log_summary_ms >= kLogSummaryIntervalMs) {
    // Keep buffered frame lines ordered before the periodic summary.
    if (!flushBufferedLog()) {
      Serial.printf("ERROR: %s buffered summary write failed; logging stopped\n",
                    storageName());
      ++dropped_frames;
      stopLogging();
      return;
    }
    const VehicleSignals& signals = signal_store.current();
    char summary[640];
    const int summary_length = snprintf(
        summary, sizeof(summary),
        "# stats uptime_ms=%u rx=%llu tx_queued=%llu tx_success_alert=%llu tx_fail_alert=%llu obd_rx=%llu flash_filtered=%llu errors=%u source=%s rpm=%.1f speed_kmh=%.2f coolant_c=%.1f fuel_pct=%.1f rs485_frames=%u free_heap=%u\n",
        now, static_cast<unsigned long long>(received_frames),
        static_cast<unsigned long long>(transmitted_frames),
        static_cast<unsigned long long>(can_tx_success_alerts),
        static_cast<unsigned long long>(can_tx_alert_failures),
        static_cast<unsigned long long>(obd_responses),
        static_cast<unsigned long long>(flash_filtered_frames), twai_errors,
        SignalStore::sourceName(signals.vehicle_source), signals.engine_rpm,
        signals.speed_kmh, signals.coolant_c, signals.fuel_pct,
        rs485_service.receivedFrames(), ESP.getFreeHeap());
    if (summary_length <= 0 ||
        static_cast<size_t>(summary_length) >= sizeof(summary) ||
        !appendLogBytes(summary, static_cast<size_t>(summary_length))) {
      Serial.printf("ERROR: %s summary write failed; logging stopped\n",
                    storageName());
      ++dropped_frames;
      stopLogging();
      return;
    }
    last_log_summary_ms = now;
  }
  if (storage_backend == StorageBackend::Flash &&
      log_file.position() + flash_log_buffer_used >= kFlashLogRotateBytes) {
    stopLogging();
    pruneOldLogsIfNeeded(true);
    startLogging();
  }
}

void checkCanAlerts() {
  if (!can_started) return;
  uint32_t alerts = 0;
  if (twai_read_alerts(&alerts, 0) != ESP_OK || alerts == 0) return;
  if (alerts & TWAI_ALERT_RX_QUEUE_FULL) {
    ++twai_errors;
    Serial.println("WARN: TWAI RX queue full");
  }
  if (alerts & TWAI_ALERT_RX_FIFO_OVERRUN) {
    ++twai_errors;
    Serial.println("WARN: TWAI RX FIFO overrun");
  }
  if (alerts & TWAI_ALERT_TX_FAILED) {
    ++can_tx_alert_failures;
  }
  if (alerts & TWAI_ALERT_TX_SUCCESS) {
    ++can_tx_success_alerts;
  }
  if (alerts & TWAI_ALERT_TX_IDLE) {
    ++can_tx_idle_alerts;
  }
  if (alerts & TWAI_ALERT_ERR_PASS) {
    ++twai_errors;
    Serial.println("WARN: TWAI error-passive; check bitrate and CAN wiring");
  }
  if (alerts & TWAI_ALERT_BUS_OFF) {
    ++twai_errors;
    Serial.println("WARN: TWAI bus-off; starting recovery (check bitrate, polarity, and ground)");
    can_recovering = twai_initiate_recovery() == ESP_OK;
  }
  if (alerts & TWAI_ALERT_BUS_RECOVERED) {
    can_recovering = false;
    if (twai_start() == ESP_OK) {
      Serial.println("CAN: recovered and running");
    } else {
      ++twai_errors;
      Serial.println("ERROR: TWAI recovery completed but restart failed");
    }
  }
}

struct ObdProbeStep {
  uint32_t identifier = 0;
  bool extended = false;
  uint8_t length = 0;
  uint8_t payload[7] = {};
};

ObdProbeStep makeProbeStep(uint32_t identifier, bool extended,
                           std::initializer_list<uint8_t> payload) {
  ObdProbeStep step{};
  step.identifier = identifier;
  step.extended = extended;
  step.length = min<size_t>(payload.size(), sizeof(step.payload));
  size_t offset = 0;
  for (const uint8_t value : payload) {
    if (offset >= sizeof(step.payload)) break;
    step.payload[offset++] = value;
  }
  return step;
}

ObdProbeStep obdProbeStep(uint16_t index) {
  if (index < 8) {
    return makeProbeStep(0x7DF, false, {0x01, kProbeMode01Pids[index]});
  }
  index -= 8;
  if (index < 6) {
    return makeProbeStep(0x7DF, false, {0x09, kProbeMode09Pids[index]});
  }
  index -= 6;
  if (index < 3) {
    constexpr uint8_t services[] = {0x03, 0x07, 0x0A};
    return makeProbeStep(0x7DF, false, {services[index]});
  }
  index -= 3;

  if (index < kProbePhysicalCoreSteps) {
    const uint8_t ecu = index / 4;
    const uint8_t request = index % 4;
    const uint32_t identifier = 0x7E0 + ecu;
    if (request == 0) return makeProbeStep(identifier, false, {0x01, 0x00});
    if (request == 1) return makeProbeStep(identifier, false, {0x09, 0x00});
    if (request == 2) return makeProbeStep(identifier, false, {0x22, 0xF1, 0x90});
    return makeProbeStep(identifier, false, {0x1A, 0x80});
  }
  index -= kProbePhysicalCoreSteps;

  if (index < kProbeExpandedSteps) {
    const uint8_t ecu = index / kProbeExpandedStepsPerEcu;
    uint16_t request = index % kProbeExpandedStepsPerEcu;
    const uint32_t identifier = 0x7E0 + ecu;
    if (request < 5) {
      return makeProbeStep(identifier, false,
                           {0x09, kProbeMode09Pids[request + 1]});
    }
    request -= 5;
    if (request < 18) {
      const uint16_t did = kProbeStandardDids[request];
      return makeProbeStep(identifier, false,
                           {0x22, static_cast<uint8_t>(did >> 8),
                            static_cast<uint8_t>(did)});
    }
    request -= 18;
    if (request < 2) {
      return request == 0
                 ? makeProbeStep(identifier, false, {0x19, 0x01, 0xFF})
                 : makeProbeStep(identifier, false, {0x19, 0x02, 0xFF});
    }
    request -= 2;
    if (request < 32) {
      return makeProbeStep(identifier, false,
                           {0x1A, static_cast<uint8_t>(0x80 + request)});
    }
    request -= 32;
    return makeProbeStep(identifier, false,
                         {0x21, static_cast<uint8_t>(request)});
  }
  index -= kProbeExpandedSteps;

  if (index == 0) return makeProbeStep(0x18DB33F1, true, {0x01, 0x00});
  if (index == 1) return makeProbeStep(0x18DB33F1, true, {0x09, 0x00});
  if (index == 2) return makeProbeStep(0x18DB33F1, true, {0x22, 0xF1, 0x90});
  return makeProbeStep(0x18DB33F1, true, {0x1A, 0x80});
}

bool probeResponseAddressMatches(const twai_message_t& frame,
                                 const ObdProbeStep& step) {
  if (step.extended) {
    return frame.extd && (frame.identifier & 0x1FFFFF00UL) == 0x18DAF100UL;
  }
  if (frame.extd) return false;
  if (step.identifier == 0x7DF) {
    return frame.identifier >= 0x7E8 && frame.identifier <= 0x7EF;
  }
  return frame.identifier == step.identifier + 8;
}

bool transmitProbeFrame(const ObdProbeStep& step, const char* log_interface) {
  twai_message_t request{};
  request.identifier = step.identifier;
  request.extd = step.extended;
  request.data_length_code = 8;
  request.data[0] = step.length;
  memcpy(&request.data[1], step.payload, step.length);
  if (twai_transmit(&request, 0) == ESP_OK) {
    ++transmitted_frames;
    writeFrame(request, log_interface);
    return true;
  }
  ++obd_tx_failures;
  return false;
}

void transmitProbeFlowControl(const ObdProbeStep& step,
                              const twai_message_t& response) {
  ObdProbeStep flow_control{};
  if (step.extended) {
    flow_control.identifier = 0x18DA00F1UL | ((response.identifier & 0xFFUL) << 8);
  } else if (step.identifier == 0x7DF) {
    flow_control.identifier = response.identifier - 8;
  } else {
    flow_control.identifier = step.identifier;
  }
  flow_control.extended = step.extended;
  flow_control.length = 3;
  flow_control.payload[0] = 0x30;
  flow_control.payload[1] = 0x00;
  flow_control.payload[2] = 0x00;

  twai_message_t request{};
  request.identifier = flow_control.identifier;
  request.extd = flow_control.extended;
  request.data_length_code = 8;
  memcpy(request.data, flow_control.payload, flow_control.length);
  if (twai_transmit(&request, 0) == ESP_OK) {
    ++transmitted_frames;
    ++obd_probe_flow_controls;
    writeFrame(request, "probe-fc");
  } else {
    ++obd_tx_failures;
  }
}

void observeObdProbeResponse(const twai_message_t& frame) {
  if (!obd_probe_active || obd_probe_current_step >= kObdProbeStepCount ||
      frame.data_length_code < 3) {
    return;
  }
  const ObdProbeStep step = obdProbeStep(obd_probe_current_step);
  if (!probeResponseAddressMatches(frame, step)) return;

  const uint8_t pci_type = frame.data[0] >> 4;
  if (pci_type == 2) return;  // Consecutive ISO-TP frames are already logged.
  const uint8_t service_offset = pci_type == 1 ? 2 : 1;
  if (service_offset >= frame.data_length_code) return;
  const uint8_t response_service = frame.data[service_offset];
  const uint8_t request_service = step.payload[0];

  if (response_service == static_cast<uint8_t>(request_service + 0x40)) {
    if (obd_probe_current_step < 32) {
      obd_probe_response_mask |= 1UL << obd_probe_current_step;
    }
    ++obd_probe_responses;
    if (frame.extd) ++obd_probe_extended_responses;
    if (pci_type == 1) {
      ++obd_probe_multiframe_responses;
      transmitProbeFlowControl(step, frame);
    }
    obd_probe_last_response_id = frame.identifier;
    obd_probe_last_response_extended = frame.extd;
    obd_probe_last_response_pid =
        service_offset + 1 < frame.data_length_code ? frame.data[service_offset + 1] : 0;
  } else if (response_service == 0x7F &&
             service_offset + 2 < frame.data_length_code &&
             frame.data[service_offset + 1] == request_service) {
    if (obd_probe_current_step < 32) {
      obd_probe_negative_mask |= 1UL << obd_probe_current_step;
    }
    ++obd_probe_negative_responses;
    obd_probe_last_nrc = frame.data[service_offset + 2];
  }
}

void decodeObdResponse(const twai_message_t& frame) {
  if (frame.extd || frame.identifier < 0x7E8 || frame.identifier > 0x7EF ||
      frame.data_length_code < 4) {
    return;
  }
  if (frame.data[1] == 0x7F) {
    ++obd_negative_responses;
    return;
  }
  if (frame.data[1] != 0x41) return;

  ++obd_responses;
  const uint8_t ecu_index = frame.identifier - 0x7E8;
  ++obd_ecu_responses[ecu_index];
  obd_ecu_mask |= 1U << ecu_index;
  const uint8_t pid = frame.data[2];
  last_obd_response_pid = pid;
  last_obd_response_ms = millis();
  if (pid == last_obd_request_pid) last_obd_latency_ms = millis() - last_obd_request_ms;

  if ((pid & 0x1F) == 0 && frame.data_length_code >= 7) {
    const uint32_t bitmap = (static_cast<uint32_t>(frame.data[3]) << 24) |
                            (static_cast<uint32_t>(frame.data[4]) << 16) |
                            (static_cast<uint32_t>(frame.data[5]) << 8) |
                            frame.data[6];
    const uint8_t page = pid / 0x20;
    if (page < 8) obd_supported[page] |= bitmap;
    if ((bitmap & 1U) && pid < 0xE0) {
      obd_discovery_pid = pid + 0x20;
      obd_discovery_attempts = 0;
      obd_discovery_complete = false;
    } else if (pid == obd_discovery_pid) {
      obd_discovery_complete = true;
    }
    return;
  }

  switch (pid) {
    case 0x01:
      obd_mil_on = (frame.data[3] & 0x80) != 0;
      obd_dtc_count = frame.data[3] & 0x7F;
      break;
    case 0x04:
      obd_engine_load_pct = static_cast<uint16_t>(frame.data[3]) * 100 / 255;
      obd_engine_load_valid = true;
      break;
    case 0x05:
      obd_coolant_c = static_cast<int16_t>(frame.data[3]) - 40;
      break;
    case 0x0B:
      obd_map_kpa = frame.data[3];
      break;
    case 0x0C:
      if (frame.data_length_code >= 5) {
        obd_engine_rpm = (static_cast<uint16_t>(frame.data[3]) << 8 |
                          frame.data[4]) / 4;
      }
      break;
    case 0x0D:
      obd_speed_kmh = frame.data[3];
      break;
    case 0x0F:
      obd_intake_c = static_cast<int16_t>(frame.data[3]) - 40;
      break;
    case 0x10:
      if (frame.data_length_code >= 5) {
        obd_maf_cgps = (static_cast<uint16_t>(frame.data[3]) << 8) | frame.data[4];
      }
      break;
    case 0x11:
      obd_throttle_pct = static_cast<uint16_t>(frame.data[3]) * 100 / 255;
      break;
    case 0x1F:
      if (frame.data_length_code >= 5) {
        obd_runtime_s = (static_cast<uint16_t>(frame.data[3]) << 8) | frame.data[4];
      }
      break;
    case 0x2F:
      obd_fuel_pct = static_cast<uint16_t>(frame.data[3]) * 100 / 255;
      break;
    case 0x31:
      if (frame.data_length_code >= 5) {
        obd_distance_since_clear_km =
            (static_cast<uint16_t>(frame.data[3]) << 8) | frame.data[4];
      }
      break;
    case 0x42:
      if (frame.data_length_code >= 5) {
        obd_control_voltage_mv = (static_cast<uint16_t>(frame.data[3]) << 8) | frame.data[4];
        if (kwp_live.sleeping()) {
          kwp_live.wake(millis());
          ++obd_sleep_wake_replies;
          Serial.println("OBD sleep: PID 42 replied; resuming live KWP polling");
        }
      }
      break;
    case 0x46:
      obd_ambient_c = static_cast<int16_t>(frame.data[3]) - 40;
      break;
    case 0x5C:
      obd_oil_c = static_cast<int16_t>(frame.data[3]) - 40;
      break;
    case 0x5E:
      if (frame.data_length_code >= 5) {
        const uint16_t raw = (static_cast<uint16_t>(frame.data[3]) << 8) | frame.data[4];
        obd_fuel_rate_cph = raw * 5;
      }
      break;
    default:
      break;
  }

  // Standard PID replies update their diagnostic fields above, but they do
  // not refresh the normalized multi-signal snapshot. Refreshing the whole
  // snapshot on a voltage-only PID 42 reply would make stale RPM/coolant/fuel
  // values look current. The proved KWP aggregate path owns that snapshot.
}

bool obdPidSupported(uint8_t pid) {
  if (pid == 0) return false;
  const uint8_t page = (pid - 1) / 32;
  const uint8_t bit = 31 - ((pid - 1) % 32);
  return page < 8 && (obd_supported[page] & (1UL << bit));
}

uint8_t nextObdPid() {
  if (!obd_discovery_complete) {
    if (++obd_discovery_attempts > 8) obd_discovery_complete = true;
    else return obd_discovery_pid;
  }
  for (size_t count = 0; count < sizeof(kObdDataPids); ++count) {
    const uint8_t pid = kObdDataPids[obd_pid_index];
    obd_pid_index = (obd_pid_index + 1) % sizeof(kObdDataPids);
    if (obdPidSupported(pid)) return pid;
  }
  return 0x00;  // Periodic discovery retry when no useful PID is known.
}

bool setupCanRxWorker() {
  can_rx_queue = xQueueCreate(128, sizeof(twai_message_t));
  if (can_rx_queue == nullptr) {
    Serial.println("ERROR: CAN worker queue allocation failed");
    return false;
  }
  const BaseType_t created = xTaskCreatePinnedToCore(
      canRxTask, "can-rx", 4096, nullptr, 4, &can_rx_task_handle, 1);
  if (created != pdPASS) {
    Serial.println("ERROR: CAN RX task creation failed");
    can_rx_task_handle = nullptr;
    return false;
  }
  Serial.println("CAN worker: high-priority RX task running on core 1");
  return true;
}

void canRxTask(void*) {
  twai_message_t frame{};
  for (;;) {
    if (can_rx_pause_requested || !can_started) {
      can_rx_task_paused = true;
      vTaskDelay(pdMS_TO_TICKS(1));
      continue;
    }
    can_rx_task_paused = false;
    if (twai_receive(&frame, pdMS_TO_TICKS(5)) != ESP_OK) continue;

    if (xQueueSend(can_rx_queue, &frame, 0) != pdTRUE) {
      ++can_rx_task_drops;
    }
  }
}

const char* kwpGearLabel(uint8_t code) {
  switch (code) {
    case 1: return "1";
    case 2: return "2";
    case 3: return "3";
    case 4: return "4";
    case 8: return "R candidate";
    case 9: return "P/N candidate";
    case 0: return "transition/unknown";
    default: return "unmapped";
  }
}

void applyKwpAssumedSignals() {
  // Correlated on 2026-10-03: voltage matched standard PID 0x42 within 5 mV;
  // RPM changed from a plausible 785.5 rpm idle to zero with engine stopped.
  // Preliminary drive/refill mapping on 2026-10-05: secondary 7F byte 04 and
  // engine 00 byte 28 tracked 0-63 km/h within +/-1; engine 00 byte 63 moved
  // from a low-tank median of 63 to a full-tank median of 241. The 2026-10-07
  // thermal audit disproved engine 34 byte 14 (it is a linear timer/counter).
  // Coolant is secondary 7F byte 07, duplicated at transmission 05 byte 04,
  // using the conventional raw-40 scaling. The 2026-10-12 cold reference
  // proved raw 68 = 28 C against the 30 C dash ambient; warmed raw 122 = 82 C.
  // Transmission 05 byte 39 uses the conventional raw-40 scaling and warmed
  // 27->85 C, then 78->86 C, making it the preliminary ATF field.
  // Transmission 05 byte 52 followed gears 1-4, with codes 8/9 retained as
  // explicit reverse/P-N candidates.
  const KwpLiveBlockState& engine = kwp_live.state(0);       // 0x7E0:00
  const KwpLiveBlockState& transmission = kwp_live.state(16);  // 0x7E1:05
  const KwpLiveBlockState& summary = kwp_live.state(25);  // 0x7E1, local ID 0x7F.
  if (!summary.valid || summary.length < 5 ||
      summary.updated_ms == kwp_assumed_signals_applied_ms) {
    return;
  }
  kwp_assumed_signals_applied_ms = summary.updated_ms;
  const uint16_t voltage_mv =
      (static_cast<uint16_t>(summary.data[0]) << 8) | summary.data[1];
  const uint16_t rpm_raw =
      (static_cast<uint16_t>(summary.data[2]) << 8) | summary.data[3];
  const float rpm = rpm_raw / 4.0f;
  kwp_speed_secondary_kmh = summary.data[4];
  if (engine.valid && engine.length > 0x63) {
    kwp_speed_engine_kmh = engine.data[0x28];
    kwp_fuel_level_raw = engine.data[0x63];
    obd_fuel_pct = std::min<uint16_t>(
        100, (static_cast<uint16_t>(kwp_fuel_level_raw) * 100 +
              kKwpFuelFullReferenceRaw / 2) /
                 kKwpFuelFullReferenceRaw);
  }
  if (summary.length > 0x07) {
    kwp_coolant_candidate_c = static_cast<int16_t>(summary.data[0x07]) - 40;
    obd_coolant_c = kwp_coolant_candidate_c;
  }
  if (transmission.valid && transmission.length > 0x52) {
    if (transmission.length > 0x39) {
      kwp_atf_candidate_c = transmission.data[0x39] >= 40
                                  ? transmission.data[0x39] - 40
                                  : 0;
    }
    kwp_gear_code = transmission.data[0x52];
  }
  obd_control_voltage_mv = voltage_mv;
  obd_engine_rpm = static_cast<uint16_t>(rpm);
  obd_speed_kmh = kwp_speed_secondary_kmh;
  signal_store.updateObd(kwp_speed_secondary_kmh, rpm, obd_coolant_c, obd_fuel_pct,
                         voltage_mv / 1000.0f, millis());
}

void receiveCanFrames() {
  if (can_rx_queue == nullptr) return;
  twai_message_t frame{};
  while (xQueueReceive(can_rx_queue, &frame, 0) == pdTRUE) {
    ++received_frames;
    can_frame_seen = true;
    last_can_frame_ms = millis();
    twai_message_t flow_control{};
    bool flow_control_required = false;
    kwp_live.observe(frame, millis(), flow_control, flow_control_required);
    applyKwpAssumedSignals();
    if (flow_control_required) {
      if (twai_transmit(&flow_control, 0) == ESP_OK) {
        ++transmitted_frames;
        writeFrame(flow_control, "kwp-fc");
      } else {
        ++obd_tx_failures;
      }
    }
    observeObdProbeResponse(frame);
    decodeObdResponse(frame);
    writeFrame(frame);
  }
}

bool transmitMode01(uint32_t identifier, bool extended, uint8_t pid,
                    const char* log_interface) {
  twai_message_t request{};
  request.identifier = identifier;
  request.extd = extended;
  request.data_length_code = 8;
  request.data[0] = 0x02;
  request.data[1] = 0x01;
  request.data[2] = pid;
  last_obd_request_pid = pid;
  last_obd_request_ms = millis();
  if (twai_transmit(&request, 0) == ESP_OK) {
    ++transmitted_frames;
    writeFrame(request, log_interface);
    return true;
  }
  ++obd_tx_failures;
  return false;
}

bool startObdProbe() {
  if (!can_started || !obd_poll_enabled || ota_in_progress || can_recovering ||
      obd_probe_active) {
    return false;
  }
  obd_probe_active = true;
  obd_probe_completed = false;
  obd_probe_next_step = 0;
  obd_probe_current_step = UINT16_MAX;
  obd_probe_last_tx_ms = millis() - kObdProbeIntervalMs;
  obd_probe_response_mask = 0;
  obd_probe_negative_mask = 0;
  obd_probe_responses = 0;
  obd_probe_negative_responses = 0;
  obd_probe_extended_responses = 0;
  obd_probe_multiframe_responses = 0;
  obd_probe_flow_controls = 0;
  obd_probe_last_nrc = 0;
  obd_probe_last_response_id = 0;
  obd_probe_last_response_extended = false;
  obd_probe_last_response_pid = 0;
  obd_probe_completed_ms = 0;
  kwp_live.reset(millis());
  Serial.printf("OBD probe: starting %u fixed read-only diagnostic requests\n",
                kObdProbeStepCount);
  return true;
}

void serviceObdProbe() {
  if (!obd_probe_active || !can_started || !obd_poll_enabled || ota_in_progress ||
      can_recovering) {
    return;
  }
  const uint32_t now = millis();
  if (now - obd_probe_last_tx_ms < kObdProbeIntervalMs) return;
  if (obd_probe_next_step >= kObdProbeStepCount) {
    if (now - obd_probe_last_tx_ms < kObdProbeFinalSettleMs) return;
    obd_probe_active = false;
    obd_probe_completed = true;
    obd_probe_completed_ms = now;
    Serial.printf("OBD probe: complete positive=%u negative=%u multi=%u fc=%u "
                  "mask=%08lX negative_mask=%08lX ext=%u\n",
                  obd_probe_responses,
                  obd_probe_negative_responses,
                  obd_probe_multiframe_responses,
                  obd_probe_flow_controls,
                  static_cast<unsigned long>(obd_probe_response_mask),
                  static_cast<unsigned long>(obd_probe_negative_mask),
                  obd_probe_extended_responses);
    return;
  }
  obd_probe_current_step = obd_probe_next_step++;
  obd_probe_last_tx_ms = now;
  const ObdProbeStep step = obdProbeStep(obd_probe_current_step);
  transmitProbeFrame(step, "probe-tx");
}

void serviceObdPoll() {
  if (!can_started || !obd_poll_enabled || ota_in_progress || can_recovering ||
      obd_probe_active || kwp_live.waiting() ||
      millis() - kwp_live.lastTxMs() < 100) {
    return;
  }
  const uint32_t now = millis();
  if (kwp_live.sleeping()) {
    if (last_obd_sleep_poll_ms < kwp_live.sleepEnteredMs()) {
      last_obd_sleep_poll_ms = kwp_live.sleepEnteredMs();
      return;
    }
    if (now - last_obd_sleep_poll_ms < kObdSleepPollIntervalMs) return;
    last_obd_sleep_poll_ms = now;
    ++obd_sleep_wake_polls;
    transmitMode01(0x7DF, false, 0x42, "wake-tx");
    return;
  }
  if (now - last_obd_poll_ms < kObdPollIntervalMs) return;
  last_obd_poll_ms = now;
  transmitMode01(0x7DF, false, nextObdPid(), "can0-tx");
}

void serviceKwpLive() {
  if (!can_started || ota_in_progress || can_recovering) return;
  twai_message_t request{};
  const uint32_t now = millis();
  if (!kwp_live.nextRequest(now, obd_poll_enabled, obd_probe_active,
                            last_obd_poll_ms, request)) {
    return;
  }
  if (twai_transmit(&request, 0) == ESP_OK) {
    ++transmitted_frames;
    writeFrame(request, "kwp-tx");
  } else {
    ++obd_tx_failures;
  }
}

void serviceStatusLed() {
  static int8_t current_state = -1;
  if (power_save_active) {
    if (current_state != 0) {
      neopixelWrite(board::kStatusLed, 0, 0, 0);
      current_state = 0;
    }
    return;
  }
  const uint32_t now = millis();
  int8_t next_state = 0;  // Off for the first ten seconds after boot.
  if (can_frame_seen && now - last_can_frame_ms < kCanActivityTimeoutMs) {
    next_state = 1;  // Recent CAN traffic: green.
  } else if (now >= kCanActivityTimeoutMs) {
    next_state = 2;  // No CAN frame for ten seconds: red.
  }
  if (next_state == current_state) return;
  current_state = next_state;
  if (current_state == 1) {
    neopixelWrite(board::kStatusLed, 0, 24, 0);
  } else if (current_state == 2) {
    neopixelWrite(board::kStatusLed, 24, 0, 0);
  } else {
    neopixelWrite(board::kStatusLed, 0, 0, 0);
  }
}

void printStatus() {
  twai_status_info_t status{};
  if (can_started) twai_get_status_info(&status);
  Serial.printf(
      "STATUS: mode=%s rx=%llu tx=%llu obd_rx=%llu tx_fail=%llu "
      "worker_drop=%u ack=%llu fail_alert=%llu gps=%s/%llu/%u/%u rs485=%s/%u "
      "logged=%llu dropped=%llu twai_errors=%u rx_missed=%u "
      "rx_overrun=%u state=%d storage=%s log=%s\n",
      canModeName(),
      static_cast<unsigned long long>(received_frames),
      static_cast<unsigned long long>(transmitted_frames),
      static_cast<unsigned long long>(obd_responses),
      static_cast<unsigned long long>(obd_tx_failures),
      can_rx_task_drops,
      static_cast<unsigned long long>(can_tx_success_alerts),
      static_cast<unsigned long long>(can_tx_alert_failures),
      gps_service.fixValid() ? "fix" : "no-fix",
      static_cast<unsigned long long>(gps_service.charsProcessed()),
      gps_service.passedChecksums(), gps_service.failedChecksums(),
      rs485_service.modeName(),
      rs485_service.receivedFrames(),
      static_cast<unsigned long long>(logged_frames),
      static_cast<unsigned long long>(dropped_frames), twai_errors,
      status.rx_missed_count, status.rx_overrun_count, status.state,
      storageName(), logging ? log_path.c_str() : "stopped");
}

bool restartCanAndLogging() {
  stopLogging();
  pauseCanRxTask();
  const bool was_started = can_started;
  can_started = false;
  if (was_started) {
    twai_stop();
    twai_driver_uninstall();
  }
  if (can_rx_queue != nullptr) xQueueReset(can_rx_queue);
  can_recovering = false;
  const bool started = startCan();
  if (started) startLogging();
  return started;
}

bool setObdPolling(bool enabled) {
  if (enabled == obd_poll_enabled) return true;
  obd_poll_enabled = enabled;
  obd_probe_active = false;
  kwp_live.reset(millis());
  if (enabled) {
    memset(obd_supported, 0, sizeof(obd_supported));
    memset(obd_ecu_responses, 0, sizeof(obd_ecu_responses));
    obd_pid_index = 0;
    obd_discovery_pid = 0;
    obd_discovery_attempts = 0;
    obd_discovery_complete = false;
    obd_ecu_mask = 0;
  }
  last_obd_poll_ms = millis();
  preferences.begin("jimny-can", false);
  preferences.putBool("obd_poll", enabled);
  preferences.end();
  return restartCanAndLogging();
}

void listLogs() {
  if (!mountStorage()) return;
  File root = storage_fs->open("/");
  if (!root) {
    Serial.printf("ERROR: cannot open %s root\n", storageName());
    return;
  }
  for (File entry = root.openNextFile(); entry; entry = root.openNextFile()) {
    if (!entry.isDirectory() && String(entry.name()).endsWith(".log")) {
      const String name = entry.name();
      Serial.printf("FILE: %s%s %u bytes [%s]\n", name.startsWith("/") ? "" : "/",
                    name.c_str(), entry.size(), storageName());
    }
    entry.close();
  }
  root.close();
}

void runCommand(String command) {
  command.trim();
  command.toLowerCase();
  if (command == "status") {
    printStatus();
  } else if (command == "start") {
    startLogging();
  } else if (command == "stop") {
    stopLogging();
  } else if (command == "files") {
    listLogs();
  } else if (command == "wifi") {
    Serial.printf("WiFi: mode=%s ssid=%s ip=%s OTA user=%s password=%s\n",
                  stationConnected() ? "station" :
                  (access_point_active ? "ap" : "offline"),
                  stationConnected() ? WiFi.SSID().c_str() : device_name.c_str(),
                  activeIp().c_str(), kOtaUsername, service_password.c_str());
  } else if (command == "wifi forget") {
    preferences.begin("jimny-can", false);
    preferences.remove("wifi_ssid");
    preferences.remove("wifi_pass");
    preferences.end();
    Serial.println("WiFi: saved network removed; rebooting into fallback AP");
    delay(250);
    ESP.restart();
  } else if (command == "obd on") {
    Serial.printf("OBD polling: %s\n", setObdPolling(true) ? "enabled" : "failed");
  } else if (command == "obd off") {
    Serial.printf("OBD polling: %s\n", setObdPolling(false) ? "disabled" : "failed");
  } else if (command == "obd probe") {
    Serial.printf("OBD probe: %s\n", startObdProbe() ? "started" : "not available");
  } else if (command == "help" || command == "?") {
    Serial.println("Commands: status, start, stop, files, wifi, wifi forget, obd on, obd off, obd probe, help");
  } else if (!command.isEmpty()) {
    Serial.println("Unknown command. Type 'help'.");
  }
}

void serviceSerial() {
  while (Serial.available() > 0) {
    const char character = static_cast<char>(Serial.read());
    if (character == '\n' || character == '\r') {
      if (!command_buffer.isEmpty()) {
        runCommand(command_buffer);
        command_buffer = "";
      }
    } else if (command_buffer.length() < 32) {
      command_buffer += character;
    }
  }
}

String htmlEscape(String value) {
  value.replace("&", "&amp;");
  value.replace("<", "&lt;");
  value.replace(">", "&gt;");
  value.replace("\"", "&quot;");
  value.replace("'", "&#39;");
  return value;
}

String jsonEscape(String value) {
  value.replace("\\", "\\\\");
  value.replace("\"", "\\\"");
  value.replace("\n", "\\n");
  value.replace("\r", "\\r");
  value.replace("\t", "\\t");
  return value;
}

String cleanTopic(String topic) {
  topic.trim();
  while (topic.startsWith("/")) topic.remove(0, 1);
  while (topic.endsWith("/")) topic.remove(topic.length() - 1);
  return topic.isEmpty() ? "jimny/can" : topic;
}

String mqttTopic(const char* suffix) {
  return cleanTopic(mqtt_base_topic) + "/" + suffix;
}

String defaultTeltonikaImei() {
  // Deterministic 15-digit test identity. The leading 9 marks a synthetic
  // gateway; the remaining digits are derived from the ESP hardware MAC.
  char imei[16];
  snprintf(imei, sizeof(imei), "9%014llu",
           ESP.getEfuseMac() % 100000000000000ULL);
  return String(imei);
}

bool validTeltonikaImei(const String& imei) {
  if (imei.length() < 8 || imei.length() > 17) return false;
  for (size_t i = 0; i < imei.length(); ++i) {
    if (!isDigit(imei[i])) return false;
  }
  return true;
}

void loadNetworkConfig() {
  char suffix[7];
  snprintf(suffix, sizeof(suffix), "%06lx",
           static_cast<unsigned long>(ESP.getEfuseMac() & 0xFFFFFFULL));
  device_name = "jimny-can-" + String(suffix);

  preferences.begin("jimny-can", false);
  service_password = preferences.getString("admin_pw", "");
  if (service_password.length() < 12) {
    static constexpr char kPasswordAlphabet[] =
        "ABCDEFGHJKLMNPQRSTUVWXYZabcdefghijkmnopqrstuvwxyz23456789";
    service_password = "Jm-";
    for (uint8_t i = 0; i < 13; ++i) {
      service_password +=
          kPasswordAlphabet[esp_random() % (sizeof(kPasswordAlphabet) - 1)];
    }
    preferences.putString("admin_pw", service_password);
    Serial.println("Admin: generated a new per-device password; record the serial output");
  }
  wifi_ssid = preferences.getString("wifi_ssid", "");
  wifi_password = preferences.getString("wifi_pass", "");
  mqtt_enabled = preferences.getBool("m_en", false);
  mqtt_host = preferences.getString("m_host", "");
  mqtt_port = preferences.getUShort("m_port", 1883);
  mqtt_user = preferences.getString("m_user", "");
  mqtt_password = preferences.getString("m_pass", "");
  mqtt_base_topic = cleanTopic(preferences.getString("m_topic", "jimny/can"));
  teltonika_config.enabled = preferences.getBool("tel_en", false);
  teltonika_config.host =
      preferences.getString("tel_host", "");
  teltonika_config.port = preferences.getUShort("tel_port", 5027);
  teltonika_config.imei =
      preferences.getString("tel_imei", defaultTeltonikaImei());
  teltonika_config.interval_ms =
      static_cast<uint32_t>(preferences.getUShort("tel_int", 15)) * 1000UL;
  const uint16_t power_save_delay_minutes = constrain(
      preferences.getUShort("pwr_delay_m", kDefaultPowerSaveDelayMinutes),
      static_cast<uint16_t>(0), kMaxPowerSaveDelayMinutes);
  power_save_delay_ms =
      static_cast<uint32_t>(power_save_delay_minutes) * 60UL * 1000UL;
  if (teltonika_config.port == 0) teltonika_config.port = 5027;
  if (!validTeltonikaImei(teltonika_config.imei)) {
    teltonika_config.imei = defaultTeltonikaImei();
  }
  teltonika_config.interval_ms =
      constrain(teltonika_config.interval_ms, 5000UL, 3600000UL);
  wg_enabled = preferences.getBool("wg_en", false);
  wg_private_key = preferences.getString("wg_priv", "");
  wg_address = preferences.getString("wg_addr", "");
  wg_peer_public_key = preferences.getString("wg_peer", "");
  wg_endpoint_host = preferences.getString("wg_host", "");
  wg_endpoint_port = preferences.getUShort("wg_port", 51820);
  wg_allowed_ips = preferences.getString("wg_allow", "");
  wg_preshared_key = preferences.getString("wg_psk", "");
  wg_keepalive = preferences.getUShort("wg_keep", 25);
  preferences.end();
  preferences.begin("jimny-can", false);
  boot_count = preferences.getUInt("boot_count", 0) + 1;
  preferences.putUInt("boot_count", boot_count);
  preferences.end();
  Serial.printf("WiFi config: %s%s\n", wifi_ssid.isEmpty() ? "not configured" : "saved SSID=",
                wifi_ssid.isEmpty() ? "" : wifi_ssid.c_str());
}

void saveIntegrationConfig() {
  preferences.begin("jimny-can", false);
  preferences.putBool("m_en", mqtt_enabled);
  preferences.putString("m_host", mqtt_host);
  preferences.putUShort("m_port", mqtt_port ? mqtt_port : 1883);
  preferences.putString("m_user", mqtt_user);
  preferences.putString("m_pass", mqtt_password);
  preferences.putString("m_topic", cleanTopic(mqtt_base_topic));
  preferences.putBool("tel_en", teltonika_config.enabled);
  preferences.putString("tel_host", teltonika_config.host);
  preferences.putUShort("tel_port",
                        teltonika_config.port ? teltonika_config.port : 5027);
  preferences.putString("tel_imei", teltonika_config.imei);
  preferences.putUShort(
      "tel_int",
      static_cast<uint16_t>(constrain(teltonika_config.interval_ms / 1000UL,
                                      5UL, 3600UL)));
  preferences.putUShort(
      "pwr_delay_m",
      static_cast<uint16_t>(min<uint32_t>(
          power_save_delay_ms / (60UL * 1000UL),
          static_cast<uint32_t>(kMaxPowerSaveDelayMinutes))));
  preferences.putBool("wg_en", wg_enabled);
  preferences.putString("wg_priv", wg_private_key);
  preferences.putString("wg_addr", wg_address);
  preferences.putString("wg_peer", wg_peer_public_key);
  preferences.putString("wg_host", wg_endpoint_host);
  preferences.putUShort("wg_port", wg_endpoint_port ? wg_endpoint_port : 51820);
  preferences.putString("wg_allow", wg_allowed_ips);
  preferences.putString("wg_psk", wg_preshared_key);
  preferences.putUShort("wg_keep", wg_keepalive ? wg_keepalive : 25);
  preferences.end();
}

void loadCanConfig() {
  preferences.begin("jimny-can", true);
  obd_poll_enabled = preferences.getBool("obd_poll", JIMNY_OBD_POLL_DEFAULT != 0);
  rs485_mode = static_cast<Rs485Mode>(preferences.getUChar("rs_mode", 0));
  if (static_cast<uint8_t>(rs485_mode) > static_cast<uint8_t>(Rs485Mode::ModbusMaster)) {
    rs485_mode = Rs485Mode::Disabled;
  }
  rs485_baud = preferences.getUInt("rs_baud", 9600);
  preferences.end();
}

void saveRs485Config() {
  preferences.begin("jimny-can", false);
  preferences.putUChar("rs_mode", static_cast<uint8_t>(rs485_mode));
  preferences.putUInt("rs_baud", rs485_baud);
  preferences.end();
}

void saveNetworkConfig(const String& ssid, const String& password) {
  preferences.begin("jimny-can", false);
  preferences.putString("wifi_ssid", ssid);
  preferences.putString("wifi_pass", password);
  preferences.end();
}

bool stationConnected() {
  return WiFi.status() == WL_CONNECTED;
}

String activeIp() {
  return stationConnected() ? WiFi.localIP().toString()
                            : WiFi.softAPIP().toString();
}

void startAccessPoint() {
  if (access_point_active) return;
  WiFi.mode(WIFI_AP_STA);
  if (!WiFi.softAP(device_name.c_str(), service_password.c_str())) {
    Serial.println("ERROR: WiFi fallback AP failed to start");
    return;
  }
  access_point_active = true;
  Serial.printf("WiFi AP: %s password=%s http://%s/\n", device_name.c_str(),
                service_password.c_str(), WiFi.softAPIP().toString().c_str());
}

void startWifi(bool allow_ap_fallback = true) {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setHostname(device_name.c_str());
  WiFi.mode(WIFI_STA);

  if (!wifi_ssid.isEmpty()) {
    Serial.printf("WiFi: connecting to %s\n", wifi_ssid.c_str());
    WiFi.begin(wifi_ssid.c_str(), wifi_password.c_str());
    const uint32_t started = millis();
    while (!stationConnected() && millis() - started < kWifiConnectTimeoutMs) {
      receiveCanFrames();
      gps_service.loop(millis());
      serviceClock(millis());
      delay(25);
    }
  } else {
    // Permit a one-time migration from an older sketch that used the Arduino
    // Wi-Fi driver's retained station profile instead of this app's NVS keys.
    // No credential is read back, logged, copied, or embedded in the image.
    Serial.println("WiFi: no Jimny profile; trying retained SDK station profile");
    WiFi.begin();
    const uint32_t started = millis();
    while (!stationConnected() && millis() - started < kWifiConnectTimeoutMs) {
      receiveCanFrames();
      gps_service.loop(millis());
      serviceClock(millis());
      delay(25);
    }
  }

  if (stationConnected()) {
    Serial.printf("WiFi: connected http://%s/\n",
                  WiFi.localIP().toString().c_str());
  } else if (allow_ap_fallback) {
    startAccessPoint();
  } else {
    WiFi.disconnect(false, false);
    WiFi.mode(WIFI_OFF);
    Serial.println("WiFi: parked heartbeat station unavailable; AP suppressed");
  }
}

void serviceWifi() {
  if (power_save_active && !stationConnected() &&
      !wifi_suspended_for_power_save) {
    mqtt.disconnect();
    teltonika.stop();
    stopWireGuard();
    if (access_point_active) {
      WiFi.softAPdisconnect(true);
      access_point_active = false;
    }
    WiFi.disconnect(false, false);
    WiFi.mode(WIFI_OFF);
    wifi_suspended_for_power_save = true;
    wifi_max_modem_power_save = false;
    Serial.println("POWER: parked WiFi link lost; radio suspended until vehicle wake");
    return;
  }
  if (wifi_suspended_for_power_save) return;
  if (stationConnected()) {
    wifi_lost_at_ms = 0;
    if (access_point_active) {
      WiFi.softAPdisconnect(true);
      WiFi.mode(WIFI_STA);
      access_point_active = false;
      ++wifi_reconnects;
      Serial.printf("WiFi: reconnected http://%s/\n",
                    WiFi.localIP().toString().c_str());
    }
    return;
  }

  if (wifi_lost_at_ms == 0) wifi_lost_at_ms = millis();
  if (!access_point_active &&
      millis() - wifi_lost_at_ms >= kWifiLossFallbackMs) {
    startAccessPoint();
  }
}

bool powerSaveBaseEligible() {
  const bool ecu_recent = power_save_policy::activityRecent(
      last_obd_response_ms, millis(), kObdActivityHoldMs);
  return obd_poll_enabled && kwp_live.sleeping() && !ecu_recent &&
      rs485_mode == Rs485Mode::Disabled && !ota_in_progress &&
      !obd_probe_active && !can_recovering;
}

bool powerSaveEligible() {
  const bool telemetry_confirmed = power_save_policy::telemetryReadyForPark(
      teltonika.enabled(), teltonika.outboxReady(),
      powerSaveIgnitionOffQueuedObserved());
  return powerSaveBaseEligible() && telemetry_confirmed;
}

bool powerSaveHoldEligible() {
  const bool telemetry_confirmed =
      power_save_policy::telemetryReadyWhileParked(
          teltonika.enabled(), teltonika.outboxReady(),
          powerSaveIgnitionOffQueuedObserved());
  return powerSaveBaseEligible() && telemetry_confirmed;
}

bool powerSaveIgnitionOffAckObserved() {
  return power_save_policy::ignitionOffAckObserved(
      kwp_live.sleepEnteredMs(), teltonika.lastAckMs(),
      teltonika.lastAckWasIgnitionOff());
}

bool powerSaveIgnitionOffQueuedObserved() {
  return power_save_policy::ignitionOffQueuedObserved(
      kwp_live.sleepEnteredMs(), teltonika.lastEnqueueMs(),
      teltonika.lastEnqueueWasIgnitionOff());
}

bool powerSaveDelayPending() {
  return power_save_policy::delayPending(
      powerSaveEligible(), kwp_live.sleepEnteredMs(), millis(),
      power_save_delay_ms);
}

uint32_t powerSaveDelayRemainingMs() {
  const uint32_t now = millis();
  const bool pending = power_save_policy::delayPending(
      powerSaveEligible(), kwp_live.sleepEnteredMs(), now,
      power_save_delay_ms);
  return power_save_policy::delayRemainingMs(
      pending, kwp_live.sleepEnteredMs(), now, power_save_delay_ms);
}

void resumeWifiAfterPowerSave() {
  if (!wifi_suspended_for_power_save) return;
  wifi_suspended_for_power_save = false;
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setHostname(device_name.c_str());
  WiFi.mode(WIFI_STA);
  if (!wifi_ssid.isEmpty()) {
    WiFi.begin(wifi_ssid.c_str(), wifi_password.c_str());
    wifi_lost_at_ms = millis();
    Serial.printf("POWER: WiFi station resumed; reconnecting to %s\n",
                  wifi_ssid.c_str());
  } else {
    startAccessPoint();
  }
}

[[noreturn]] void enterParkedDeepSleep(const char* reason) {
  if (logging) stopLogging();
  mqtt.disconnect();
  teltonika.stop();
  stopWireGuard();
  gps_service.enterStandby();
  if (access_point_active) {
    WiFi.softAPdisconnect(true);
    access_point_active = false;
  }
  WiFi.disconnect(false, false);
  WiFi.mode(WIFI_OFF);
  wifi_suspended_for_power_save = true;
  wifi_max_modem_power_save = false;

  pauseCanRxTask();
  if (can_started) {
    twai_stop();
    twai_driver_uninstall();
    can_started = false;
  }
  digitalWrite(board::kRs485Enable, LOW);
  digitalWrite(board::kRs485ReceiveEnable, LOW);
  digitalWrite(board::kPeripheral5VEnable, LOW);
  gpio_hold_en(static_cast<gpio_num_t>(board::kPeripheral5VEnable));
  gpio_deep_sleep_hold_en();
  neopixelWrite(board::kStatusLed, 0, 0, 0);

  if (parked_rtc_state.magic != kParkedRtcMagic) {
    parked_rtc_state = ParkedRtcState{kParkedRtcMagic};
  }
  ++parked_rtc_state.sleep_entries;
  esp_sleep_enable_timer_wakeup(kParkedDeepSleepIntervalUs);
  Serial.printf("POWER: deep sleep reason=%s wifi=off transceiver-rail=off "
                "timer-wake=%us entry=%u\n",
                reason, kParkedWakeIntervalMs / 1000,
                parked_rtc_state.sleep_entries);
  Serial.flush();
  esp_deep_sleep_start();
  abort();
}

bool parkedTimerWakeVehiclePresent() {
  ++parked_rtc_state.timer_wake_probes;
  const uint64_t responses_before = obd_responses;
  const uint32_t started = millis();
  ++obd_sleep_wake_polls;
  transmitMode01(0x7DF, false, 0x42, "deep-wake-tx");
  while (true) {
    receiveCanFrames();
    checkCanAlerts();
    const bool replied = obd_responses > responses_before &&
        last_obd_response_pid == 0x42;
    const auto decision = power_save_policy::parkedWakeDecision(
        replied, started, millis(), kParkedWakeProbeTimeoutMs);
    if (decision == power_save_policy::ParkedWakeDecision::ResumeActive) {
      ++parked_rtc_state.vehicle_wake_replies;
      ++obd_sleep_wake_replies;
      Serial.println("POWER: timer wake PID 42 reply; resuming full active boot");
      return true;
    }
    if (decision == power_save_policy::ParkedWakeDecision::SleepAgain) {
      Serial.println("POWER: timer wake found no vehicle reply; sleeping again");
      return false;
    }
    delay(1);
  }
}

TeltonikaSample makeTeltonikaSample(bool force_parked = false) {
  const VehicleSignals& signals = signal_store.current();
  const uint32_t now = millis();
  const bool vehicle_fresh = signals.vehicle_valid &&
      now - signals.vehicle_updated_ms <= kTeltonikaSignalFreshMs;
  const bool vehicle_values_valid = !force_parked && vehicle_fresh &&
      !kwp_live.sleeping();
  const bool vehicle_awake = !force_parked &&
      (vehicle_values_valid ||
       power_save_policy::activityRecent(last_obd_response_ms, now,
                                         kObdActivityHoldMs));
  const bool position_fresh = signals.position_valid &&
      now - signals.position_updated_ms <= kTeltonikaSignalFreshMs &&
      signals.satellites > 0;

  TeltonikaSample sample;
  sample.timestamp_ms = wallClockUnixMs();
  sample.ignition_valid = force_parked || vehicle_awake || kwp_live.sleeping();
  sample.ignition_on = vehicle_awake;
  sample.position_valid = position_fresh;
  sample.latitude_deg = signals.latitude_deg;
  sample.longitude_deg = signals.longitude_deg;
  sample.altitude_m = static_cast<int16_t>(constrain(
      lroundf(signals.altitude_m), -32768L, 32767L));
  sample.heading_deg = static_cast<uint16_t>(constrain(
      lroundf(signals.cog_deg), 0L, 359L));
  sample.satellites = signals.satellites;
  sample.gps_speed_kmh = static_cast<uint16_t>(constrain(
      lroundf(signals.sog_kmh), 0L, 65535L));
  sample.aux_voltage_valid = vehicle_values_valid;
  sample.aux_voltage_mv = static_cast<uint16_t>(constrain(
      lroundf(signals.control_voltage_v * 1000.0f), 0L, 65535L));
  sample.rpm_valid = vehicle_values_valid;
  sample.rpm = static_cast<uint16_t>(constrain(
      lroundf(signals.engine_rpm), 0L, 65535L));
  sample.coolant_valid = vehicle_values_valid;
  sample.coolant_c = static_cast<int16_t>(constrain(
      lroundf(signals.coolant_c), -128L, 127L));
  sample.obd_speed_valid = vehicle_values_valid;
  sample.obd_speed_kmh = static_cast<uint16_t>(constrain(
      lroundf(signals.speed_kmh), 0L, 65535L));
  // A zero is the repeatable acquisition placeholder at the start of a drive,
  // not a proved empty-tank reading. Publish positive values only.
  sample.fuel_valid = vehicle_values_valid && signals.fuel_pct > 0.0f;
  sample.fuel_pct = static_cast<uint8_t>(constrain(
      lroundf(signals.fuel_pct), 0L, 100L));
  return sample;
}

bool runParkedHeartbeatCycle() {
  ++parked_rtc_state.heartbeat_attempts;
  const uint32_t cycle_started = millis();
  Serial.printf("POWER: parked heartbeat %u starting; GPS=%u-%ums delivery=%ums\n",
                parked_rtc_state.heartbeat_attempts,
                kParkedHeartbeatGpsBaseTimeoutMs,
                kParkedHeartbeatGpsMaxTimeoutMs,
                kParkedHeartbeatDeliveryWindowMs);

  const uint32_t gps_checksums_before = gps_service.passedChecksums();
  startWifi(false);
  while (true) {
    receiveCanFrames();
    checkCanAlerts();
    gps_service.loop(millis());
    serviceClock(millis());
    const VehicleSignals& signals = signal_store.current();
    const bool fresh_fix = signals.position_valid &&
        millis() - signals.position_updated_ms <= kTeltonikaSignalFreshMs &&
        signals.satellites > 0;
    const bool receiver_active =
        gps_service.passedChecksums() > gps_checksums_before;
    const auto gps_decision = power_save_policy::parkedGpsDecision(
        fresh_fix, wallClockSynchronized(), receiver_active,
        gps_service.satellites(), cycle_started, millis(),
        kParkedHeartbeatGpsBaseTimeoutMs, kParkedHeartbeatGpsMaxTimeoutMs);
    if (gps_decision == power_save_policy::ParkedGpsDecision::Ready) break;
    if (gps_decision == power_save_policy::ParkedGpsDecision::GiveUp) {
      if (receiver_active && gps_service.satellites() > 0) {
        Serial.printf("GPS: parked partial lock timed out after %ums with %u satellite(s)\n",
                      millis() - cycle_started, gps_service.satellites());
      }
      break;
    }
    delay(10);
  }

  const TeltonikaSample sample = makeTeltonikaSample(true);
  if (!sample.position_valid) {
    ++parked_rtc_state.heartbeat_no_fix;
    Serial.println("POWER: parked heartbeat has no fresh GPS fix; queuing truthful off-only point");
  }
  const uint64_t queued_before = teltonika.pointsQueuedSession();
  teltonika.loop(millis(), sample, stationConnected(),
                 wallClockSynchronized(), false);
  const bool persisted = !teltonika.enabled() ||
      teltonika.pointsQueuedSession() > queued_before;
  if (persisted && teltonika.enabled()) {
    ++parked_rtc_state.heartbeat_persisted;
  }

  if (!power_save_policy::parkedHeartbeatCanSleep(
          teltonika.enabled(), teltonika.outboxReady(), persisted)) {
    Serial.printf("ERROR: parked heartbeat was not persisted; clock=%s outbox=%s; "
                  "continuing active boot for recovery\n",
                  clockQualityName(), teltonika.outboxReady() ? "ready" : "failed");
    return false;
  }

  if (stationConnected() && teltonika.enabled()) {
    const uint32_t delivery_started = millis();
    while (!teltonika.queueDrained() &&
           millis() - delivery_started < kParkedHeartbeatDeliveryWindowMs) {
      teltonika.loop(millis(), sample, true, wallClockSynchronized(), false);
      gps_service.loop(millis());
      serviceClock(millis());
      delay(1);
    }
    if (teltonika.queueDrained()) {
      ++parked_rtc_state.heartbeat_delivered;
      Serial.println("POWER: parked heartbeat queue delivered");
    } else {
      Serial.printf("POWER: parked heartbeat delivery window ended with %u queued\n",
                    teltonika.queuedPoints());
    }
  } else if (!stationConnected()) {
    ++parked_rtc_state.heartbeat_no_wifi;
    Serial.printf("POWER: parked heartbeat stored offline with %u queued\n",
                  teltonika.queuedPoints());
  }

  enterParkedDeepSleep(teltonika.queueDrained()
                           ? "parked-heartbeat-delivered"
                           : "parked-heartbeat-queued");
}

void enterPowerSave() {
  if (power_save_active) return;
  power_save_active = true;
  power_save_entered_ms = millis();
  ++power_save_entries;

  logging_suspended_for_power_save = logging;
  if (logging_suspended_for_power_save) stopLogging();
  neopixelWrite(board::kStatusLed, 0, 0, 0);

  Serial.printf("POWER: parked entry accepted logging=%s "
                "post-sleep-sample-persisted=%s queue=%u\n",
                logging_suspended_for_power_save ? "paused" : "already-off",
                powerSaveIgnitionOffQueuedObserved() ? "yes" : "no",
                teltonika.queuedPoints());
  enterParkedDeepSleep("vehicle-off-sample-persisted");
}

void exitPowerSave(const char* reason, bool resume_logging = true) {
  if (!power_save_active) return;
  power_save_accumulated_ms +=
      static_cast<uint32_t>(millis() - power_save_entered_ms);
  power_save_active = false;

  if (!setCpuFrequencyMhz(active_cpu_mhz)) {
    Serial.printf("WARN: could not restore CPU clock to %u MHz\n",
                  active_cpu_mhz);
  }
  resumeWifiAfterPowerSave();
  if (stationConnected()) {
    const esp_err_t result = esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    if (result != ESP_OK) {
      Serial.printf("WARN: WiFi normal modem sleep restore failed: %s\n",
                    esp_err_to_name(result));
    }
  }
  wifi_max_modem_power_save = false;
  if (resume_logging && logging_suspended_for_power_save) startLogging();
  if (resume_logging) logging_suspended_for_power_save = false;
  Serial.printf("POWER: active mode restored reason=%s cpu=%uMHz wifi=%s "
                "logging=%s\n",
                reason, getCpuFrequencyMhz(),
                wifi_suspended_for_power_save ? "off" : "enabled",
                logging ? "active" : "off");
}

void servicePowerSaving() {
  static uint32_t delay_reported_for_sleep_ms = 0;
  const bool eligible = powerSaveEligible();
  if (eligible) {
    if (powerSaveDelayPending()) {
      if (delay_reported_for_sleep_ms != kwp_live.sleepEnteredMs()) {
        delay_reported_for_sleep_ms = kwp_live.sleepEnteredMs();
        Serial.printf("POWER: parked entry delayed %umin after diagnostic "
                      "sleep; telemetry remains active\n",
                      power_save_delay_ms / 60000UL);
      }
      return;
    }
    enterPowerSave();
  }
  if (!eligible) delay_reported_for_sleep_ms = 0;
}

void serviceOtaRecovery() {
  if (!ota_in_progress || ota_last_progress_ms == 0 ||
      millis() - ota_last_progress_ms <= kOtaProgressTimeoutMs) {
    return;
  }
  Serial.printf("OTA: no progress for %us at %u/%u bytes; aborting inactive "
                "slot and rebooting unchanged image\n",
                kOtaProgressTimeoutMs / 1000,
                static_cast<unsigned>(ota_progress_bytes),
                static_cast<unsigned>(ota_progress_total_bytes));
  Update.abort();
  Serial.flush();
  delay(100);
  ESP.restart();
}

ip4_addr_t prefixToNetmask(uint8_t prefix) {
  ip4_addr_t mask;
  const uint32_t bits = prefix == 0 ? 0 : (0xFFFFFFFFUL << (32 - prefix));
  ip4_addr_set_u32(&mask, PP_HTONL(bits));
  return mask;
}

IPAddress parseAddressOnly(String address) {
  const int slash = address.indexOf('/');
  if (slash > 0) address = address.substring(0, slash);
  address.trim();
  IPAddress parsed;
  if (!parsed.fromString(address)) return IPAddress(0, 0, 0, 0);
  return parsed;
}

bool wireGuardConfigured() {
  return !wg_private_key.isEmpty() && !wg_address.isEmpty() &&
         !wg_peer_public_key.isEmpty() && !wg_endpoint_host.isEmpty() &&
         !wg_allowed_ips.isEmpty();
}

void stopWireGuard() {
  if (wg_netif != nullptr) {
    if (wg_peer_index != WIREGUARDIF_INVALID_INDEX) {
      wireguardif_disconnect(wg_netif, wg_peer_index);
      wireguardif_remove_peer(wg_netif, wg_peer_index);
      wg_peer_index = WIREGUARDIF_INVALID_INDEX;
    }
    wireguardif_shutdown(wg_netif);
    netif_remove(wg_netif);
    wg_netif = nullptr;
  }
  wg_active = false;
}

bool startWireGuard() {
  if (!wg_enabled || !stationConnected() || !wireGuardConfigured()) return false;
  last_wg_attempt_ms = millis();
  stopWireGuard();

  const IPAddress local = parseAddressOnly(wg_address);
  if (static_cast<uint32_t>(local) == 0) {
    wg_last_error = "invalid local address";
    return false;
  }
  uint8_t local_prefix = 24;
  const int local_slash = wg_address.indexOf('/');
  if (local_slash > 0) {
    const int parsed = wg_address.substring(local_slash + 1).toInt();
    if (parsed >= 8 && parsed <= 32) local_prefix = parsed;
  }

  struct wireguardif_init_data wg = {};
  struct wireguardif_peer peer = {};
  ip_addr_t ipaddr = IPADDR4_INIT(static_cast<uint32_t>(local));
  ip_addr_t gateway = IPADDR4_INIT_BYTES(0, 0, 0, 0);
  ip_addr_t netmask = IPADDR4_INIT_BYTES(0, 0, 0, 0);
  *ip_2_ip4(&netmask) = prefixToNetmask(local_prefix);
  wg.private_key = wg_private_key.c_str();
  wg.listen_port = wg_endpoint_port;
  wg.bind_netif = nullptr;

  wireguard_platform_init();
  memset(&wg_netif_struct, 0, sizeof(wg_netif_struct));
  wg_netif = netif_add(&wg_netif_struct, ip_2_ip4(&ipaddr), ip_2_ip4(&netmask),
                       ip_2_ip4(&gateway), &wg, &wireguardif_init, &ip_input);
  if (wg_netif == nullptr) {
    wg_last_error = "netif init failed";
    return false;
  }
  netif_set_up(wg_netif);
  wg_netif->mtu = 1280;

  wireguardif_peer_init(&peer);
  ip_addr_t endpoint = IPADDR4_INIT_BYTES(0, 0, 0, 0);
  IPAddress endpoint_literal;
  if (endpoint_literal.fromString(wg_endpoint_host)) {
    ip_addr_set_ip4_u32(&endpoint, static_cast<uint32_t>(endpoint_literal));
  } else {
    struct addrinfo* resolved = nullptr;
    struct addrinfo hint = {};
    if (lwip_getaddrinfo(wg_endpoint_host.c_str(), nullptr, &hint, &resolved) != 0 ||
        resolved == nullptr) {
      wg_last_error = "endpoint DNS failed";
      stopWireGuard();
      return false;
    }
    const struct in_addr address =
        reinterpret_cast<struct sockaddr_in*>(resolved->ai_addr)->sin_addr;
    inet_addr_to_ip4addr(ip_2_ip4(&endpoint), &address);
    lwip_freeaddrinfo(resolved);
  }

  if (!wg_preshared_key.isEmpty()) {
    size_t decoded = sizeof(wg_psk);
    memset(wg_psk, 0, sizeof(wg_psk));
    if (!wireguard_base64_decode(wg_preshared_key.c_str(), wg_psk, &decoded) ||
        decoded != WIREGUARD_SESSION_KEY_LEN) {
      wg_last_error = "invalid preshared key";
      stopWireGuard();
      return false;
    }
    peer.preshared_key = wg_psk;
  }
  peer.public_key = wg_peer_public_key.c_str();
  peer.endpoint_ip = endpoint;
  peer.endport_port = wg_endpoint_port;

  String allowed = wg_allowed_ips;
  const int comma = allowed.indexOf(',');
  if (comma > 0) allowed = allowed.substring(0, comma);
  allowed.trim();
  uint8_t allowed_prefix = 32;
  const int allowed_slash = allowed.indexOf('/');
  if (allowed_slash > 0) {
    const int parsed = allowed.substring(allowed_slash + 1).toInt();
    if (parsed >= 0 && parsed <= 32) allowed_prefix = parsed;
  }
  const IPAddress allowed_ip = parseAddressOnly(allowed);
  peer.allowed_ip = IPADDR4_INIT(static_cast<uint32_t>(allowed_ip));
  peer.allowed_mask = IPADDR4_INIT_BYTES(0, 0, 0, 0);
  *ip_2_ip4(&peer.allowed_mask) = prefixToNetmask(allowed_prefix);
  peer.keep_alive = wg_keepalive ? wg_keepalive : WIREGUARDIF_KEEPALIVE_DEFAULT;

  if (wireguardif_add_peer(wg_netif, &peer, &wg_peer_index) != ERR_OK ||
      wg_peer_index == WIREGUARDIF_INVALID_INDEX) {
    wg_last_error = "peer add failed";
    stopWireGuard();
    return false;
  }
  wireguardif_connect(wg_netif, wg_peer_index);
  wg_last_error = "";
  wg_active = true;
  Serial.printf("WireGuard: active address=%s endpoint=%s:%u\n", wg_address.c_str(),
                wg_endpoint_host.c_str(), wg_endpoint_port);
  return true;
}

void serviceWireGuard(uint32_t now) {
  if (!wg_enabled || wg_active || !stationConnected() ||
      !wireGuardConfigured() || ota_in_progress || power_save_active) {
    return;
  }
  if (last_wg_attempt_ms != 0 &&
      now - last_wg_attempt_ms < kWireGuardRetryIntervalMs) {
    return;
  }
  startWireGuard();
}

String statusJson() {
  twai_status_info_t can_status{};
  const bool can_ok = twai_get_status_info(&can_status) == ESP_OK;
  const VehicleSignals& signals = signal_store.current();
  char supported[8 * 9] = {};
  size_t supported_used = 0;
  for (size_t i = 0; i < 8; ++i) {
    supported_used += snprintf(supported + supported_used,
                               sizeof(supported) - supported_used,
                               "%s%08lX", i ? "," : "",
                               static_cast<unsigned long>(obd_supported[i]));
  }
  char probe_response_mask[9];
  char probe_negative_mask[9];
  char probe_last_response_id[9];
  snprintf(probe_response_mask, sizeof(probe_response_mask), "%08lX",
           static_cast<unsigned long>(obd_probe_response_mask));
  snprintf(probe_negative_mask, sizeof(probe_negative_mask), "%08lX",
           static_cast<unsigned long>(obd_probe_negative_mask));
  snprintf(probe_last_response_id, sizeof(probe_last_response_id), "%08lX",
           static_cast<unsigned long>(obd_probe_last_response_id));
  String json;
  json.reserve(5200);
  json += "{\"firmware\":\"" + String(kFirmwareVersion) + "\"";
  json += ",\"commit\":\"" + String(BUILD_COMMIT) + "\"";
  json += ",\"device\":\"" + jsonEscape(device_name) + "\"";
  json += ",\"uptime_ms\":" + String(millis());
  json += ",\"clock_quality\":\"" + String(clockQualityName()) + "\"";
  json += ",\"unix_time\":" + String(wallClockSynchronized() ? static_cast<unsigned long>(time(nullptr)) : 0UL);
  json += ",\"log_timestamp_basis\":\"monotonic-uptime\"";
  json += ",\"gps_utc_valid\":" +
      String(gps_service.utcValid(millis()) ? "true" : "false");
  json += ",\"gps_utc_age_ms\":" + String(gps_service.utcAgeMs(millis()));
  json += ",\"gps_utc_unix_ms\":" +
      String(static_cast<unsigned long long>(gps_service.utcUnixMs()));
  json += ",\"boot_count\":" + String(boot_count);
  json += ",\"reset_reason\":" + String(static_cast<int>(esp_reset_reason()));
  json += ",\"wake_cause\":" + String(static_cast<int>(boot_wakeup_cause));
  json += ",\"resumed_from_parked_sleep\":" +
      String(resumed_from_parked_sleep ? "true" : "false");
  json += ",\"parked_sleep_entries\":" +
      String(parked_rtc_state.magic == kParkedRtcMagic
                 ? parked_rtc_state.sleep_entries
                 : 0);
  json += ",\"parked_timer_wake_probes\":" +
      String(parked_rtc_state.magic == kParkedRtcMagic
                 ? parked_rtc_state.timer_wake_probes
                 : 0);
  json += ",\"parked_vehicle_wake_replies\":" +
      String(parked_rtc_state.magic == kParkedRtcMagic
                 ? parked_rtc_state.vehicle_wake_replies
                 : 0);
  json += ",\"parked_heartbeat_attempts\":" +
      String(parked_rtc_state.magic == kParkedRtcMagic
                 ? parked_rtc_state.heartbeat_attempts
                 : 0);
  json += ",\"parked_heartbeat_persisted\":" +
      String(parked_rtc_state.magic == kParkedRtcMagic
                 ? parked_rtc_state.heartbeat_persisted
                 : 0);
  json += ",\"parked_heartbeat_delivered\":" +
      String(parked_rtc_state.magic == kParkedRtcMagic
                 ? parked_rtc_state.heartbeat_delivered
                 : 0);
  json += ",\"parked_heartbeat_no_fix\":" +
      String(parked_rtc_state.magic == kParkedRtcMagic
                 ? parked_rtc_state.heartbeat_no_fix
                 : 0);
  json += ",\"parked_heartbeat_no_wifi\":" +
      String(parked_rtc_state.magic == kParkedRtcMagic
                 ? parked_rtc_state.heartbeat_no_wifi
                 : 0);
  json += ",\"free_heap\":" + String(ESP.getFreeHeap());
  json += ",\"min_free_heap\":" + String(ESP.getMinFreeHeap());
  json += ",\"max_alloc_heap\":" + String(ESP.getMaxAllocHeap());
  json += ",\"sketch_size_bytes\":" + String(ESP.getSketchSize());
  json += ",\"sketch_free_bytes\":" + String(ESP.getFreeSketchSpace());
  json += ",\"wifi\":\"" + String(stationConnected() ? "station" :
                                      (access_point_active ? "ap" : "offline")) + "\"";
  json += ",\"wifi_configured\":" + String(wifi_ssid.isEmpty() ? "false" : "true");
  json += ",\"ssid\":\"" + jsonEscape(stationConnected() ? WiFi.SSID() : device_name) + "\"";
  json += ",\"ip\":\"" + activeIp() + "\"";
  json += ",\"rssi_dbm\":" + String(stationConnected() ? WiFi.RSSI() : 0);
  json += ",\"wifi_reconnects\":" + String(wifi_reconnects);
  json += ",\"power_mode\":\"" +
      String(power_save_active ? "parked" : "active") + "\"";
  json += ",\"power_save_eligible\":" +
      String((power_save_active ? powerSaveHoldEligible()
                                : powerSaveEligible())
                 ? "true"
                 : "false");
  json += ",\"power_save_entry_eligible\":" +
      String(powerSaveEligible() ? "true" : "false");
  json += ",\"power_save_hold_eligible\":" +
      String(powerSaveHoldEligible() ? "true" : "false");
  json += ",\"power_save_delay_ms\":" + String(power_save_delay_ms);
  json += ",\"power_save_delay_pending\":" +
      String(powerSaveDelayPending() ? "true" : "false");
  json += ",\"power_save_delay_remaining_ms\":" +
      String(powerSaveDelayRemainingMs());
  json += ",\"power_save_post_sleep_ignition_off_ack\":" +
      String(powerSaveIgnitionOffAckObserved() ? "true" : "false");
  json += ",\"power_save_post_sleep_ignition_off_queued\":" +
      String(powerSaveIgnitionOffQueuedObserved() ? "true" : "false");
  json += ",\"power_save_waiting_for_telemetry\":" +
      String(teltonika.enabled() &&
                     (!teltonika.outboxReady() ||
                      !powerSaveIgnitionOffQueuedObserved())
                 ? "true"
                 : "false");
  json += ",\"power_save_entries\":" + String(power_save_entries);
  const uint64_t power_save_total_ms = power_save_accumulated_ms +
      (power_save_active
           ? static_cast<uint32_t>(millis() - power_save_entered_ms)
           : 0);
  json += ",\"power_save_total_ms\":" + String(power_save_total_ms);
  json += ",\"cpu_mhz\":" + String(getCpuFrequencyMhz());
  json += ",\"wifi_power_suspended\":" +
      String(wifi_suspended_for_power_save ? "true" : "false");
  json += ",\"wifi_max_modem_power_save\":" +
      String(wifi_max_modem_power_save ? "true" : "false");
  json += ",\"logging_power_suspended\":" +
      String(logging_suspended_for_power_save ? "true" : "false");
  json += ",\"parked_wake_interval_ms\":" +
      String(kParkedWakeIntervalMs);
  json += ",\"parked_gps_base_timeout_ms\":" +
      String(kParkedHeartbeatGpsBaseTimeoutMs);
  json += ",\"parked_gps_max_timeout_ms\":" +
      String(kParkedHeartbeatGpsMaxTimeoutMs);
  json += ",\"parked_wake_source\":\"timer-pid42-gps-heartbeat\"";
  json += ",\"parked_max_ignition_detection_delay_ms\":" +
      String(kParkedWakeIntervalMs + kParkedWakeProbeTimeoutMs);
  json += ",\"can_ok\":" + String(can_ok ? "true" : "false");
  json += ",\"can_state\":" + String(can_status.state);
  json += ",\"can_bitrate\":" + String(JIMNY_CAN_BITRATE);
  json += ",\"can_mode\":\"" + String(canModeName()) + "\"";
  json += ",\"can_listen_only\":" + String(canTransmitEnabled() ? "false" : "true");
  json += ",\"can_tx_policy\":\"bounded OBD Mode 01 and KWP service 21 reads only\"";
  json += ",\"can_recovering\":" + String(can_recovering ? "true" : "false");
  json += ",\"can_recent\":" + String(can_frame_seen &&
      millis() - last_can_frame_ms < kCanActivityTimeoutMs ? "true" : "false");
  json += ",\"received_frames\":" + String(received_frames);
  json += ",\"transmitted_frames\":" + String(transmitted_frames);
  json += ",\"can_tx_success_alerts\":" + String(can_tx_success_alerts);
  json += ",\"can_tx_idle_alerts\":" + String(can_tx_idle_alerts);
  json += ",\"can_tx_alert_failures\":" + String(can_tx_alert_failures);
  json += ",\"can_rx_worker\":" + String(can_rx_task_handle != nullptr ? "true" : "false");
  json += ",\"can_rx_worker_drops\":" + String(can_rx_task_drops);
  json += ",\"signal_vehicle_valid\":" + String(signals.vehicle_valid ? "true" : "false");
  json += ",\"signal_position_valid\":" + String(signals.position_valid ? "true" : "false");
  json += ",\"signal_vehicle_source\":\"" + String(SignalStore::sourceName(signals.vehicle_source)) + "\"";
  json += ",\"signal_position_source\":\"" + String(SignalStore::sourceName(signals.position_source)) + "\"";
  json += ",\"signal_speed_kmh\":" + String(signals.speed_kmh, 2);
  json += ",\"signal_engine_rpm\":" + String(signals.engine_rpm, 1);
  json += ",\"signal_coolant_c\":" + String(signals.coolant_c, 1);
  json += ",\"signal_fuel_pct\":" + String(signals.fuel_pct, 1);
  json += ",\"signal_voltage_v\":" + String(signals.control_voltage_v, 2);
  json += ",\"signal_latitude_deg\":" + String(signals.latitude_deg, 7);
  json += ",\"signal_longitude_deg\":" + String(signals.longitude_deg, 7);
  json += ",\"signal_sog_kmh\":" + String(signals.sog_kmh, 2);
  json += ",\"signal_cog_deg\":" + String(signals.cog_deg, 1);
  json += ",\"signal_altitude_m\":" + String(signals.altitude_m, 1);
  json += ",\"signal_hdop\":" + String(signals.hdop, 2);
  json += ",\"signal_satellites\":" + String(signals.satellites);
  json += ",\"signal_fix_quality\":" + String(signals.fix_quality);
  json += ",\"obd_responses\":" + String(obd_responses);
  json += ",\"obd_tx_failures\":" + String(obd_tx_failures);
  json += ",\"obd_negative_responses\":" + String(obd_negative_responses);
  json += ",\"obd_latency_ms\":" + String(last_obd_latency_ms);
  json += ",\"obd_discovery_complete\":" + String(obd_discovery_complete ? "true" : "false");
  json += ",\"obd_discovery_pid\":" + String(obd_discovery_pid);
  json += ",\"obd_supported_hex\":\"" + String(supported) + "\"";
  json += ",\"obd_ecu_mask\":" + String(obd_ecu_mask);
  json += ",\"obd_ecu_responses\":[";
  for (size_t i = 0; i < 8; ++i) {
    if (i) json += ',';
    json += String(obd_ecu_responses[i]);
  }
  json += ']';
  json += ",\"obd_last_pid\":" + String(last_obd_response_pid);
  json += ",\"obd_last_response_age_ms\":" +
      String(last_obd_response_ms == 0 ? 0 : millis() - last_obd_response_ms);
  json += ",\"vehicle_awake\":" +
      String(((signals.vehicle_valid &&
               millis() - signals.vehicle_updated_ms <= kTeltonikaSignalFreshMs &&
               !kwp_live.sleeping()) ||
              power_save_policy::activityRecent(
                  last_obd_response_ms, millis(), kObdActivityHoldMs))
                 ? "true"
                 : "false");
  json += ",\"obd_rpm\":" + String(obd_engine_rpm);
  json += ",\"obd_speed_kmh\":" + String(obd_speed_kmh);
  json += ",\"obd_coolant_c\":" + String(obd_coolant_c);
  json += ",\"obd_throttle_pct\":" + String(obd_throttle_pct);
  json += ",\"obd_fuel_pct\":" + String(obd_fuel_pct);
  json += ",\"obd_engine_load_pct\":" + String(obd_engine_load_pct);
  json += ",\"obd_map_kpa\":" + String(obd_map_kpa);
  json += ",\"obd_maf_cgps\":" + String(obd_maf_cgps);
  json += ",\"obd_runtime_s\":" + String(obd_runtime_s);
  json += ",\"obd_control_voltage_mv\":" + String(obd_control_voltage_mv);
  json += ",\"obd_intake_c\":" + String(obd_intake_c);
  json += ",\"obd_ambient_c\":" + String(obd_ambient_c);
  json += ",\"obd_oil_c\":" + String(obd_oil_c);
  json += ",\"obd_fuel_rate_cph\":" + String(obd_fuel_rate_cph);
  json += ",\"obd_dtc_count\":" + String(obd_dtc_count);
  json += ",\"obd_mil_on\":" + String(obd_mil_on ? "true" : "false");
  json += ",\"obd_distance_since_clear_km\":" + String(obd_distance_since_clear_km);
  json += ",\"kwp_mappings_preliminary\":true";
  json += ",\"kwp_speed_engine_kmh\":" + String(kwp_speed_engine_kmh);
  json += ",\"kwp_speed_secondary_kmh\":" + String(kwp_speed_secondary_kmh);
  json += ",\"kwp_fuel_level_raw\":" + String(kwp_fuel_level_raw);
  json += ",\"kwp_fuel_full_reference_raw\":" + String(kKwpFuelFullReferenceRaw);
  json += ",\"kwp_fuel_pct_estimate\":" + String(obd_fuel_pct);
  json += ",\"kwp_coolant_candidate_c\":" + String(kwp_coolant_candidate_c);
  json += ",\"kwp_atf_candidate_c\":" + String(kwp_atf_candidate_c);
  json += ",\"kwp_gear_code\":" + String(kwp_gear_code);
  json += ",\"kwp_gear_label\":\"" + String(kwpGearLabel(kwp_gear_code)) + "\"";
  json += ",\"obd_probe_active\":" + String(obd_probe_active ? "true" : "false");
  json += ",\"obd_probe_completed\":" + String(obd_probe_completed ? "true" : "false");
  json += ",\"obd_probe_step\":" + String(obd_probe_next_step);
  json += ",\"obd_probe_total_steps\":" + String(kObdProbeStepCount);
  json += ",\"obd_probe_response_mask\":\"" + String(probe_response_mask) + "\"";
  json += ",\"obd_probe_negative_mask\":\"" + String(probe_negative_mask) + "\"";
  json += ",\"obd_probe_responses\":" + String(obd_probe_responses);
  json += ",\"obd_probe_negative_responses\":" +
          String(obd_probe_negative_responses);
  json += ",\"obd_probe_extended_responses\":" + String(obd_probe_extended_responses);
  json += ",\"obd_probe_multiframe_responses\":" +
          String(obd_probe_multiframe_responses);
  json += ",\"obd_probe_flow_controls\":" + String(obd_probe_flow_controls);
  json += ",\"obd_probe_last_nrc\":" + String(obd_probe_last_nrc);
  json += ",\"obd_probe_last_response_id\":\"" + String(probe_last_response_id) + "\"";
  json += ",\"obd_probe_last_response_extended\":" + String(obd_probe_last_response_extended ? "true" : "false");
  json += ",\"obd_probe_last_response_pid\":" + String(obd_probe_last_response_pid);
  json += ",\"obd_probe_completed_ms\":" + String(obd_probe_completed_ms);
  json += ",\"kwp_live_blocks\":" + String(KwpLiveService::kBlockCount);
  json += ",\"kwp_live_requests\":" + String(kwp_live.requests());
  json += ",\"kwp_live_responses\":" + String(kwp_live.responses());
  json += ",\"kwp_live_timeouts\":" + String(kwp_live.timeouts());
  json += ",\"kwp_live_flow_controls\":" + String(kwp_live.flowControls());
  json += ",\"kwp_live_waiting\":" + String(kwp_live.waiting() ? "true" : "false");
  json += ",\"kwp_live_sleeping\":" + String(kwp_live.sleeping() ? "true" : "false");
  json += ",\"kwp_live_consecutive_timeouts\":" + String(kwp_live.consecutiveTimeouts());
  json += ",\"kwp_live_sleep_entered_ms\":" + String(kwp_live.sleepEnteredMs());
  json += ",\"kwp_live_wake_count\":" + String(kwp_live.wakeCount());
  json += ",\"obd_sleep_poll_interval_ms\":" + String(kObdSleepPollIntervalMs);
  json += ",\"obd_sleep_wake_polls\":" + String(obd_sleep_wake_polls);
  json += ",\"obd_sleep_wake_replies\":" + String(obd_sleep_wake_replies);
  json += ",\"logged_frames\":" + String(logged_frames);
  json += ",\"dropped_frames\":" + String(dropped_frames);
  json += ",\"flash_filtered_frames\":" + String(flash_filtered_frames);
  json += ",\"pruned_log_files\":" + String(pruned_log_files);
  json += ",\"twai_errors\":" + String(twai_errors);
  json += ",\"rx_missed\":" + String(can_status.rx_missed_count);
  json += ",\"rx_overrun\":" + String(can_status.rx_overrun_count);
  json += ",\"messages_waiting\":" + String(can_status.msgs_to_rx);
  json += ",\"storage\":\"" + String(storageName()) + "\"";
  json += ",\"sd_mounted\":" + String(sd_mounted ? "true" : "false");
  json += ",\"flash_mounted\":" + String(flash_mounted ? "true" : "false");
  json += ",\"storage_total_bytes\":" + String(storageTotalBytes());
  json += ",\"storage_used_bytes\":" + String(storageUsedBytes());
  json += ",\"storage_free_bytes\":" + String(storageFreeBytes());
  json += ",\"storage_used_percent\":" + String(storageUsedPercent());
  json += ",\"storage_trim_start_percent\":" + String(kStorageTrimStartPercent);
  json += ",\"storage_trim_target_percent\":" + String(kStorageTrimTargetPercent);
  json += ",\"logging\":" + String(logging ? "true" : "false");
  json += ",\"log_file\":\"" + jsonEscape(logging ? log_path : "") + "\"";
  json += ",\"log_size_bytes\":" +
      String(logging ? log_file.position() + flash_log_buffer_used : 0);
  json += ",\"mqtt_enabled\":" + String(mqtt_enabled ? "true" : "false");
  json += ",\"mqtt_connected\":" + String(mqtt.connected() ? "true" : "false");
  json += ",\"mqtt_host\":\"" + jsonEscape(mqtt_host) + "\"";
  json += ",\"mqtt_topic\":\"" + jsonEscape(cleanTopic(mqtt_base_topic)) + "\"";
  json += ",\"mqtt_publishes\":" + String(mqtt_publish_count);
  json += ",\"teltonika_enabled\":" +
          String(teltonika.enabled() ? "true" : "false");
  json += ",\"teltonika_state\":\"" + String(teltonika.stateName()) + "\"";
  json += ",\"teltonika_host\":\"" + jsonEscape(teltonika_config.host) + "\"";
  json += ",\"teltonika_port\":" + String(teltonika_config.port);
  json += ",\"teltonika_imei\":\"" + jsonEscape(teltonika_config.imei) + "\"";
  json += ",\"teltonika_interval_s\":" +
          String(teltonika_config.interval_ms / 1000UL);
  json += ",\"teltonika_current_ignition_valid\":" +
          String(current_teltonika_sample.ignition_valid ? "true" : "false");
  json += ",\"teltonika_current_ignition_on\":" +
          String(current_teltonika_sample.ignition_on ? "true" : "false");
  json += ",\"teltonika_current_position_valid\":" +
          String(current_teltonika_sample.position_valid ? "true" : "false");
  json += ",\"teltonika_fuel_publication\":\"positive-values-only\"";
  const bool current_vehicle_values_valid =
      current_teltonika_sample.aux_voltage_valid ||
      current_teltonika_sample.rpm_valid ||
      current_teltonika_sample.coolant_valid ||
      current_teltonika_sample.obd_speed_valid ||
      current_teltonika_sample.fuel_valid;
  json += ",\"teltonika_current_vehicle_values_valid\":" +
          String(current_vehicle_values_valid ? "true" : "false");
  json += ",\"teltonika_connect_attempts\":" +
          String(teltonika.connectAttempts());
  json += ",\"teltonika_handshakes\":" + String(teltonika.handshakes());
  json += ",\"teltonika_packets_sent\":" + String(teltonika.packetsSent());
  json += ",\"teltonika_packets_acked\":" + String(teltonika.packetsAcked());
  json += ",\"teltonika_failures\":" + String(teltonika.failures());
  json += ",\"teltonika_pending_bytes\":" + String(teltonika.pendingBytes());
  json += ",\"teltonika_delivery_in_progress\":" +
          String(teltonika.deliveryInProgress() ? "true" : "false");
  json += ",\"teltonika_outbox_ready\":" +
          String(teltonika.outboxReady() ? "true" : "false");
  json += ",\"teltonika_queue_drained\":" +
          String(teltonika.queueDrained() ? "true" : "false");
  json += ",\"teltonika_queued_points\":" +
          String(teltonika.queuedPoints());
  json += ",\"teltonika_queued_bytes\":" +
          String(teltonika.queuedBytes());
  json += ",\"teltonika_oldest_queued_timestamp_ms\":" +
          String(static_cast<unsigned long long>(
              teltonika.oldestQueuedTimestampMs()));
  json += ",\"teltonika_points_queued_session\":" +
          String(static_cast<unsigned long long>(
              teltonika.pointsQueuedSession()));
  json += ",\"teltonika_points_delivered_total\":" +
          String(static_cast<unsigned long long>(
              teltonika.pointsDeliveredTotal()));
  json += ",\"teltonika_last_delivered_timestamp_ms\":" +
          String(static_cast<unsigned long long>(
              teltonika.lastDeliveredTimestampMs()));
  json += ",\"teltonika_points_dropped_session\":" +
          String(static_cast<unsigned long long>(
              teltonika.pointsDroppedSession()));
  json += ",\"teltonika_outbox_recoveries\":" +
          String(teltonika.outboxRecoveries());
  json += ",\"teltonika_outbox_storage_failures\":" +
          String(teltonika.outboxStorageFailures());
  json += ",\"teltonika_unsupported_rx_bytes\":" +
          String(teltonika.unsupportedRxBytes());
  json += ",\"teltonika_last_ack_age_ms\":" +
          String(teltonika.lastAckMs() ? millis() - teltonika.lastAckMs() : 0);
  json += ",\"wireguard_enabled\":" + String(wg_enabled ? "true" : "false");
  json += ",\"wireguard_configured\":" + String(wireGuardConfigured() ? "true" : "false");
  json += ",\"wireguard_active\":" + String(wg_active ? "true" : "false");
  json += ",\"wireguard_address\":\"" + jsonEscape(wg_address) + "\"";
  json += ",\"wireguard_endpoint\":\"" + jsonEscape(wg_endpoint_host) + "\"";
  json += ",\"wireguard_error\":\"" + jsonEscape(wg_last_error) + "\"";
  json += ",\"rs485_mode\":\"" + String(rs485_service.modeName()) + "\"";
  json += ",\"rs485_baud\":" + String(rs485_service.baud());
  json += ",\"rs485_received_bytes\":" + String(rs485_service.receivedBytes());
  json += ",\"rs485_received_frames\":" + String(rs485_service.receivedFrames());
  json += ",\"rs485_valid_sentences\":" + String(rs485_service.validSentences());
  json += ",\"rs485_invalid_sentences\":" + String(rs485_service.invalidSentences());
  json += ",\"rs485_last_frame\":\"" + jsonEscape(rs485_service.lastFrame()) + "\"";
  json += ",\"gps_running\":" + String(gps_service.running() ? "true" : "false");
  json += ",\"gps_uart\":\"UART1\"";
  json += ",\"gps_rx_gpio\":" + String(board::kGpsRx);
  json += ",\"gps_tx_gpio\":" + String(board::kGpsTx);
  json += ",\"gps_baud\":9600";
  json += ",\"gps_chars\":" + String(static_cast<unsigned long long>(gps_service.charsProcessed()));
  json += ",\"gps_checksum_passed\":" + String(gps_service.passedChecksums());
  json += ",\"gps_checksum_failed\":" + String(gps_service.failedChecksums());
  json += ",\"gps_fix_valid\":" + String(gps_service.fixValid() ? "true" : "false");
  json += ",\"gps_fix_age_ms\":" + String(gps_service.fixAgeMs(millis()));
  json += ",\"gps_satellites\":" + String(gps_service.satellites());
  json += ",\"gps_hdop\":" + String(gps_service.hdop(), 2);
  json += ",\"gps_fix_quality\":" + String(gps_service.fixQuality());
  json += ",\"ota_in_progress\":" + String(ota_in_progress ? "true" : "false");
  json += ",\"ota_progress_bytes\":" + String(ota_progress_bytes);
  json += ",\"ota_progress_total_bytes\":" +
      String(ota_progress_total_bytes);
  json += ",\"ota_progress_age_ms\":" +
      String(ota_in_progress && ota_last_progress_ms != 0
                 ? millis() - ota_last_progress_ms
                 : 0);
  json += ",\"ota_progress_timeout_ms\":" +
      String(kOtaProgressTimeoutMs);
  json += ",\"admin_auth_enabled\":" + String(kAdminAuthEnabled ? "true" : "false");
  json += "}";
  return json;
}

String signalsJson() {
  const VehicleSignals& signals = signal_store.current();
  String json;
  json.reserve(620);
  json += "{\"schema\":1";
  json += ",\"device\":\"" + jsonEscape(device_name) + "\"";
  json += ",\"uptime_ms\":" + String(millis());
  json += ",\"vehicle_source\":\"" + String(SignalStore::sourceName(signals.vehicle_source)) + "\"";
  json += ",\"position_source\":\"" + String(SignalStore::sourceName(signals.position_source)) + "\"";
  json += ",\"speed_kmh\":" + String(signals.speed_kmh, 2);
  json += ",\"engine_rpm\":" + String(signals.engine_rpm, 1);
  json += ",\"coolant_c\":" + String(signals.coolant_c, 1);
  json += ",\"fuel_pct\":" + String(signals.fuel_pct, 1);
  json += ",\"fuel_raw\":" + String(kwp_fuel_level_raw);
  json += ",\"fuel_quality\":\"provisional-full-point-only\"";
  json += ",\"gear_code\":" + String(kwp_gear_code);
  json += ",\"gear_label\":\"" + String(kwpGearLabel(kwp_gear_code)) + "\"";
  json += ",\"gear_quality\":\"preliminary\"";
  json += ",\"atf_candidate_c\":" + String(kwp_atf_candidate_c);
  json += ",\"control_voltage_v\":" + String(signals.control_voltage_v, 2);
  json += ",\"latitude_deg\":" + String(signals.latitude_deg, 7);
  json += ",\"longitude_deg\":" + String(signals.longitude_deg, 7);
  json += ",\"sog_kmh\":" + String(signals.sog_kmh, 2);
  json += ",\"cog_deg\":" + String(signals.cog_deg, 1);
  json += ",\"altitude_m\":" + String(signals.altitude_m, 1);
  json += ",\"hdop\":" + String(signals.hdop, 2);
  json += ",\"satellites\":" + String(signals.satellites);
  json += ",\"fix_quality\":" + String(signals.fix_quality);
  json += "}";
  return json;
}

String hexBytes(const uint8_t* data, size_t length) {
  static constexpr char kHex[] = "0123456789ABCDEF";
  String value;
  value.reserve(length * 3);
  for (size_t i = 0; i < length; ++i) {
    if (i) value += ' ';
    value += kHex[data[i] >> 4];
    value += kHex[data[i] & 0x0F];
  }
  return value;
}

String liveDataJson() {
  const KwpLiveBlockState& engine_34 = kwp_live.state(7);
  const KwpLiveBlockState& secondary_05 = kwp_live.state(16);
  const KwpLiveBlockState& secondary_7f = kwp_live.state(25);
  const VehicleSignals& signals = signal_store.current();
  const uint32_t now = millis();
  const bool vehicle_data_valid = signals.vehicle_valid &&
      now - signals.vehicle_updated_ms <= kTeltonikaSignalFreshMs &&
      !kwp_live.sleeping();
  const bool vehicle_awake = vehicle_data_valid ||
      power_save_policy::activityRecent(last_obd_response_ms, now,
                                        kObdActivityHoldMs);
  const char* vehicle_state = vehicle_data_valid
                                  ? "live"
                                  : (vehicle_awake
                                         ? "awake"
                                         : (kwp_live.sleeping() ? "off"
                                                                : "unavailable"));
  const auto be16 = [](const KwpLiveBlockState& block, size_t offset) -> uint16_t {
    if (!block.valid || offset + 1 >= block.length) return 0;
    return (static_cast<uint16_t>(block.data[offset]) << 8) |
           block.data[offset + 1];
  };
  const auto be24 = [](const KwpLiveBlockState& block, size_t offset) -> uint32_t {
    if (!block.valid || offset + 2 >= block.length) return 0;
    return (static_cast<uint32_t>(block.data[offset]) << 16) |
           (static_cast<uint32_t>(block.data[offset + 1]) << 8) |
           block.data[offset + 2];
  };
  String json;
  json.reserve(18000);
  json += "{\"schema\":2,\"uptime_ms\":" + String(now);
  json += ",\"vehicle_state\":\"" + String(vehicle_state) + "\"";
  json += ",\"vehicle_data_valid\":" +
      String(vehicle_data_valid ? "true" : "false");
  json += ",\"vehicle_awake\":" + String(vehicle_awake ? "true" : "false");
  json += ",\"polling_enabled\":" + String(obd_poll_enabled ? "true" : "false");
  json += ",\"requests\":" + String(kwp_live.requests());
  json += ",\"responses\":" + String(kwp_live.responses());
  json += ",\"timeouts\":" + String(kwp_live.timeouts());
  json += ",\"flow_controls\":" + String(kwp_live.flowControls());
  json += ",\"sleeping\":" + String(kwp_live.sleeping() ? "true" : "false");
  json += ",\"wake_interval_ms\":" + String(kObdSleepPollIntervalMs);
  json += ",\"wake_polls\":" + String(obd_sleep_wake_polls);
  json += ",\"wake_replies\":" + String(obd_sleep_wake_replies);
  json += ",\"standard\":{";
  json += "\"mil_dtc_count\":" + String(obd_dtc_count);
  json += ",\"mil_on\":" + String(obd_mil_on ? "true" : "false");
  json += ",\"distance_since_clear_km\":" + String(obd_distance_since_clear_km);
  json += ",\"control_voltage_v\":" + String(obd_control_voltage_mv / 1000.0f, 3);
  json += ",\"rpm\":" + String(obd_engine_rpm);
  json += ",\"speed_kmh\":" + String(obd_speed_kmh);
  json += ",\"coolant_c\":" + String(obd_coolant_c);
  json += ",\"engine_load_valid\":" +
      String(obd_engine_load_valid ? "true" : "false");
  json += ",\"engine_load_pct\":" + String(obd_engine_load_pct);
  json += "},\"candidates\":{";
  json += "\"control_voltage_v\":" + String(be16(secondary_7f, 0) / 1000.0f, 3);
  json += ",\"rpm_7e1_05_00\":" + String(be16(secondary_05, 0) / 4.0f, 1);
  json += ",\"rpm_7e1_05_30\":" + String(be16(secondary_05, 0x30) / 4.0f, 1);
  json += ",\"rpm_7e1_7f_02\":" + String(be16(secondary_7f, 2) / 4.0f, 1);
  json += ",\"speed_7e0_00_28_kmh\":" + String(kwp_speed_engine_kmh);
  json += ",\"speed_7e1_7f_04_kmh\":" + String(kwp_speed_secondary_kmh);
  json += ",\"fuel_7e0_00_63_raw\":" + String(kwp_fuel_level_raw);
  json += ",\"fuel_pct_estimate\":" + String(obd_fuel_pct);
  json += ",\"coolant_7e1_7f_07_c\":" + String(kwp_coolant_candidate_c);
  json += ",\"atf_7e1_05_39_minus40_c\":" + String(kwp_atf_candidate_c);
  json += ",\"gear_7e1_05_52_code\":" + String(kwp_gear_code);
  json += ",\"gear_label\":\"" + String(kwpGearLabel(kwp_gear_code)) + "\"";
  json += ",\"odometer_7e0_34_0e_km\":" + String(be24(engine_34, 0x0E));
  json += ",\"odometer_quality\":\"candidate-matches-one-dash-reference\"";
  json += "},\"blocks\":[";
  for (size_t i = 0; i < KwpLiveService::kBlockCount; ++i) {
    if (i) json += ',';
    const KwpLiveBlockDefinition& definition = kwp_live.definition(i);
    const KwpLiveBlockState& state = kwp_live.state(i);
    char request_id[4];
    char response_id[4];
    char local_id[3];
    snprintf(request_id, sizeof(request_id), "%03X", definition.request_id);
    snprintf(response_id, sizeof(response_id), "%03X", definition.request_id + 8);
    snprintf(local_id, sizeof(local_id), "%02X", definition.local_id);
    json += "{\"request_id\":\"" + String(request_id) + "\"";
    json += ",\"response_id\":\"" + String(response_id) + "\"";
    json += ",\"local_id\":\"" + String(local_id) + "\"";
    json += ",\"label\":\"" + jsonEscape(definition.label) + "\"";
    json += ",\"valid\":" + String(state.valid ? "true" : "false");
    json += ",\"length\":" + String(state.length);
    json += ",\"updated_ms\":" + String(state.updated_ms);
    json += ",\"age_ms\":" + String(state.valid ? millis() - state.updated_ms : 0);
    json += ",\"responses\":" + String(state.response_count);
    json += ",\"changes\":" + String(state.change_count);
    json += ",\"timeouts\":" + String(state.timeout_count);
    json += ",\"negative\":" + String(state.negative_count);
    json += ",\"last_nrc\":" + String(state.last_nrc);
    json += ",\"latency_ms\":" + String(state.last_latency_ms);
    json += ",\"hex\":\"" + hexBytes(state.data, state.length) + "\"}";
  }
  json += "]}";
  return json;
}

String liveDataPage() {
  String page;
  page.reserve(12500);
  page = R"html(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Jimny live data</title><style>
*{box-sizing:border-box}body{font:15px system-ui,sans-serif;background:#0b0d0f;color:#edf0f2;margin:0}.wrap{max-width:1180px;margin:auto;padding:20px}.bar{position:sticky;top:0;z-index:2;background:#101316ee;backdrop-filter:blur(12px);border-bottom:1px solid #30363b}.bar .wrap{display:flex;align-items:center;justify-content:space-between;gap:18px}.nav{display:flex;gap:16px;flex-wrap:wrap}.nav a,a{color:#ff9a69}.nav a{text-decoration:none;font-size:13px}h1{margin:0;font-size:1.35rem}h2{margin:28px 0 12px;color:#ff8c42;font-size:1rem;text-transform:uppercase;letter-spacing:.08em}.hero{display:flex;align-items:center;justify-content:space-between;gap:16px;margin:8px 0 20px;padding:18px 20px;border-radius:14px;background:linear-gradient(135deg,#1c2227,#141719);border:1px solid #343a40}.hero strong{font-size:1.25rem}.chips{display:flex;gap:8px;flex-wrap:wrap}.chip{padding:6px 10px;border-radius:99px;background:#242a2f;color:#b8c0c7;font-size:.8rem}.summary,.blocks{display:grid;grid-template-columns:repeat(auto-fit,minmax(205px,1fr));gap:12px}.card{min-width:0;background:#171a1d;border:1px solid #30363b;border-radius:12px;padding:16px}.metric{font-size:1.6rem;font-weight:760;line-height:1.2;margin-bottom:5px}.ok{color:#63d477}.warn{color:#ffb54d}.bad{color:#ff6f61}.muted{color:#929aa1}.quality{display:inline-block;margin-top:9px;padding:3px 7px;border-radius:99px;background:#2c2620;color:#ffc77d;font-size:.72rem}.notice{border-color:#72532d;background:#201b16}.identity code{display:block;color:#ffc4aa;overflow-wrap:anywhere;margin:5px 0}.block h3{color:#ff8c42;margin:0 0 6px}.meta{color:#9aa2a9;font-size:.83rem}.bytes{display:grid;grid-template-columns:repeat(auto-fill,minmax(58px,1fr));gap:4px;margin-top:12px}.byte{background:#22272b;border-radius:5px;padding:5px;text-align:center;font:12px ui-monospace,monospace}.byte small{display:block;color:#737b82}.supported{line-height:1.7;color:#b6bdc3}details.advanced{margin-top:30px;border-top:1px solid #30363b;padding-top:18px}details.advanced>summary{cursor:pointer;color:#ff9a69;font-weight:700}code{color:#ffc4aa}@media(max-width:700px){.wrap{padding:14px}.bar{position:static}.bar .wrap,.hero{align-items:flex-start;flex-direction:column}.summary,.blocks{grid-template-columns:repeat(2,minmax(0,1fr))}.metric{font-size:1.35rem}}@media(max-width:430px){.summary,.blocks{grid-template-columns:1fr}}</style></head><body>
<header class="bar"><div class="wrap"><h1>Jimny</h1><nav class="nav"><a href="/">Live</a><a href="/diagnostics">Diagnostics</a><a href="/logs">Logs</a><a href="/integrations">Integrations</a></nav></div></header><main class="wrap">
<section class="hero"><div><strong>Live vehicle data</strong><div class="muted" id="deviceLine">Connecting to gateway…</div></div><div class="chips"><span class="chip" id="canChip">CAN —</span><span class="chip" id="gpsChip">GPS —</span><span class="chip" id="publishChip">Telemetry —</span><span class="chip" id="clockChip">Clock —</span></div></section>
<h2>Vehicle now</h2><div class="summary">
<section class="card"><div class="metric" id="speed">—</div><span class="muted">Vehicle speed</span></section>
<section class="card"><div class="metric" id="rpm">—</div><span class="muted">Engine speed</span></section>
<section class="card"><div class="metric" id="coolant">—</div><span class="muted">Coolant candidate</span><span class="quality">provisional</span></section>
<section class="card"><div class="metric" id="engineLoad">—</div><span class="muted">Engine load</span><span class="quality" id="engineLoadQuality">awaiting a valid source</span></section>
<section class="card"><div class="metric" id="odometer">—</div><span class="muted">Odometer candidate</span><span class="quality">one dash match; increment test pending</span></section>
<section class="card"><div class="metric" id="fuel">—</div><span class="muted">Fuel level estimate</span><span class="quality">full point only</span></section>
<section class="card"><div class="metric" id="gear">—</div><span class="muted">Selector state</span><span class="quality">9 = P/N, not distinguished</span></section>
<section class="card"><div class="metric" id="voltage">—</div><span class="muted">Control-module voltage</span></section>
<section class="card"><div class="metric" id="position">—</div><span class="muted">GPS position</span></section>
</div>
<h2>Health and references</h2><div class="summary"><section class="card"><div class="metric" id="health">Loading…</div><span class="muted">Diagnostic polling</span></section><section class="card"><div class="metric" id="distance">—</div><span class="muted">Distance since DTC clear — not odometer</span></section><section class="card"><div class="metric" id="atf">—</div><span class="muted">ATF temperature candidate</span><span class="quality">provisional</span></section><section class="card"><div class="metric" id="dtc">—</div><span class="muted">MIL / stored DTC count</span></section></div>
<section class="card notice" style="margin-top:18px"><b>Signal truth:</b> raw evidence is retained. Coolant, ATF, fuel, gear and odometer stay visibly provisional until their independent checks are complete; values are never rescaled merely to look plausible.</section>
<details class="advanced"><summary>Engineering evidence and raw ECU blocks</summary>
<h2>ECU identity evidence</h2><section class="card"><p>Read-only identity responses are retained in the raw probe log. They are not hard-coded into this page because part numbers and software versions vary by vehicle.</p><p class="quality">Redact VIN and location data before sharing a capture.</p></section>
<h2>Proprietary live blocks</h2><div id="blocks" class="blocks"></div>
<h2>Complete supported identifier inventory</h2><section class="card supported"><b>Engine 0x7E0 · service 0x21:</b> 00, 27, 28, 30, 31, 32, 33, 34, 35, 36, 3A, 3C, 3D, 3E, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, A2, D0<br><b>Engine 0x7E0 · service 0x1A:</b> 80, 81, 89, 8A, 8B, 8C, 8D, 8E, 90, 91, 92, 95, 97, 98, 99, 9A, 9E, 9F<br><b>Secondary 0x7E1 · service 0x21:</b> 05, 20, 21, 38, 39, 3A, 3B, 3C, 3D, 3E, 3F, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 4A, 4B, 60, 61, 62, 7F, 80<br><b>Secondary 0x7E1 · service 0x1A:</b> 80, 81, 89, 8A, 8B, 8C, 8D, 8E, 91, 92, 95, 97, 98, 99, 9A, 9F</section>
</details></main><script>
function byteGrid(hex){if(!hex)return '<span class="muted">Waiting for first response…</span>';return '<div class="bytes">'+hex.split(' ').map((v,i)=>'<span class="byte"><small>'+i.toString(16).toUpperCase().padStart(2,'0')+'</small>'+v+'</span>').join('')+'</div>'}
async function refresh(){try{const [d,s]=await Promise.all([fetch('/api/live',{cache:'no-store'}).then(r=>r.json()),fetch('/api/status',{cache:'no-store'}).then(r=>r.json())]);deviceLine.textContent=s.device+' · v'+s.firmware+' · '+s.commit;const awake=d.vehicle_state==='awake';canChip.textContent=s.can_recent?'CAN active':(d.vehicle_state==='off'?'Vehicle off':(awake?'Vehicle awake':'CAN quiet'));gpsChip.textContent=s.gps_fix_valid?(s.gps_satellites+' satellites · HDOP '+Number(s.gps_hdop).toFixed(2)):'GPS no fix';publishChip.textContent=s.teltonika_enabled?(s.teltonika_state+' · '+s.teltonika_packets_acked+' ACKs'):'Telemetry off';clockChip.textContent=(s.clock_quality||'uptime-only').replace('-',' ');const off=d.vehicle_state==='off';const unknown=!d.vehicle_data_valid;const unavailable=off?'Vehicle off':(awake?'Reacquiring':'—');speed.textContent=unknown?unavailable:(d.candidates.speed_7e1_7f_04_kmh+' km/h');rpm.textContent=unknown?unavailable:(d.candidates.rpm_7e1_7f_02.toFixed(0)+' rpm');coolant.textContent=unknown?unavailable:(d.candidates.coolant_7e1_7f_07_c+' °C');engineLoad.textContent=unknown?unavailable:(d.standard.engine_load_valid?(d.standard.engine_load_pct+'%'):'Not available');engineLoadQuality.textContent=d.standard.engine_load_valid?'standard PID 04':'proprietary candidate still required';odometer.textContent=unknown?unavailable:(d.candidates.odometer_7e0_34_0e_km+' km');fuel.textContent=unknown?unavailable:(d.candidates.fuel_pct_estimate+'%');gear.textContent=unknown?unavailable:(d.candidates.gear_label+' · code '+d.candidates.gear_7e1_05_52_code);voltage.textContent=unknown?unavailable:(d.standard.control_voltage_v.toFixed(2)+' V');position.textContent=s.signal_position_valid?(Number(s.signal_latitude_deg).toFixed(5)+', '+Number(s.signal_longitude_deg).toFixed(5)):'No fix';distance.textContent=unknown?unavailable:(d.standard.distance_since_clear_km+' km');atf.textContent=unknown?unavailable:(d.candidates.atf_7e1_05_39_minus40_c+' °C');dtc.textContent=unknown?unavailable:((d.standard.mil_on?'MIL on · ':'MIL off · ')+d.standard.mil_dtc_count+' DTC');health.textContent=off?('Vehicle off · wake check every '+Math.round(d.wake_interval_ms/1000)+' s'):(awake?'Vehicle awake · data reacquiring':(d.responses+'/'+d.requests+' replies'));health.className='metric '+(off||awake?'warn':'ok');blocks.innerHTML=d.blocks.map(b=>'<article class="card block"><h3>'+b.label+'</h3><div class="meta">0x'+b.request_id+' → 0x'+b.response_id+' · service 21 '+b.local_id+'</div><div class="meta">'+(b.valid?(b.length+' bytes · '+b.age_ms+' ms old · '+b.latency_ms+' ms'):'no response yet')+' · responses '+b.responses+' · changes '+b.changes+' · timeouts '+b.timeouts+'</div>'+byteGrid(b.hex)+'</article>').join('')}catch(e){deviceLine.textContent='Gateway link lost';health.textContent='Unavailable';health.className='metric bad'}}refresh();setInterval(refresh,2000);
</script></body></html>)html";
  return page;
}

bool mqttConnect() {
  if (!mqtt_enabled || mqtt_host.isEmpty() || !stationConnected()) return false;
  mqtt.setServer(mqtt_host.c_str(), mqtt_port ? mqtt_port : 1883);
  mqtt.setBufferSize(3072);
  const String availability = mqttTopic("availability");
  const String client_id = device_name + "-telemetry";
  bool connected = false;
  if (!mqtt_user.isEmpty()) {
    connected = mqtt.connect(client_id.c_str(), mqtt_user.c_str(), mqtt_password.c_str(),
                             availability.c_str(), 1, true, "offline");
  } else {
    connected = mqtt.connect(client_id.c_str(), availability.c_str(), 1, true, "offline");
  }
  if (!connected) {
    Serial.printf("MQTT: connect failed state=%d\n", mqtt.state());
    return false;
  }
  mqtt.publish(availability.c_str(), "online", true);
  const String status = statusJson();
  if (mqtt.publish(mqttTopic("status").c_str(), status.c_str(), true)) ++mqtt_publish_count;
  const String signals = signalsJson();
  if (mqtt.publish(mqttTopic("signals").c_str(), signals.c_str(), false)) ++mqtt_publish_count;
  last_mqtt_publish_ms = millis();
  Serial.printf("MQTT: connected %s:%u topic=%s (publish-only)\n",
                mqtt_host.c_str(), mqtt_port, cleanTopic(mqtt_base_topic).c_str());
  return true;
}

void serviceMqtt() {
  if (!mqtt_enabled || !stationConnected() || ota_in_progress) return;
  const uint32_t now = millis();
  if (!mqtt.connected()) {
    if (now - last_mqtt_attempt_ms >= kMqttRetryIntervalMs) {
      last_mqtt_attempt_ms = now;
      mqttConnect();
    }
    return;
  }
  mqtt.loop();
  if (now - last_mqtt_publish_ms >= kMqttPublishIntervalMs) {
    const String status = statusJson();
    if (mqtt.publish(mqttTopic("status").c_str(), status.c_str(), true)) {
      ++mqtt_publish_count;
    }
    const String signals = signalsJson();
    if (mqtt.publish(mqttTopic("signals").c_str(), signals.c_str(), false)) {
      ++mqtt_publish_count;
    }
    last_mqtt_publish_ms = now;
  }
}

String getConfValue(const String& line) {
  const int equals = line.indexOf('=');
  if (equals < 0) return String();
  String value = line.substring(equals + 1);
  value.trim();
  return value;
}

bool importWireGuardConfig(String conf, String& error) {
  String private_key, address, peer_key, endpoint, allowed, psk;
  uint16_t keepalive = 25;
  bool in_interface = false;
  bool in_peer = false;
  conf.replace("\r", "");
  for (int start = 0; start < static_cast<int>(conf.length());) {
    int end = conf.indexOf('\n', start);
    if (end < 0) end = conf.length();
    String line = conf.substring(start, end);
    start = end + 1;
    line.trim();
    if (line.isEmpty() || line.startsWith("#")) continue;
    if (line == "[Interface]") {
      in_interface = true;
      in_peer = false;
    } else if (line == "[Peer]") {
      in_interface = false;
      in_peer = true;
    } else if (in_interface && line.startsWith("PrivateKey")) {
      private_key = getConfValue(line);
    } else if (in_interface && line.startsWith("Address")) {
      address = getConfValue(line);
    } else if (in_peer && line.startsWith("PublicKey")) {
      peer_key = getConfValue(line);
    } else if (in_peer && line.startsWith("Endpoint")) {
      endpoint = getConfValue(line);
    } else if (in_peer && line.startsWith("AllowedIPs")) {
      allowed = getConfValue(line);
    } else if (in_peer && line.startsWith("PresharedKey")) {
      psk = getConfValue(line);
    } else if (in_peer && line.startsWith("PersistentKeepalive")) {
      keepalive = getConfValue(line).toInt();
    }
  }
  if (private_key.isEmpty() || address.isEmpty() || peer_key.isEmpty() ||
      endpoint.isEmpty() || allowed.isEmpty()) {
    error = "WireGuard config needs PrivateKey, Address, Peer PublicKey, Endpoint, and AllowedIPs";
    return false;
  }
  String host = endpoint;
  uint16_t port = 51820;
  const int colon = endpoint.lastIndexOf(':');
  if (colon > 0) {
    host = endpoint.substring(0, colon);
    const int parsed_port = endpoint.substring(colon + 1).toInt();
    if (parsed_port > 0 && parsed_port <= 65535) port = parsed_port;
  }
  wg_private_key = private_key;
  wg_address = address;
  wg_peer_public_key = peer_key;
  wg_endpoint_host = host;
  wg_endpoint_port = port;
  wg_allowed_ips = allowed;
  wg_preshared_key = psk;
  wg_keepalive = keepalive ? keepalive : 25;
  return true;
}

String integrationsPage() {
  String page;
  page.reserve(7300);
  page += R"html(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Jimny integrations</title><style>*{box-sizing:border-box}body{font:16px system-ui;background:#0a0a0a;color:#e8e8e8}.wrap{max-width:760px;margin:30px auto;padding:16px}.card{background:#1a1a1a;border:1px solid #333;border-radius:12px;padding:22px;margin:14px 0}h1,h2{color:#ff6b35}label{display:block;margin-top:12px}input,textarea{width:100%;padding:10px;margin-top:4px;background:#222;color:white;border:1px solid #444;border-radius:7px}input[type=checkbox]{width:auto}button{margin-top:16px;padding:10px 14px;font-weight:bold;background:linear-gradient(135deg,#ff6b35,#ff8c42);color:white;border:0;border-radius:7px}a{color:#ff9a69}.muted{color:#999}</style></head><body><main class="wrap"><h1>Jimny Gateway · Integrations</h1><form class="card" method="post" action="/integrations/mqtt"><h2>MQTT telemetry</h2><label><input type="checkbox" name="enabled" )html";
  if (mqtt_enabled) page += "checked";
  page += R"html(> Enable outbound status publishing</label><label>Broker host<input name="host" value=")html";
  page += htmlEscape(mqtt_host);
  page += R"html("></label><label>Port<input name="port" type="number" min="1" max="65535" value=")html";
  page += String(mqtt_port);
  page += R"html("></label><label>Username<input name="user" value=")html";
  page += htmlEscape(mqtt_user);
  page += R"html("></label><label>Password<input name="password" type="password" placeholder="leave blank to keep saved password"></label><label>Base topic<input name="topic" value=")html";
  page += htmlEscape(mqtt_base_topic);
  page += R"html("></label><button>Save MQTT</button><p class="muted">Publish-only. No subscriptions or remote CAN-control path exist.</p></form>)html";
  page += R"html(<form class="card" method="post" action="/integrations/power"><h2>Parked-mode delay</h2><label>Delay after diagnostic sleep (minutes)<input name="delay_minutes" type="number" min="0" max="120" required value=")html";
  page += String(power_save_delay_ms / (60UL * 1000UL));
  page += R"html("></label><button>Save parked delay</button><p class="muted">Default 5 minutes. Parked entry requires the final ignition-off point to be durably queued, but an offline backlog no longer prevents sleep. Every 15 minutes the board probes the vehicle, records a parked GPS heartbeat, tries Wi-Fi delivery for a bounded window, and sleeps again even when Wi-Fi is unavailable. Remote access returns after an ECU reply. The selected delay survives reboot.</p></form>)html";
  page += R"html(<form class="card" method="post" action="/integrations/teltonika"><h2>Teltonika Codec8 TCP</h2><label><input type="checkbox" name="enabled" )html";
  if (teltonika_config.enabled) page += "checked";
  page += R"html(> Enable telemetry publishing</label><label>Server host<input name="host" required value=")html";
  page += htmlEscape(teltonika_config.host);
  page += R"html("></label><label>TCP port<input name="port" type="number" min="1" max="65535" value=")html";
  page += String(teltonika_config.port);
  page += R"html("></label><label>IMEI / gateway identity<input name="imei" inputmode="numeric" minlength="8" maxlength="17" required value=")html";
  page += htmlEscape(teltonika_config.imei);
  page += R"html("></label><label>Ignition-on interval (seconds)<input name="interval" type="number" min="5" max="3600" value=")html";
  page += String(teltonika_config.interval_ms / 1000UL);
  page += R"html("></label><button>Save Teltonika</button><p class="muted">Codec8 telemetry only. Timestamped points are queued durably while offline and replayed oldest-first; removal requires a server ACK. UTC comes from GPS when offline and NTP when connected. No fake coordinates or remote command channel.</p></form>)html";
  page += R"html(<form class="card" method="post" action="/integrations/wireguard"><h2>WireGuard</h2><label><input type="checkbox" name="enabled" )html";
  if (wg_enabled) page += "checked";
  page += R"html(> Enable WireGuard</label><label>Paste wg0.conf<textarea name="conf" rows="11" placeholder="[Interface]&#10;PrivateKey = ...&#10;Address = ...&#10;&#10;[Peer]&#10;PublicKey = ...&#10;Endpoint = ...&#10;AllowedIPs = ..."></textarea></label><button>Import / save</button><p class="muted">Secrets are kept in NVS and are never returned by the status API. Current address: )html";
  page += htmlEscape(wg_address);
  page += " · endpoint: ";
  page += htmlEscape(wg_endpoint_host);
  page += R"html(</p></form><p><a href="/">Back to diagnostics</a></p></main></body></html>)html";
  return page;
}

bool requireAdmin() {
  if (!kAdminAuthEnabled) return true;
  if (server.authenticate(kOtaUsername, service_password.c_str())) return true;
  server.requestAuthentication();
  return false;
}

void handleMqttSave() {
  if (!requireAdmin()) return;
  mqtt_enabled = server.hasArg("enabled");
  mqtt_host = server.arg("host");
  const int port = server.arg("port").toInt();
  mqtt_port = port > 0 && port <= 65535 ? port : 1883;
  mqtt_user = server.arg("user");
  if (!server.arg("password").isEmpty()) mqtt_password = server.arg("password");
  mqtt_base_topic = cleanTopic(server.arg("topic"));
  saveIntegrationConfig();
  mqtt.disconnect();
  if (mqtt_enabled) mqttConnect();
  server.sendHeader("Location", "/integrations");
  server.send(303);
}

void handleTeltonikaSave() {
  if (!requireAdmin()) return;
  TeltonikaConfig next = teltonika_config;
  next.enabled = server.hasArg("enabled");
  next.host = server.arg("host");
  next.host.trim();
  const int port = server.arg("port").toInt();
  next.port = port > 0 && port <= 65535 ? static_cast<uint16_t>(port) : 5027;
  next.imei = server.arg("imei");
  next.imei.trim();
  const int interval = server.arg("interval").toInt();
  next.interval_ms =
      static_cast<uint32_t>(constrain(interval, 5, 3600)) * 1000UL;
  if (next.host.isEmpty() || !validTeltonikaImei(next.imei)) {
    server.send(400, "text/plain",
                "Teltonika needs a server host and an 8-17 digit identity");
    return;
  }
  teltonika_config = next;
  saveIntegrationConfig();
  teltonika.configure(teltonika_config);
  server.sendHeader("Location", "/integrations");
  server.send(303);
}

void handlePowerSaveSettings() {
  if (!requireAdmin()) return;
  String value = server.arg("delay_minutes");
  value.trim();
  if (value.isEmpty()) {
    server.send(400, "text/plain", "Parked delay is required");
    return;
  }
  for (size_t i = 0; i < value.length(); ++i) {
    if (!isDigit(value[i])) {
      server.send(400, "text/plain", "Parked delay must be whole minutes");
      return;
    }
  }
  const unsigned long minutes = value.toInt();
  if (minutes > kMaxPowerSaveDelayMinutes) {
    server.send(400, "text/plain", "Parked delay must be 0-120 minutes");
    return;
  }
  power_save_delay_ms = minutes * 60UL * 1000UL;
  saveIntegrationConfig();
  server.sendHeader("Location", "/integrations");
  server.send(303);
}

void handleWireGuardSave() {
  if (!requireAdmin()) return;
  wg_enabled = server.hasArg("enabled");
  const String conf = server.arg("conf");
  String error;
  if (!conf.isEmpty() && !importWireGuardConfig(conf, error)) {
    server.send(400, "text/plain", error);
    return;
  }
  saveIntegrationConfig();
  stopWireGuard();
  if (wg_enabled) startWireGuard();
  server.sendHeader("Location", "/integrations");
  server.send(303);
}

String rs485Page() {
  String page;
  page.reserve(3600);
  page += R"html(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Jimny RS485</title><style>
*{box-sizing:border-box}body{font:15px system-ui;background:#0a0a0a;color:#e0e0e0;margin:0}.head{padding:24px;background:linear-gradient(135deg,#1a1a1a,#2d2d2d);border-bottom:2px solid #ff6b35}.wrap{max-width:760px;margin:auto;padding:22px}.card{background:#1a1a1a;border:1px solid #333;border-radius:12px;padding:22px;margin:16px 0}h1,h2{color:#ff6b35}label{display:block;margin:14px 0}select,input{width:100%;padding:11px;background:#222;color:#eee;border:1px solid #444;border-radius:7px}button,.btn{background:linear-gradient(135deg,#ff6b35,#ff8c42);color:white;border:0;border-radius:7px;padding:11px 17px;font-weight:700;text-decoration:none}code{color:#ffc4aa;word-break:break-all}.muted{color:#999}</style></head><body><div class="head"><div class="wrap"><h1>RS485</h1><div>Raw capture and NMEA 0183 GNSS foundation</div></div></div><main class="wrap"><form class="card" method="post" action="/rs485"><h2>Bus mode</h2><label>Mode<select name="mode">)html";
  const char* modes[] = {"disabled", "raw", "gnss"};
  for (const char* mode : modes) {
    page += "<option value='" + String(mode) + "'";
    if (String(mode) == rs485_service.modeName()) page += " selected";
    page += ">" + String(mode) + "</option>";
  }
  page += R"html(</select></label><label>Baud<input type="number" name="baud" min="1200" max="1000000" value=")html";
  page += String(rs485_baud);
  page += R"html("></label><button>Apply and save</button><p class="muted">8N1 in this release. Raw mode frames on line ending or 20 ms idle. GNSS mode validates NMEA checksums and parses active RMC fixes. Modbus RTU profiles are the next RS485 increment.</p></form><section class="card"><h2>Diagnostics</h2><p>Mode <b>)html";
  page += rs485_service.modeName();
  page += "</b> · bytes <b>" + String(rs485_service.receivedBytes()) +
          "</b> · frames <b>" + String(rs485_service.receivedFrames()) + "</b></p>";
  page += "<p>Valid NMEA <b>" + String(rs485_service.validSentences()) +
          "</b> · invalid <b>" + String(rs485_service.invalidSentences()) + "</b></p>";
  page += "<p>Last frame <code>" + htmlEscape(rs485_service.lastFrame()) + "</code></p>";
  page += R"html(</section><p><a class="btn" href="/">Dashboard</a></p></main></body></html>)html";
  return page;
}

void handleRs485Save() {
  if (!requireAdmin()) return;
  const Rs485Mode requested = Rs485Service::parseMode(server.arg("mode"));
  if (requested == Rs485Mode::ModbusMaster) {
    server.send(501, "text/plain", "Modbus master profile engine is not enabled in v0.8");
    return;
  }
  const uint32_t requested_baud = server.arg("baud").toInt();
  if (requested_baud < 1200 || requested_baud > 1000000) {
    server.send(400, "text/plain", "Baud must be 1200..1000000");
    return;
  }
  rs485_mode = requested;
  rs485_baud = requested_baud;
  saveRs485Config();
  rs485_service.begin(rs485_mode, rs485_baud, &signal_store);
  server.sendHeader("Location", "/rs485");
  server.send(303);
}

String dashboardPage() {
  String page;
  page.reserve(8200);
  page += R"html(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Jimny CAN logger</title><style>
*{box-sizing:border-box}body{font:15px system-ui,sans-serif;background:#0a0a0a;color:#e8e8e8;margin:0}.wrap{max-width:1100px;margin:auto;padding:20px}.bar{background:linear-gradient(135deg,#1a1a1a,#2d2d2d);border-bottom:2px solid #ff6b35;box-shadow:0 4px 20px #0008}.brand{display:flex;align-items:center;gap:14px}.logo{background:linear-gradient(135deg,#ff6b35,#ff8c42);border-radius:10px;padding:8px 12px;font-size:24px}.nav{background:#151515;border-bottom:1px solid #333}.nav .wrap{display:flex;gap:18px;overflow:auto;padding-top:0;padding-bottom:0}.nav a{padding:13px 0;text-decoration:none;text-transform:uppercase;font-size:11px;letter-spacing:.08em;color:#aaa;white-space:nowrap}.nav a:hover{color:#ff6b35}h1{margin:0;color:#ff6b35}h2{color:#ff8c42}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:14px}.grid>*{min-width:0}.card{min-width:0;overflow:hidden;background:#1a1a1a;border:1px solid #333;border-radius:12px;padding:18px;margin:8px 0;box-shadow:0 5px 16px #0005}.card p,.value,code{overflow-wrap:anywhere}.value{font-size:1.45rem;font-weight:700}.muted{color:#999}.ok{color:#63d477}.bad{color:#ff6f61}.warn{color:#ffb54d}button,.btn{display:inline-flex;align-items:center;justify-content:center;background:linear-gradient(135deg,#ff6b35,#ff8c42);color:white;border:0;border-radius:7px;padding:10px 14px;font-weight:700;text-decoration:none;cursor:pointer;text-align:center;line-height:1.2}.actions{display:flex;flex-wrap:wrap;align-items:stretch;gap:8px;margin-top:12px}.actions form{display:flex;min-width:0;margin:0}.actions button,.actions .btn{height:100%;max-width:100%;white-space:normal}a{color:#ff9a69}form{display:inline-block;margin:4px 5px 4px 0}code{color:#ffc4aa}@media(max-width:650px){.wrap{padding:15px}.grid{grid-template-columns:1fr}.actions>*{flex:1 1 140px}}</style></head><body>
<div class="bar"><div class="wrap"><div class="brand"><div class="logo">⚡</div><div><h1>Jimny Gateway</h1><div class="muted">)html";
  page += htmlEscape(device_name) + " · v" + kFirmwareVersion + " · " + BUILD_COMMIT;
  page += R"html(</div></div></div></div></div><nav class="nav"><div class="wrap"><a href="/">Live data</a><a href="/diagnostics">Diagnostics</a><a href="/logs">Storage</a><a href="/integrations">Integrations</a><a href="/wifi">Wi-Fi</a><a href="/update">Firmware</a><a href="/rs485">RS485</a></div></nav><main class="wrap"><div class="grid">
<section class="card"><h2>CAN / OBD</h2><div class="value" id="can">Loading…</div><p>Mode <b id="mode">—</b> · RX <b id="rx">0</b> · TX <b id="tx">0</b></p><p>OBD replies <b id="obdrx">0</b> · TX failures <b id="txfail">0</b></p><p>RPM <b id="rpm">0</b> · speed <b id="speed">0</b> km/h · coolant <b id="coolant">0</b> °C</p><p>Fuel <b id="fuel">0</b>% · gear <b id="gear">unmapped</b> · ATF candidate <b id="atf">0</b> °C</p><p class="muted">Speed, fuel, coolant and gear mappings are preliminary and retain raw evidence on the Live data page.</p><p>Probe <b id="probe">not run</b></p><p>Missed <b id="missed">0</b> · overrun <b id="overrun">0</b> · errors <b id="errors">0</b></p><div class="actions"><form method="post" action="/api/obd/enable"><button>Enable OBD polling</button></form><form method="post" action="/api/obd/disable"><button>Passive mode</button></form><form method="post" action="/api/obd/probe"><button>Run full read-only probe</button></form></div></section>
<section class="card"><h2>Logger</h2><div class="value" id="storage">Loading…</div><p>File <code id="file">—</code></p><p>Logged <b id="logged">0</b> · dropped <b id="dropped">0</b></p><p><span id="space">0</span> storage used · <a href="/logs">Browse logs</a></p><div class="actions"><form method="post" action="/api/storage/remount"><button>Retry SD / remount</button></form><form method="post" action="/api/log/start"><button>Start log</button></form><form method="post" action="/api/log/stop"><button>Stop log</button></form></div></section>
<section class="card"><h2>Network</h2><div class="value" id="wifi">Loading…</div><p id="net"></p><p>MQTT <b id="mqtt">—</b> · WireGuard <b id="wg">—</b></p><p>Teltonika <b id="teltonika">—</b> · ACKs <b id="teltonikaAcks">0</b> · failures <b id="teltonikaFailures">0</b></p><p>Outbox <b id="teltonikaQueue">—</b> · confirmed total <b id="teltonikaDelivered">0</b> · dropped <b id="teltonikaDropped">0</b></p><p class="ok" id="auth">Admin authentication enabled.</p><div class="actions"><a class="btn" href="/wifi">Wi-Fi setup</a><a class="btn" href="/integrations">Integrations</a><a class="btn" href="/update">OTA update</a></div></section>
<section class="card"><h2>RS485</h2><div class="value" id="rsMode">Loading…</div><p>Baud <b id="rsBaud">0</b> · bytes <b id="rsBytes">0</b> · frames <b id="rsFrames">0</b></p><p>NMEA valid <b id="rsValid">0</b> · invalid <b id="rsInvalid">0</b></p><div class="actions"><a class="btn" href="/rs485">Configure RS485</a></div></section>
<section class="card"><h2>System</h2><p>Uptime <b id="uptime">0</b></p><p>Clock <b id="clock">—</b></p><p>Free heap <b id="heap">0</b></p><div class="actions"><a class="btn" href="/api/status">JSON status</a><form method="post" action="/reboot"><button>Reboot</button></form></div></section>
</div><p class="muted">Updates every two seconds. The vehicle-bus transmit boundary is limited to fixed, bounded, read-only diagnostic polling.</p></main>
<script>async function refresh(){try{const s=await fetch('/api/status',{cache:'no-store'}).then(r=>r.json());
const canOk=s.can_ok&&s.can_state===1; document.querySelector('#can').textContent=!canOk?'CAN stopped':(s.can_recent?'Traffic active':'No recent traffic');document.querySelector('#can').className='value '+(canOk&&s.can_recent?'ok':'bad');
mode.textContent=s.can_mode;rx.textContent=s.received_frames;tx.textContent=s.transmitted_frames;obdrx.textContent=s.obd_responses;txfail.textContent=s.obd_tx_failures;rpm.textContent=s.obd_rpm;speed.textContent=s.obd_speed_kmh;coolant.textContent=s.obd_coolant_c;fuel.textContent=s.kwp_fuel_pct_estimate;gear.textContent=s.kwp_gear_label+' ('+s.kwp_gear_code+')';atf.textContent=s.kwp_atf_candidate_c;probe.textContent=s.obd_probe_active?('running '+s.obd_probe_step+'/'+s.obd_probe_total_steps):(s.obd_probe_completed?('done · '+s.obd_probe_responses+' replies'):'not run');missed.textContent=s.rx_missed;overrun.textContent=s.rx_overrun;errors.textContent=s.twai_errors;
storage.textContent=s.storage==='none'?'Unavailable':((s.logging?'Recording · ':'Mounted · ')+s.storage);storage.className='value '+(s.storage!=='none'?'ok':'bad');file.textContent=s.log_file||'—';logged.textContent=s.logged_frames;dropped.textContent=s.dropped_frames;space.textContent=s.storage_used_percent+'% ('+Math.round(s.storage_used_bytes/1024)+' / '+Math.round(s.storage_total_bytes/1024)+' KB)';
wifi.textContent=s.wifi;net.textContent=s.ssid+' · '+s.ip+(s.rssi_dbm?' · '+s.rssi_dbm+' dBm':'');mqtt.textContent=s.mqtt_enabled?(s.mqtt_connected?'connected':'enabled / offline'):'disabled';wg.textContent=s.wireguard_enabled?(s.wireguard_active?'active':'enabled / inactive'):'disabled';teltonika.textContent=s.teltonika_enabled?s.teltonika_state:'disabled';teltonikaAcks.textContent=s.teltonika_packets_acked;teltonikaFailures.textContent=s.teltonika_failures;teltonikaQueue.textContent=s.teltonika_outbox_ready?(s.teltonika_queued_points+' points · '+Math.round(s.teltonika_queued_bytes/1024)+' KB'):'unavailable';teltonikaDelivered.textContent=s.teltonika_points_delivered_total+(s.teltonika_last_delivered_timestamp_ms?(' · '+new Date(s.teltonika_last_delivered_timestamp_ms).toLocaleString()):'');teltonikaDropped.textContent=s.teltonika_points_dropped_session;auth.textContent=s.admin_auth_enabled?'Admin authentication enabled.':'Admin authentication disabled by build flag.';auth.className=s.admin_auth_enabled?'ok':'warn';rsMode.textContent=s.rs485_mode;rsBaud.textContent=s.rs485_baud;rsBytes.textContent=s.rs485_received_bytes;rsFrames.textContent=s.rs485_received_frames;rsValid.textContent=s.rs485_valid_sentences;rsInvalid.textContent=s.rs485_invalid_sentences;uptime.textContent=Math.floor(s.uptime_ms/1000)+' s';clock.textContent=s.clock_quality==='ntp'?'NTP synchronized':(s.clock_quality==='gps'?'GPS synchronized':'uptime only');heap.textContent=s.free_heap+' bytes';}catch(e){can.textContent='Web link lost';can.className='value bad'}}refresh();setInterval(refresh,2000);</script></body></html>)html";
  return page;
}

String wifiPage() {
  String page;
  page.reserve(2200);
  page += R"html(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Jimny Wi-Fi</title><style>*{box-sizing:border-box}body{font:16px system-ui;background:#0a0a0a;color:#e8e8e8}.box{max-width:560px;margin:40px auto;padding:24px;background:#1a1a1a;border:1px solid #333;border-radius:12px}h1{color:#ff6b35}label{display:block;margin-top:14px}input{width:100%;padding:10px;margin-top:4px;background:#222;color:white;border:1px solid #444;border-radius:7px}button{margin-top:18px;padding:10px 14px;font-weight:bold;background:linear-gradient(135deg,#ff6b35,#ff8c42);color:white;border:0;border-radius:7px}a{color:#ff9a69}.muted{color:#999}</style></head><body><div class="box"><h1>Jimny Gateway · Wi-Fi</h1><form method="post" action="/wifi"><label>SSID<input name="ssid" maxlength="32" required value=")html";
  page += htmlEscape(wifi_ssid) + "\"";
  page += R"html(></label><label>Password<input name="password" type="password" maxlength="63" placeholder="leave blank to keep saved password"></label><button>Save and reboot</button></form><form method="post" action="/wifi/forget" onsubmit="return confirm('Forget saved Wi-Fi and reboot into AP mode?')"><button>Forget network / use AP</button></form><p class="muted">Saved credentials are held in NVS and survive OTA. A blank password keeps the existing password when the SSID is unchanged. If the saved network is unavailable, the fallback AP starts automatically. This page requires the per-device admin password printed on USB serial.</p><p><a href="/">Back to diagnostics</a></p></div></body></html>)html";
  return page;
}

void redirectHome() {
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleWifiSave() {
  if (!requireAdmin()) return;
  const String ssid = server.arg("ssid");
  String password = server.arg("password");
  // Match the proven bridge behaviour: an empty password keeps the existing
  // secret when the SSID is unchanged instead of silently erasing it.
  if (password.isEmpty() && ssid == wifi_ssid) password = wifi_password;
  if (ssid.length() > 32 || password.length() > 63) {
    server.send(400, "text/plain", "SSID or password too long");
    return;
  }
  saveNetworkConfig(ssid, password);
  server.send(200, "text/html",
              "<!doctype html><meta name='viewport' content='width=device-width'>"
              "<p>Saved. Rebooting…</p>");
  delay(500);
  ESP.restart();
}

void handleWifiForget() {
  if (!requireAdmin()) return;
  preferences.begin("jimny-can", false);
  preferences.remove("wifi_ssid");
  preferences.remove("wifi_pass");
  preferences.end();
  server.send(200, "text/html",
              "<!doctype html><meta name='viewport' content='width=device-width'>"
              "<p>Saved Wi-Fi removed. Rebooting into fallback AP…</p>");
  delay(500);
  ESP.restart();
}

void handleSdRemount() {
  if (!requireAdmin()) return;
  teltonika.stop();
  stopLogging();
  unmountStorage();
  delay(20);
  startLogging();
  teltonika.beginOutbox(storage_fs);
  redirectHome();
}

bool safeLogPath(const String& path) {
  return path.startsWith("/jimny-") && path.endsWith(".log") &&
         path.indexOf("..") < 0 && path.indexOf('/', 1) < 0;
}

String formatBytes(uint64_t bytes) {
  if (bytes >= 1024ULL * 1024ULL) {
    return String(static_cast<double>(bytes) / (1024.0 * 1024.0), 2) + " MiB";
  }
  if (bytes >= 1024ULL) {
    return String(static_cast<double>(bytes) / 1024.0, 1) + " KiB";
  }
  return String(bytes) + " bytes";
}

String logsPage() {
  const uint64_t total = storageTotalBytes();
  const uint64_t used = storageUsedBytes();
  const uint64_t free = storageFreeBytes();
  const uint8_t used_percent = storageUsedPercent();
  String page;
  page.reserve(7200);
  page = R"html(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Jimny logs</title><style>
*{box-sizing:border-box}body{font:16px system-ui;background:#0a0a0a;color:#e8e8e8;margin:0}.wrap{max-width:900px;margin:auto;padding:24px}h1{color:#ff6b35}.card,.log{background:#1a1a1a;border:1px solid #333;border-radius:10px;padding:16px;margin:12px 0}.capacity{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;margin:16px 0}.metric{background:#222;border-radius:8px;padding:12px}.metric b{display:block;color:#ff8c42;font-size:1.15rem}.track{height:18px;background:#333;border-radius:99px;overflow:hidden}.fill{height:100%;background:linear-gradient(90deg,#63d477,#ffb54d 75%,#ff6f61)}.logs{display:grid;gap:10px}.log{display:flex;align-items:center;justify-content:space-between;gap:14px;margin:0}.name{min-width:0;overflow-wrap:anywhere}code{color:#ffc4aa}.muted{color:#999}.btn{display:inline-flex;align-items:center;justify-content:center;flex:0 0 auto;background:linear-gradient(135deg,#ff6b35,#ff8c42);color:#fff;border-radius:7px;padding:10px 14px;font-weight:700;text-decoration:none}.badge{display:inline-block;margin-left:8px;padding:3px 7px;border-radius:99px;background:#285d35;color:#8bef9f;font-size:.8rem}a{color:#ff9a69}@media(max-width:600px){.wrap{padding:16px}.capacity{grid-template-columns:1fr}.log{align-items:stretch;flex-direction:column}.btn{width:100%}}</style></head><body><main class="wrap"><h1>Jimny Gateway · Stored logs</h1><section class="card"><p>Backend: <b>)html";
  page += storageName();
  page += "</b></p><div class='capacity'><div class='metric'><b>" +
          formatBytes(total) + "</b>Total</div><div class='metric'><b>" +
          formatBytes(used) + "</b>Used</div><div class='metric'><b>" +
          formatBytes(free) + "</b>Available</div></div><div class='track' role='progressbar' aria-label='Storage used' aria-valuemin='0' aria-valuemax='100' aria-valuenow='" +
          String(used_percent) + "'><div class='fill' style='width:" +
          String(used_percent) + "%'></div></div><p><b>" + String(used_percent) +
          "% used</b> · retention starts at " + String(kStorageTrimStartPercent) +
          "% and removes the oldest closed logs until usage is below " +
          String(kStorageTrimTargetPercent) + "%.</p></section><h2>Log files</h2><div class='logs'>";
  size_t log_count = 0;
  if (storage_fs != nullptr) {
    File root = storage_fs->open("/");
    for (File entry = root.openNextFile(); entry; entry = root.openNextFile()) {
      String name = entry.name();
      if (!name.startsWith("/")) name = "/" + name;
      if (!entry.isDirectory() && safeLogPath(name)) {
        const bool active = logging && name == log_path;
        const uint64_t size = active ? log_file.position() : entry.size();
        page += "<article class='log'><div class='name'><code>" + htmlEscape(name) +
                "</code><div class='muted'>" + formatBytes(size);
        if (active) page += "<span class='badge'>recording</span>";
        page += "</div></div><a class='btn' download href='/api/log/download?name=" +
                name + "'>Download</a></article>";
        ++log_count;
      }
      entry.close();
    }
    root.close();
  }
  if (log_count == 0) page += "<p class='card muted'>No stored logs.</p>";
  page += "</div><p><a href='/'>Back to diagnostics</a></p></main></body></html>";
  return page;
}

void handleLogDownload() {
  if (!requireAdmin()) return;
  const String path = server.arg("name");
  if (storage_fs == nullptr || !safeLogPath(path) || !storage_fs->exists(path)) {
    server.send(404, "text/plain", "Log not found");
    return;
  }
  if (logging && path == log_path) {
    if (!flushBufferedLog()) {
      server.send(500, "text/plain", "Could not flush active log");
      return;
    }
    log_file.flush();
  }
  File file = storage_fs->open(path, FILE_READ);
  if (!file) {
    server.send(500, "text/plain", "Cannot open log");
    return;
  }
  uint64_t remaining = file.size();
  if (server.hasArg("tail_bytes")) {
    constexpr uint32_t kMaxTailBytes = 2U * 1024U * 1024U;
    uint32_t requested = static_cast<uint32_t>(server.arg("tail_bytes").toInt());
    requested = min(requested, kMaxTailBytes);
    if (requested > 0 && remaining > requested) {
      const uint64_t offset = remaining - requested;
      if (!file.seek(offset, SeekSet)) {
        file.close();
        server.send(500, "text/plain", "Cannot seek log");
        return;
      }
      remaining = requested;
    }
  }
  const String filename = path.substring(1);
  server.sendHeader("Content-Disposition", "attachment; filename=\"" + filename + "\"");
  server.setContentLength(remaining);
  server.send(200, "text/plain", "");
  WiFiClient client = server.client();
  uint8_t buffer[1024];
  while (remaining > 0 && client.connected()) {
    const size_t chunk = static_cast<size_t>(min<uint64_t>(sizeof(buffer), remaining));
    const size_t read = file.read(buffer, chunk);
    if (read == 0) break;
    size_t sent = 0;
    while (sent < read && client.connected()) {
      const size_t written = client.write(buffer + sent, read - sent);
      if (written == 0) {
        delay(1);
        continue;
      }
      sent += written;
    }
    remaining -= sent;
    yield();
  }
  file.close();
}

void setupWeb() {
  server.on("/", HTTP_GET, []() {
    if (requireAdmin()) server.send(200, "text/html; charset=utf-8", liveDataPage());
  });
  server.on("/diagnostics", HTTP_GET, []() {
    if (requireAdmin()) server.send(200, "text/html; charset=utf-8", dashboardPage());
  });
  server.on("/api/status", HTTP_GET, []() {
    if (requireAdmin()) server.send(200, "application/json", statusJson());
  });
  server.on("/live", HTTP_GET, []() {
    if (requireAdmin()) server.send(200, "text/html; charset=utf-8", liveDataPage());
  });
  server.on("/api/live", HTTP_GET, []() {
    if (requireAdmin()) server.send(200, "application/json", liveDataJson());
  });
  server.on("/logs", HTTP_GET, []() {
    if (requireAdmin()) server.send(200, "text/html; charset=utf-8", logsPage());
  });
  server.on("/api/log/download", HTTP_GET, handleLogDownload);
  server.on("/wifi", HTTP_GET, []() {
    if (requireAdmin()) server.send(200, "text/html; charset=utf-8", wifiPage());
  });
  server.on("/wifi", HTTP_POST, handleWifiSave);
  server.on("/wifi/forget", HTTP_POST, handleWifiForget);
  server.on("/integrations", HTTP_GET, []() {
    if (requireAdmin()) server.send(200, "text/html; charset=utf-8", integrationsPage());
  });
  server.on("/integrations/mqtt", HTTP_POST, handleMqttSave);
  server.on("/integrations/power", HTTP_POST, handlePowerSaveSettings);
  server.on("/integrations/teltonika", HTTP_POST, handleTeltonikaSave);
  server.on("/integrations/wireguard", HTTP_POST, handleWireGuardSave);
  server.on("/rs485", HTTP_GET, []() {
    if (requireAdmin()) server.send(200, "text/html; charset=utf-8", rs485Page());
  });
  server.on("/rs485", HTTP_POST, handleRs485Save);
  server.on("/api/storage/remount", HTTP_POST, handleSdRemount);
  server.on("/api/sd/remount", HTTP_POST, handleSdRemount);
  server.on("/api/log/start", HTTP_POST, []() {
    if (!requireAdmin()) return;
    startLogging();
    redirectHome();
  });
  server.on("/api/log/stop", HTTP_POST, []() {
    if (!requireAdmin()) return;
    stopLogging();
    redirectHome();
  });
  server.on("/api/obd/enable", HTTP_POST, []() {
    if (!requireAdmin()) return;
    setObdPolling(true);
    redirectHome();
  });
  server.on("/api/obd/disable", HTTP_POST, []() {
    if (!requireAdmin()) return;
    setObdPolling(false);
    redirectHome();
  });
  server.on("/api/obd/probe", HTTP_POST, []() {
    if (!requireAdmin()) return;
    if (!startObdProbe()) {
      server.send(409, "text/plain",
                  "Probe requires running OBD mode and no active update/recovery/probe");
      return;
    }
    redirectHome();
  });
  server.on("/reboot", HTTP_POST, []() {
    if (!requireAdmin()) return;
    stopLogging();
    server.send(200, "text/plain", "Rebooting");
    delay(250);
    ESP.restart();
  });
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });

  if (kAdminAuthEnabled) {
    ElegantOTA.begin(&server, kOtaUsername, service_password.c_str());
  } else {
    ElegantOTA.begin(&server);
  }
  ElegantOTA.onStart([]() {
    ota_in_progress = true;
    ota_last_progress_ms = millis();
    ota_progress_bytes = 0;
    ota_progress_total_bytes = 0;
    if (power_save_active) exitPowerSave("ota", false);
    pauseCanRxTask();
    obd_probe_active = false;
    kwp_live.reset(millis());
    mqtt.disconnect();
    teltonika.stop();
    gps_service.stop();
    stopLogging();
    Serial.println("OTA: update started; logging stopped cleanly");
  });
  ElegantOTA.onProgress([](size_t current, size_t total) {
    ota_last_progress_ms = millis();
    ota_progress_bytes = current;
    ota_progress_total_bytes = total;
  });
  ElegantOTA.onEnd([](bool success) {
    Serial.printf("OTA: %s\n", success ? "complete; rebooting" : "failed");
    ota_in_progress = false;
    ota_last_progress_ms = 0;
    if (!success) {
      resumeCanRxTask();
      gps_service.begin(&signal_store);
      startLogging();
      mqttConnect();
    }
  });
  server.begin();
  if (kAdminAuthEnabled) {
    Serial.printf("Web: http://%s/ OTA user=%s password=%s\n", activeIp().c_str(),
                  kOtaUsername, service_password.c_str());
  } else {
    Serial.printf("Web: http://%s/ admin authentication DISABLED (JIMNY_ADMIN_AUTH=0)\n",
                  activeIp().c_str());
  }
}

}  // namespace

void setup() {
  Serial.begin(kSerialBaud);
  boot_wakeup_cause = esp_sleep_get_wakeup_cause();
  if (boot_wakeup_cause == ESP_SLEEP_WAKEUP_TIMER &&
      time(nullptr) >= 1704067200) {
    clock_source = ClockSource::Rtc;
  }
  delay(boot_wakeup_cause == ESP_SLEEP_WAKEUP_TIMER ? 20 : 500);
  gpio_deep_sleep_hold_dis();
  gpio_hold_dis(static_cast<gpio_num_t>(board::kPeripheral5VEnable));
  active_cpu_mhz = getCpuFrequencyMhz();
  Serial.printf("\nesp32-jimny v%s (%s) CAN/OBD logger\n",
                kFirmwareVersion, BUILD_COMMIT);
  Serial.println("TX POLICY: bounded OBD Mode 01 and KWP service 21 reads only; body-control transmission is absent.");

  loadCanConfig();
  configureBoard();
  const bool can_ready = setupCanRxWorker() && startCan();
  const bool parked_timer_wake =
      boot_wakeup_cause == ESP_SLEEP_WAKEUP_TIMER &&
      parked_rtc_state.magic == kParkedRtcMagic;
  bool parked_heartbeat_wake = false;
  if (parked_timer_wake) {
    if (!can_ready) {
      Serial.println("POWER: timer wake CAN unavailable; staying awake for diagnostics");
    } else if (!parkedTimerWakeVehiclePresent()) {
      parked_heartbeat_wake = true;
    } else {
      resumed_from_parked_sleep = true;
    }
  }

  loadNetworkConfig();
  gps_service.begin(&signal_store);
  rs485_service.begin(rs485_mode, rs485_baud, &signal_store);
  Serial.printf("Teltonika Codec8 self-test: %s; mode=%s identity=%s\n",
                TeltonikaCodec8::selfTest() ? "PASS" : "FAIL",
                teltonika_config.enabled ? "enabled" : "disabled",
                teltonika_config.imei.c_str());
  teltonika.configure(teltonika_config);
  if (!can_ready) {
    Serial.println("ERROR: CAN did not start; diagnostics will remain available");
    mountStorage();
  } else if (parked_heartbeat_wake) {
    // A parked heartbeat needs durable storage but not a raw CAN log.
    mountStorage();
  } else {
    // Prefer microSD; use onboard LittleFS automatically when no card responds.
    startLogging();
  }
  if (!teltonika.beginOutbox(storage_fs)) {
    Serial.println("ERROR: Teltonika durable outbox unavailable; parked mode will remain inhibited");
  } else {
    Serial.printf("Teltonika outbox: ready with %u queued point(s), %llu previously delivered\n",
                  teltonika.queuedPoints(),
                  static_cast<unsigned long long>(
                      teltonika.pointsDeliveredTotal()));
  }
  sntp_set_time_sync_notification_cb(onNtpTimeSync);
  configTime(0, 0, "pool.ntp.org", "time.google.com");
  if (parked_heartbeat_wake) {
    runParkedHeartbeatCycle();
  }
  startWifi();
  setupWeb();
  if (MDNS.begin(device_name.c_str())) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("mDNS: http://%s.local/\n", device_name.c_str());
  } else {
    Serial.println("WARN: mDNS failed to start; use the numeric IP address");
  }
  if (wg_enabled && stationConnected()) startWireGuard();
  if (mqtt_enabled && stationConnected()) mqttConnect();
  Serial.println("Commands: status, start, stop, files, wifi, wifi forget, obd on, obd off, obd probe, help");
}

void loop() {
  static bool was_station_connected = stationConnected();
  receiveCanFrames();
  checkCanAlerts();
  serviceObdProbe();
  serviceKwpLive();
  serviceObdPoll();
  servicePowerSaving();
  gps_service.loop(millis());
  serviceClock(millis());
  rs485_service.loop(millis());
  serviceSerial();
  serviceStatusLed();
  serviceWifi();
  const bool station_connected = stationConnected();
  if (was_station_connected && !station_connected) {
    mqtt.disconnect();
    stopWireGuard();
  } else if (!was_station_connected && station_connected) {
    if (wg_enabled) startWireGuard();
    if (mqtt_enabled) mqttConnect();
  }
  was_station_connected = station_connected;
  serviceWireGuard(millis());
  const uint32_t telemetry_now = millis();
  const TeltonikaSample teltonika_sample = makeTeltonikaSample();
  current_teltonika_sample = teltonika_sample;
  teltonika.loop(telemetry_now, teltonika_sample, station_connected,
                 wallClockSynchronized(), ota_in_progress);
  serviceMqtt();
  server.handleClient();
  ElegantOTA.loop();
  serviceOtaRecovery();
  serviceLogging();

  const uint32_t now = millis();
  if (now - last_status_ms >= kStatusIntervalMs) {
    printStatus();
    last_status_ms = now;
  }
  delay(1);
}
