// clang-format off
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_MAX31865.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <math.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
// clang-format on

// Definisi tipe data dan struktur status sistem
struct ElectricalMeasurements {
  float voltageR = NAN, voltageS = NAN, voltageT = NAN;
  float currentR = NAN, currentS = NAN, currentT = NAN;
  float frequency = NAN, powerW = NAN, powerFactor = NAN;
  float activeEnergyKWh = NAN;
};

struct TemperatureMeasurement {
  float celsius = NAN;
};

enum class Health : uint8_t { SUSPECT, OK, FAULT };
enum class SystemState : uint8_t { INIT_SAFE, NORMAL, WARNING, TRIPPED, SENSOR_ERROR };

enum class FaultType : uint8_t {
  NONE,
  UNDERVOLTAGE,
  OVERVOLTAGE,
  OVERCURRENT_R,
  OVERCURRENT_S,
  OVERCURRENT_T,
  OVERLOAD,
  OVERHEAT,
  INVALID_MEASUREMENT,
  METER_SENSOR_ERROR,
  PT100_SENSOR_ERROR,
  FORCED_TRIP
};

enum class MeterProbeResult : uint8_t { NO_RESPONSE, OK, CONFIG_MISMATCH };

struct HealthStatus {
  Health meter = Health::SUSPECT;
  Health pt100 = Health::SUSPECT;
};

struct NetworkStatus {
  bool wifi = false;
  bool thingsboard = false;
};

namespace UserConfig {
// Konfigurasi Sistem: Motor Induksi 3-Fasa 380 VAC (Schneider Electric EasyLogic PM2230)
// Integrasi Power Meter: Schneider Electric EasyLogic PM2230 (METSEPM2230 - Class 0.5S)
constexpr const char* PROJECT_TITLE =
    "Sistem Monitoring & Proteksi Motor Induksi 3-Fasa (380 VAC)";
constexpr const char* FIRMWARE_ID = "MOTOR_PROTECTION_PM2230_FINAL";
constexpr const char* FIRMWARE_VERSION = "PROD_PM2230_V19";

// Kredensial WiFi Fisik Lapangan
constexpr const char* WIFI_SSID = "YOUR_FACTORY_WIFI_SSID";
constexpr const char* WIFI_PASSWORD = "YOUR_FACTORY_WIFI_PASSWORD";

// Kredensial ThingsBoard Cloud MQTT
constexpr const char* TB_HOST = "mqtt.thingsboard.cloud";
constexpr uint16_t TB_PORT = 1883;
constexpr const char* TB_ACCESS_TOKEN = "MOTOR_3PHASE_TOKEN";
constexpr const char* TB_DEVICE_NAME = "MOTOR_3PHASE_PM2230";

// Flag Telemetri ThingsBoard Cloud:
// Set 'true' saat tersambung internet aktif untuk telemetri cloud.
// Set 'false' saat pengujian meja atau hotspot tanpa internet agar ESP32 tidak freeze oleh DNS timeout.
constexpr bool ENABLE_THINGSBOARD = true;

// Web Server Lokal & Jaringan
constexpr uint16_t WEB_PORT = 80;
constexpr const char* HOSTNAME = "compressor15kw";
constexpr const char* OTA_PASSWORD = "";

// Mode Sensor Fisik Lapangan:
// Set 'true' saat sensor suhu fisik PT100 terpasang (normal operasional).
// Set 'false' hanya jika uji coba tanpa modul MAX31865 / PT100 (bypass suhu 28.5 C).
constexpr bool ENABLE_PT100_SENSOR = true;

// Set 'true' saat meter Schneider PM2230 terpasang di panel (normal operasional).
// Set 'false' jika uji meja mandiri sensor suhu PT100 tanpa meter terhubung.
constexpr bool ENABLE_METER_SENSOR = true;

// Set 'false' untuk operasional lapangan 380V (proteksi undervolt aktif jika V < 342V).
// Set 'true' jika uji meja kontak relai tanpa tegangan 380V (mencegah trip undervolt saat V=0V).
constexpr bool BYPASS_UNDERVOLT_FOR_TEST = false;
}  // namespace UserConfig

namespace Pin {
// =============================================================================
// ALOKASI PIN FISIK ESP32S 38P /V4/ Goouuu Expansion Board (G-V-S HEADER)
// Catatan Fisik Header 3-Baris:
// * Baris Luar   (Warna KUNING) = PIN SINYAL (S) -> KABEL KONTROL/DATA DI SINI
// * Baris Tengah (Warna MERAH)  = TEGANGAN (V)   -> 5V DC (Jumper 5V terpasang)
// * Baris Dalam  (Warna HITAM)  = GROUND (G)     -> 0V DC
//
// PERHATIAN KHUSUS RS485 (Hardware UART2):
// * Menggunakan Modul TTL to RS485 Hardware Auto Flow Control (4-Pin: GND, RXD, TXD, VCC)
// * Jalur TTL:
//   - Pin TXD Modul -> Pin S kuning P16 (GPIO 16 / RX2 Hardware)
//   - Pin RXD Modul -> Pin S kuning P17 (GPIO 17 / TX2 Hardware)
//   - Pin VCC Modul -> Pin V merah (3.3V atau 5V)
//   - Pin GND Modul -> Pin G hitam (0V GND)
// * Sisi RS485 (Terminal Blok Biru):
//   - Terminal A+   -> Terminal Schneider PM2230 (22) D1 [+]
//   - Terminal B-   -> Terminal Schneider PM2230 (23) D0 [-]
//   - Terminal GND  -> Ground Shield Kabel STP / Earth Panel (Filter derau)
// =============================================================================

// SISI KANAN (KOMUNIKASI & SENSOR)
constexpr uint8_t MAX_CS = 5;      // MAX31865 CS (Chip Select Suhu) -> Header P5 (Kuning S)
constexpr uint8_t RS485_RX = 16;   // Modul TXD ke UART2 RX Hardware -> Header P16 (Kuning S)
constexpr uint8_t RS485_TX = 17;   // Modul RXD ke UART2 TX Hardware -> Header P17 (Kuning S)
constexpr uint8_t MAX_SCK = 18;    // MAX31865 SCK (Clock SPI)       -> Header P18 (Kuning S)
constexpr uint8_t MAX_MISO = 19;   // MAX31865 MISO / SDO            -> Header P19 (Kuning S)
constexpr uint8_t LCD_SDA = 21;    // LCD 16x2 I2C SDA               -> Header P21 (Kuning S)
constexpr uint8_t LCD_SCL = 22;    // LCD 16x2 I2C SCL               -> Header P22 (Kuning S)
constexpr uint8_t MAX_MOSI = 23;   // MAX31865 MOSI / SDI            -> Header P23 (Kuning S)

// SISI KIRI (KONTROL AKTUATOR DAYA & INDIKATOR)
constexpr uint8_t MOTOR_RELAY = 26;  // Relai Kontaktor Fuji SC-N2 IN  -> Header P26 (Kuning S)
constexpr uint8_t BUZZER = 27;       // Buzzer Alarm Aktif 5V S/IO     -> Header P27 (Kuning S)
constexpr uint8_t LAMP_RELAY = 32;   // Relai SPDT Lampu Panel 220V IN -> Header P32 (Kuning S)
}  // namespace Pin

namespace RelayConfig {
constexpr bool ACTIVE_LOW = false;
}  // namespace RelayConfig

namespace Threshold {
// Nilai Ambang Batas Proteksi Motor Kompresor 3-Fasa 15 kW:
static float UNDERVOLT_V = 342.0f;    // 380V - 10% (Tegangan Kurang L-L)
static float OVERVOLT_V = 399.0f;     // 380V + 5%  (Tegangan Lebih L-L)
static float OVERCURRENT_A = 29.49f;  // 115% Inom 25.64A (Arus Lebih per Fasa)
static float OVERLOAD_W = 16500.0f;   // 16.5 kW (Beban Lebih Daya Aktif Total)
static float OVERHEAT_C = 100.0f;     // Batas Suhu Kumparan Motor (100 C)

constexpr float MIN_UNDERVOLT_V = 300.0f;
constexpr float MAX_UNDERVOLT_V = 375.0f;
constexpr float MIN_OVERVOLT_V = 385.0f;
constexpr float MAX_OVERVOLT_V = 460.0f;
constexpr float MIN_OVERCURRENT_A = 15.0f;
constexpr float MAX_OVERCURRENT_A = 40.0f;
constexpr float MIN_OVERLOAD_W = 8000.0f;
constexpr float MAX_OVERLOAD_W = 20000.0f;
constexpr float MIN_OVERHEAT_C = 60.0f;
constexpr float MAX_OVERHEAT_C = 130.0f;

static float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
}  // namespace Threshold

namespace TimeCfg {
constexpr uint32_t FAULT_VALIDATION_MS = 7000UL;
constexpr uint32_t BUZZER_CYCLE_MS = 10000UL;
constexpr uint32_t BUZZER_ON_MS = 5000UL;
constexpr uint32_t SENSOR_POLL_MS = 500UL;
constexpr uint32_t LCD_PAGE_MS = 2500UL;
constexpr uint32_t TELEMETRY_MS = 2000UL;
constexpr uint32_t WIFI_RETRY_MS = 5000UL;
constexpr uint32_t MQTT_RETRY_MS = 5000UL;
constexpr uint32_t METER_STALE_MS = 2500UL;
constexpr uint32_t RTD_STALE_MS = 2500UL;
constexpr uint32_t METER_DISCOVERY_RETRY_MS = 10000UL;
constexpr uint32_t WEB_HANDLER_MS = 10UL;
constexpr uint32_t WATCHDOG_SEC = 10UL;
}  // namespace TimeCfg

// Konfigurasi Power Meter Schneider Electric EasyLogic PM2230 (METSEPM2230)
// Sensor Arus: Current Transformer Schneider METSECT5MA030 (300/5A)
namespace MeterCfg {
constexpr uint32_t BAUD = 9600UL;
constexpr uint8_t FIRST_PROBE_ADDRESS = 1;   // Default Slave ID Schneider PM2230 adalah 1
constexpr uint16_t REG_CURRENT_BASE = 3000;  // Arus fasa A, B, C (3000, 3002, 3004) - Float32
constexpr uint16_t REG_CURRENT_AVG = 3010;   // Arus rata-rata fasa - Float32
constexpr uint16_t REG_VOLTAGE_LL_BASE = 3020;  // Tegangan V_RS, V_ST, V_TR (3020, 3022, 3024) - Float32
constexpr uint16_t REG_VOLTAGE_LN_BASE = 3028;  // Tegangan V_RN, V_SN, V_TN (3028, 3030, 3032) - Float32
constexpr uint16_t REG_VOLTAGE_LN_AVG = 3036;   // Tegangan rata-rata fasa-netral - Float32
constexpr uint16_t REG_TOTAL_ACTIVE_POWER = 3060;  // Total Active Power (kW) - Float32
constexpr uint16_t REG_TOTAL_PF = 3084;            // Total Power Factor - Float32
constexpr uint16_t REG_FREQUENCY = 3110;           // Frekuensi jala-jala (Hz) - Float32
constexpr uint16_t REG_TOTAL_ACTIVE_ENERGY = 3204; // Total Active Energy (Wh) - Int64 (4 registers)
constexpr uint16_t IO_TIMEOUT_MS = 350;         // Timeout toleran respon Schneider PM2230 (350 ms)
constexpr uint16_t DISCOVERY_TIMEOUT_MS = 350;  // Timeout discovery respon meter (350 ms)
}  // namespace MeterCfg

namespace RtdCfg {
constexpr float RNOMINAL = 100.0f;
constexpr float RREF = 430.0f;
}  // namespace RtdCfg

static ElectricalMeasurements g_em;
static TemperatureMeasurement g_tm;
static HealthStatus g_health;
static NetworkStatus g_net;

static SystemState g_state = SystemState::INIT_SAFE;
static FaultType g_faultType = FaultType::NONE;
static volatile bool g_motorRunning = false;
static volatile bool g_manualStopActive = false;
static bool g_startupComplete = false;
static bool g_restoredLatch = false;

static char g_reason[96] = "";
static char g_faultIdentity[40] = "";
static uint32_t g_faultCandidateSince = 0;
static uint32_t g_alarmCycleSince = 0;

static Preferences g_prefs;
static LiquidCrystal_I2C* g_lcd = nullptr;
static uint8_t g_lcdAddress = 0;
static uint8_t g_lcdPage = 0;
static uint32_t g_lcdPageSince = 0;
static bool g_lcdDirty = true;
static String g_lastFaultDisplay;
static SystemState g_lastDisplayState = SystemState::INIT_SAFE;

static Adafruit_MAX31865 g_rtd(Pin::MAX_CS);
static HardwareSerial* g_rs485 = &Serial2;

static uint8_t g_meterAddress = 1;    // Slave ID 1 (Schneider PM2230)
static int8_t g_meterRegOffset = -1;  // -1 standar PDU 0-based Schneider (PDU 3019 = Reg 3020)
static bool g_meterConfigValid = true;
static bool g_meterConfigMismatch = false;
static uint32_t g_lastMeterPoll = 0;
static uint32_t g_lastGoodMeterMs = 0;
static uint8_t g_meterConsecutiveFails = 0;
static uint32_t g_lastMeterDiscovery = 0;
static uint16_t g_discoveryAddress = MeterCfg::FIRST_PROBE_ADDRESS;
static bool g_discoveryActive = false;

static uint32_t g_lastRtdRead = 0;
static uint32_t g_lastGoodRtdMs = 0;
static bool g_rtdHardwareFault = false;
static uint8_t g_rtdConsecutiveFails = 0;
static uint8_t g_lastRtdFaultCode = 0;

static uint32_t g_lastTelemetry = 0;
static uint32_t g_lastWifiAttempt = 0;
static uint32_t g_lastMqttAttempt = 0;
static uint32_t g_lastWebHandle = 0;

static WiFiClient g_tbNet;
static PubSubClient g_tb(g_tbNet);
static WebServer g_web(UserConfig::WEB_PORT);

// Mode Uji Coba Manual / Commissioning Test Mode
static volatile bool g_forceTestMode = false;
static volatile bool g_forceRelayState = false;
static volatile bool g_relayActiveLow = RelayConfig::ACTIVE_LOW;

static const char* stateText(SystemState s = g_state) {
  switch (s) {
    case SystemState::INIT_SAFE:
      return "INIT_SAFE";
    case SystemState::NORMAL:
      return "NORMAL";
    case SystemState::WARNING:
      return "WARNING";
    case SystemState::TRIPPED:
      return "TRIPPED";
    case SystemState::SENSOR_ERROR:
      return "SENSOR_ERROR";
  }
  return "UNKNOWN";
}

static const char* healthText(Health h) {
  switch (h) {
    case Health::SUSPECT:
      return "SUSPECT";
    case Health::OK:
      return "OK";
    case Health::FAULT:
      return "FAULT";
  }
  return "UNKNOWN";
}

static const char* faultText(FaultType f) {
  switch (f) {
    case FaultType::NONE:
      return "NONE";
    case FaultType::UNDERVOLTAGE:
      return "UNDERVOLTAGE";
    case FaultType::OVERVOLTAGE:
      return "OVERVOLTAGE";
    case FaultType::OVERCURRENT_R:
      return "OC-R";
    case FaultType::OVERCURRENT_S:
      return "OC-S";
    case FaultType::OVERCURRENT_T:
      return "OC-T";
    case FaultType::OVERLOAD:
      return "OVERLOAD";
    case FaultType::OVERHEAT:
      return "OVERHEAT";
    case FaultType::INVALID_MEASUREMENT:
      return "INVALID_MEASUREMENT";
    case FaultType::METER_SENSOR_ERROR:
      return "METER_PM2230_ERROR";
    case FaultType::PT100_SENSOR_ERROR:
      return "PT100_SENSOR_ERROR";
    case FaultType::FORCED_TRIP:
      return "FORCED_TRIP";
  }
  return "UNKNOWN";
}

static bool latched() {
  return g_state == SystemState::TRIPPED || g_state == SystemState::SENSOR_ERROR;
}

static void copyText(char* dst, size_t cap, const char* src) {
  if (!dst || cap == 0) return;
  strncpy(dst, src ? src : "", cap - 1);
  dst[cap - 1] = '\0';
}

static void relayWrite(uint8_t pin, bool on) {
  const bool level = g_relayActiveLow ? !on : on;
  digitalWrite(pin, level ? HIGH : LOW);
}

static void motorOffPhysical() {
  g_motorRunning = false;
  relayWrite(Pin::MOTOR_RELAY, false);
}

static void outputsSafe() {
  motorOffPhysical();
  relayWrite(Pin::LAMP_RELAY, false); // Relai OFF -> Kontak NC aktif -> Lampu Merah NYALA (Fail-Safe)
  digitalWrite(Pin::BUZZER, LOW);
  g_alarmCycleSince = millis();
}

// FreeRTOS Mutex untuk keamanan akses thread dual-core (Core 0 WebServer vs Core 1 Sensor Polling)
static SemaphoreHandle_t s_rs485Mutex = NULL;
static SemaphoreHandle_t s_spiMutex = NULL;
static TaskHandle_t s_webTaskHandle = NULL;

namespace RS485 {
static uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 1U) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

static size_t g_lastGotBytes = 0;
static uint8_t g_lastFrame[64] = {};

void begin(uint32_t baud, uint32_t config = SERIAL_8N1) {
  pinMode(Pin::RS485_RX, INPUT_PULLUP);
  g_rs485->begin(baud, config, Pin::RS485_RX, Pin::RS485_TX);
}

static bool readRegisters(uint8_t slave, uint8_t function, uint16_t start, uint16_t count,
                          uint16_t* out, uint16_t timeoutMs) {
  if (!out || count == 0 || count > 64) return false;

  bool lockTaken = false;
  if (s_rs485Mutex != NULL) {
    if (xSemaphoreTake(s_rs485Mutex, pdMS_TO_TICKS(timeoutMs + 200)) == pdTRUE) {
      lockTaken = true;
    }
  }

  uint8_t req[8] = {
      slave, function, uint8_t(start >> 8), uint8_t(start), uint8_t(count >> 8), uint8_t(count),
      0,     0};
  const uint16_t reqCrc = crc16(req, 6);
  req[6] = uint8_t(reqCrc);
  req[7] = uint8_t(reqCrc >> 8);

  while (g_rs485->available()) (void)g_rs485->read();

  g_rs485->write(req, sizeof(req));
  g_rs485->flush();
  delay(1);

  uint8_t frame[140] = {};
  size_t got = 0;
  const uint32_t started = millis();
  uint32_t lastByteMs = started;
  const size_t expectedDataLen = 3U + (size_t)count * 2U + 2U;

  while ((millis() - started) <= timeoutMs) {
    while (g_rs485->available() && got < sizeof(frame)) {
      frame[got++] = uint8_t(g_rs485->read());
      lastByteMs = millis();
    }
    if (got > 0 && (millis() - lastByteMs >= 10UL)) {
      break;
    }
    if (got >= expectedDataLen && (millis() - lastByteMs >= 4UL)) {
      break;
    }
    delay(1);
  }

  if (lockTaken) {
    xSemaphoreGive(s_rs485Mutex);
  }

  g_lastGotBytes = got;
  if (got > 0) {
    memcpy(g_lastFrame, frame, got < sizeof(g_lastFrame) ? got : sizeof(g_lastFrame));
  }

  if (got < 5) return false;

  int startIdx = -1;
  for (size_t i = 0; i + 4 < got; ++i) {
    if (frame[i] == slave && frame[i + 1] == function && frame[i + 2] == (count * 2U)) {
      startIdx = i;
      break;
    }
    if (frame[i] == slave && frame[i + 1] == (function | 0x80U)) {
      startIdx = i;
      break;
    }
  }
  if (startIdx < 0) return false;

  const uint8_t* pFrame = &frame[startIdx];
  const size_t validGot = got - startIdx;

  if (pFrame[1] & 0x80U) return false;
  if (pFrame[2] != count * 2U) return false;
  const size_t frameLen = 3U + pFrame[2] + 2U;
  if (validGot < frameLen) return false;

  const uint16_t rxCrc = uint16_t(pFrame[frameLen - 2]) | (uint16_t(pFrame[frameLen - 1]) << 8);
  if (rxCrc != crc16(pFrame, frameLen - 2)) return false;

  for (uint16_t i = 0; i < count; ++i) {
    const uint8_t high = pFrame[3 + i * 2];
    const uint8_t low = pFrame[4 + i * 2];
    out[i] = (uint16_t(high) << 8) | uint16_t(low);
  }
  return true;
}

bool readInput(uint8_t slave, uint16_t start, uint16_t count, uint16_t* out, uint16_t timeoutMs) {
  return readRegisters(slave, 0x04, start, count, out, timeoutMs);
}

bool readHolding(uint8_t slave, uint16_t start, uint16_t count, uint16_t* out, uint16_t timeoutMs) {
  return readRegisters(slave, 0x03, start, count, out, timeoutMs);
}
}  // namespace RS485

// Helper dekoder data IEEE-754 32-bit Float (Standar PM2230: Big Endian ABCD, opsi Word Swap CDAB)
static bool g_meterWordSwap = false;
static float decodeFloat32(uint16_t w1, uint16_t w2) {
  const uint32_t hi = g_meterWordSwap ? w2 : w1;
  const uint32_t lo = g_meterWordSwap ? w1 : w2;
  const uint32_t raw = (hi << 16) | lo;
  float val = 0.0f;
  memcpy(&val, &raw, sizeof(val));
  return val;
}

// Helper dekoder energi 64-bit integer dari 4 holding register Modbus (Wh -> kWh)
static float decodeEnergyKWh(const uint16_t* r) {
  uint64_t wh =
      (uint64_t(r[0]) << 48) | (uint64_t(r[1]) << 32) | (uint64_t(r[2]) << 16) | uint64_t(r[3]);
  return float(wh) / 1000.0f;
}

static void deriveElectrical(ElectricalMeasurements& m) {
  (void)m;
}

static bool meterValuesPlausible(const ElectricalMeasurements& m) {
  if (!isfinite(m.voltageR) || !isfinite(m.voltageS) || !isfinite(m.voltageT) ||
      !isfinite(m.currentR) || !isfinite(m.currentS) || !isfinite(m.currentT))
    return false;
  if (m.voltageR < 0.0f || m.voltageR > 600.0f || m.voltageS < 0.0f || m.voltageS > 600.0f ||
      m.voltageT < 0.0f || m.voltageT > 600.0f)
    return false;
  if (m.currentR < 0.0f || m.currentR > 400.0f || m.currentS < 0.0f || m.currentS > 400.0f ||
      m.currentT < 0.0f || m.currentT > 400.0f)
    return false;
  if (isfinite(m.powerW) && (m.powerW < -50000.0f || m.powerW > 250000.0f)) return false;
  const bool voltagePresent = (m.voltageR > 100.0f || m.voltageS > 100.0f || m.voltageT > 100.0f);
  if (voltagePresent && isfinite(m.frequency) && (m.frequency < 40.0f || m.frequency > 70.0f))
    return false;
  return true;
}

static MeterProbeResult probeMeter(uint8_t addr) {
  uint16_t buf[2] = {};

  // 1. Coba baca Tegangan L-L (3020) di PDU offset -1 (standar 0-based PDU Schneider PM2230 = 3019)
  if (RS485::readHolding(addr, 3019, 2, buf, MeterCfg::DISCOVERY_TIMEOUT_MS)) {
    const float v = decodeFloat32(buf[0], buf[1]);
    if (isfinite(v) && v >= 0.0f && v <= 600.0f) {
      g_meterRegOffset = -1;
      g_meterConfigValid = true;
      return MeterProbeResult::OK;
    }
  }

  delay(15);
  // 2. Coba baca Tegangan L-L (3020) di offset 0 (jika meter diset 1-based)
  if (RS485::readHolding(addr, MeterCfg::REG_VOLTAGE_LL_BASE, 2, buf, MeterCfg::DISCOVERY_TIMEOUT_MS)) {
    const float v = decodeFloat32(buf[0], buf[1]);
    if (isfinite(v) && v >= 0.0f && v <= 600.0f) {
      g_meterRegOffset = 0;
      g_meterConfigValid = true;
      return MeterProbeResult::OK;
    }
  }

  delay(15);
  // 3. Fallback: baca Frekuensi di PDU 3109 (offset -1)
  if (RS485::readHolding(addr, 3109, 2, buf, MeterCfg::DISCOVERY_TIMEOUT_MS)) {
    const float f = decodeFloat32(buf[0], buf[1]);
    if (isfinite(f) && (f == 0.0f || (f >= 40.0f && f <= 70.0f))) {
      g_meterRegOffset = -1;
      g_meterConfigValid = true;
      return MeterProbeResult::OK;
    }
  }

  return MeterProbeResult::NO_RESPONSE;
}

static void beginMeter() {
  if (!UserConfig::ENABLE_METER_SENSOR) {
    g_em.voltageR = 380.0f;
    g_em.voltageS = 380.0f;
    g_em.voltageT = 380.0f;
    g_em.currentR = 0.0f;
    g_em.currentS = 0.0f;
    g_em.currentT = 0.0f;
    g_em.powerW = 0.0f;
    g_em.powerFactor = 1.0f;
    g_em.frequency = 50.0f;
    g_em.activeEnergyKWh = 0.0f;
    g_health.meter = Health::OK;
    g_lastGoodMeterMs = millis();
    return;
  }

  RS485::begin(MeterCfg::BAUD);
  g_lastMeterPoll = millis();
  g_lastMeterDiscovery = millis();
  g_discoveryAddress = MeterCfg::FIRST_PROBE_ADDRESS;
  g_discoveryActive = false;
  g_meterAddress = 1;
  g_meterRegOffset = -1;
  g_meterConfigValid = true;
  g_meterConfigMismatch = false;
  g_health.meter = Health::SUSPECT;
}

static void meterDiscoveryStep() {
  static const uint8_t candidateList[] = {1, 2, 3};
  static uint8_t candidateIdx = 0;

  if (millis() - g_lastMeterDiscovery < 3000UL) return;
  g_lastMeterDiscovery = millis();

  const uint8_t candidate = candidateList[candidateIdx];
  candidateIdx = (candidateIdx + 1) % (sizeof(candidateList) / sizeof(candidateList[0]));

  const MeterProbeResult result = probeMeter(candidate);
  if (result == MeterProbeResult::OK) {
    g_meterAddress = candidate;
    g_meterConsecutiveFails = 0;
    g_meterConfigMismatch = false;
    g_health.meter = Health::OK;
    Serial.printf("[RS485] Schneider PM2230 TERHUBUNG di Slave ID %d (PDU Offset %d)\n",
                  g_meterAddress, g_meterRegOffset);
  }
}

static bool meterDataFresh() {
  if (!UserConfig::ENABLE_METER_SENSOR) return true;
  return g_lastGoodMeterMs != 0 && (millis() - g_lastGoodMeterMs <= TimeCfg::METER_STALE_MS);
}

static void updateMeter() {
  if (!UserConfig::ENABLE_METER_SENSOR) {
    g_em.voltageR = 380.0f;
    g_em.voltageS = 380.0f;
    g_em.voltageT = 380.0f;
    g_em.currentR = 0.0f;
    g_em.currentS = 0.0f;
    g_em.currentT = 0.0f;
    g_em.powerW = 0.0f;
    g_em.powerFactor = 1.0f;
    g_em.frequency = 50.0f;
    g_health.meter = Health::OK;
    g_lastGoodMeterMs = millis();
    return;
  }

  if (millis() - g_lastMeterPoll < TimeCfg::SENSOR_POLL_MS) {
    if (!meterDataFresh() && g_lastGoodMeterMs != 0) g_health.meter = Health::FAULT;
    return;
  }
  g_lastMeterPoll = millis();

  const uint16_t regI = uint16_t(MeterCfg::REG_CURRENT_BASE + g_meterRegOffset);
  const uint16_t regV = uint16_t(MeterCfg::REG_VOLTAGE_LL_BASE + g_meterRegOffset);
  const uint16_t regP = uint16_t(MeterCfg::REG_TOTAL_ACTIVE_POWER + g_meterRegOffset);
  const uint16_t regPF = uint16_t(MeterCfg::REG_TOTAL_PF + g_meterRegOffset);
  const uint16_t regF = uint16_t(MeterCfg::REG_FREQUENCY + g_meterRegOffset);
  const uint16_t regE = uint16_t(MeterCfg::REG_TOTAL_ACTIVE_ENERGY + g_meterRegOffset);

  uint16_t curBuf[6] = {};
  uint16_t vllBuf[6] = {};
  uint16_t pwrBuf[2] = {};
  uint16_t pfBuf[2] = {};
  uint16_t freqBuf[2] = {};
  uint16_t egyBuf[4] = {};

  // 1. Tegangan Line-to-Line 380V (3020 / 3019)
  const bool okV = RS485::readHolding(g_meterAddress, regV, 6, vllBuf, MeterCfg::IO_TIMEOUT_MS);
  delay(15);
  // 2. Arus 3-Fasa (3000 / 2999)
  const bool okI = RS485::readHolding(g_meterAddress, regI, 6, curBuf, MeterCfg::IO_TIMEOUT_MS);
  delay(15);
  // 3. Daya Aktif Total (3060 / 3059)
  const bool okP = RS485::readHolding(g_meterAddress, regP, 2, pwrBuf, MeterCfg::IO_TIMEOUT_MS);
  delay(15);
  const bool okPF = okP && RS485::readHolding(g_meterAddress, regPF, 2, pfBuf, MeterCfg::IO_TIMEOUT_MS);
  delay(15);
  const bool okF = okP && RS485::readHolding(g_meterAddress, regF, 2, freqBuf, MeterCfg::IO_TIMEOUT_MS);
  delay(15);
  const bool okE = okP && RS485::readHolding(g_meterAddress, regE, 4, egyBuf, MeterCfg::IO_TIMEOUT_MS);

  if (!okV && !okI) {
    g_health.meter = Health::SUSPECT;
    if (g_meterConsecutiveFails < 255) ++g_meterConsecutiveFails;
    if (g_meterConsecutiveFails == 4) {
      g_meterRegOffset = (g_meterRegOffset == -1) ? 0 : -1;
      Serial.printf("[RS485] Mencoba beralih PDU Offset ke %d...\n", g_meterRegOffset);
    }
    if (g_meterConsecutiveFails >= 8) {
      meterDiscoveryStep();
    }
    if (!meterDataFresh() && g_lastGoodMeterMs != 0) {
      g_health.meter = Health::FAULT;
    }
    return;
  }

  ElectricalMeasurements m;
  m.currentR = decodeFloat32(curBuf[0], curBuf[1]);
  m.currentS = decodeFloat32(curBuf[2], curBuf[3]);
  m.currentT = decodeFloat32(curBuf[4], curBuf[5]);

  m.voltageR = decodeFloat32(vllBuf[0], vllBuf[1]);  // V_RS (Line-to-Line 380V)
  m.voltageS = decodeFloat32(vllBuf[2], vllBuf[3]);  // V_ST (Line-to-Line 380V)
  m.voltageT = decodeFloat32(vllBuf[4], vllBuf[5]);  // V_TR (Line-to-Line 380V)

  // PM2230 melaporkan daya aktif total dalam kW -> kalikan 1000 agar menjadi Watt (W)
  m.powerW = decodeFloat32(pwrBuf[0], pwrBuf[1]) * 1000.0f;
  m.powerFactor = fabsf(decodeFloat32(pfBuf[0], pfBuf[1]));
  m.frequency = decodeFloat32(freqBuf[0], freqBuf[1]);

  if (!isfinite(m.powerFactor)) m.powerFactor = 1.0f;
  if (!isfinite(m.frequency)) m.frequency = 0.0f;
  if (!isfinite(m.powerW)) m.powerW = 0.0f;

  if (okE) {
    m.activeEnergyKWh = decodeEnergyKWh(egyBuf);
  } else if (isfinite(g_em.activeEnergyKWh)) {
    m.activeEnergyKWh = g_em.activeEnergyKWh;
  }

  deriveElectrical(m);
  if (m.currentR < 0.10f) m.currentR = 0.0f;
  if (m.currentS < 0.10f) m.currentS = 0.0f;
  if (m.currentT < 0.10f) m.currentT = 0.0f;
  if (m.powerW < 5.0f) m.powerW = 0.0f;

  if (!meterValuesPlausible(m)) {
    g_health.meter = Health::SUSPECT;
    if (!meterDataFresh()) g_health.meter = Health::FAULT;
    return;
  }

  g_em = m;
  g_lastGoodMeterMs = millis();
  g_meterConsecutiveFails = 0;
  g_health.meter = Health::OK;
}

static bool rtdDataFresh() {
  if (!UserConfig::ENABLE_PT100_SENSOR) return true;
  return g_lastGoodRtdMs != 0 && (millis() - g_lastGoodRtdMs <= TimeCfg::RTD_STALE_MS);
}

static void beginRtd() {
  if (!UserConfig::ENABLE_PT100_SENSOR) {
    g_tm.celsius = 28.5f;
    g_health.pt100 = Health::OK;
    g_lastGoodRtdMs = millis();
    return;
  }
  pinMode(Pin::MAX_CS, OUTPUT);
  digitalWrite(Pin::MAX_CS, HIGH);
  SPI.begin(Pin::MAX_SCK, Pin::MAX_MISO, Pin::MAX_MOSI, -1);
  g_rtd.begin(MAX31865_3WIRE);
  delay(100);
  g_rtd.clearFault();
  g_rtdConsecutiveFails = 0;
  g_lastRtdRead = millis() - TimeCfg::SENSOR_POLL_MS;
  g_health.pt100 = Health::SUSPECT;

  const float initialTemp = g_rtd.temperature(RtdCfg::RNOMINAL, RtdCfg::RREF);
  const uint8_t initialFault = g_rtd.readFault();
  g_lastRtdFaultCode = initialFault;

  if (initialFault == 0 && isfinite(initialTemp) && initialTemp >= -20.0f && initialTemp <= 180.0f) {
    g_tm.celsius = initialTemp;
    g_lastGoodRtdMs = millis();
    g_health.pt100 = Health::OK;
    Serial.printf("[RTD] Inisialisasi SUKSES! Suhu Kumparan Motor: %.2f C\n", initialTemp);
  } else {
    g_rtd.clearFault();
    if (isfinite(initialTemp) && initialTemp >= -20.0f && initialTemp <= 180.0f) {
      g_tm.celsius = initialTemp;
      g_lastGoodRtdMs = millis();
      g_health.pt100 = Health::OK;
      Serial.printf("[RTD] Inisialisasi (Data Valid: %.2f C, Fault Awal: 0x%02X dibersihkan)\n", initialTemp, initialFault);
    } else {
      Serial.printf("[RTD] Menunggu sensor stabil (Fault Awal: 0x%02X)...\n", initialFault);
    }
  }
}

static void updateRtd() {
  if (!UserConfig::ENABLE_PT100_SENSOR) {
    g_tm.celsius = 28.5f;
    g_health.pt100 = Health::OK;
    g_lastGoodRtdMs = millis();
    g_rtdHardwareFault = false;
    return;
  }

  if (millis() - g_lastRtdRead < TimeCfg::SENSOR_POLL_MS) {
    if (!rtdDataFresh() && g_lastGoodRtdMs != 0 && g_rtdConsecutiveFails >= 6) {
      g_health.pt100 = Health::FAULT;
    }
    return;
  }
  g_lastRtdRead = millis();

  // Baca suhu dan fault register
  bool spiLock = false;
  if (s_spiMutex != NULL) {
    if (xSemaphoreTake(s_spiMutex, pdMS_TO_TICKS(100)) == pdTRUE) spiLock = true;
  }
  const float temp = g_rtd.temperature(RtdCfg::RNOMINAL, RtdCfg::RREF);
  const uint8_t fault = g_rtd.readFault();
  if (fault) g_rtd.clearFault();
  if (spiLock) xSemaphoreGive(s_spiMutex);
  g_lastRtdFaultCode = fault;

  // Validasi nilai suhu masuk akal untuk motor induksi (-20 C s.d 180 C)
  const bool tempValid = isfinite(temp) && temp >= -20.0f && temp <= 180.0f;

  if (tempValid) {
    g_tm.celsius = temp;
  }

  if (fault != 0 || !tempValid) {
    g_rtd.clearFault();
    g_rtdHardwareFault = true;
    if (g_rtdConsecutiveFails < 255) ++g_rtdConsecutiveFails;

    // Filter anti-glitch: Jika suhu masih valid namun ada fault transien, beri toleransi
    if (tempValid && g_rtdConsecutiveFails < 6) {
      g_lastGoodRtdMs = millis();
      g_health.pt100 = Health::OK;
      return;
    }

    if (g_rtdConsecutiveFails >= 6) {
      g_health.pt100 = Health::FAULT;
    } else {
      g_health.pt100 = rtdDataFresh() ? Health::OK : Health::SUSPECT;
    }
    return;
  }

  // Pembacaan valid dan normal
  g_tm.celsius = temp;
  g_lastGoodRtdMs = millis();
  g_rtdHardwareFault = false;
  g_rtdConsecutiveFails = 0;
  g_health.pt100 = Health::OK;
}

static FaultType faultTypeFromIdentity(const String& identity) {
  if (identity.startsWith("UNDERVOLTAGE")) return FaultType::UNDERVOLTAGE;
  if (identity.startsWith("OVERVOLTAGE")) return FaultType::OVERVOLTAGE;
  if (identity.startsWith("OC-")) {
    if (identity == "OC-R") return FaultType::OVERCURRENT_R;
    if (identity == "OC-S") return FaultType::OVERCURRENT_S;
    if (identity == "OC-T") return FaultType::OVERCURRENT_T;
    return FaultType::OVERCURRENT_R;
  }
  if (identity == "OVERLOAD") return FaultType::OVERLOAD;
  if (identity == "OVERHEAT") return FaultType::OVERHEAT;
  if (identity == "PT100_SENSOR_ERROR") return FaultType::PT100_SENSOR_ERROR;
  if (identity == "METER_SENSOR_ERROR" || identity == "METER_PM2230_ERROR")
    return FaultType::METER_SENSOR_ERROR;
  if (identity == "INVALID_MEASUREMENT") return FaultType::INVALID_MEASUREMENT;
  return FaultType::FORCED_TRIP;
}

static void persistPolarity() {
  g_prefs.putBool("pol_act_low", g_relayActiveLow);
}

static void persistManualStop() {
  g_prefs.putBool("manualStop", g_manualStopActive);
}

static void persistLatch(bool active) {
  g_prefs.putBool("latched", active);
  g_prefs.putString("state", active ? stateText() : "NORMAL");
  g_prefs.putString("reason", g_reason);
  g_prefs.putString("identity", g_faultIdentity);
  g_prefs.putUChar("faultCode", uint8_t(g_faultType));
}

static void beginProtection() {
  g_prefs.begin("motorprot", false);
  g_relayActiveLow = g_prefs.getBool("pol_act_low", RelayConfig::ACTIVE_LOW);
  g_meterWordSwap = g_prefs.getBool("word_swap", false);
  g_manualStopActive = g_prefs.getBool("manualStop", false);
  const bool savedLatched = g_prefs.getBool("latched", false);

  if (savedLatched) {
    const String savedState = g_prefs.getString("state", "TRIPPED");
    const String savedReason = g_prefs.getString("reason", "RESTORED FAULT");
    const String savedIdentity = g_prefs.getString("identity", "RESTORED_FAULT");
    copyText(g_reason, sizeof(g_reason), savedReason.c_str());
    copyText(g_faultIdentity, sizeof(g_faultIdentity), savedIdentity.c_str());
    g_state = (savedState == "SENSOR_ERROR") ? SystemState::SENSOR_ERROR : SystemState::TRIPPED;
    const uint8_t savedFaultCode = g_prefs.getUChar("faultCode", uint8_t(FaultType::FORCED_TRIP));
    g_faultType = (savedFaultCode <= uint8_t(FaultType::FORCED_TRIP))
                      ? FaultType(savedFaultCode)
                      : faultTypeFromIdentity(savedIdentity);
    g_restoredLatch = true;
    motorOffPhysical();
  } else {
    g_state = SystemState::INIT_SAFE;
    g_faultType = FaultType::NONE;
    g_reason[0] = '\0';
    g_faultIdentity[0] = '\0';
    g_restoredLatch = false;
  }
}

static bool evaluateParameterFault(char* reasonOut, size_t reasonCap, FaultType& faultOut,
                                   char* identityOut, size_t identityCap) {
  faultOut = FaultType::NONE;
  if (!isfinite(g_em.voltageR) || !isfinite(g_em.voltageS) || !isfinite(g_em.voltageT) ||
      !isfinite(g_em.currentR) || !isfinite(g_em.currentS) || !isfinite(g_em.currentT) ||
      !isfinite(g_em.powerW) || !isfinite(g_tm.celsius)) {
    copyText(reasonOut, reasonCap, "INVALID MEASUREMENT");
    faultOut = FaultType::INVALID_MEASUREMENT;
    copyText(identityOut, identityCap, "INVALID_MEASUREMENT");
    return true;
  }

  // Prioritas 1: Proteksi arus lebih (overcurrent 3-fasa)
  const bool ocR = (g_em.currentR >= Threshold::OVERCURRENT_A);
  const bool ocS = (g_em.currentS >= Threshold::OVERCURRENT_A);
  const bool ocT = (g_em.currentT >= Threshold::OVERCURRENT_A);

  if (ocR || ocS || ocT) {
    if (ocR && ocS && ocT) {
      const float maxI = fmaxf(g_em.currentR, fmaxf(g_em.currentS, g_em.currentT));
      snprintf(reasonOut, reasonCap, "OC-RST %.1fA", maxI);
      copyText(identityOut, identityCap, "OC-RST");
      faultOut = FaultType::OVERCURRENT_R;
      return true;
    }
    if (ocR && ocS) {
      const float maxI = fmaxf(g_em.currentR, g_em.currentS);
      snprintf(reasonOut, reasonCap, "OC-R,S %.1fA", maxI);
      copyText(identityOut, identityCap, "OC-RS");
      faultOut = FaultType::OVERCURRENT_R;
      return true;
    }
    if (ocS && ocT) {
      const float maxI = fmaxf(g_em.currentS, g_em.currentT);
      snprintf(reasonOut, reasonCap, "OC-S,T %.1fA", maxI);
      copyText(identityOut, identityCap, "OC-ST");
      faultOut = FaultType::OVERCURRENT_S;
      return true;
    }
    if (ocR && ocT) {
      const float maxI = fmaxf(g_em.currentR, g_em.currentT);
      snprintf(reasonOut, reasonCap, "OC-R,T %.1fA", maxI);
      copyText(identityOut, identityCap, "OC-RT");
      faultOut = FaultType::OVERCURRENT_R;
      return true;
    }
    if (ocR) {
      snprintf(reasonOut, reasonCap, "OC-R %.2fA", g_em.currentR);
      copyText(identityOut, identityCap, "OC-R");
      faultOut = FaultType::OVERCURRENT_R;
      return true;
    }
    if (ocS) {
      snprintf(reasonOut, reasonCap, "OC-S %.2fA", g_em.currentS);
      copyText(identityOut, identityCap, "OC-S");
      faultOut = FaultType::OVERCURRENT_S;
      return true;
    }
    if (ocT) {
      snprintf(reasonOut, reasonCap, "OC-T %.2fA", g_em.currentT);
      copyText(identityOut, identityCap, "OC-T");
      faultOut = FaultType::OVERCURRENT_T;
      return true;
    }
  }

  // Prioritas 2: Proteksi suhu lebih kumparan motor (overheat)
  if (g_tm.celsius >= Threshold::OVERHEAT_C) {
    snprintf(reasonOut, reasonCap, "OVERHEAT %.1fC", g_tm.celsius);
    faultOut = FaultType::OVERHEAT;
    copyText(identityOut, identityCap, "OVERHEAT");
    return true;
  }

  // Prioritas 3: Proteksi beban lebih daya total (overload)
  if (g_em.powerW >= Threshold::OVERLOAD_W) {
    snprintf(reasonOut, reasonCap, "OVERLOAD %.2fkW", g_em.powerW / 1000.0f);
    faultOut = FaultType::OVERLOAD;
    copyText(identityOut, identityCap, "OVERLOAD");
    return true;
  }

  // Prioritas 4: Proteksi tegangan kurang (undervoltage 3-fasa)
  if (!UserConfig::BYPASS_UNDERVOLT_FOR_TEST && UserConfig::ENABLE_METER_SENSOR) {
    const bool uvR = (g_em.voltageR < Threshold::UNDERVOLT_V);
    const bool uvS = (g_em.voltageS < Threshold::UNDERVOLT_V);
    const bool uvT = (g_em.voltageT < Threshold::UNDERVOLT_V);

    if (uvR || uvS || uvT) {
      faultOut = FaultType::UNDERVOLTAGE;
      if (uvR && uvS && uvT) {
        snprintf(reasonOut, reasonCap, "UNDERVOLT RST 3P");
        copyText(identityOut, identityCap, "UNDERVOLTAGE-RST");
        return true;
      }
      if (uvR && uvS) {
        snprintf(reasonOut, reasonCap, "UNDERVOLT R-S");
        copyText(identityOut, identityCap, "UNDERVOLTAGE-RS");
        return true;
      }
      if (uvS && uvT) {
        snprintf(reasonOut, reasonCap, "UNDERVOLT S-T");
        copyText(identityOut, identityCap, "UNDERVOLTAGE-ST");
        return true;
      }
      if (uvR && uvT) {
        snprintf(reasonOut, reasonCap, "UNDERVOLT R-T");
        copyText(identityOut, identityCap, "UNDERVOLTAGE-RT");
        return true;
      }
      if (uvR) {
        snprintf(reasonOut, reasonCap, "UNDERVOLT R %.1fV", g_em.voltageR);
        copyText(identityOut, identityCap, "UNDERVOLTAGE-R");
        return true;
      }
      if (uvS) {
        snprintf(reasonOut, reasonCap, "UNDERVOLT S %.1fV", g_em.voltageS);
        copyText(identityOut, identityCap, "UNDERVOLTAGE-S");
        return true;
      }
      if (uvT) {
        snprintf(reasonOut, reasonCap, "UNDERVOLT T %.1fV", g_em.voltageT);
        copyText(identityOut, identityCap, "UNDERVOLTAGE-T");
        return true;
      }
    }
  }

  // Prioritas 5: Proteksi tegangan lebih (overvoltage 3-fasa)
  const bool ovR = (g_em.voltageR > Threshold::OVERVOLT_V);
  const bool ovS = (g_em.voltageS > Threshold::OVERVOLT_V);
  const bool ovT = (g_em.voltageT > Threshold::OVERVOLT_V);

  if (ovR || ovS || ovT) {
    faultOut = FaultType::OVERVOLTAGE;
    if (ovR && ovS && ovT) {
      snprintf(reasonOut, reasonCap, "OVERVOLT RST 3P");
      copyText(identityOut, identityCap, "OVERVOLTAGE-RST");
      return true;
    }
    if (ovR && ovS) {
      snprintf(reasonOut, reasonCap, "OVERVOLT R-S");
      copyText(identityOut, identityCap, "OVERVOLTAGE-RS");
      return true;
    }
    if (ovS && ovT) {
      snprintf(reasonOut, reasonCap, "OVERVOLT S-T");
      copyText(identityOut, identityCap, "OVERVOLTAGE-ST");
      return true;
    }
    if (ovR && ovT) {
      snprintf(reasonOut, reasonCap, "OVERVOLT R-T");
      copyText(identityOut, identityCap, "OVERVOLTAGE-RT");
      return true;
    }
    if (ovR) {
      snprintf(reasonOut, reasonCap, "OVERVOLT R %.1fV", g_em.voltageR);
      copyText(identityOut, identityCap, "OVERVOLTAGE-R");
      return true;
    }
    if (ovS) {
      snprintf(reasonOut, reasonCap, "OVERVOLT S %.1fV", g_em.voltageS);
      copyText(identityOut, identityCap, "OVERVOLTAGE-S");
      return true;
    }
    if (ovT) {
      snprintf(reasonOut, reasonCap, "OVERVOLT T %.1fV", g_em.voltageT);
      copyText(identityOut, identityCap, "OVERVOLTAGE-T");
      return true;
    }
  }

  reasonOut[0] = '\0';
  identityOut[0] = '\0';
  return false;
}

static void latchSensorError(const char* reason, FaultType type, const char* identity) {
  g_state = SystemState::SENSOR_ERROR;
  g_faultType = type;
  copyText(g_reason, sizeof(g_reason), reason);
  copyText(g_faultIdentity, sizeof(g_faultIdentity), identity);
  g_faultCandidateSince = 0;
  persistLatch(true);
  motorOffPhysical();
}

static void tripParameterFault(FaultType type, const char* reason, const char* identity) {
  g_state = SystemState::TRIPPED;
  g_faultType = type;
  copyText(g_reason, sizeof(g_reason), reason);
  copyText(g_faultIdentity, sizeof(g_faultIdentity), identity);
  persistLatch(true);
  motorOffPhysical();
}

static void updateProtection() {
  const bool meterHealthy = (!UserConfig::ENABLE_METER_SENSOR || (g_health.meter == Health::OK && meterDataFresh()));
  const bool pt100Healthy = (!UserConfig::ENABLE_PT100_SENSOR || (g_health.pt100 == Health::OK && rtdDataFresh()));
  const bool criticalHealthy = meterHealthy && pt100Healthy;

  if (UserConfig::ENABLE_METER_SENSOR && g_health.meter == Health::FAULT) {
    latchSensorError("PM2230/RS485 ERROR", FaultType::METER_SENSOR_ERROR, "METER_PM2230_ERROR");
    return;
  }
  if (UserConfig::ENABLE_PT100_SENSOR && g_health.pt100 == Health::FAULT) {
    latchSensorError("PT100/MAX31865 ERROR", FaultType::PT100_SENSOR_ERROR, "PT100_SENSOR_ERROR");
    return;
  }

  if (!g_startupComplete) {
    motorOffPhysical();
    if (criticalHealthy) {
      g_startupComplete = true;
      g_faultCandidateSince = 0;
      if (g_restoredLatch && g_state != SystemState::SENSOR_ERROR) {
        g_state = SystemState::TRIPPED;
      } else {
        g_state = SystemState::NORMAL;
        g_faultType = FaultType::NONE;
        g_reason[0] = '\0';
        g_faultIdentity[0] = '\0';
        g_restoredLatch = false;
        persistLatch(false);
      }
    } else {
      g_state = g_restoredLatch ? g_state : SystemState::INIT_SAFE;
      if (!g_restoredLatch) g_faultType = FaultType::NONE;
    }
    return;
  }

  if (latched()) {
    // Auto-unlatch untuk SENSOR_ERROR jika sensor yang bermasalah telah pulih normal
    if (g_state == SystemState::SENSOR_ERROR && criticalHealthy) {
      g_state = SystemState::NORMAL;
      g_faultType = FaultType::NONE;
      g_reason[0] = '\0';
      g_faultIdentity[0] = '\0';
      g_restoredLatch = false;
      persistLatch(false);
      Serial.println(F("[PROT] Seluruh sensor pulih normal! Status sistem kembali NORMAL."));
      return;
    }
    motorOffPhysical();
    return;
  }

  if (!criticalHealthy) {
    g_faultType = FaultType::NONE;
    g_reason[0] = '\0';
    g_faultIdentity[0] = '\0';
    g_faultCandidateSince = 0;
    if (!g_motorRunning) g_state = SystemState::NORMAL;
    return;
  }

  char reason[96] = "";
  char identity[40] = "";
  FaultType type = FaultType::NONE;

  if (!evaluateParameterFault(reason, sizeof(reason), type, identity, sizeof(identity))) {
    g_state = SystemState::NORMAL;
    g_faultType = FaultType::NONE;
    g_reason[0] = '\0';
    g_faultIdentity[0] = '\0';
    g_faultCandidateSince = 0;
    return;
  }

  if (strcmp(g_faultIdentity, identity) != 0) {
    copyText(g_faultIdentity, sizeof(g_faultIdentity), identity);
    g_faultCandidateSince = millis();
  }
  g_faultType = type;
  copyText(g_reason, sizeof(g_reason), reason);

  if (millis() - g_faultCandidateSince >= TimeCfg::FAULT_VALIDATION_MS) {
    tripParameterFault(type, reason, identity);
  } else {
    g_state = SystemState::WARNING;
  }
}

static bool measurementsSafe() {
  const bool meterHealthy = (!UserConfig::ENABLE_METER_SENSOR || (g_health.meter == Health::OK && meterDataFresh()));
  const bool pt100Healthy = (!UserConfig::ENABLE_PT100_SENSOR || (g_health.pt100 == Health::OK && rtdDataFresh()));
  if (!meterHealthy || !pt100Healthy) return false;

  char reason[96] = "";
  char identity[40] = "";
  FaultType type = FaultType::NONE;
  return !evaluateParameterFault(reason, sizeof(reason), type, identity, sizeof(identity));
}

static bool requestReset(const char* source) {
  const bool benchTestMode = UserConfig::BYPASS_UNDERVOLT_FOR_TEST || !UserConfig::ENABLE_METER_SENSOR;
  if (!measurementsSafe() && !benchTestMode) return false;

  g_state = measurementsSafe() ? SystemState::NORMAL : SystemState::INIT_SAFE;
  g_faultType = FaultType::NONE;
  g_reason[0] = '\0';
  g_faultIdentity[0] = '\0';
  g_faultCandidateSince = 0;
  g_restoredLatch = false;
  g_manualStopActive = false;
  persistManualStop();
  persistLatch(false);
  Serial.printf("[RESET] Reset dipicu oleh %s. Latch dibersihkan dari NVS Flash.\n", source);
  return true;
}

static void updateAlarm(bool active) {
  if (!active) {
    digitalWrite(Pin::BUZZER, LOW);
    g_alarmCycleSince = millis();
    return;
  }
  if ((millis() - g_alarmCycleSince) % TimeCfg::BUZZER_CYCLE_MS < TimeCfg::BUZZER_ON_MS) {
    digitalWrite(Pin::BUZZER, HIGH);
  } else {
    digitalWrite(Pin::BUZZER, LOW);
  }
}

static void updateActuators() {
  if (g_forceTestMode) {
    g_motorRunning = g_forceRelayState;
    relayWrite(Pin::MOTOR_RELAY, g_forceRelayState);
    relayWrite(Pin::LAMP_RELAY, g_forceRelayState);
    updateAlarm(false);
    return;
  }

  if (g_state == SystemState::INIT_SAFE) {
    motorOffPhysical();
    relayWrite(Pin::LAMP_RELAY, false);
    updateAlarm(false);
    return;
  }

  if (g_state == SystemState::TRIPPED || g_state == SystemState::SENSOR_ERROR) {
    motorOffPhysical();
    relayWrite(Pin::LAMP_RELAY, false);
    updateAlarm(true);
    return;
  }

  if (g_manualStopActive) {
    motorOffPhysical();
    relayWrite(Pin::LAMP_RELAY, false);
    updateAlarm(false);
    return;
  }

  if (g_state == SystemState::WARNING) {
    g_motorRunning = true;
    relayWrite(Pin::MOTOR_RELAY, true);
    relayWrite(Pin::LAMP_RELAY, true);
    updateAlarm(true);
    return;
  }

  // SystemState::NORMAL
  g_motorRunning = true;
  relayWrite(Pin::MOTOR_RELAY, true);
  relayWrite(Pin::LAMP_RELAY, true);
  updateAlarm(false);
}

static bool i2cPresent(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

static void lcdLine(uint8_t row, const String& text) {
  if (!g_lcd) return;
  String out = text;
  if (out.length() > 16) out.remove(16);
  while (out.length() < 16) out += ' ';
  g_lcd->setCursor(0, row);
  g_lcd->print(out);
}

static bool beginLcd() {
  Wire.begin(Pin::LCD_SDA, Pin::LCD_SCL);
  Wire.setTimeOut(50);

  uint8_t found[8] = {};
  uint8_t count = 0;
  for (uint8_t address = 1; address < 127 && count < 8; ++address) {
    if (i2cPresent(address)) found[count++] = address;
  }
  if (count == 0) return false;

  uint8_t selected = found[0];
  for (uint8_t i = 0; i < count; ++i) {
    if (found[i] == 0x27 || found[i] == 0x3F) {
      selected = found[i];
      break;
    }
  }
  g_lcdAddress = selected;
  g_lcd = new LiquidCrystal_I2C(g_lcdAddress, 16, 2);
  g_lcd->init();
  g_lcd->backlight();
  g_lcd->clear();
  lcdLine(0, "MOTOR 3P PM2230");
  lcdLine(1, "SYSTEM BOOT SAFE");
  g_lcdPageSince = millis();
  g_lcdDirty = true;
  return true;
}

static void drawLcd() {
  if (!g_lcd) return;

  static uint32_t faultViewSince = 0;
  static bool faultView = false;
  const bool faultState = (g_state == SystemState::TRIPPED || g_state == SystemState::SENSOR_ERROR);
  const uint32_t now = millis();

  if (g_state != g_lastDisplayState) {
    g_lastDisplayState = g_state;
    g_lcdPage = 0;
    g_lcdPageSince = now;
    g_lcdDirty = true;
    faultViewSince = now;
    faultView = faultState;
  }

  if (faultState) {
    if (!faultView && now - faultViewSince >= (TimeCfg::LCD_PAGE_MS * 8UL)) {
      faultView = true;
      faultViewSince = now;
      g_lcdDirty = true;
    }

    if (faultView) {
      if (g_lcdDirty || String(g_reason) != g_lastFaultDisplay) {
        g_lcd->clear();
        lcdLine(0, g_state == SystemState::SENSOR_ERROR ? "SENSOR ERROR!" : "TRIP PROTEKSI!");
        lcdLine(1, g_reason[0] ? String(g_reason) : String(faultText(g_faultType)));
        g_lastFaultDisplay = String(g_reason);
        g_lcdDirty = false;
      }
      if (now - faultViewSince >= TimeCfg::LCD_PAGE_MS) {
        faultView = false;
        faultViewSince = now;
        g_lcdPage = 0;
        g_lcdPageSince = now;
        g_lcdDirty = true;
      }
      return;
    }
  } else {
    faultView = false;
    faultViewSince = now;
  }

  if (now - g_lcdPageSince >= TimeCfg::LCD_PAGE_MS) {
    g_lcdPage = (g_lcdPage + 1) % 8;
    g_lcdPageSince = now;
    g_lcdDirty = true;
  }

  if (!g_lcdDirty) return;
  g_lcdDirty = false;

  switch (g_lcdPage) {
    case 0: {
      const char* mtr = g_manualStopActive ? "STOP(M)" : g_motorRunning ? "RUN" : "STANDBY";
      const char* st = (g_state == SystemState::INIT_SAFE)    ? "INIT"
                       : (g_state == SystemState::NORMAL)     ? "NORMAL"
                       : (g_state == SystemState::WARNING)    ? "WARNING"
                       : (g_state == SystemState::TRIPPED)    ? "TRIPPED"
                                                              : "S-ERR";
      lcdLine(0, String("MOTOR : ") + mtr);
      lcdLine(1, String("STATUS: ") + st);
      break;
    }
    case 1: {
      const String vr = isfinite(g_em.voltageR) ? String((int)roundf(g_em.voltageR)) : "--";
      const String vs = isfinite(g_em.voltageS) ? String((int)roundf(g_em.voltageS)) : "--";
      const String vt = isfinite(g_em.voltageT) ? String((int)roundf(g_em.voltageT)) : "--";
      char l0[17], l1[17];
      snprintf(l0, sizeof(l0), "RS:%3sV  ST:%3sV", vr.c_str(), vs.c_str());
      snprintf(l1, sizeof(l1), "TR:%3sV  VAC L-L", vt.c_str());
      lcdLine(0, l0);
      lcdLine(1, l1);
      break;
    }
    case 2: {
      const String ir = isfinite(g_em.currentR) ? String(g_em.currentR, 1) : "--";
      const String is = isfinite(g_em.currentS) ? String(g_em.currentS, 1) : "--";
      const String it = isfinite(g_em.currentT) ? String(g_em.currentT, 1) : "--";
      char l0[17], l1[17];
      snprintf(l0, sizeof(l0), "R:%4sA  S:%4sA", ir.c_str(), is.c_str());
      snprintf(l1, sizeof(l1), "T:%4sA  CT:300A", it.c_str());
      lcdLine(0, l0);
      lcdLine(1, l1);
      break;
    }
    case 3: {
      const String pStr = isfinite(g_em.powerW) ? String(g_em.powerW / 1000.0f, 1) : "--";
      const String pfStr = isfinite(g_em.powerFactor) ? String(g_em.powerFactor, 2) : "--";
      const String fStr = isfinite(g_em.frequency) ? String(g_em.frequency, 1) : "--";
      char l0[17], l1[17];
      snprintf(l0, sizeof(l0), "P:%skW PF:%s", pStr.c_str(), pfStr.c_str());
      snprintf(l1, sizeof(l1), "FREQ : %s Hz", fStr.c_str());
      lcdLine(0, l0);
      lcdLine(1, l1);
      break;
    }
    case 4: {
      if (!UserConfig::ENABLE_PT100_SENSOR) {
        lcdLine(0, "SUHU MOTOR:");
        lcdLine(1, "BYPASS (SOLDER)");
      } else {
        const String tStr = isfinite(g_tm.celsius) ? String(g_tm.celsius, 1) : "--";
        char l1[17];
        snprintf(l1, sizeof(l1), "%s C  MAX:100C", tStr.c_str());
        lcdLine(0, "SUHU MOTOR:");
        lcdLine(1, l1);
      }
      break;
    }
    case 5: {
      const char* pmStr = (!UserConfig::ENABLE_METER_SENSOR)   ? "BYPASS"
                          : (g_health.meter == Health::OK)     ? "NORMAL"
                          : (g_health.meter == Health::SUSPECT)? "SUSPECT"
                                                               : "ERROR";
      const char* ptStr = (!UserConfig::ENABLE_PT100_SENSOR)   ? "BYPASS"
                          : (g_health.pt100 == Health::OK)     ? "NORMAL"
                                                               : "ERROR";
      char l0[17], l1[17];
      snprintf(l0, sizeof(l0), "PM2230 : %s", pmStr);
      snprintf(l1, sizeof(l1), "PT100  : %s", ptStr);
      lcdLine(0, l0);
      lcdLine(1, l1);
      break;
    }
    case 6: {
      const bool tbConfigured =
          UserConfig::TB_HOST[0] != '\0' && UserConfig::TB_ACCESS_TOKEN[0] != '\0';
      const char* wifiStr =
          g_net.wifi ? "TERHUBUNG" : (UserConfig::WIFI_SSID[0] ? "MENUNGGU" : "NONAKTIF");
      const char* tbStr =
          !tbConfigured ? "NONAKTIF" : (g_net.thingsboard ? "TERHUBUNG" : "MENUNGGU");
      char l0[17], l1[17];
      snprintf(l0, sizeof(l0), "WIFI : %s", wifiStr);
      snprintf(l1, sizeof(l1), "CLOUD: %s", tbStr);
      lcdLine(0, l0);
      lcdLine(1, l1);
      break;
    }
    case 7: {
      if (g_net.wifi) {
        lcdLine(0, "IP HMI HOTSPOT");
        lcdLine(1, WiFi.localIP().toString());
      } else {
        lcdLine(0, "WIFI: Panel-15kW");
        lcdLine(1, "IP : 192.168.4.1");
      }
      break;
    }
  }
}

static void fillCoreTelemetry(DynamicJsonDocument& doc) {
  doc["device"] = UserConfig::TB_DEVICE_NAME;
  doc["project_title"] = UserConfig::PROJECT_TITLE;
  doc["undervolt_limit"] = Threshold::UNDERVOLT_V;
  doc["overvolt_limit"] = Threshold::OVERVOLT_V;
  doc["overcurrent_limit"] = Threshold::OVERCURRENT_A;
  doc["overload_limit"] = Threshold::OVERLOAD_W;
  doc["state"] = stateText();

  doc["fault_code"] = faultText(g_faultType);
  doc["fault"] = g_reason;
  doc["fault_id"] = g_faultIdentity;
  doc["fault_timer_ms"] = (g_faultIdentity[0] != '\0' && g_faultCandidateSince != 0)
                              ? (millis() - g_faultCandidateSince)
                              : 0;
  doc["fault_latched"] = latched();

  doc["motor_command"] = g_motorRunning;
  doc["manual_stop_active"] = g_manualStopActive;
  doc["force_test_mode"] = g_forceTestMode;
  doc["relay_active_low"] = g_relayActiveLow;
  doc["lamp_relay"] = g_motorRunning;
  doc["lamp_status"] = g_motorRunning ? "GREEN_NORMAL" : "RED_FAULT_OR_STOP";

  if (g_health.meter == Health::OK || meterDataFresh() || isfinite(g_em.voltageR)) {
    doc["voltage_r"] = isfinite(g_em.voltageR) ? g_em.voltageR : 0.0f;
    doc["voltage_s"] = isfinite(g_em.voltageS) ? g_em.voltageS : 0.0f;
    doc["voltage_t"] = isfinite(g_em.voltageT) ? g_em.voltageT : 0.0f;
    doc["current_r"] = isfinite(g_em.currentR) ? g_em.currentR : 0.0f;
    doc["current_s"] = isfinite(g_em.currentS) ? g_em.currentS : 0.0f;
    doc["current_t"] = isfinite(g_em.currentT) ? g_em.currentT : 0.0f;
    doc["power_w"] = isfinite(g_em.powerW) ? g_em.powerW : 0.0f;
    doc["frequency_hz"] = isfinite(g_em.frequency) ? g_em.frequency : 0.0f;
    doc["power_factor"] = isfinite(g_em.powerFactor) ? g_em.powerFactor : 0.0f;
    doc["active_energy_kwh"] = isfinite(g_em.activeEnergyKWh) ? g_em.activeEnergyKWh : 0.0f;
  }

  // Tampilkan selalu nilai suhu jika secara fisik masuk akal, agar tidak muncul tanda dash di web
  if (isfinite(g_tm.celsius) && g_tm.celsius >= -20.0f && g_tm.celsius <= 180.0f) {
    doc["temperature_c"] = g_tm.celsius;
  }

  doc["meter_health"] = healthText(g_health.meter);
  doc["meter_fresh"] = meterDataFresh();
  doc["meter_enabled"] = UserConfig::ENABLE_METER_SENSOR;
  doc["meter_address"] = g_meterAddress;
  doc["meter_offset"] = g_meterRegOffset;
  doc["meter_config_ok"] = g_meterConfigValid;
  doc["meter_consecutive_failures"] = g_meterConsecutiveFails;
  doc["meter_last_good_age_ms"] = g_lastGoodMeterMs ? (millis() - g_lastGoodMeterMs) : 0;

  doc["pt100_health"] = healthText(g_health.pt100);
  doc["pt100_fresh"] = rtdDataFresh();
  doc["pt100_enabled"] = UserConfig::ENABLE_PT100_SENSOR;
  doc["pt100_fault_code"] = g_lastRtdFaultCode;
  doc["pt100_last_good_age_ms"] = g_lastGoodRtdMs ? (millis() - g_lastGoodRtdMs) : 0;

  doc["lcd_address"] = g_lcdAddress;
  doc["wifi_connected"] = g_net.wifi;
  doc["wifi_configured"] = UserConfig::WIFI_SSID[0] != '\0';
  doc["wifi_rssi_dbm"] = g_net.wifi ? WiFi.RSSI() : 0;

  const bool tbConfigured =
      UserConfig::TB_HOST[0] != '\0' && UserConfig::TB_ACCESS_TOKEN[0] != '\0';
  doc["thingsboard_configured"] = tbConfigured;
  doc["thingsboard_connected"] = g_net.thingsboard;

  doc["uptime_s"] = millis() / 1000UL;
  doc["safe_startup_complete"] = g_startupComplete;
  doc["restored_after_reboot"] = g_restoredLatch;
}

static String buildStateJson() {
  DynamicJsonDocument doc(3072);
  fillCoreTelemetry(doc);
  doc["firmware"] = UserConfig::FIRMWARE_ID;
  doc["firmware_version"] = UserConfig::FIRMWARE_VERSION;
  doc["ap_clients"] = WiFi.softAPgetStationNum();
  doc["ip"] = g_net.wifi ? WiFi.localIP().toString()
                         : (WiFi.softAPIP().toString() + " (AP Panel-Motor-15kW)");
  String out;
  serializeJson(doc, out);
  return out;
}

static String buildTelemetryJson() {
  DynamicJsonDocument doc(3072);
  fillCoreTelemetry(doc);
  doc["project"] = UserConfig::PROJECT_TITLE;
  doc["fault_active"] = latched();
  doc["fault_reason"] = g_reason;
  String out;
  serializeJson(doc, out);
  return out;
}

// Web Dashboard HMI Lokal (Mematuhi antislop Mode 1: DURING)
static const char DASHBOARD_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="id">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
  <title>SCADA HMI: Sistem Monitoring &amp; Proteksi Motor Induksi 3-Fasa (Schneider PM2230)</title>
  <style>
    :root {
      --bg: #070c14;
      --panel: #0d1523;
      --card: #131f33;
      --card-hover: #17263d;
      --border: #22324b;
      --border-accent: #334b70;
      --text: #f8fafc;
      --muted: #94a3b8;
      --dim: #64748b;
      --emerald: #10b981;
      --emerald-glow: rgba(16, 185, 129, 0.25);
      --amber: #f59e0b;
      --amber-glow: rgba(245, 158, 11, 0.25);
      --crimson: #ef4444;
      --crimson-glow: rgba(239, 68, 68, 0.25);
      --sky: #0ea5e9;
      --indigo: #6366f1;
    }
    * { box-sizing: border-box; margin: 0; padding: 0; touch-action: manipulation; }
    body {
      background: var(--bg);
      color: var(--text);
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
      padding: 12px;
      line-height: 1.5;
      -webkit-font-smoothing: antialiased;
      user-select: none;
    }
    .container { max-width: 1100px; margin: 0 auto; }

    /* Top Industrial Header */
    header {
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 8px;
      padding: 12px 16px;
      margin-bottom: 12px;
      display: flex;
      justify-content: space-between;
      align-items: center;
      flex-wrap: wrap;
      gap: 10px;
      box-shadow: 0 4px 12px rgba(0, 0, 0, 0.35);
    }
    .plant-meta { display: flex; align-items: center; gap: 10px; }
    .plant-logo {
      width: 40px; height: 40px;
      background: linear-gradient(135deg, #0284c7, #0369a1);
      border-radius: 8px;
      display: flex; align-items: center; justify-content: center;
      font-weight: 800; font-size: 1.1rem; color: #fff;
      border: 1px solid #38bdf8;
      box-shadow: 0 0 10px rgba(2, 132, 199, 0.3);
    }
    .plant-title { font-size: 1.1rem; font-weight: 700; color: #fff; line-height: 1.2; }
    .plant-sub { font-size: 0.75rem; color: var(--muted); margin-top: 2px; }
    .tag-badge {
      display: inline-block;
      font-family: monospace;
      font-size: 0.6875rem;
      background: rgba(14, 165, 233, 0.15);
      color: #38bdf8;
      border: 1px solid rgba(56, 189, 248, 0.3);
      border-radius: 4px;
      padding: 1px 6px;
      margin-left: 4px;
    }
    .header-right { display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }
    .pill-info {
      font-family: monospace;
      font-size: 0.75rem;
      color: var(--muted);
      background: rgba(0, 0, 0, 0.35);
      padding: 4px 8px;
      border-radius: 4px;
      border: 1px solid var(--border);
    }
    .status-pill {
      font-size: 0.75rem;
      font-weight: 700;
      padding: 4px 10px;
      border-radius: 9999px;
      text-transform: uppercase;
      letter-spacing: 0.05em;
      display: inline-flex; align-items: center; gap: 6px;
    }
    .status-pill.online { background: rgba(16,185,129,0.15); color: #34d399; border: 1px solid var(--emerald); }
    .status-pill.offline { background: rgba(239,68,68,0.15); color: #f87171; border: 1px solid var(--crimson); }
    .live-dot {
      width: 8px; height: 8px; border-radius: 50%;
      background: currentColor; display: inline-block;
      box-shadow: 0 0 6px currentColor;
    }

    /* Feedback Banner */
    #feedback {
      padding: 10px 14px; border-radius: 6px; margin-bottom: 12px;
      font-size: 0.875rem; display: none; font-weight: 600;
      transition: all 0.15s ease;
    }
    .feedback-ok { background: rgba(16,185,129,0.15); color: #6ee7b7; border: 1px solid var(--emerald); }
    .feedback-err { background: rgba(239,68,68,0.15); color: #fca5a5; border: 1px solid var(--crimson); }
    .feedback-pending { background: rgba(14,165,233,0.15); color: #7dd3fc; border: 1px solid var(--sky); }

    /* Single-Line Diagram (SLD) & Master State */
    .sld-panel {
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 8px;
      padding: 14px 16px;
      margin-bottom: 12px;
      display: grid;
      grid-template-columns: 1fr auto;
      gap: 16px;
      align-items: center;
    }
    @media (max-width: 768px) { .sld-panel { grid-template-columns: 1fr; } }
    .state-hero-title { font-size: 0.6875rem; font-weight: 700; color: var(--dim); text-transform: uppercase; letter-spacing: 0.06em; }
    .state-hero-val {
      font-family: monospace;
      font-size: 1.875rem;
      font-weight: 800;
      letter-spacing: -0.02em;
      margin: 4px 0;
      display: flex; align-items: center; gap: 10px;
    }
    .state-hero-desc { font-size: 0.8125rem; color: var(--muted); }

    /* Circuit Diagram Flow with Animated Motor */
    .circuit-diagram {
      background: rgba(0, 0, 0, 0.4);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 10px 14px;
      display: flex;
      align-items: center;
      gap: 8px;
      flex-wrap: wrap;
    }
    .circuit-node {
      display: flex; flex-direction: column; align-items: center; justify-content: center;
      padding: 4px 8px; background: rgba(255, 255, 255, 0.03);
      border: 1px solid rgba(255, 255, 255, 0.08); border-radius: 4px;
      font-size: 0.6875rem; font-weight: 700; text-align: center;
    }
    .circuit-arrow { color: var(--dim); font-size: 0.875rem; }
    .circuit-switch {
      padding: 4px 10px; border-radius: 4px; font-family: monospace;
      font-weight: 800; font-size: 0.75rem; letter-spacing: 0.05em;
      border: 1px solid transparent;
      transition: all 0.15s ease;
    }
    .switch-closed { background: rgba(16,185,129,0.2); color: #34d399; border-color: var(--emerald); box-shadow: 0 0 8px rgba(16,185,129,0.3); }
    .switch-open { background: rgba(239,68,68,0.2); color: #f87171; border-color: var(--crimson); }

    /* Motor Spinning Animation */
    @keyframes motorSpin {
      from { transform: rotate(0deg); }
      to { transform: rotate(360deg); }
    }
    .motor-icon-box {
      display: inline-flex; align-items: center; justify-content: center;
      width: 18px; height: 18px; margin-right: 4px;
    }
    .motor-spinning { animation: motorSpin 1.2s linear infinite; }

    /* Control Toolbars */
    .toolbar-section {
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 8px;
      padding: 12px 14px;
      margin-bottom: 12px;
    }
    .toolbar-title {
      font-size: 0.6875rem;
      font-weight: 700;
      color: var(--dim);
      text-transform: uppercase;
      letter-spacing: 0.06em;
      margin-bottom: 8px;
      display: flex; justify-content: space-between; align-items: center;
    }
    .controls-primary {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(170px, 1fr));
      gap: 8px;
    }
    .controls-secondary {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(140px, 1fr));
      gap: 8px;
      margin-top: 8px;
      padding-top: 8px;
      border-top: 1px dashed var(--border);
    }
    button {
      font-family: inherit;
      font-size: 0.8125rem;
      font-weight: 700;
      padding: 10px 12px;
      border-radius: 6px;
      border: 1px solid transparent;
      cursor: pointer;
      color: #fff;
      transition: filter 0.1s ease, transform 0.05s ease, background 0.1s ease, box-shadow 0.1s ease;
      min-height: 44px;
      display: inline-flex; align-items: center; justify-content: center; text-align: center;
      position: relative;
    }
    button:hover { filter: brightness(1.15); }
    button:active { transform: scale(0.96); filter: brightness(0.9); }
    .btn-busy { filter: brightness(0.8) !important; cursor: wait !important; }
    .btn-reset { background: #059669; border-color: #10b981; }
    .btn-stop { background: #dc2626; border-color: #ef4444; }
    .btn-resume { background: #0284c7; border-color: #38bdf8; }
    .btn-force-on { background: #b45309; border-color: #f59e0b; }
    .btn-force-off { background: #334155; border-color: #64748b; }
    .btn-polarity { background: #4338ca; border-color: #6366f1; }
    .btn-diag-pm { background: #0369a1; border-color: #0284c7; }
    .btn-diag-rtd { background: #0f766e; border-color: #14b8a6; }

    /* Industrial Metric Cards */
    .grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(300px, 1fr));
      gap: 12px;
      margin-bottom: 12px;
    }
    .card {
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 8px;
      padding: 14px;
      display: flex;
      flex-direction: column;
      justify-content: space-between;
      transition: border-color 0.15s ease;
    }
    .card:hover { border-color: var(--border-accent); }
    .card-header {
      display: flex;
      justify-content: space-between;
      align-items: flex-start;
      margin-bottom: 6px;
    }
    .card-title {
      font-size: 0.75rem;
      font-weight: 700;
      color: var(--muted);
      text-transform: uppercase;
      letter-spacing: 0.05em;
    }
    .card-badge {
      font-size: 0.6875rem;
      font-family: monospace;
      padding: 2px 6px;
      border-radius: 4px;
      background: rgba(255, 255, 255, 0.05);
      color: var(--muted);
      border: 1px solid rgba(255, 255, 255, 0.08);
    }
    .card-value {
      font-family: monospace;
      font-size: 1.875rem;
      font-weight: 700;
      color: #fff;
      line-height: 1.2;
    }

    /* Phase Grid */
    .phase-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; margin: 8px 0 6px 0; }
    .phase-cell {
      background: rgba(0, 0, 0, 0.35);
      border: 1px solid rgba(255, 255, 255, 0.06);
      border-radius: 6px;
      padding: 6px 4px;
      text-align: center;
    }
    .phase-name { font-size: 0.6875rem; font-weight: 700; color: var(--muted); margin-bottom: 2px; }
    .phase-num { font-family: monospace; font-size: 1.2rem; font-weight: 700; color: #fff; line-height: 1.2; }
    .phase-unit { font-size: 0.6875rem; color: var(--dim); margin-top: 1px; }

    /* Level / Gauge Bar */
    .bar-track {
      width: 100%;
      height: 6px;
      background: rgba(0, 0, 0, 0.5);
      border-radius: 3px;
      overflow: hidden;
      margin: 6px 0 4px 0;
      border: 1px solid rgba(255, 255, 255, 0.06);
    }
    .bar-fill {
      height: 100%;
      border-radius: 3px;
      transition: width 0.3s ease, background-color 0.3s ease;
    }

    .card-meta {
      font-size: 0.75rem;
      color: var(--muted);
      display: flex;
      justify-content: space-between;
      align-items: center;
      border-top: 1px solid rgba(255, 255, 255, 0.06);
      padding-top: 6px;
      margin-top: 8px;
    }

    /* Diagnostics Table */
    .table-list { width: 100%; border-collapse: collapse; font-size: 0.8125rem; margin-top: 4px; }
    .table-list td { padding: 5px 0; border-bottom: 1px solid rgba(255, 255, 255, 0.05); }
    .table-list td:last-child { text-align: right; font-family: monospace; font-weight: 600; color: #fff; }
    .healthy-tag { color: #34d399; font-weight: 700; }
    .warning-tag { color: #fbbf24; font-weight: 700; }
    .danger-tag { color: #f87171; font-weight: 700; }

    footer {
      text-align: center;
      padding: 12px 0 20px 0;
      font-size: 0.75rem;
      color: var(--dim);
    }
  </style>
</head>
<body>
<div class="container">

  <!-- Header -->
  <header>
    <div class="plant-meta">
      <div class="plant-logo">3&#934;</div>
      <div>
        <div class="plant-title">
          SISTEM PROTEKSI MOTOR INDUKSI 3-FASA
          <span class="tag-badge">SCHNEIDER PM2230</span>
        </div>
        <div class="plant-sub">Jaringan 3-Fasa 380 VAC &bull; MAX31865 PT100 &bull; FreeRTOS Zero-Delay HMI</div>
      </div>
    </div>
    <div class="header-right">
      <div class="pill-info" id="live-clock">--:--:--</div>
      <div class="pill-info" id="live-ping">Ping: -- ms</div>
      <div class="status-pill online" id="conn-status">
        <span class="live-dot"></span>
        <span id="conn-text">ONLINE</span>
      </div>
    </div>
  </header>

  <!-- Instant Feedback Notification -->
  <div id="feedback"></div>

  <!-- Single-Line Diagram & System State Hero -->
  <div class="sld-panel">
    <div>
      <div class="state-hero-title">Status Operasional Sistem</div>
      <div class="state-hero-val" id="val-state">
        <span id="val-state-text">MEMUAT STATUS...</span>
      </div>
      <div class="state-hero-desc" id="val-fault-detail">Menghubungkan ke mikrokontroler ESP32...</div>
    </div>
    <div>
      <div class="circuit-diagram">
        <div class="circuit-node">
          <span style="color:#38bdf8;">PLN 380V</span>
          <span style="font-size:0.6rem;color:var(--dim);">BUSBAR R-S-T</span>
        </div>
        <span class="circuit-arrow">&rarr;</span>
        <div class="circuit-node">
          <span style="color:#a78bfa;">PM2230</span>
          <span style="font-size:0.6rem;color:var(--dim);">METER ENERGI</span>
        </div>
        <span class="circuit-arrow">&rarr;</span>
        <div class="circuit-node">
          <span class="circuit-switch switch-open" id="sld-k1">OPEN</span>
          <span style="font-size:0.6rem;color:var(--dim);">KONTAKTOR K1</span>
        </div>
        <span class="circuit-arrow">&rarr;</span>
        <div class="circuit-node">
          <span id="sld-motor" style="display:inline-flex;align-items:center;">
            <span class="motor-icon-box" id="sld-motor-icon">&#9881;</span>
            <span id="sld-motor-text">STANDBY</span>
          </span>
          <span style="font-size:0.6rem;color:var(--dim);">MOTOR 3-FASA</span>
        </div>
      </div>
    </div>
  </div>

  <!-- Operator Control Toolbars (Zero-Delay) -->
  <div class="toolbar-section">
    <div class="toolbar-title">
      <span>Kontrol Operasional &bull; Eksekusi Cepat (Zero-Delay Core 0)</span>
      <span id="op-mode-tag" style="color:var(--sky);font-family:monospace;">MODE: OTOMATIS</span>
    </div>
    <div class="controls-primary">
      <button class="btn-resume" id="btn-resume" onclick="handleAction('/api/resume', 'resume')">START / RESUME AUTO</button>
      <button class="btn-stop" id="btn-stop" onclick="handleAction('/api/stop', 'stop')">STOP MOTOR (OFF)</button>
      <button class="btn-reset" id="btn-reset" onclick="handleAction('/api/reset', 'reset')">RESET GANGGUAN</button>
      <button class="btn-force-on" id="btn-force-on" onclick="handleAction('/api/force_on', 'force_on')">TEST PAKSA ON (KLAK!)</button>
      <button class="btn-force-off" id="btn-force-off" onclick="handleAction('/api/force_off', 'force_off')">TEST PAKSA OFF</button>
    </div>
    <div class="controls-secondary">
      <button class="btn-polarity" id="btn-pol" onclick="handleAction('/api/toggle_polarity', 'pol')">TOGGLE POLARITAS RELAI</button>
      <button class="btn-diag-pm" id="btn-swap" onclick="handleAction('/api/toggle_word_swap', 'swap')">SWAP WORD MODBUS</button>
      <button class="btn-diag-pm" id="btn-test-pm" onclick="handleAction('/api/test_rs485', 'test_pm')">TEST RS485 PM2230</button>
      <button class="btn-diag-rtd" id="btn-test-rtd" onclick="handleAction('/api/test_rtd', 'test_rtd')">TEST RTD PT100</button>
    </div>
  </div>

  <!-- Primary SCADA Monitoring Grid -->
  <div class="grid">

    <!-- Card 1: Tegangan 3-Fasa (V L-L) -->
    <div class="card">
      <div>
        <div class="card-header">
          <span class="card-title">Tegangan L-L (3-Fasa)</span>
          <span class="card-badge" id="v-balance-text">Deviasi: 0.0%</span>
        </div>
        <div class="phase-grid">
          <div class="phase-cell">
            <div class="phase-name">V_RS</div>
            <div class="phase-num" id="val-v-r">--</div>
            <div class="phase-unit">Volt AC</div>
          </div>
          <div class="phase-cell">
            <div class="phase-name">V_ST</div>
            <div class="phase-num" id="val-v-s">--</div>
            <div class="phase-unit">Volt AC</div>
          </div>
          <div class="phase-cell">
            <div class="phase-name">V_TR</div>
            <div class="phase-num" id="val-v-t">--</div>
            <div class="phase-unit">Volt AC</div>
          </div>
        </div>
        <div class="bar-track">
          <div class="bar-fill" id="bar-v-gauge" style="width:0%;background:var(--emerald);"></div>
        </div>
      </div>
      <div class="card-meta">
        <span>Batas Normal: 342V &ndash; 399V</span>
        <span id="v-status-tag" class="healthy-tag">NORMAL</span>
      </div>
    </div>

    <!-- Card 2: Arus Beban 3-Fasa (Ampere) -->
    <div class="card">
      <div>
        <div class="card-header">
          <span class="card-title">Arus Beban Motor (CT 300/5A)</span>
          <span class="card-badge" id="i-load-pct">Beban: 0%</span>
        </div>
        <div class="phase-grid">
          <div class="phase-cell">
            <div class="phase-name">FASA R</div>
            <div class="phase-num" id="val-i-r">--</div>
            <div class="phase-unit">Ampere</div>
          </div>
          <div class="phase-cell">
            <div class="phase-name">FASA S</div>
            <div class="phase-num" id="val-i-s">--</div>
            <div class="phase-unit">Ampere</div>
          </div>
          <div class="phase-cell">
            <div class="phase-name">FASA T</div>
            <div class="phase-num" id="val-i-t">--</div>
            <div class="phase-unit">Ampere</div>
          </div>
        </div>
        <div class="bar-track">
          <div class="bar-fill" id="bar-i-gauge" style="width:0%;background:var(--sky);"></div>
        </div>
      </div>
      <div class="card-meta">
        <span>Ambang Batas OC: 29.49 A</span>
        <span id="i-status-tag" class="healthy-tag">NORMAL</span>
      </div>
    </div>

    <!-- Card 3: Daya Aktif & Kualitas Daya -->
    <div class="card">
      <div>
        <div class="card-header">
          <span class="card-title">Daya Aktif Total</span>
          <span class="card-badge">MAX 16.5 kW</span>
        </div>
        <div class="card-value" id="val-power">-- kW</div>
        <div class="bar-track">
          <div class="bar-fill" id="bar-p-gauge" style="width:0%;background:var(--sky);"></div>
        </div>
        <div class="phase-grid" style="margin-top:8px;">
          <div class="phase-cell">
            <div class="phase-name">FREKUENSI</div>
            <div class="phase-num" id="val-freq" style="font-size:1rem;">-- Hz</div>
          </div>
          <div class="phase-cell">
            <div class="phase-name">FAKTOR DAYA</div>
            <div class="phase-num" id="val-pf" style="font-size:1rem;">--</div>
          </div>
          <div class="phase-cell">
            <div class="phase-name">TOTAL ENERGI</div>
            <div class="phase-num" id="val-energy" style="font-size:0.9rem;">-- kWh</div>
          </div>
        </div>
      </div>
      <div class="card-meta">
        <span>Motor Induksi 3-Fasa 380 VAC</span>
        <span class="card-badge">Schneider PM2230</span>
      </div>
    </div>

    <!-- Card 4: Suhu Kumparan Motor (PT100 MAX31865) -->
    <div class="card">
      <div>
        <div class="card-header">
          <span class="card-title">Suhu Kumparan Motor (PT100)</span>
          <span class="card-badge" id="temp-margin-text">Margin Aman: --</span>
        </div>
        <div class="card-value" id="val-temp">-- &deg;C</div>
        <div class="bar-track">
          <div class="bar-fill" id="bar-t-gauge" style="width:0%;background:var(--emerald);"></div>
        </div>
      </div>
      <div class="card-meta">
        <span>Ambang Batas Overheat: 100.0 &deg;C</span>
        <span id="rtd-status-tag" class="healthy-tag">SEHAT</span>
      </div>
    </div>

    <!-- Card 5: Parameter Proteksi & Ambang Batas Tripping -->
    <div class="card">
      <div>
        <div class="card-header">
          <span class="card-title">Ambang Batas Trip (Debounce 7 Detik)</span>
          <span class="card-badge">Standar IEC</span>
        </div>
        <table class="table-list">
          <tr><td>Tegangan Kurang (Under-V)</td><td>&lt; 342.0 V (380V -10%)</td></tr>
          <tr><td>Tegangan Lebih (Over-V)</td><td>&gt; 399.0 V (380V +5%)</td></tr>
          <tr><td>Arus Lebih Fasa (Overcurrent)</td><td>&gt; 29.49 A (115% Inom)</td></tr>
          <tr><td>Daya Beban Lebih (Overload)</td><td>&gt; 16500 W (16.5 kW)</td></tr>
          <tr><td>Suhu Kumparan (Overheat)</td><td>&ge; 100.0 &deg;C</td></tr>
        </table>
      </div>
      <div class="card-meta">
        <span>Validasi Debounce</span>
        <span style="font-family:monospace;color:#fff;">7.0 detik</span>
      </div>
    </div>

    <!-- Card 6: Telemetri & Diagnostik Perangkat -->
    <div class="card">
      <div>
        <div class="card-header">
          <span class="card-title">Diagnostik Modul &amp; Komunikasi</span>
          <span class="card-badge">Hardware</span>
        </div>
        <table class="table-list">
          <tr><td>Power Meter PM2230</td><td id="diag-meter">--</td></tr>
          <tr><td>Modbus Slave ID &amp; Offset</td><td>ID <span id="diag-meter-addr">1</span> (Offset <span id="diag-meter-offset">-1</span>)</td></tr>
          <tr><td>Sensor Suhu PT100</td><td id="diag-pt100">--</td></tr>
          <tr><td>Polaritas Aktuator Relai</td><td id="diag-polarity">--</td></tr>
          <tr><td>Display LCD 16x2 I2C</td><td id="diag-lcd-addr">--</td></tr>
          <tr><td>Koneksi WiFi Jaringan</td><td id="diag-wifi">--</td></tr>
          <tr><td>ThingsBoard Cloud MQTT</td><td id="diag-tb">--</td></tr>
          <tr><td>Alamat IP HMI Localhost</td><td id="diag-ip">--</td></tr>
          <tr><td>mDNS Hostname</td><td>http://compressor15kw.local</td></tr>
          <tr><td>Waktu Operasi Sistem</td><td id="diag-uptime">--</td></tr>
        </table>
      </div>
      <div class="card-meta">
        <span>Arsitektur Dual-Core</span>
        <span style="font-family:monospace;color:var(--emerald);">Core 0 HMI &bull; Core 1 Polling</span>
      </div>
    </div>

  </div>

  <footer>
    Sistem Monitoring &amp; Proteksi Motor Induksi 3-Fasa (380 VAC) &middot; Schneider Electric EasyLogic PM2230 &middot; Firmware PROD_PM2230_V19
  </footer>

</div>

<script>
  function el(id) { return document.getElementById(id); }

  setInterval(() => {
    const now = new Date();
    el('live-clock').textContent = now.toTimeString().split(' ')[0];
  }, 1000);

  function showMsg(msg, status) {
    const box = el('feedback');
    box.textContent = msg;
    box.className = (status === 'err') ? 'feedback-err' : (status === 'pending' ? 'feedback-pending' : 'feedback-ok');
    box.style.display = 'block';
    if (status !== 'pending') {
      setTimeout(() => { box.style.display = 'none'; }, 4000);
    }
  }

  let pollCtrl = null;
  let actionBusy = false;

  // Optimistic UI & Zero-Delay Command Handler
  async function handleAction(url, actionType) {
    // 1. Instant Haptic Feedback (<1ms)
    if (window.navigator && window.navigator.vibrate) {
      window.navigator.vibrate(25);
    }

    // Abort in-flight poll immediately so single-socket ESP32 WebServer serves button command with zero queue wait
    if (pollCtrl) {
      try { pollCtrl.abort(); } catch (e) {}
      pollCtrl = null;
    }
    actionBusy = true;

    // 2. Instant Optimistic Visual Update (<1ms perceived delay)
    const sldK1 = el('sld-k1');
    const sldMtr = el('sld-motor-text');
    const sldIcon = el('sld-motor-icon');
    const opMode = el('op-mode-tag');

    if (actionType === 'stop' || actionType === 'force_off') {
      sldK1.textContent = 'OPEN';
      sldK1.className = 'circuit-switch switch-open';
      sldMtr.textContent = (actionType === 'stop') ? 'STOP MANUAL' : 'UJI TEST OFF';
      sldIcon.className = 'motor-icon-box';
      opMode.textContent = (actionType === 'stop') ? 'MODE: STOP MANUAL' : 'MODE: UJI MEJA (OFF)';
      showMsg('Menghentikan motor...', 'pending');
    } else if (actionType === 'force_on') {
      sldK1.textContent = 'CLOSED';
      sldK1.className = 'circuit-switch switch-closed';
      sldMtr.textContent = 'UJI TEST ON';
      sldIcon.className = 'motor-icon-box motor-spinning';
      opMode.textContent = 'MODE: UJI MEJA (TEST)';
      showMsg('Mengaktifkan relai & kontaktor...', 'pending');
    } else if (actionType === 'resume') {
      showMsg('Mengaktifkan mode Auto-run...', 'pending');
    } else if (actionType === 'reset') {
      showMsg('Memproses reset memori gangguan...', 'pending');
    } else if (actionType === 'pol') {
      showMsg('Mengubah & menyimpan polaritas relai ke NVS...', 'pending');
    } else if (actionType === 'swap') {
      showMsg('Mengubah format Word Modbus...', 'pending');
    } else if (actionType === 'test_pm') {
      showMsg('Menguji komunikasi RS485 PM2230...', 'pending');
    } else if (actionType === 'test_rtd') {
      showMsg('Menguji pembacaan sensor PT100...', 'pending');
    }

    // 3. Fast Network Execution to Core 0 WebTask (GET anti-cache for 100% SoftAP & Captive Portal compatibility)
    const tStart = performance.now();
    const cmdCtrl = window.AbortController ? new AbortController() : null;
    const cmdTimer = cmdCtrl ? setTimeout(() => cmdCtrl.abort(), 4500) : null;
    try {
      const sep = url.indexOf('?') >= 0 ? '&' : '?';
      const opts = { method: 'GET', cache: 'no-store' };
      if (cmdCtrl) opts.signal = cmdCtrl.signal;
      const res = await fetch(url + sep + 't=' + Date.now(), opts);
      if (cmdTimer) clearTimeout(cmdTimer);
      const data = await res.json();
      const rtt = Math.round(performance.now() - tStart);
      el('live-ping').textContent = `Ping: ${rtt} ms`;
      showMsg(data.message || (data.ok ? 'Perintah berhasil dieksekusi.' : 'Perintah ditolak sistem.'), data.ok ? 'ok' : 'err');
    } catch (e) {
      if (cmdTimer) clearTimeout(cmdTimer);
      showMsg('Gagal mengirim perintah: pastikan terhubung ke WiFi Panel-Motor-15kW / Hotspot.', 'err');
    } finally {
      actionBusy = false;
      poll();
    }
  }

  // Telemetry Polling (Every 1000ms with anti-cache timestamp)
  async function poll() {
    if (actionBusy) return;
    const t0 = performance.now();
    if (pollCtrl) {
      try { pollCtrl.abort(); } catch (e) {}
    }
    pollCtrl = window.AbortController ? new AbortController() : null;
    const pollTimer = pollCtrl ? setTimeout(() => pollCtrl.abort(), 2500) : null;
    try {
      const opts = { cache: 'no-store' };
      if (pollCtrl) opts.signal = pollCtrl.signal;
      const res = await fetch('/api/state?t=' + Date.now(), opts);
      if (pollTimer) clearTimeout(pollTimer);
      if (!res.ok) throw new Error();
      const d = await res.json();

      const rtt = Math.round(performance.now() - t0);
      el('live-ping').textContent = `Ping: ${rtt} ms`;
      el('conn-status').className = 'status-pill online';
      el('conn-text').textContent = 'ONLINE';

      // Master State Hero
      const stateTextEl = el('val-state-text');
      const stateBox = el('val-state');
      if (d.state === 'SENSOR_ERROR') {
        stateTextEl.textContent = 'SENSOR ERROR';
        stateBox.className = 'state-hero-val danger-tag';
        if (d.fault_code === 'METER_PM2230_ERROR') {
          el('val-fault-detail').textContent = 'Schneider PM2230 RS485 Terputus (Periksa Kabel & Daya Meter)';
        } else if (d.fault_code === 'PT100_SENSOR_ERROR') {
          el('val-fault-detail').textContent = 'Sensor PT100 MAX31865 Error (Periksa Jalur SPI / Kabel Sensor)';
        } else {
          el('val-fault-detail').textContent = d.fault || 'Gangguan Komunikasi Sensor';
        }
      } else if (d.state === 'TRIPPED') {
        stateTextEl.textContent = 'TRIP PROTEKSI';
        stateBox.className = 'state-hero-val danger-tag';
        el('val-fault-detail').textContent = d.fault ? `Pemicu: ${d.fault} (${d.fault_code || ''})` : 'Kontaktor Terbuka oleh Proteksi';
      } else if (d.state === 'WARNING') {
        stateTextEl.textContent = 'PERINGATAN';
        stateBox.className = 'state-hero-val warning-tag';
        el('val-fault-detail').textContent = d.fault ? `Peringatan: ${d.fault}` : 'Parameter Mendekati Ambang Batas';
      } else if (d.state === 'NORMAL') {
        stateTextEl.textContent = 'NORMAL (SIAP OPERASI)';
        stateBox.className = 'state-hero-val healthy-tag';
        el('val-fault-detail').textContent = 'Seluruh parameter kelistrikan dan suhu kumparan aman.';
      } else {
        stateTextEl.textContent = d.state || 'INIT_SAFE';
        stateBox.className = 'state-hero-val warning-tag';
        el('val-fault-detail').textContent = 'Inisialisasi sistem aman...';
      }

      // SLD Circuit Schematic Update
      const sldK1 = el('sld-k1');
      const sldMtr = el('sld-motor-text');
      const sldIcon = el('sld-motor-icon');
      const opMode = el('op-mode-tag');

      if (d.force_test_mode) {
        sldK1.textContent = d.motor_command ? 'CLOSED' : 'OPEN';
        sldK1.className = d.motor_command ? 'circuit-switch switch-closed' : 'circuit-switch switch-open';
        sldMtr.textContent = d.motor_command ? 'UJI TEST ON' : 'UJI TEST OFF';
        sldIcon.className = d.motor_command ? 'motor-icon-box motor-spinning' : 'motor-icon-box';
        opMode.textContent = 'MODE: UJI MEJA (TEST)';
      } else if (d.manual_stop_active) {
        sldK1.textContent = 'OPEN';
        sldK1.className = 'circuit-switch switch-open';
        sldMtr.textContent = 'STOP MANUAL';
        sldIcon.className = 'motor-icon-box';
        opMode.textContent = 'MODE: STOP MANUAL';
      } else if (d.motor_command) {
        sldK1.textContent = 'CLOSED';
        sldK1.className = 'circuit-switch switch-closed';
        sldMtr.textContent = 'RUNNING';
        sldIcon.className = 'motor-icon-box motor-spinning';
        opMode.textContent = 'MODE: AUTO-RUN AKTIF';
      } else {
        sldK1.textContent = 'OPEN';
        sldK1.className = 'circuit-switch switch-open';
        sldMtr.textContent = 'STANDBY';
        sldIcon.className = 'motor-icon-box';
        opMode.textContent = 'MODE: AUTO-STANDBY';
      }

      // Voltage Processing
      const uvLim = d.undervolt_limit || 342;
      const ovLim = d.overvolt_limit || 399;
      if (d.voltage_r !== undefined && d.voltage_s !== undefined && d.voltage_t !== undefined) {
        const vr = Math.round(d.voltage_r);
        const vs = Math.round(d.voltage_s);
        const vt = Math.round(d.voltage_t);
        el('val-v-r').textContent = vr;
        el('val-v-s').textContent = vs;
        el('val-v-t').textContent = vt;

        el('val-v-r').style.color = (vr < uvLim || vr > ovLim) ? 'var(--crimson)' : '#fff';
        el('val-v-s').style.color = (vs < uvLim || vs > ovLim) ? 'var(--crimson)' : '#fff';
        el('val-v-t').style.color = (vt < uvLim || vt > ovLim) ? 'var(--crimson)' : '#fff';

        const vAvg = (vr + vs + vt) / 3.0;
        const vMax = Math.max(vr, vs, vt);
        const vMin = Math.min(vr, vs, vt);
        const vDev = vAvg > 50 ? (((vMax - vMin) / vAvg) * 100).toFixed(1) : 0;
        el('v-balance-text').textContent = `Deviasi: ${vDev}%`;

        const vPct = Math.min(100, Math.max(0, ((vAvg - 300) / (420 - 300)) * 100));
        const vBar = el('bar-v-gauge');
        vBar.style.width = `${vPct}%`;
        vBar.style.background = (vAvg < uvLim || vAvg > ovLim) ? 'var(--crimson)' : 'var(--emerald)';
        el('v-status-tag').textContent = (vAvg < uvLim) ? 'UNDER-V' : (vAvg > ovLim ? 'OVER-V' : 'NORMAL');
        el('v-status-tag').className = (vAvg < uvLim || vAvg > ovLim) ? 'danger-tag' : 'healthy-tag';
      } else {
        el('val-v-r').textContent = '--';
        el('val-v-s').textContent = '--';
        el('val-v-t').textContent = '--';
      }

      // Current Processing
      const ocLim = d.overcurrent_limit || 29.49;
      if (d.current_r !== undefined && d.current_s !== undefined && d.current_t !== undefined) {
        const ir = d.current_r.toFixed(1);
        const is = d.current_s.toFixed(1);
        const it = d.current_t.toFixed(1);
        el('val-i-r').textContent = ir;
        el('val-i-s').textContent = is;
        el('val-i-t').textContent = it;

        el('val-i-r').style.color = (d.current_r >= ocLim) ? 'var(--crimson)' : '#fff';
        el('val-i-s').style.color = (d.current_s >= ocLim) ? 'var(--crimson)' : '#fff';
        el('val-i-t').style.color = (d.current_t >= ocLim) ? 'var(--crimson)' : '#fff';

        const iMax = Math.max(d.current_r, d.current_s, d.current_t);
        const iLoadPct = Math.min(100, Math.round((iMax / ocLim) * 100));
        el('i-load-pct').textContent = `Beban: ${iLoadPct}%`;
        const iBar = el('bar-i-gauge');
        iBar.style.width = `${iLoadPct}%`;
        iBar.style.background = (iMax >= ocLim) ? 'var(--crimson)' : (iLoadPct > 85 ? 'var(--amber)' : 'var(--sky)');
        el('i-status-tag').textContent = (iMax >= ocLim) ? 'OVERCURRENT' : (iLoadPct > 85 ? 'BEBAN TINGGI' : 'NORMAL');
        el('i-status-tag').className = (iMax >= ocLim) ? 'danger-tag' : (iLoadPct > 85 ? 'warning-tag' : 'healthy-tag');
      } else {
        el('val-i-r').textContent = '--';
        el('val-i-s').textContent = '--';
        el('val-i-t').textContent = '--';
      }

      // Power Quality
      if (d.power_w !== undefined) {
        const pKw = (d.power_w / 1000.0).toFixed(2);
        el('val-power').textContent = `${pKw} kW`;
        const pPct = Math.min(100, Math.round((d.power_w / (d.overload_limit || 16500)) * 100));
        const pBar = el('bar-p-gauge');
        pBar.style.width = `${pPct}%`;
        pBar.style.background = (d.power_w >= (d.overload_limit || 16500)) ? 'var(--crimson)' : 'var(--sky)';

        el('val-freq').textContent = `${d.frequency_hz ? d.frequency_hz.toFixed(1) : '--'} Hz`;
        el('val-pf').textContent = d.power_factor ? d.power_factor.toFixed(2) : '--';
        el('val-energy').textContent = `${d.active_energy_kwh ? d.active_energy_kwh.toFixed(1) : '0.0'} kWh`;
      }

      // Temperature Processing
      if (d.pt100_enabled === false) {
        el('val-temp').textContent = 'NONAKTIF';
        el('val-temp').style.color = 'var(--muted)';
        el('temp-margin-text').textContent = 'Mode Uji Meja (Bypass)';
        el('rtd-status-tag').textContent = 'UJI MEJA (BYPASS)';
        el('diag-pt100').textContent = 'BYPASS (TEST MODE)';
      } else if (d.temperature_c !== undefined) {
        const tVal = d.temperature_c.toFixed(1);
        el('val-temp').textContent = `${tVal} \u00B0C`;
        const tMax = 100.0;
        const margin = (tMax - d.temperature_c).toFixed(1);
        el('temp-margin-text').textContent = margin > 0 ? `Margin Aman: +${margin} \u00B0C` : `Suhu Kritis! Overheat`;

        const tPct = Math.min(100, Math.max(0, Math.round((d.temperature_c / 120.0) * 100)));
        const tBar = el('bar-t-gauge');
        tBar.style.width = `${tPct}%`;
        if (d.temperature_c >= 100.0) {
          tBar.style.background = 'var(--crimson)';
          el('val-temp').style.color = 'var(--crimson)';
          el('rtd-status-tag').textContent = 'OVERHEAT';
          el('rtd-status-tag').className = 'danger-tag';
        } else if (d.temperature_c >= 75.0) {
          tBar.style.background = 'var(--amber)';
          el('val-temp').style.color = 'var(--amber)';
          el('rtd-status-tag').textContent = 'HANGAT';
          el('rtd-status-tag').className = 'warning-tag';
        } else {
          tBar.style.background = 'var(--emerald)';
          el('val-temp').style.color = '#fff';
          el('rtd-status-tag').textContent = 'SEHAT (NORMAL)';
          el('rtd-status-tag').className = 'healthy-tag';
        }
        el('diag-pt100').textContent = (d.pt100_health || '--') + (d.pt100_fresh ? '' : ' (STALE)');
      } else {
        el('val-temp').textContent = '-- \u00B0C';
        el('diag-pt100').textContent = (d.pt100_health || '--') + (d.pt100_fresh ? '' : ' (STALE)');
      }

      // Diagnostics Table
      const mHealth = (d.meter_enabled === false) ? 'BYPASS (TEST)' : (d.meter_health || '--');
      const mFresh = d.meter_fresh;
      el('diag-meter').textContent = mHealth + (mFresh ? '' : ' (STALE)');
      if (mHealth === 'OK') el('diag-meter').className = 'healthy-tag';
      else if (mHealth === 'FAULT') el('diag-meter').className = 'danger-tag';

      el('diag-meter-addr').textContent = d.meter_address || '--';
      el('diag-meter-offset').textContent = (d.meter_offset !== undefined) ? d.meter_offset : '--';
      el('diag-polarity').textContent = d.relay_active_low
        ? 'ACTIVE-LOW (0V=ON, NVS)'
        : 'ACTIVE-HIGH (3.3V=ON, NVS)';
      el('diag-lcd-addr').textContent = d.lcd_address ? ('0x' + Number(d.lcd_address).toString(16).toUpperCase()) : '--';

      el('diag-wifi').textContent = d.wifi_connected
        ? `TERHUBUNG (${d.wifi_rssi_dbm} dBm)`
        : `MODE AP LOKAL (${d.ap_clients || 0} Klien)`;
      el('diag-tb').textContent = d.thingsboard_connected ? 'TERHUBUNG' : 'MENUNGGU';
      el('diag-ip').textContent = d.ip || '--';

      const s = d.uptime_s || 0;
      const hrs = Math.floor(s / 3600);
      const mins = Math.floor((s % 3600) / 60);
      const secs = s % 60;
      el('diag-uptime').textContent = `${hrs} jam ${mins} mnt ${secs} dtk`;

    } catch (e) {
      if (pollTimer) clearTimeout(pollTimer);
      if (e && e.name === 'AbortError') return;
      el('conn-status').className = 'status-pill offline';
      el('conn-text').textContent = 'TERPUTUS';
    }
  }

  poll();
  setInterval(poll, 1000);
</script>
</body>
</html>
)HTML";

static void sendJsonResponse(int code, const String& body) {
  g_web.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  g_web.sendHeader("Pragma", "no-cache");
  g_web.sendHeader("Expires", "-1");
  g_web.sendHeader("Connection", "close");
  g_web.sendHeader("Access-Control-Allow-Origin", "*");
  g_web.send(code, "application/json; charset=utf-8", body);
}

static void webState() {
  sendJsonResponse(200, buildStateJson());
}

static void webHealth() {
  DynamicJsonDocument doc(768);
  doc["ok"] = true;
  doc["state"] = stateText();
  doc["meter_health"] = healthText(g_health.meter);
  doc["pt100_health"] = healthText(g_health.pt100);
  doc["meter_fresh"] = meterDataFresh();
  doc["pt100_fresh"] = rtdDataFresh();
  doc["wifi"] = g_net.wifi;
  doc["thingsboard"] = g_net.thingsboard;
  doc["ip"] = g_net.wifi ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  String out;
  serializeJson(doc, out);
  sendJsonResponse(200, out);
}

static void handleReset() {
  if (requestReset("WEB_LOCAL")) {
    updateActuators();
    sendJsonResponse(200,
                     "{\"ok\":true,\"message\":\"Trip berhasil direset. Sistem kembali normal.\"}");
  } else {
    sendJsonResponse(
        400,
        "{\"ok\":false,\"message\":\"Reset ditolak. Kondisi sensor masih mendeteksi fault atau parameter belum aman.\"}");
  }
}

static void handleStop() {
  g_forceTestMode = false;
  g_forceRelayState = false;
  g_manualStopActive = true;
  persistManualStop();
  updateActuators();
  sendJsonResponse(
      200,
      "{\"ok\":true,\"message\":\"Motor distop manual. Relai & Kontaktor MATI (Tersimpan di NVS).\"}");
}

static void handleResume() {
  g_forceTestMode = false;
  if (latched()) {
    sendJsonResponse(
        400,
        "{\"ok\":false,\"message\":\"Auto-run menunggu sensor normal. Gunakan tombol TEST PAKSA untuk kontrol langsung.\"}");
    return;
  }
  g_manualStopActive = false;
  persistManualStop();
  updateActuators();
  sendJsonResponse(200, "{\"ok\":true,\"message\":\"Mode Auto-run diaktifkan kembali.\"}");
}

static void handleForceOn() {
  g_forceTestMode = true;
  g_forceRelayState = true;
  g_manualStopActive = false;
  persistManualStop();
  updateActuators();
  sendJsonResponse(200,
                   "{\"ok\":true,\"message\":\"Uji Paksa: Relai & Kontaktor AKTIF (KLAK!).\"}");
}

static void handleForceOff() {
  g_forceTestMode = true;
  g_forceRelayState = false;
  g_manualStopActive = false;
  persistManualStop();
  updateActuators();
  sendJsonResponse(200,
                   "{\"ok\":true,\"message\":\"Uji Paksa: Relai & Kontaktor DINONAKTIFKAN.\"}");
}

static void handleAutoMode() {
  g_forceTestMode = false;
  g_manualStopActive = false;
  persistManualStop();
  updateActuators();
  sendJsonResponse(200,
                   "{\"ok\":true,\"message\":\"Mode Operasional: KEMBALI KE OTOMATIS.\"}");
}

static void handleTogglePolarity() {
  g_relayActiveLow = !g_relayActiveLow;
  persistPolarity();
  updateActuators();
  char msg[160];
  snprintf(msg, sizeof(msg),
           "{\"ok\":true,\"message\":\"Polaritas diubah & disimpan permanen (NVS): %s\"}",
           g_relayActiveLow ? "ACTIVE-LOW (0V=ON, 3.3V=OFF)" : "ACTIVE-HIGH (3.3V=ON, 0V=OFF)");
  sendJsonResponse(200, msg);
}

static void handleTestRs485() {
  if (!UserConfig::ENABLE_METER_SENSOR) {
    sendJsonResponse(
        200,
        "{\"ok\":true,\"message\":\"METER STATUS: Mode Bypass Uji Meja Aktif. Komunikasi RS485 dinonaktifkan.\"}");
    return;
  }

  uint16_t vBuf[6] = {};
  const uint16_t regV = uint16_t(MeterCfg::REG_VOLTAGE_LL_BASE + g_meterRegOffset);
  const bool ok = RS485::readHolding(g_meterAddress, regV, 6, vBuf, MeterCfg::IO_TIMEOUT_MS);

  if (ok) {
    const float v1 = decodeFloat32(vBuf[0], vBuf[1]);
    const float v2 = decodeFloat32(vBuf[2], vBuf[3]);
    const float v3 = decodeFloat32(vBuf[4], vBuf[5]);
    char msg[256];
    snprintf(msg, sizeof(msg),
             "{\"ok\":true,\"message\":\"PM2230 SUKSES! V_RS: %.1fV, V_ST: %.1fV, V_TR: %.1fV (Slave ID %d, Offset %d)\"}",
             v1, v2, v3, g_meterAddress, g_meterRegOffset);
    sendJsonResponse(200, msg);
  } else {
    char msg[256];
    if (RS485::g_lastGotBytes == 0) {
      snprintf(msg, sizeof(msg),
               "{\"ok\":false,\"message\":\"PM2230 TIMEOUT: 0 byte diterima. Periksa daya L/N PM2230, kabel A+ ke (22) D1 & B- ke (23) D0.\"}");
    } else {
      snprintf(msg, sizeof(msg),
               "{\"ok\":false,\"message\":\"PM2230 ERROR CRC: Menerima %d byte tapi format data salah. Cek baudrate 9600 & parity None.\"} ",
               RS485::g_lastGotBytes);
    }
    sendJsonResponse(200, msg);
  }
}

static void handleTestRtd() {
  if (!UserConfig::ENABLE_PT100_SENSOR) {
    sendJsonResponse(
        200,
        "{\"ok\":true,\"message\":\"STATUS PT100: Mode Bypass Uji Meja Aktif (Suhu Simulasi 28.5 C).\"}");
    return;
  }
  bool spiLock = false;
  if (s_spiMutex != NULL) {
    if (xSemaphoreTake(s_spiMutex, pdMS_TO_TICKS(200)) == pdTRUE) spiLock = true;
  }
  const float t = g_rtd.temperature(RtdCfg::RNOMINAL, RtdCfg::RREF);
  const uint8_t f = g_rtd.readFault();
  g_rtd.clearFault();
  if (spiLock) xSemaphoreGive(s_spiMutex);

  char msg[256];
  if (isfinite(t) && t >= -20.0f && t <= 180.0f) {
    snprintf(msg, sizeof(msg),
             "{\"ok\":true,\"message\":\"PT100 SUKSES! Suhu Kumparan: %.2f C | Fault Reg: 0x%02X. Sensor MAX31865 Sehat!\"}", t, f);
  } else {
    const char* errDetail = (f & 0x80) ? "Open Circuit (Cek Terminal F+ & RTD-)"
                          : (f & 0x40) ? "Short Circuit (Kabel Sensor Korslet)"
                          : (f & 0x04) ? "OV/UV Fault (Periksa Jumper 24/3 PCB)"
                          : "Sinyal SPI tidak terbaca / Fault register";
    snprintf(msg, sizeof(msg),
             "{\"ok\":false,\"message\":\"PT100 FAULT (0x%02X): %s! (Bacaan: %.1f C)\"}", f, errDetail, t);
  }
  sendJsonResponse(200, msg);
}

static void handleToggleWordSwap() {
  g_meterWordSwap = !g_meterWordSwap;
  g_prefs.putBool("word_swap", g_meterWordSwap);
  char msg[128];
  snprintf(msg, sizeof(msg), "{\"ok\":true,\"message\":\"Format Word Float: %s\"}",
           g_meterWordSwap ? "WORD-SWAP CDAB" : "STANDARD ABCD (BIG-ENDIAN)");
  sendJsonResponse(200, msg);
}

static void webServerTask(void* pvParameters) {
  for (;;) {
    g_web.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

static void beginWebDashboard() {
  g_web.on("/", HTTP_GET, []() {
    g_web.sendHeader("Connection", "close");
    g_web.send_P(200, "text/html; charset=utf-8", DASHBOARD_HTML);
  });
  g_web.on("/api/state", HTTP_GET, webState);
  g_web.on("/api/health", HTTP_GET, webHealth);

  g_web.on("/api/reset", HTTP_POST, handleReset);
  g_web.on("/api/reset", HTTP_GET, handleReset);
  g_web.on("/api/stop", HTTP_POST, handleStop);
  g_web.on("/api/stop", HTTP_GET, handleStop);
  g_web.on("/api/resume", HTTP_POST, handleResume);
  g_web.on("/api/resume", HTTP_GET, handleResume);

  g_web.on("/api/force_on", HTTP_POST, handleForceOn);
  g_web.on("/api/force_on", HTTP_GET, handleForceOn);
  g_web.on("/api/force_off", HTTP_POST, handleForceOff);
  g_web.on("/api/force_off", HTTP_GET, handleForceOff);
  g_web.on("/api/auto_mode", HTTP_POST, handleAutoMode);
  g_web.on("/api/auto_mode", HTTP_GET, handleAutoMode);
  g_web.on("/api/toggle_polarity", HTTP_POST, handleTogglePolarity);
  g_web.on("/api/toggle_polarity", HTTP_GET, handleTogglePolarity);
  g_web.on("/api/toggle_word_swap", HTTP_POST, handleToggleWordSwap);
  g_web.on("/api/toggle_word_swap", HTTP_GET, handleToggleWordSwap);
  g_web.on("/api/test_rs485", HTTP_POST, handleTestRs485);
  g_web.on("/api/test_rs485", HTTP_GET, handleTestRs485);
  g_web.on("/api/test_rtd", HTTP_POST, handleTestRtd);
  g_web.on("/api/test_rtd", HTTP_GET, handleTestRtd);

  g_web.onNotFound([]() {
    g_web.sendHeader("Connection", "close");
    g_web.send(404, "text/plain; charset=utf-8", "Not found");
  });
  g_web.begin();
  if (s_webTaskHandle == NULL) {
    xTaskCreatePinnedToCore(webServerTask, "WebTask", 8192, NULL, 2, &s_webTaskHandle, 0);
  }
}

static void publishThresholdAttributes() {
  if (!g_tb.connected()) return;

  DynamicJsonDocument doc(256);
  doc["undervolt_v"] = Threshold::UNDERVOLT_V;
  doc["overvolt_v"] = Threshold::OVERVOLT_V;
  doc["overcurrent_a"] = Threshold::OVERCURRENT_A;
  doc["overload_w"] = Threshold::OVERLOAD_W;
  doc["overheat_c"] = Threshold::OVERHEAT_C;
  doc["fault_validation_s"] = TimeCfg::FAULT_VALIDATION_MS / 1000.0f;

  char out[256];
  const size_t n = serializeJson(doc, out, sizeof(out));
  if (n) {
    g_tb.publish("v1/devices/me/attributes", reinterpret_cast<const uint8_t*>(out), n, false);
  }
}

static void publishDeviceAttributes() {
  if (!g_tb.connected()) return;

  DynamicJsonDocument doc(512);
  doc["device_model"] = UserConfig::PROJECT_TITLE;
  doc["firmware"] = UserConfig::FIRMWARE_ID;
  doc["firmware_version"] = UserConfig::FIRMWARE_VERSION;
  doc["mac_address"] = WiFi.macAddress();
  doc["undervolt_v"] = Threshold::UNDERVOLT_V;
  doc["overvolt_v"] = Threshold::OVERVOLT_V;
  doc["overcurrent_a"] = Threshold::OVERCURRENT_A;
  doc["overload_w"] = Threshold::OVERLOAD_W;
  doc["overheat_c"] = Threshold::OVERHEAT_C;
  doc["fault_validation_s"] = TimeCfg::FAULT_VALIDATION_MS / 1000.0f;

  char out[512];
  const size_t n = serializeJson(doc, out, sizeof(out));
  if (n) {
    g_tb.publish("v1/devices/me/attributes", reinterpret_cast<const uint8_t*>(out), n, false);
  }
}

static void applyThresholdKV(const char* key, float value) {
  if (!key || !isfinite(value)) return;
  if (strcmp(key, "undervolt_v") == 0)
    Threshold::UNDERVOLT_V =
        Threshold::clampf(value, Threshold::MIN_UNDERVOLT_V, Threshold::MAX_UNDERVOLT_V);
  else if (strcmp(key, "overvolt_v") == 0)
    Threshold::OVERVOLT_V =
        Threshold::clampf(value, Threshold::MIN_OVERVOLT_V, Threshold::MAX_OVERVOLT_V);
  else if (strcmp(key, "overcurrent_a") == 0)
    Threshold::OVERCURRENT_A =
        Threshold::clampf(value, Threshold::MIN_OVERCURRENT_A, Threshold::MAX_OVERCURRENT_A);
  else if (strcmp(key, "overload_w") == 0)
    Threshold::OVERLOAD_W =
        Threshold::clampf(value, Threshold::MIN_OVERLOAD_W, Threshold::MAX_OVERLOAD_W);
  else if (strcmp(key, "overheat_c") == 0)
    Threshold::OVERHEAT_C =
        Threshold::clampf(value, Threshold::MIN_OVERHEAT_C, Threshold::MAX_OVERHEAT_C);
}

static void applyThresholdObject(JsonObject obj) {
  bool changed = false;
  for (JsonPair kv : obj) {
    if (kv.value().is<float>() || kv.value().is<int>() || kv.value().is<double>()) {
      applyThresholdKV(kv.key().c_str(), kv.value().as<float>());
      changed = true;
    }
  }
  if (changed) publishThresholdAttributes();
}

static void mqttCallback(char* topic, byte* payload, unsigned int length) {
  const String t = topic ? topic : "";
  if (t == "v1/devices/me/attributes") {
    DynamicJsonDocument doc(512);
    if (!deserializeJson(doc, payload, length)) applyThresholdObject(doc.as<JsonObject>());
    return;
  }
  if (t.startsWith("v1/devices/me/attributes/response/")) {
    DynamicJsonDocument doc(768);
    if (!deserializeJson(doc, payload, length)) {
      JsonObject shared = doc["shared"];
      if (!shared.isNull()) applyThresholdObject(shared);
    }
    return;
  }

  const String prefix = "v1/devices/me/rpc/request/";
  if (!t.startsWith(prefix)) return;
  const String requestId = t.substring(prefix.length());

  DynamicJsonDocument doc(512);
  const DeserializationError err = deserializeJson(doc, payload, length);
  bool success = false;
  const char* error = nullptr;

  if (err) {
    error = "INVALID_JSON";
  } else {
    const char* method = doc["method"] | "";
    if (strcasecmp(method, "reset") == 0 || strcasecmp(method, "clearFault") == 0 ||
        strcasecmp(method, "motor_reset") == 0) {
      success = requestReset("THINGSBOARD");
      if (!success) error = "RESET_REJECTED_UNSAFE";
    } else if (strcasecmp(method, "stop") == 0 || strcasecmp(method, "remote_stop") == 0) {
      g_forceTestMode = false;
      g_forceRelayState = false;
      g_manualStopActive = true;
      persistManualStop();
      updateActuators();
      success = true;
    } else if (strcasecmp(method, "resume") == 0 || strcasecmp(method, "start") == 0 ||
               strcasecmp(method, "remote_start") == 0 || strcasecmp(method, "auto_mode") == 0) {
      if (latched()) {
        success = false;
        error = "CANNOT_RESUME_TRIPPED";
      } else {
        g_forceTestMode = false;
        g_manualStopActive = false;
        persistManualStop();
        updateActuators();
        success = true;
      }
    } else if (strcasecmp(method, "force_on") == 0) {
      g_forceTestMode = true;
      g_forceRelayState = true;
      g_manualStopActive = false;
      persistManualStop();
      updateActuators();
      success = true;
    } else if (strcasecmp(method, "force_off") == 0) {
      g_forceTestMode = true;
      g_forceRelayState = false;
      g_manualStopActive = false;
      persistManualStop();
      updateActuators();
      success = true;
    } else if (strcasecmp(method, "toggle_polarity") == 0 || strcasecmp(method, "polarity") == 0) {
      g_relayActiveLow = !g_relayActiveLow;
      persistPolarity();
      updateActuators();
      success = true;
    } else {
      error = "UNKNOWN_METHOD";
    }
  }

  DynamicJsonDocument resp(256);
  resp["success"] = success;
  resp["motor"] = g_motorRunning;
  resp["state"] = stateText();
  if (error) resp["error"] = error;

  char out[256];
  const size_t n = serializeJson(resp, out, sizeof(out));
  if (n && g_tb.connected()) {
    const String responseTopic = String("v1/devices/me/rpc/response/") + requestId;
    g_tb.publish(responseTopic.c_str(), reinterpret_cast<const uint8_t*>(out), n, false);
  }
}

static bool g_staConnecting = false;

static void beginNetwork() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.setHostname(UserConfig::HOSTNAME);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_15dBm);

  WiFi.softAP("Panel-Motor-15kW", "YOUR_SOFTAP_PASSWORD", 1, 0, 4);

  g_tb.setServer(UserConfig::TB_HOST, UserConfig::TB_PORT);
  g_tb.setCallback(mqttCallback);
  g_tb.setBufferSize(2048);
  g_tb.setKeepAlive(30);
  g_tb.setSocketTimeout(3);

  if (UserConfig::WIFI_SSID[0] != '\0' &&
      strcmp(UserConfig::WIFI_SSID, "PASTE_WIFI_SSID_HERE") != 0) {
    g_lastWifiAttempt = millis();
    g_staConnecting = true;
    WiFi.begin(UserConfig::WIFI_SSID, UserConfig::WIFI_PASSWORD);
  }

  if (MDNS.begin(UserConfig::HOSTNAME)) {
    MDNS.addService("http", "tcp", UserConfig::WEB_PORT);
  }

  ArduinoOTA.setHostname(UserConfig::HOSTNAME);
  if (UserConfig::OTA_PASSWORD[0] != '\0') {
    ArduinoOTA.setPassword(UserConfig::OTA_PASSWORD);
  }
  ArduinoOTA.begin();
}

static void feedWatchdog();

static void networkUpdate() {
  const uint32_t now = millis();
  const bool wifiConfigured = UserConfig::WIFI_SSID[0] != '\0' &&
                              strcmp(UserConfig::WIFI_SSID, "PASTE_WIFI_SSID_HERE") != 0;
  const bool wifiNow = (WiFi.status() == WL_CONNECTED);
  const uint8_t apClients = WiFi.softAPgetStationNum();

  if (wifiNow) {
    g_staConnecting = false;
  } else if (apClients > 0) {
    // Jika ada perangkat (HP/Laptop) login ke AP Panel-Motor-15kW saat Hotspot luar mati,
    // hentikan scanning kanal STA agar koneksi 192.168.4.1 & eksekusi tombol 100% stabil.
    if (g_staConnecting) {
      WiFi.disconnect(false, false);
      g_staConnecting = false;
    }
  } else if (wifiConfigured) {
    if (g_staConnecting && (now - g_lastWifiAttempt >= 5000UL)) {
      WiFi.disconnect(false, false);
      g_staConnecting = false;
    } else if (!g_staConnecting && (now - g_lastWifiAttempt >= 25000UL)) {
      g_lastWifiAttempt = now;
      g_staConnecting = true;
      WiFi.begin(UserConfig::WIFI_SSID, UserConfig::WIFI_PASSWORD);
    }
  }

  static bool s_prevWifiConnected = false;
  if (wifiNow && !s_prevWifiConnected) {
    if (MDNS.begin(UserConfig::HOSTNAME)) {
      MDNS.addService("http", "tcp", UserConfig::WEB_PORT);
    }
    Serial.println();
    Serial.println(F("=================================================="));
    Serial.println(F("[WIFI] BERHASIL TERHUBUNG KE HOTSPOT!"));
    Serial.printf("[WIFI] SSID : %s\n", UserConfig::WIFI_SSID);
    Serial.printf("[WIFI] IP   : %s\n", WiFi.localIP().toString().c_str());
    Serial.printf("[HMI]  BUKA BROWSER KE : http://%s\n", WiFi.localIP().toString().c_str());
    Serial.printf("[HMI]  ATAU mDNS       : http://%s.local\n", UserConfig::HOSTNAME);
    Serial.println(F("=================================================="));
    Serial.println();
  } else if (!wifiNow && s_prevWifiConnected) {
    Serial.println(F("[WIFI] Terputus dari Hotspot! Menghubungkan ulang..."));
  }
  s_prevWifiConnected = wifiNow;

  g_net.wifi = wifiNow;
  if (!g_net.wifi && g_tb.connected()) g_tb.disconnect();

  const bool tbConfigured = UserConfig::ENABLE_THINGSBOARD && UserConfig::TB_HOST[0] != '\0' &&
                            UserConfig::TB_ACCESS_TOKEN[0] != '\0';

  if (g_net.wifi && apClients == 0 && tbConfigured && !g_tb.connected() &&
      now - g_lastMqttAttempt >= 10000UL) {
    g_lastMqttAttempt = now;
    g_tbNet.setTimeout(1);
    feedWatchdog();
    const String clientId = String("ESP32-PM2230-") + String((uint32_t)ESP.getEfuseMac(), HEX);
    if (g_tb.connect(clientId.c_str(), UserConfig::TB_ACCESS_TOKEN, "")) {
      Serial.println(F("[CLOUD] BERHASIL TERHUBUNG KE THINGSBOARD CLOUD (mqtt.thingsboard.cloud)!"));
      g_tb.subscribe("v1/devices/me/rpc/request/+");
      g_tb.subscribe("v1/devices/me/attributes");
      g_tb.subscribe("v1/devices/me/attributes/response/+");
      g_tb.publish("v1/devices/me/attributes/request/1",
                   "{\"sharedKeys\":\"undervolt_v,overvolt_v,overcurrent_a,"
                   "overload_w,overheat_c\"}");
      publishDeviceAttributes();
      publishThresholdAttributes();
    }
    feedWatchdog();
  }

  if (g_tb.connected()) g_tb.loop();
  g_net.thingsboard = g_tb.connected();

  if (s_webTaskHandle == NULL && (now - g_lastWebHandle >= TimeCfg::WEB_HANDLER_MS)) {
    g_lastWebHandle = now;
    g_web.handleClient();
  }

  ArduinoOTA.handle();
}

static void telemetryUpdate() {
  if (!UserConfig::ENABLE_THINGSBOARD) return;
  if (millis() - g_lastTelemetry < TimeCfg::TELEMETRY_MS) return;
  g_lastTelemetry = millis();
  const String payload = buildTelemetryJson();
  if (g_tb.connected()) {
    if (!g_tb.publish("v1/devices/me/telemetry", payload.c_str())) {
      g_net.thingsboard = false;
    }
  }
}

static void beginWatchdog() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = TimeCfg::WATCHDOG_SEC * 1000UL;
  cfg.idle_core_mask = (1U << portNUM_PROCESSORS) - 1U;
  cfg.trigger_panic = true;
  esp_err_t err = esp_task_wdt_init(&cfg);
  if (err == ESP_ERR_INVALID_STATE) esp_task_wdt_reconfigure(&cfg);
  esp_task_wdt_add(NULL);
#else
  enableLoopWDT();
#endif
}

static void feedWatchdog() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_reset();
#else
  feedLoopWDT();
#endif
}

static uint32_t g_lastSerialLog = 0;
static void logSerialStatus() {
  if (millis() - g_lastSerialLog < 2000UL) return;
  g_lastSerialLog = millis();

  const char* stateStr = (g_state == SystemState::NORMAL)         ? "NORMAL"
                         : (g_state == SystemState::WARNING)      ? "WARNING"
                         : (g_state == SystemState::TRIPPED)      ? "TRIPPED"
                         : (g_state == SystemState::SENSOR_ERROR) ? "SENSOR_ERROR"
                                                                  : "INIT";

  const char* motorStr = g_manualStopActive ? "STOP (MANUAL)"
                         : g_motorRunning   ? "RUNNING"
                                            : "OFF (STANDBY)";

  if (g_health.meter == Health::OK) {
    Serial.printf(
        "[STATUS: %s | MOTOR: %s] V: %.0f/%.0f/%.0f V | I: %.1f/%.1f/%.1f A | P: %.2f kW | T: %.1f C\n",
        stateStr, motorStr, g_em.voltageR, g_em.voltageS, g_em.voltageT, g_em.currentR,
        g_em.currentS, g_em.currentT, g_em.powerW / 1000.0f, g_tm.celsius);
  } else {
    Serial.printf("[STATUS: %s | MOTOR: %s] PM2230: %s | Suhu: %.1f C | Fault: %s\n", stateStr,
                  motorStr, healthText(g_health.meter), g_tm.celsius,
                  g_reason[0] ? g_reason : "None");
  }
}

void setup() {
  if (s_rs485Mutex == NULL) s_rs485Mutex = xSemaphoreCreateMutex();
  if (s_spiMutex == NULL) s_spiMutex = xSemaphoreCreateMutex();

  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  setCpuFrequencyMhz(160);

  Serial.begin(115200);
  Serial.setTimeout(100);
  delay(150);

  Serial.println();
  Serial.println(F("--------------------------------------------------"));
  Serial.println(F("[SISTEM] Monitoring & Proteksi Motor Induksi 3-Fasa (380 VAC)"));
  Serial.println(F("[METER]  Schneider Electric EasyLogic PM2230 (RS485 Modbus RTU)"));
  Serial.printf("[FIRMWARE] ID: %s | Versi: %s\n", UserConfig::FIRMWARE_ID,
                UserConfig::FIRMWARE_VERSION);
  Serial.println(F("--------------------------------------------------"));

  beginProtection();

  outputsSafe();
  pinMode(Pin::MOTOR_RELAY, OUTPUT);
  pinMode(Pin::LAMP_RELAY, OUTPUT);
  pinMode(Pin::BUZZER, OUTPUT);
  outputsSafe();
  Serial.printf(
      "[INIT] Hardware Safe State OK (Polaritas NVS: %s, Motor MATI, Relai Lampu AMAN).\n",
      g_relayActiveLow ? "ACTIVE-LOW" : "ACTIVE-HIGH");

  beginRtd();
  beginMeter();
  beginLcd();
  beginNetwork();
  beginWebDashboard();
  beginWatchdog();

  outputsSafe();
  Serial.println(F("[BOOT] Seluruh modul berhasil diinisialisasi."));
  Serial.printf("[WIFI] Menghubungkan ke Hotspot: '%s'...\n", UserConfig::WIFI_SSID);
  Serial.println(F("[HMI]  IP Web Dashboard & ThingsBoard aktif setelah tersambung ke Hotspot."));
  if (UserConfig::ENABLE_PT100_SENSOR) {
    Serial.println(F("[RTD]  Sensor PT100 FISIK aktif."));
  } else {
    Serial.println(F("[RTD]  Mode Uji Meja: Sensor PT100 di-bypass aman (28.5 C)."));
  }
  if (!UserConfig::ENABLE_METER_SENSOR) {
    Serial.println(F("[TEST] Mode Meja: Bypass Meter PM2230 AKTIF."));
  } else if (UserConfig::BYPASS_UNDERVOLT_FOR_TEST) {
    Serial.println(F("[TEST] Mode Meja: Bypass Undervolt AKTIF."));
  } else {
    Serial.println(F("[PROT] Proteksi Lapangan AKTIF (Trip jika V < 342V, I > 29.5A, T >= 100C)."));
  }
  Serial.println(F("--------------------------------------------------"));
  Serial.println(F("Memulai loop pemantauan operasional..."));
}

static void handleSerialCommands() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toUpperCase();

  if (cmd == "FORCE ON" || cmd == "TEST ON" || cmd == "ON") {
    g_forceTestMode = true;
    g_forceRelayState = true;
    g_manualStopActive = false;
    persistManualStop();
    updateActuators();
    Serial.println(F(">> [MANUAL] TEST PAKSA ON: Relai & Kontaktor AKTIF (KLAK!)"));
  } else if (cmd == "FORCE OFF" || cmd == "TEST OFF" || cmd == "OFF") {
    g_forceTestMode = true;
    g_forceRelayState = false;
    g_manualStopActive = false;
    persistManualStop();
    updateActuators();
    Serial.println(F(">> [MANUAL] TEST PAKSA OFF: Relai & Kontaktor MATI!"));
  } else if (cmd == "AUTO" || cmd == "RUN" || cmd == "RESUME") {
    g_forceTestMode = false;
    g_manualStopActive = false;
    persistManualStop();
    updateActuators();
    Serial.println(F(">> [AUTO] Mode Auto-Run Kembali Aktif!"));
  } else if (cmd == "STOP") {
    g_forceTestMode = false;
    g_manualStopActive = true;
    persistManualStop();
    updateActuators();
    Serial.println(F(">> [STOP] Motor Dihentikan Manual (Tersimpan di NVS)!"));
  } else if (cmd == "POLARITY" || cmd == "POL") {
    g_relayActiveLow = !g_relayActiveLow;
    persistPolarity();
    updateActuators();
    Serial.print(F(">> [POLARITY] Polaritas Relai Diubah & Disimpan Permanen (NVS): "));
    Serial.println(g_relayActiveLow ? F("ACTIVE-LOW") : F("ACTIVE-HIGH"));
  } else if (cmd == "RESET" || cmd == "CLEAR" || cmd == "R") {
    requestReset("SERIAL_CMD");
    Serial.println(F(">> [RESET] Reset Gangguan Dijalankan (Memori Latch Dihapus)."));
  } else if (cmd == "METER" || cmd == "RS485" || cmd == "TEST METER") {
    Serial.printf(
        ">> [RS485] Menguji baca Schneider PM2230 Slave ID %d (PDU Offset %d, Mode: 3-FASA 380V LL)...\n",
        g_meterAddress, g_meterRegOffset);
    uint16_t vBuf[6] = {};
    const uint16_t regV = uint16_t(MeterCfg::REG_VOLTAGE_LL_BASE + g_meterRegOffset);
    const bool ok = RS485::readHolding(g_meterAddress, regV, 6, vBuf, MeterCfg::IO_TIMEOUT_MS);
    if (ok) {
      const float v1 = decodeFloat32(vBuf[0], vBuf[1]);
      const float v2 = decodeFloat32(vBuf[2], vBuf[3]);
      const float v3 = decodeFloat32(vBuf[4], vBuf[5]);
      Serial.printf(">> [RS485] SUKSES! V_RS: %.1f V | V_ST: %.1f V | V_TR: %.1f V | Format: %s\n",
                    v1, v2, v3, g_meterWordSwap ? "CDAB" : "ABCD");
    } else {
      if (RS485::g_lastGotBytes == 0) {
        Serial.printf(">> [RS485] GAGAL: 0 byte diterima (Timeout / Jalur terputus).\n");
        Serial.println(F("   [CEK 1] Apakah daya kontrol L/N Schneider PM2230 menyala?"));
        Serial.println(F("   [CEK 2] Polaritas kabel: Terminal A+ modul ke (22) D1 [+], Terminal B- ke (23) D0 [-]."));
        Serial.println(F("   [CEK 3] Modul Auto Flow Control: Pastikan pin TXD ke P16 (RX2), RXD ke P17 (TX2)."));
        Serial.println(F("   [CEK 4] Pin VCC modul ke 5V / 3.3V, GND ke GND."));
      } else {
        Serial.printf(">> [RS485] GAGAL: Menerima %d byte, tapi frame/CRC salah!\n", RS485::g_lastGotBytes);
        Serial.println(F("   [SOLUSI 1] Coba tukar kabel A+ dan B- pada terminal baut biru modul RS485."));
        Serial.println(F("   [SOLUSI 2] Cek layar PM2230: SET -> COMM -> PRTY (Wajib diset NONE, 1 Stop bit, Baud 9600)."));
      }
    }
  } else if (cmd.startsWith("ADDR ")) {
    const int newAddr = cmd.substring(5).toInt();
    if (newAddr >= 1 && newAddr <= 247) {
      g_meterAddress = uint8_t(newAddr);
      g_meterConsecutiveFails = 0;
      Serial.printf(">> [RS485] Slave ID diubah ke: %d\n", g_meterAddress);
    }
  } else if (cmd == "OFFSET") {
    g_meterRegOffset = (g_meterRegOffset == -1) ? 0 : -1;
    Serial.printf(">> [RS485] PDU Offset diubah ke: %d\n", g_meterRegOffset);
  } else if (cmd == "SWAP" || cmd == "WORDSWAP") {
    g_meterWordSwap = !g_meterWordSwap;
    g_prefs.putBool("word_swap", g_meterWordSwap);
    Serial.printf(">> [RS485] Format Word Float diubah & disimpan ke: %s\n",
                  g_meterWordSwap ? "CDAB (Swapped)" : "ABCD (Big-Endian Standard)");
  } else if (cmd == "SCAN" || cmd == "AUTOSCAN" || cmd == "FIND") {
    Serial.println(F(">> [SCAN] Memulai pemindaian otomatis Schneider PM2230..."));
    Serial.println(F("   Menguji Baudrate (9600 / 19200), Parity (8N1 / 8E1), dan Slave ID (1, 2)..."));
    bool found = false;
    const uint32_t bauds[] = {9600UL, 19200UL};
    const uint32_t parities[] = {SERIAL_8N1, SERIAL_8E1};
    const char* parityNames[] = {"8N1 (None)", "8E1 (Even)"};
    const int8_t offsets[] = {-1, 0};
    const uint8_t addrs[] = {1, 2};

    for (uint32_t b : bauds) {
      for (size_t p = 0; p < 2; ++p) {
        feedWatchdog();
        RS485::begin(b, parities[p]);
        delay(20);
        for (uint8_t a : addrs) {
          for (int8_t off : offsets) {
            feedWatchdog();
            uint16_t tBuf[2] = {};
            const uint16_t reg = uint16_t(MeterCfg::REG_VOLTAGE_LL_BASE + off);
            if (RS485::readHolding(a, reg, 2, tBuf, 250)) {
              const float val = decodeFloat32(tBuf[0], tBuf[1]);
              Serial.println(F(">> [SCAN SUKSES] Schneider PM2230 BERHASIL MERESPONS!"));
              Serial.printf("   -> Slave ID: %d | Baud: %u | Parity: %s | PDU Offset: %d\n", a, b, parityNames[p], off);
              Serial.printf("   -> Bacaan Tegangan LL: %.1f V\n", val);
              g_meterAddress = a;
              g_meterRegOffset = off;
              g_meterConsecutiveFails = 0;
              g_health.meter = Health::OK;
              found = true;
              break;
            }
          }
          if (found) break;
        }
        if (found) break;
      }
      if (found) break;
    }
    if (!found) {
      RS485::begin(MeterCfg::BAUD, SERIAL_8N1);
      Serial.println(F(">> [SCAN SELESAI] Belum ada balasan dari PM2230."));
    }
  } else if (cmd == "RTD" || cmd == "TEMP" || cmd == "TEST RTD") {
    Serial.println(F(">> [RTD/PT100] Membaca status instan modul MAX31865 SPI..."));
    const float t = g_rtd.temperature(RtdCfg::RNOMINAL, RtdCfg::RREF);
    const uint8_t f = g_rtd.readFault();
    Serial.printf("   -> Suhu Kumparan Motor : %.2f C\n", t);
    Serial.printf("   -> Register Fault      : 0x%02X (%s)\n", f, (f == 0) ? "NORMAL / NO FAULT" : "FAULT TERDETEKSI");
    Serial.printf("   -> Health Status       : %s\n", (g_health.pt100 == Health::OK) ? "OK" : ((g_health.pt100 == Health::SUSPECT) ? "SUSPECT" : "FAULT"));
    Serial.printf("   -> Data Fresh          : %s (Update: %lu ms lalu)\n", rtdDataFresh() ? "YA" : "KADALUWARSA", millis() - g_lastGoodRtdMs);
    g_rtd.clearFault();
  } else if (cmd == "STATUS" || cmd == "HELP") {
    Serial.println(F("============================================="));
    Serial.println(F("PERINTAH SERIAL ESP32 (SCHNEIDER PM2230):"));
    Serial.println(F(" - FORCE ON   : Uji paksa relai & kontaktor ON (KLAK!)"));
    Serial.println(F(" - FORCE OFF  : Uji paksa relai & kontaktor OFF"));
    Serial.println(F(" - METER      : Uji komunikasi Modbus RS485 ke PM2230"));
    Serial.println(F(" - SCAN       : Pindai otomatis Baudrate & Parity PM2230"));
    Serial.println(F(" - RTD        : Uji pembacaan sensor suhu PT100 MAX31865"));
    Serial.println(F(" - ADDR <n>   : Ganti Slave ID (contoh: ADDR 1)"));
    Serial.println(F(" - OFFSET     : Beralih PDU Offset (-1 vs 0)"));
    Serial.println(F(" - SWAP       : Beralih Endianness Word Float (ABCD vs CDAB)"));
    Serial.println(F(" - AUTO       : Kembali ke mode proteksi otomatis"));
    Serial.println(F(" - STOP       : Hentikan motor manual"));
    Serial.println(F(" - POLARITY   : Balik polaritas relai (Active-Low / High)"));
    Serial.println(F(" - RESET      : Reset trip terkunci"));
    Serial.println(F("============================================="));
  }
}

void loop() {
  const uint32_t loopStart = millis();

  updateMeter();
  updateRtd();
  updateProtection();
  updateActuators();
  networkUpdate();
  drawLcd();
  telemetryUpdate();
  feedWatchdog();
  logSerialStatus();
  handleSerialCommands();

  const uint32_t elapsed = millis() - loopStart;
  if (elapsed < 20UL) delay(20UL - elapsed);
}
