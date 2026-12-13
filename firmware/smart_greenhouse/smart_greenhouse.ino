// ============================================================================
// INDUSTRIAL-GRADE SMART GREENHOUSE IoT FIRMWARE (v3.0)
// MCU         : ESP32 DevKit V1 (30-Pin)
// Protocol    : MQTT over TLS (Port 8883) - EMQX Cloud Serverless
// Persistence : ESP32 NVS (Preferences) Zero-Flashing OTA Calibration
// Stability   : Hardware WDT, Relay Staggering, I2C Timeout, Sensor Fault,
//               NTP Photoperiod, Pulse Timer, Emergency Stop, Wi-Fi Portal
// ============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <ESP32Servo.h>
#include <time.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>

#include "config.h"

// ---------------------------- DATA STRUCTURES -------------------------------
struct GreenhouseConfig {
  char lcd_l1[17];
  char lcd_l2[17];
  float pump_on;
  float pump_off;
  float fan_on;
  float fan_off;
  float mist_on;
  float mist_off;
  float roof_on;
  float roof_off;
  float light_on;
  float light_off;
  float water_min;
  bool pump_lock;       // true = Kunci pompa saat tandon kritis, false = Bebas
  int soil_dry;
  int soil_wet;
  int water_dry;
  int water_wet;
  int ldr_dark;
  int ldr_bright;
  int servo_close;      // Sudut servo saat atap tertutup (0-180 deg)
  int servo_open;       // Sudut servo saat atap terbuka (0-180 deg)
  bool sched_en;        // true = Aktifkan jadwal jam kerja Grow Light (NTP WIB)
  int light_h_on;       // Jam mulai (0-23)
  int light_h_off;      // Jam berhenti (0-23)
};

struct NetCredentials {
  char wifi_ssid[64];
  char wifi_pass[64];
  char mqtt_host[96];
  char mqtt_user[64];
  char mqtt_pass[64];
  bool from_portal;
};

struct TelemetryData {
  float air_temp;
  int air_hum;
  float soil_temp;
  int soil_moist;
  int water_level;
  int ldr_pct;
  int soil_raw;
  int water_raw;
  int ldr_raw;
  bool dht_ok;
  bool ds18_ok;
};

struct SystemState {
  bool auto_mode;       // false = MANUAL (Boot default), true = AUTO
  bool pump;
  bool fan;
  bool grow_light;
  bool mist;
  bool roof;            // false = 0 deg (Tutup), true = 90 deg (Buka)
  bool buzzer;
  bool water_critical;
  bool buzzer_muted;
};

struct RuntimeStats {
  uint32_t pump_s;
  uint32_t fan_s;
  uint32_t light_s;
  uint32_t mist_s;
};

// ---------------------------- GLOBAL OBJECTS --------------------------------
WiFiClientSecure tlsClient;
PubSubClient mqttClient(tlsClient);
Preferences prefs;
WebServer setupServer(80);
DNSServer dnsServer;

DHT dht(PIN_DHT, DHT_TYPE);
OneWire oneWire(PIN_DS18B20);
DallasTemperature soilTempSensor(&oneWire);
Servo roofServo;
LiquidCrystal_I2C* lcd = nullptr;

GreenhouseConfig cfg;
NetCredentials netCfg;
TelemetryData telemetry = {28.0f, 65, 26.0f, 50, 75, 60, 2100, 1950, 1500, true, true};

// Boot awal: Mode MANUAL (auto_mode = false) dan seluruh aktuator OFF/Tutup
SystemState state = {false, false, false, false, false, false, false, false, false};
SystemState lastPublishedState = {true, false, false, false, false, false, false, false, false};
bool forceStatePublish = true;
RuntimeStats runtimeStats = {0, 0, 0, 0};

// Physical applied relay states for Relay Staggering (Anti-Brownout)
bool hwPump  = false;
bool hwFan   = false;
bool hwLight = false;
bool hwMist  = false;
bool anyRelayActivated = false;
unsigned long lastRelayOnMs = 0;

// Live Servo angle tracking & calibration test hold
int lastAppliedServoAngle    = -1;
unsigned long servoTestUntil = 0;

// Wi-Fi Captive Setup Portal state
bool portalActive              = false;
bool portalRoutesBound         = false;
unsigned long wifiLostSince    = 0;
unsigned long lastWifiRetryMs  = 0;

// Non-blocking Serial command buffer
String serialCmdBuf = "";

// Sensor fault debounce counters
uint8_t dhtFailCount  = 0;
uint8_t ds18FailCount = 0;

// Manual Pump Pulse Timer (non-blocking countdown inside ESP32)
bool pumpTimerActive       = false;
unsigned long pumpTimerEnd = 0;
uint16_t lastPumpTimerRem  = 0;

// Command RTT Echo ID
long long lastAckId = 0;

// NTP Time state
bool ntpConfigured = false;
bool ntpSynced     = false;
int currentHour    = -1;
int currentMin     = 0;

// ---------------------------- TIMERS (MILLIS) -------------------------------
unsigned long lastTelemetryMs   = 0;
unsigned long lastControlMs     = 0;
unsigned long lastLcdRotateMs   = 0;
unsigned long lastBuzzerMs      = 0;
unsigned long lastReconnectMs   = 0;
unsigned long lastRuntimeTickMs = 0;
unsigned long ds18RequestMs     = 0;

bool ds18ConversionPending = false;
bool buzzerBeepPhase       = false;
uint8_t currentLcdPage     = 0;
bool lcdAvailable          = false;

// ------------------------ FORWARD DECLARATIONS ------------------------------
void initWatchdog();
void loadNetCredentials();
void loadConfigFromNVS();
void saveConfigToNVS();
void initHardware();
void initLCD();
int readAdcFiltered(uint8_t pin);
void sampleSensors();
void updateNtpClock();
bool isHourInWindow(int h, int startH, int endH);
void evaluateControlAndSafety();
void applyHardwareOutputs(bool immediateOffOnly = false);
void updateLcdDisplay();
void startSetupPortal();
void stopSetupPortal();
void handleSerialCommands();
void maintainNetworkConnection();
void publishTelemetry();
void publishState();
void publishConfigState();
void onMqttMessage(char* topic, byte* payload, unsigned int length);
float round1Dec(float val);
void safeCopyStr(char* dst, size_t dstSize, const char* src);
String htmlEscapeAttr(const char* src);
bool parseBoolVariant(JsonVariantConst v);

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println(F("\n===================================================="));
  Serial.println(F(" SMART GREENHOUSE INDUSTRIAL IoT v3.0 - BOOTING"));
  Serial.println(F("===================================================="));

  initHardware();
  loadConfigFromNVS();
  loadNetCredentials();
  initLCD();

  // Attach Servo SG90 setelah NVS dimuat agar langsung ke sudut tutup terkalibrasi
  ESP32PWM::allocateTimer(0);
  roofServo.setPeriodHertz(50);
  roofServo.attach(PIN_SERVO_ROOF, 500, 2400);
  roofServo.write(cfg.servo_close);
  lastAppliedServoAngle = cfg.servo_close;

  initWatchdog();

  // Setup Wi-Fi Station Mode (Auto-Reconnect Aktif)
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(netCfg.wifi_ssid, netCfg.wifi_pass);
  wifiLostSince = millis();
  Serial.printf("[WIFI] Menghubungkan ke SSID: %s\n", netCfg.wifi_ssid);

  // Setup TLS untuk EMQX Cloud Serverless
  #if MQTT_VERIFY_TLS_CERT
    tlsClient.setCACert(EMQX_ROOT_CA);
  #else
    tlsClient.setInsecure();
  #endif

  mqttClient.setServer(netCfg.mqtt_host, MQTT_BROKER_PORT);
  mqttClient.setBufferSize(1536); // Cukup besar untuk payload Telemetry & Config lengkap
  mqttClient.setKeepAlive(10);    // LWT Offline terdeteksi broker dalam ~15 detik saat dicabut
  mqttClient.setCallback(onMqttMessage);

  // Pengambilan sampel awal agar nilai sensor langsung siap
  soilTempSensor.requestTemperatures();
  ds18RequestMs = millis();
  ds18ConversionPending = true;
  sampleSensors();
  evaluateControlAndSafety();
  applyHardwareOutputs();
  updateLcdDisplay();
}

// ============================================================================
// MAIN NON-BLOCKING LOOP
// ============================================================================
void loop() {
  esp_task_wdt_reset();
  unsigned long now = millis();

  // 0. Perintah bantuan via Serial Monitor (ketik "resetwifi" untuk reset Wi-Fi portal)
  handleSerialCommands();

  // 1. Layani Portal Setup Wi-Fi jika sedang aktif (fallback saat Wi-Fi utama gagal > 30s)
  if (portalActive) {
    dnsServer.processNextRequest();
    setupServer.handleClient();
  }

  // 2. Jaga koneksi Wi-Fi & MQTTS tanpa memblokir kontrol lokal
  maintainNetworkConnection();
  if (mqttClient.connected()) {
    mqttClient.loop();
  }

  // 3. Pembacaan DS18B20 secara asinkron (tanpa delay 750ms) + Deteksi Sensor Fault
  if (ds18ConversionPending && (now - ds18RequestMs >= 800UL)) {
    float tSoil = soilTempSensor.getTempCByIndex(0);
    if (tSoil > -50.0f && tSoil < 85.0f && tSoil != 85.0f) {
      telemetry.soil_temp = round1Dec(tSoil);
      telemetry.ds18_ok = true;
      ds18FailCount = 0;
    } else {
      if (ds18FailCount < 255) ds18FailCount++;
      if (ds18FailCount >= SENSOR_FAULT_LIMIT) {
        telemetry.ds18_ok = false;
      }
    }
    soilTempSensor.requestTemperatures();
    ds18RequestMs = now;
  }

  // 4. Hitung Durasi Nyala Aktuator (Runtime) & Countdown Timer Pompa tiap 1 Detik
  if (now - lastRuntimeTickMs >= 1000UL) {
    lastRuntimeTickMs += 1000UL;
    if (now - lastRuntimeTickMs >= 2000UL) lastRuntimeTickMs = now;

    if (hwPump)  runtimeStats.pump_s++;
    if (hwFan)   runtimeStats.fan_s++;
    if (hwLight) runtimeStats.light_s++;
    if (hwMist)  runtimeStats.mist_s++;

    updateNtpClock();

    if (pumpTimerActive) {
      if ((long)(now - pumpTimerEnd) >= 0) {
        pumpTimerActive = false;
        lastPumpTimerRem = 0;
        state.pump = false;
        forceStatePublish = true;
        Serial.println(F("[TIMER] Durasi siram manual selesai -> Pompa OFF"));
      } else {
        uint16_t rem = static_cast<uint16_t>((pumpTimerEnd - now + 999UL) / 1000UL);
        if (rem != lastPumpTimerRem) {
          lastPumpTimerRem = rem;
          forceStatePublish = true;
        }
      }
    }
  }

  // 5. Evaluasi Sensor, Histeresis, Proteksi, & Relay Staggering (250 ms)
  if (hwPump != state.pump || hwFan != state.fan || hwLight != state.grow_light || hwMist != state.mist) {
    applyHardwareOutputs();
  }

  if (now - lastControlMs >= CONTROL_INTERVAL_MS) {
    lastControlMs = now;
    sampleSensors();
    evaluateControlAndSafety();
    applyHardwareOutputs();

    if (forceStatePublish ||
        state.auto_mode      != lastPublishedState.auto_mode ||
        state.pump           != lastPublishedState.pump ||
        state.fan            != lastPublishedState.fan ||
        state.grow_light     != lastPublishedState.grow_light ||
        state.mist           != lastPublishedState.mist ||
        state.roof           != lastPublishedState.roof ||
        state.buzzer         != lastPublishedState.buzzer ||
        state.water_critical != lastPublishedState.water_critical) {
      publishState();
    }
  }

  // 6. Pola Beep Non-Blocking untuk Active Buzzer saat Air Tandon Kritis
  if (state.buzzer) {
    if (now - lastBuzzerMs >= BUZZER_BEEP_INTERVAL_MS) {
      lastBuzzerMs = now;
      buzzerBeepPhase = !buzzerBeepPhase;
      digitalWrite(PIN_BUZZER, buzzerBeepPhase ? HIGH : LOW);
    }
  } else {
    buzzerBeepPhase = false;
    digitalWrite(PIN_BUZZER, LOW);
  }

  // 7. Pengiriman Telemetri Berkala (Setiap 2.5 Detik)
  if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = now;
    publishTelemetry();
  }

  // 8. Rotasi Halaman LCD 16x2 (Setiap 3 Detik)
  if (now - lastLcdRotateMs >= LCD_ROTATE_INTERVAL_MS) {
    lastLcdRotateMs = now;
    currentLcdPage = (currentLcdPage + 1) % 3;
    updateLcdDisplay();
  }
}

// ============================================================================
// HARDWARE WATCHDOG TIMER (ESP32 CORE 2.x & 3.x COMPATIBLE)
// ============================================================================
void initWatchdog() {
  #if ESP_IDF_VERSION_MAJOR >= 5
    esp_task_wdt_config_t wdtCfg = {};
    wdtCfg.timeout_ms = WDT_TIMEOUT_SEC * 1000;
    wdtCfg.idle_core_mask = 0;
    wdtCfg.trigger_panic = true;
    esp_err_t wdtErr = esp_task_wdt_reconfigure(&wdtCfg);
    if (wdtErr == ESP_ERR_INVALID_STATE) {
      esp_task_wdt_init(&wdtCfg);
    }
    if (esp_task_wdt_status(NULL) != ESP_OK) {
      esp_task_wdt_add(NULL);
    }
  #else
    esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
    esp_task_wdt_add(NULL);
  #endif
  Serial.printf("[WDT] Hardware Watchdog aktif (%d detik)\n", WDT_TIMEOUT_SEC);
}

// ============================================================================
// HARDWARE INITIALIZATION
// ============================================================================
void initHardware() {
  // Pastikan seluruh Relay Active-HIGH berada pada kondisi LOW (MATI) sebelum OUTPUT
  digitalWrite(PIN_RELAY_PUMP,  RELAY_INACTIVE_STATE);
  digitalWrite(PIN_RELAY_FAN,   RELAY_INACTIVE_STATE);
  digitalWrite(PIN_RELAY_LIGHT, RELAY_INACTIVE_STATE);
  digitalWrite(PIN_RELAY_MIST,  RELAY_INACTIVE_STATE);

  pinMode(PIN_RELAY_PUMP,  OUTPUT);
  pinMode(PIN_RELAY_FAN,   OUTPUT);
  pinMode(PIN_RELAY_LIGHT, OUTPUT);
  pinMode(PIN_RELAY_MIST,  OUTPUT);

  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_BUZZER, OUTPUT);

  // Konfigurasi ADC1 ESP32 (Resolusi 12-bit: 0 - 4095, Atenuasi 11dB: ~0 - 3.3V)
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SOIL_MOIST,  ADC_11db);
  analogSetPinAttenuation(PIN_WATER_LEVEL, ADC_11db);
  analogSetPinAttenuation(PIN_LDR,         ADC_11db);

  // Inisialisasi Sensor Digital
  dht.begin();
  soilTempSensor.begin();
  soilTempSensor.setResolution(11);
  soilTempSensor.setWaitForConversion(false); // Non-blocking
}

void initLCD() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setTimeOut(I2C_TIMEOUT_MS); // Anti-hang jika kabel LCD longgar

  uint8_t detectedAddr = 0;
  const uint8_t candidates[2] = {LCD_I2C_ADDR_PRIMARY, LCD_I2C_ADDR_FALLBACK};
  for (uint8_t i = 0; i < 2; i++) {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission() == 0) {
      detectedAddr = candidates[i];
      break;
    }
  }

  if (detectedAddr != 0) {
    lcd = new LiquidCrystal_I2C(detectedAddr, 16, 2);
    lcd->init();
    lcd->backlight();
    lcdAvailable = true;
    Serial.printf("[LCD] Modul I2C terdeteksi pada alamat 0x%02X (Timeout %dms)\n", detectedAddr, I2C_TIMEOUT_MS);
  } else {
    Serial.println(F("[LCD] Peringatan: Modul LCD I2C tidak terdeteksi di bus I2C"));
  }
}

// ============================================================================
// NVS PERSISTENCE (CONFIGURATION & OPTIONAL PORTAL WI-FI OVERRIDE)
// ============================================================================
void loadNetCredentials() {
  safeCopyStr(netCfg.wifi_ssid, sizeof(netCfg.wifi_ssid), WIFI_SSID);
  safeCopyStr(netCfg.wifi_pass, sizeof(netCfg.wifi_pass), WIFI_PASSWORD);
  safeCopyStr(netCfg.mqtt_host, sizeof(netCfg.mqtt_host), MQTT_BROKER_HOST);
  safeCopyStr(netCfg.mqtt_user, sizeof(netCfg.mqtt_user), MQTT_USERNAME);
  safeCopyStr(netCfg.mqtt_pass, sizeof(netCfg.mqtt_pass), MQTT_PASSWORD);
  netCfg.from_portal = false;

  prefs.begin("gh_net", true);
  if (prefs.getBool("saved", false)) {
    String s  = prefs.getString("ssid", WIFI_SSID);
    String p  = prefs.getString("pass", WIFI_PASSWORD);
    String h  = prefs.getString("host", MQTT_BROKER_HOST);
    String u  = prefs.getString("muser", MQTT_USERNAME);
    String mp = prefs.getString("mpass", MQTT_PASSWORD);

    if (s.length() > 0)  safeCopyStr(netCfg.wifi_ssid, sizeof(netCfg.wifi_ssid), s.c_str());
    safeCopyStr(netCfg.wifi_pass, sizeof(netCfg.wifi_pass), p.c_str());
    if (h.length() > 0)  safeCopyStr(netCfg.mqtt_host, sizeof(netCfg.mqtt_host), h.c_str());
    if (u.length() > 0)  safeCopyStr(netCfg.mqtt_user, sizeof(netCfg.mqtt_user), u.c_str());
    if (mp.length() > 0) safeCopyStr(netCfg.mqtt_pass, sizeof(netCfg.mqtt_pass), mp.c_str());
    netCfg.from_portal = true;
    Serial.println(F("[NET] Memuat kredensial Wi-Fi/MQTT dari NVS Portal Setup"));
  }
  prefs.end();
}

void loadConfigFromNVS() {
  prefs.begin("gh_cfg", true);

  String l1 = prefs.getString("lcd_l1", DEFAULT_LCD_L1);
  String l2 = prefs.getString("lcd_l2", DEFAULT_LCD_L2);
  strncpy(cfg.lcd_l1, l1.c_str(), 16);
  cfg.lcd_l1[16] = '\0';
  strncpy(cfg.lcd_l2, l2.c_str(), 16);
  cfg.lcd_l2[16] = '\0';

  cfg.pump_on     = prefs.getFloat("pump_on",     DEFAULT_PUMP_ON);
  cfg.pump_off    = prefs.getFloat("pump_off",    DEFAULT_PUMP_OFF);
  cfg.fan_on      = prefs.getFloat("fan_on",      DEFAULT_FAN_ON);
  cfg.fan_off     = prefs.getFloat("fan_off",     DEFAULT_FAN_OFF);
  cfg.mist_on     = prefs.getFloat("mist_on",     DEFAULT_MIST_ON);
  cfg.mist_off    = prefs.getFloat("mist_off",    DEFAULT_MIST_OFF);
  cfg.roof_on     = prefs.getFloat("roof_on",     DEFAULT_ROOF_ON);
  cfg.roof_off    = prefs.getFloat("roof_off",    DEFAULT_ROOF_OFF);
  cfg.light_on    = prefs.getFloat("light_on",    DEFAULT_LIGHT_ON);
  cfg.light_off   = prefs.getFloat("light_off",   DEFAULT_LIGHT_OFF);
  cfg.water_min   = prefs.getFloat("water_min",   DEFAULT_WATER_MIN);
  cfg.pump_lock   = prefs.getBool("pump_lock",    DEFAULT_PUMP_LOCK);
  cfg.soil_dry    = prefs.getInt("soil_dry",      DEFAULT_SOIL_DRY);
  cfg.soil_wet    = prefs.getInt("soil_wet",      DEFAULT_SOIL_WET);
  cfg.water_dry   = prefs.getInt("water_dry",     DEFAULT_WATER_DRY);
  cfg.water_wet   = prefs.getInt("water_wet",     DEFAULT_WATER_WET);
  cfg.ldr_dark    = prefs.getInt("ldr_dark",      DEFAULT_LDR_DARK);
  cfg.ldr_bright  = prefs.getInt("ldr_bright",    DEFAULT_LDR_BRIGHT);
  cfg.servo_close = constrain(prefs.getInt("srv_close", DEFAULT_SERVO_CLOSE), 0, 180);
  cfg.servo_open  = constrain(prefs.getInt("srv_open",  DEFAULT_SERVO_OPEN),  0, 180);
  cfg.sched_en    = prefs.getBool("sched_en",     DEFAULT_SCHED_EN);
  cfg.light_h_on  = prefs.getInt("light_h_on",    DEFAULT_LIGHT_H_ON);
  cfg.light_h_off = prefs.getInt("light_h_off",   DEFAULT_LIGHT_H_OFF);

  prefs.end();
  Serial.printf("[NVS] Konfigurasi dimuat: LCD='%s' / '%s', PumpLock=%d, Servo=%d-%d deg\n",
                cfg.lcd_l1, cfg.lcd_l2, cfg.pump_lock ? 1 : 0, cfg.servo_close, cfg.servo_open);
}

void saveConfigToNVS() {
  prefs.begin("gh_cfg", false);

  prefs.putString("lcd_l1", cfg.lcd_l1);
  prefs.putString("lcd_l2", cfg.lcd_l2);
  prefs.putFloat("pump_on",     cfg.pump_on);
  prefs.putFloat("pump_off",    cfg.pump_off);
  prefs.putFloat("fan_on",      cfg.fan_on);
  prefs.putFloat("fan_off",     cfg.fan_off);
  prefs.putFloat("mist_on",     cfg.mist_on);
  prefs.putFloat("mist_off",    cfg.mist_off);
  prefs.putFloat("roof_on",     cfg.roof_on);
  prefs.putFloat("roof_off",    cfg.roof_off);
  prefs.putFloat("light_on",    cfg.light_on);
  prefs.putFloat("light_off",   cfg.light_off);
  prefs.putFloat("water_min",   cfg.water_min);
  prefs.putBool("pump_lock",    cfg.pump_lock);
  prefs.putInt("soil_dry",      cfg.soil_dry);
  prefs.putInt("soil_wet",      cfg.soil_wet);
  prefs.putInt("water_dry",     cfg.water_dry);
  prefs.putInt("water_wet",     cfg.water_wet);
  prefs.putInt("ldr_dark",      cfg.ldr_dark);
  prefs.putInt("ldr_bright",    cfg.ldr_bright);
  prefs.putInt("srv_close",     cfg.servo_close);
  prefs.putInt("srv_open",      cfg.servo_open);
  prefs.putBool("sched_en",     cfg.sched_en);
  prefs.putInt("light_h_on",    cfg.light_h_on);
  prefs.putInt("light_h_off",   cfg.light_h_off);

  prefs.end();
  Serial.println(F("[NVS] Parameter kalibrasi & teks LCD disimpan permanen ke Flash NVS"));
}

// ============================================================================
// BUILT-IN WI-FI CAPTIVE SETUP PORTAL (ZERO EXTERNAL LIBRARY)
// ============================================================================
void startSetupPortal() {
  if (portalActive) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(SETUP_AP_SSID, SETUP_AP_PASS);
  dnsServer.start(53, "*", WiFi.softAPIP());

  if (!portalRoutesBound) {
    setupServer.on("/", HTTP_GET, []() {
      String html = F(
        "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>Smart Greenhouse Wi-Fi Setup</title>"
        "<style>body{font-family:sans-serif;background:#080c14;color:#e2e8f0;padding:20px;max-width:420px;margin:auto}"
        "input,button{width:100%;box-sizing:border-box;padding:11px;margin:6px 0 14px;border-radius:10px;border:1px solid #334155;background:#0f172a;color:#fff}"
        "button{background:#10b981;color:#052e16;font-weight:bold;border:none;cursor:pointer}h2{color:#34d399}</style></head><body>"
        "<h2>Smart Greenhouse Wi-Fi Setup</h2>"
        "<p style='font-size:13px;color:#94a3b8'>Ganti jaringan Wi-Fi atau broker MQTT tanpa upload ulang kode.</p>"
        "<form method='POST' action='/save'>"
        "<label>Wi-Fi SSID</label><input name='ssid' required value='"
      );
      html += htmlEscapeAttr(netCfg.wifi_ssid);
      html += F("'><label>Wi-Fi Password</label><input name='pass' type='password' value='");
      html += htmlEscapeAttr(netCfg.wifi_pass);
      html += F("'><label>EMQX Host (opsional)</label><input name='host' value='");
      html += htmlEscapeAttr(netCfg.mqtt_host);
      html += F("'><label>MQTT Username (opsional)</label><input name='muser' value='");
      html += htmlEscapeAttr(netCfg.mqtt_user);
      html += F("'><label>MQTT Password (opsional)</label><input name='mpass' type='password' value='");
      html += htmlEscapeAttr(netCfg.mqtt_pass);
      html += F("'><button type='submit'>Simpan &amp; Sambungkan</button></form></body></html>");
      setupServer.send(200, "text/html", html);
    });

    setupServer.on("/save", HTTP_POST, []() {
      String s  = setupServer.arg("ssid");
      String p  = setupServer.arg("pass");
      String h  = setupServer.arg("host");
      String u  = setupServer.arg("muser");
      String mp = setupServer.arg("mpass");

      if (s.length() > 0) {
        prefs.begin("gh_net", false);
        prefs.putBool("saved", true);
        prefs.putString("ssid", s);
        prefs.putString("pass", p);
        if (h.length() > 0) prefs.putString("host", h);
        if (u.length() > 0) prefs.putString("muser", u);
        if (mp.length() > 0) prefs.putString("mpass", mp);
        prefs.end();

        loadNetCredentials();
        mqttClient.setServer(netCfg.mqtt_host, MQTT_BROKER_PORT);
        setupServer.send(200, "text/html", "<html><body style='font-family:sans-serif;background:#080c14;color:#34d399;padding:30px'><h3>Tersimpan!</h3><p>ESP32 sedang menyambungkan ke Wi-Fi baru...</p></body></html>");
        delay(300);
        WiFi.begin(netCfg.wifi_ssid, netCfg.wifi_pass);
        wifiLostSince = millis();
        lastWifiRetryMs = millis();
      } else {
        setupServer.send(400, "text/plain", "SSID tidak boleh kosong");
      }
    });

    setupServer.onNotFound([]() {
      setupServer.sendHeader("Location", "http://192.168.4.1/", true);
      setupServer.send(302, "text/plain", "");
    });

    portalRoutesBound = true;
  }

  setupServer.begin();
  portalActive = true;
  lastWifiRetryMs = millis();
  Serial.printf("[PORTAL] Wi-Fi Setup aktif! Hubungkan HP ke SSID '%s' (IP: 192.168.4.1)\n", SETUP_AP_SSID);
}

void stopSetupPortal() {
  if (!portalActive) return;
  setupServer.stop();
  dnsServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  portalActive = false;
  Serial.println(F("[PORTAL] Wi-Fi utama terhubung -> Portal Setup dimatikan."));
}

void handleSerialCommands() {
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      serialCmdBuf.trim();
      if (serialCmdBuf.equalsIgnoreCase("resetwifi")) {
        prefs.begin("gh_net", false);
        prefs.clear();
        prefs.end();
        loadNetCredentials();
        mqttClient.setServer(netCfg.mqtt_host, MQTT_BROKER_PORT);
        WiFi.begin(netCfg.wifi_ssid, netCfg.wifi_pass);
        Serial.println(F("[NET] Kredensial Wi-Fi portal direset ke default config.h"));
      }
      serialCmdBuf = "";
    } else if (serialCmdBuf.length() < 64) {
      serialCmdBuf += c;
    }
  }
}

// ============================================================================
// SENSOR ACQUISITION & FILTERING (WITH FAULT DETECTION)
// ============================================================================
int readAdcFiltered(uint8_t pin) {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(pin);
  }
  return static_cast<int>(sum / ADC_SAMPLES);
}

void sampleSensors() {
  // Baca DHT11 tiap >= 2 detik + 3-strike Sensor Fault Detection
  static unsigned long lastDhtMs = 0;
  unsigned long now = millis();
  if (lastDhtMs == 0 || (now - lastDhtMs >= 2000UL)) {
    lastDhtMs = now;
    float h = dht.readHumidity();
    float t = dht.readTemperature();
    if (!isnan(h) && !isnan(t) && h >= 0.0f && h <= 100.0f && t > -20.0f && t < 80.0f) {
      telemetry.air_temp = round1Dec(t);
      telemetry.air_hum  = constrain(static_cast<int>(roundf(h)), 0, 100);
      telemetry.dht_ok   = true;
      dhtFailCount       = 0;
    } else {
      if (dhtFailCount < 255) dhtFailCount++;
      if (dhtFailCount >= SENSOR_FAULT_LIMIT) {
        telemetry.dht_ok = false;
      }
    }
  }

  // Baca ADC1 dengan multisampling
  telemetry.soil_raw  = readAdcFiltered(PIN_SOIL_MOIST);
  telemetry.water_raw = readAdcFiltered(PIN_WATER_LEVEL);
  telemetry.ldr_raw   = readAdcFiltered(PIN_LDR);

  // Pemetaan Soil Moisture (guard division-by-zero)
  if (cfg.soil_dry != cfg.soil_wet) {
    long moistPct = map(telemetry.soil_raw, cfg.soil_dry, cfg.soil_wet, 0, 100);
    telemetry.soil_moist = constrain(static_cast<int>(moistPct), 0, 100);
  }

  // Pemetaan Water Level Tandon OTA (guard division-by-zero)
  if (cfg.water_dry != cfg.water_wet) {
    long waterPct = map(telemetry.water_raw, cfg.water_dry, cfg.water_wet, 0, 100);
    telemetry.water_level = constrain(static_cast<int>(waterPct), 0, 100);
  }

  // Pemetaan Intensitas Cahaya LDR OTA (guard division-by-zero)
  if (cfg.ldr_dark != cfg.ldr_bright) {
    long ldrPct = map(telemetry.ldr_raw, cfg.ldr_dark, cfg.ldr_bright, 0, 100);
    telemetry.ldr_pct = constrain(static_cast<int>(ldrPct), 0, 100);
  }
}

// ============================================================================
// NTP CLOCK & PHOTOPERIOD WINDOW (NON-BLOCKING)
// ============================================================================
void updateNtpClock() {
  if (!ntpConfigured) return;
  struct tm timeinfo;
  // Timeout 0ms = 100% non-blocking!
  if (getLocalTime(&timeinfo, 0)) {
    ntpSynced   = true;
    currentHour = timeinfo.tm_hour;
    currentMin  = timeinfo.tm_min;
  }
}

bool isHourInWindow(int h, int startH, int endH) {
  if (h < 0) return true; // Jika NTP belum sinkron, izinkan bekerja normal
  if (startH == endH) return true;
  if (startH < endH) {
    return (h >= startH && h < endH);
  }
  // Wrap-around tengah malam (misal 20 -> 06)
  return (h >= startH || h < endH);
}

// ============================================================================
// CLOSED-LOOP HYSTERESIS & SAFETY INTERLOCK
// ============================================================================
void evaluateControlAndSafety() {
  // 1. Evaluasi Proteksi Kritis Tandon Air dengan Histeresis 3% anti-osilasi
  float wl = static_cast<float>(telemetry.water_level);
  bool isCritical = state.water_critical
      ? (wl < (cfg.water_min + 3.0f))
      : (wl <= cfg.water_min);
  state.water_critical = isCritical;

  if (!isCritical) {
    state.buzzer_muted = false;
    state.buzzer = false;
  } else {
    if (cfg.pump_lock) {
      state.pump = false;
      pumpTimerActive = false;
      lastPumpTimerRem = 0;
    }
    state.buzzer = !state.buzzer_muted;
  }

  // 2. Kontrol Histeresis Otomatis (Hanya dieksekusi saat Mode AUTO)
  if (state.auto_mode) {
    bool pumpLocked = (state.water_critical && cfg.pump_lock);

    // Pompa Air (GPIO 23)
    if (!pumpLocked) {
      if (telemetry.soil_moist < cfg.pump_on) {
        state.pump = true;
      } else if (telemetry.soil_moist > cfg.pump_off) {
        state.pump = false;
      }
    }

    // Exhaust Fan (GPIO 26) - hanya evaluasi jika DHT sehat
    if (telemetry.dht_ok) {
      if (telemetry.air_temp > cfg.fan_on) {
        state.fan = true;
      } else if (telemetry.air_temp < cfg.fan_off) {
        state.fan = false;
      }

      // Mist Maker (GPIO 19)
      if (telemetry.air_hum < cfg.mist_on) {
        state.mist = true;
      } else if (telemetry.air_hum > cfg.mist_off) {
        state.mist = false;
      }

      // Atap Otomatis Servo SG90 (GPIO 18)
      if (telemetry.air_temp > cfg.roof_on) {
        state.roof = true;
      } else if (telemetry.air_temp < cfg.roof_off) {
        state.roof = false;
      }
    }

    // LED Grow Light (GPIO 27) dengan opsi Photoperiod NTP
    bool lightAllowed = !cfg.sched_en || !ntpSynced || isHourInWindow(currentHour, cfg.light_h_on, cfg.light_h_off);
    if (!lightAllowed) {
      state.grow_light = false;
    } else if (telemetry.ldr_pct < cfg.light_on) {
      state.grow_light = true;
    } else if (telemetry.ldr_pct > cfg.light_off) {
      state.grow_light = false;
    }
  }
}

// ============================================================================
// HARDWARE OUTPUT DRIVER WITH RELAY STAGGERING (ANTI-BROWNOUT)
// ============================================================================
void driveRelayStaggered(uint8_t pin, bool desired, bool &hwCurrent, bool forceImmediateOff) {
  unsigned long now = millis();
  if (!desired) {
    // Mematikan relay selalu INSTAN (0 ms) demi keamanan & Emergency Stop
    if (hwCurrent || forceImmediateOff) {
      digitalWrite(pin, RELAY_INACTIVE_STATE);
      hwCurrent = false;
    }
    return;
  }
  if (!hwCurrent && (!anyRelayActivated || (now - lastRelayOnMs >= RELAY_STAGGER_MS))) {
    digitalWrite(pin, RELAY_ACTIVE_STATE);
    hwCurrent = true;
    anyRelayActivated = true;
    lastRelayOnMs = now;
  }
}

void applyHardwareOutputs(bool immediateOffOnly) {
  driveRelayStaggered(PIN_RELAY_PUMP,  state.pump,       hwPump,  immediateOffOnly);
  driveRelayStaggered(PIN_RELAY_FAN,   state.fan,        hwFan,   immediateOffOnly);
  driveRelayStaggered(PIN_RELAY_LIGHT, state.grow_light, hwLight, immediateOffOnly);
  driveRelayStaggered(PIN_RELAY_MIST,  state.mist,       hwMist,  immediateOffOnly);

  // Jangan timpa posisi servo jika pengguna sedang menguji sudut kalibrasi (hold 4 detik)
  if (!immediateOffOnly && servoTestUntil != 0 && (long)(millis() - servoTestUntil) < 0) {
    return;
  }
  servoTestUntil = 0;

  int targetAngle = constrain(state.roof ? cfg.servo_open : cfg.servo_close, 0, 180);
  if (lastAppliedServoAngle != targetAngle) {
    roofServo.write(targetAngle);
    lastAppliedServoAngle = targetAngle;
  }
}

// ============================================================================
// LCD 16x2 DISPLAY MANAGER (FLICKER-FREE)
// ============================================================================
void printLcdRowPadded(uint8_t row, const char* text) {
  if (!lcdAvailable || lcd == nullptr) return;
  char buf[17];
  size_t len = strlen(text);
  for (uint8_t i = 0; i < 16; i++) {
    buf[i] = (i < len) ? text[i] : ' ';
  }
  buf[16] = '\0';
  lcd->setCursor(0, row);
  lcd->print(buf);
}

void updateLcdDisplay() {
  if (!lcdAvailable || lcd == nullptr) return;

  char line0[17];
  char line1[17];

  if (portalActive && currentLcdPage == 2) {
    snprintf(line0, sizeof(line0), "WIFI SETUP AP:  ");
    snprintf(line1, sizeof(line1), "IP: 192.168.4.1 ");
  } else if (state.water_critical && currentLcdPage == 2) {
    snprintf(line0, sizeof(line0), "!TANDON KRITIS! ");
    snprintf(line1, sizeof(line1), "Level Air:%3d%%  ", telemetry.water_level);
  } else if (currentLcdPage == 0) {
    snprintf(line0, sizeof(line0), "%-16.16s", cfg.lcd_l1);
    snprintf(line1, sizeof(line1), "%-16.16s", cfg.lcd_l2);
  } else if (currentLcdPage == 1) {
    snprintf(line0, sizeof(line0), "Udara:%4.1fC %2d%%", telemetry.air_temp, telemetry.air_hum);
    snprintf(line1, sizeof(line1), "Tanah:%4.1fC %-4s", telemetry.soil_temp, state.auto_mode ? "AUTO" : "MANU");
  } else {
    snprintf(line0, sizeof(line0), "SM:%2d%% Air:%3d%%", telemetry.soil_moist, telemetry.water_level);
    snprintf(line1, sizeof(line1), "LDR:%2d%% Atp:%-3s", telemetry.ldr_pct, state.roof ? "BUK" : "TTP");
  }

  printLcdRowPadded(0, line0);
  printLcdRowPadded(1, line1);
}

// ============================================================================
// MQTT & NETWORK MANAGEMENT (ZERO-RESET ON RECONNECT)
// ============================================================================
void maintainNetworkConnection() {
  unsigned long now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    if (wifiLostSince == 0) wifiLostSince = now;
    // Aktifkan Portal Wi-Fi Setup otomatis jika gagal konek > 30 detik
    if (!portalActive && (now - wifiLostSince >= WIFI_FAIL_PORTAL_MS)) {
      startSetupPortal();
    } else if (portalActive && WiFi.softAPgetStationNum() == 0 && (now - lastWifiRetryMs >= WIFI_FAIL_PORTAL_MS)) {
      // Tidak ada HP terhubung ke AP: coba konek ulang ke router utama secara berkala
      lastWifiRetryMs = now;
      WiFi.begin(netCfg.wifi_ssid, netCfg.wifi_pass);
    }
    return;
  }

  // Wi-Fi terhubung!
  wifiLostSince = 0;
  if (portalActive) {
    stopSetupPortal();
  }
  if (!ntpConfigured) {
    configTime(NTP_GMT_OFFSET_SEC, NTP_DAYLIGHT_OFFSET_SEC, NTP_SERVER_1, NTP_SERVER_2);
    ntpConfigured = true;
    Serial.println(F("[NTP] Sinkronisasi jam WIB (UTC+7) dimulai..."));
  }

  if (!mqttClient.connected()) {
    if (now - lastReconnectMs >= RECONNECT_INTERVAL_MS) {
      lastReconnectMs = now;
      esp_task_wdt_reset();

      String clientId = "esp32-" GREENHOUSE_ID "-" + String(static_cast<uint32_t>(ESP.getEfuseMac() & 0xFFFFFF), HEX);
      Serial.printf("[MQTT] Menghubungkan ke %s:%d sebagai %s...\n", netCfg.mqtt_host, MQTT_BROKER_PORT, clientId.c_str());

      bool connected = mqttClient.connect(
        clientId.c_str(),
        netCfg.mqtt_user,
        netCfg.mqtt_pass,
        TOPIC_STATUS,
        1,
        true,
        "offline"
      );

      esp_task_wdt_reset();

      if (connected) {
        Serial.println(F("[MQTT] Terhubung ke EMQX Cloud Serverless (TLS 8883)!"));
        mqttClient.publish(TOPIC_STATUS, "online", true);
        mqttClient.subscribe(TOPIC_COMMAND, 1);
        mqttClient.subscribe(TOPIC_CONFIG_SET, 1);

        // Sinkronisasi ulang state & config TANPA mereset mode atau aktuator aktif
        publishConfigState();
        publishState();
        publishTelemetry();
      } else {
        Serial.printf("[MQTT] Gagal konek, rc=%d. Coba lagi 4 detik...\n", mqttClient.state());
      }
    }
  }
}

void publishTelemetry() {
  if (!mqttClient.connected()) return;

  #if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument doc;
  #else
    StaticJsonDocument<512> doc;
  #endif

  doc["air_temp"]    = round1Dec(telemetry.air_temp);
  doc["air_hum"]     = telemetry.air_hum;
  doc["soil_temp"]   = round1Dec(telemetry.soil_temp);
  doc["soil_moist"]  = telemetry.soil_moist;
  doc["water_level"] = telemetry.water_level;
  doc["ldr_pct"]     = telemetry.ldr_pct;
  doc["soil_raw"]    = telemetry.soil_raw;
  doc["water_raw"]   = telemetry.water_raw;
  doc["ldr_raw"]     = telemetry.ldr_raw;
  doc["dht_ok"]      = telemetry.dht_ok  ? 1 : 0;
  doc["ds18_ok"]     = telemetry.ds18_ok ? 1 : 0;
  doc["rssi"]        = WiFi.RSSI();
  doc["uptime_s"]    = static_cast<unsigned long>(millis() / 1000UL);
  doc["ntp_ok"]      = ntpSynced ? 1 : 0;
  doc["hour"]        = currentHour;
  doc["min"]         = currentMin;
  doc["pump_s"]      = runtimeStats.pump_s;
  doc["fan_s"]       = runtimeStats.fan_s;
  doc["light_s"]     = runtimeStats.light_s;
  doc["mist_s"]      = runtimeStats.mist_s;

  char payload[512];
  serializeJson(doc, payload, sizeof(payload));
  mqttClient.publish(TOPIC_TELEMETRY, payload, false);
}

void publishState() {
  if (!mqttClient.connected()) return;

  #if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument doc;
  #else
    StaticJsonDocument<512> doc;
  #endif

  doc["mode"]           = state.auto_mode      ? "AUTO" : "MANUAL";
  doc["pump"]           = state.pump           ? 1 : 0;
  doc["fan"]            = state.fan            ? 1 : 0;
  doc["grow_light"]     = state.grow_light     ? 1 : 0;
  doc["mist"]           = state.mist           ? 1 : 0;
  doc["roof"]           = state.roof           ? 1 : 0;
  doc["buzzer"]         = state.buzzer         ? 1 : 0;
  doc["water_critical"] = state.water_critical ? 1 : 0;
  doc["pump_timer_rem"] = pumpTimerActive ? lastPumpTimerRem : 0;
  if (lastAckId > 0) {
    doc["ack_id"] = lastAckId;
  }

  char payload[512];
  serializeJson(doc, payload, sizeof(payload));
  if (mqttClient.publish(TOPIC_STATE, payload, true)) {
    lastPublishedState = state;
    forceStatePublish = false;
    lastAckId = 0;
  }
}

void publishConfigState() {
  if (!mqttClient.connected()) return;

  #if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument doc;
  #else
    StaticJsonDocument<768> doc;
  #endif

  doc["lcd_l1"]      = cfg.lcd_l1;
  doc["lcd_l2"]      = cfg.lcd_l2;
  doc["pump_on"]     = round1Dec(cfg.pump_on);
  doc["pump_off"]    = round1Dec(cfg.pump_off);
  doc["fan_on"]      = round1Dec(cfg.fan_on);
  doc["fan_off"]     = round1Dec(cfg.fan_off);
  doc["mist_on"]     = round1Dec(cfg.mist_on);
  doc["mist_off"]    = round1Dec(cfg.mist_off);
  doc["roof_on"]     = round1Dec(cfg.roof_on);
  doc["roof_off"]    = round1Dec(cfg.roof_off);
  doc["light_on"]    = round1Dec(cfg.light_on);
  doc["light_off"]   = round1Dec(cfg.light_off);
  doc["water_min"]   = round1Dec(cfg.water_min);
  doc["pump_lock"]   = cfg.pump_lock ? 1 : 0;
  doc["soil_dry"]    = cfg.soil_dry;
  doc["soil_wet"]    = cfg.soil_wet;
  doc["water_dry"]   = cfg.water_dry;
  doc["water_wet"]   = cfg.water_wet;
  doc["ldr_dark"]    = cfg.ldr_dark;
  doc["ldr_bright"]  = cfg.ldr_bright;
  doc["servo_close"] = cfg.servo_close;
  doc["servo_open"]  = cfg.servo_open;
  doc["sched_en"]    = cfg.sched_en ? 1 : 0;
  doc["light_h_on"]  = cfg.light_h_on;
  doc["light_h_off"] = cfg.light_h_off;

  char payload[768];
  serializeJson(doc, payload, sizeof(payload));
  mqttClient.publish(TOPIC_CONFIG_STATE, payload, true);
}

// ============================================================================
// INCOMING MQTT COMMAND & OTA CONFIG HANDLER
// ============================================================================
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  #if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument doc;
  #else
    StaticJsonDocument<1024> doc;
  #endif

  DeserializationError err = deserializeJson(doc, payload, length);
  if (err) {
    Serial.printf("[MQTT] JSON Parse Gagal pada %s: %s\n", topic, err.c_str());
    return;
  }

  // ---------------- A. HANDLER PERINTAH KONTROL (COMMAND) -------------------
  if (strcmp(topic, TOPIC_COMMAND) == 0) {
    if (!doc["cmd_id"].isNull()) {
      lastAckId = doc["cmd_id"].as<long long>();
    }

    // 1. Aksi khusus (sync, emergency_stop, mute_buzzer, reset_wifi)
    if (!doc["action"].isNull()) {
      const char* action = doc["action"];
      if (action && strcmp(action, "sync") == 0) {
        publishConfigState();
        publishState();
        publishTelemetry();
        return;
      }
      if (action && strcmp(action, "emergency_stop") == 0) {
        state.auto_mode  = false;
        state.pump       = false;
        state.fan        = false;
        state.grow_light = false;
        state.mist       = false;
        state.roof       = false;
        pumpTimerActive  = false;
        lastPumpTimerRem = 0;
        applyHardwareOutputs(true); // Matikan semua relay secara instan (0 ms)
        updateLcdDisplay();
        publishState();
        Serial.println(F("[SAFETY] EMERGENCY STOP -> Mode MANUAL & Seluruh Aktuator OFF!"));
        return;
      }
      if (action && strcmp(action, "mute_buzzer") == 0) {
        state.buzzer_muted = true;
        state.buzzer = false;
      }
      if (action && strcmp(action, "test_servo") == 0 && !doc["angle"].isNull()) {
        int testAngle = constrain(doc["angle"].as<int>(), 0, 180);
        roofServo.write(testAngle);
        lastAppliedServoAngle = testAngle;
        servoTestUntil = millis() + 4000UL;
        Serial.printf("[SERVO] Uji kalibrasi sudut: %d derajat (tahan 4 detik)\n", testAngle);
        publishState();
        return;
      }
      if (action && strcmp(action, "reset_wifi") == 0) {
        prefs.begin("gh_net", false);
        prefs.clear();
        prefs.end();
        Serial.println(F("[NET] Kredensial Wi-Fi portal dihapus atas perintah MQTT."));
      }
    }

    // 2. Perintah Mute Buzzer langsung
    if (!doc["mute_buzzer"].isNull()) {
      bool muteReq = parseBoolVariant(doc["mute_buzzer"]);
      state.buzzer_muted = muteReq;
      if (muteReq) state.buzzer = false;
    }

    // 3. Pergantian Mode Operasi (AUTO / MANUAL)
    if (!doc["mode"].isNull()) {
      const char* modeStr = doc["mode"];
      if (modeStr) {
        if (strcmp(modeStr, "AUTO") == 0) {
          state.auto_mode = true;
          pumpTimerActive = false;
          lastPumpTimerRem = 0;
        } else if (strcmp(modeStr, "MANUAL") == 0) {
          state.auto_mode = false;
        }
      }
    }

    // 4. Kontrol Aktuator Manual (termasuk dukungan durasi timer pompa `duration_s`)
    if (!state.auto_mode) {
      bool pumpLocked = (state.water_critical && cfg.pump_lock);
      if (!doc["actuator"].isNull() && !doc["value"].isNull()) {
        const char* act = doc["actuator"];
        bool val = parseBoolVariant(doc["value"]);
        if (act) {
          if (strcmp(act, "pump") == 0) {
            state.pump = pumpLocked ? false : val;
            if (state.pump && !doc["duration_s"].isNull()) {
              int durSec = constrain(doc["duration_s"].as<int>(), 3, 600);
              pumpTimerActive  = true;
              pumpTimerEnd     = millis() + (static_cast<unsigned long>(durSec) * 1000UL);
              lastPumpTimerRem = static_cast<uint16_t>(durSec);
            } else {
              pumpTimerActive  = false;
              lastPumpTimerRem = 0;
            }
          }
          else if (strcmp(act, "fan") == 0)        state.fan        = val;
          else if (strcmp(act, "grow_light") == 0) state.grow_light = val;
          else if (strcmp(act, "mist") == 0)       state.mist       = val;
          else if (strcmp(act, "roof") == 0)       state.roof       = val;
        }
      }

      if (!doc["pump"].isNull()) {
        state.pump = pumpLocked ? false : parseBoolVariant(doc["pump"]);
        if (!state.pump) { pumpTimerActive = false; lastPumpTimerRem = 0; }
      }
      if (!doc["fan"].isNull())        state.fan        = parseBoolVariant(doc["fan"]);
      if (!doc["grow_light"].isNull()) state.grow_light = parseBoolVariant(doc["grow_light"]);
      if (!doc["mist"].isNull())       state.mist       = parseBoolVariant(doc["mist"]);
      if (!doc["roof"].isNull())       state.roof       = parseBoolVariant(doc["roof"]);
    }

    evaluateControlAndSafety();
    applyHardwareOutputs();
    updateLcdDisplay();
    publishState(); // Umpan balik Closed-Loop + RTT ack_id
  }

  // ---------------- B. HANDLER KALIBRASI OTA NVS (CONFIG/SET) ---------------
  else if (strcmp(topic, TOPIC_CONFIG_SET) == 0) {
    if (!doc["lcd_l1"].isNull()) {
      const char* s1 = doc["lcd_l1"];
      if (s1) { strncpy(cfg.lcd_l1, s1, 16); cfg.lcd_l1[16] = '\0'; }
    }
    if (!doc["lcd_l2"].isNull()) {
      const char* s2 = doc["lcd_l2"];
      if (s2) { strncpy(cfg.lcd_l2, s2, 16); cfg.lcd_l2[16] = '\0'; }
    }

    if (!doc["pump_on"].isNull())     cfg.pump_on     = constrain(doc["pump_on"].as<float>(),   0.0f, 100.0f);
    if (!doc["pump_off"].isNull())    cfg.pump_off    = constrain(doc["pump_off"].as<float>(),  0.0f, 100.0f);
    if (!doc["fan_on"].isNull())      cfg.fan_on      = constrain(doc["fan_on"].as<float>(),    10.0f, 60.0f);
    if (!doc["fan_off"].isNull())     cfg.fan_off     = constrain(doc["fan_off"].as<float>(),   10.0f, 60.0f);
    if (!doc["mist_on"].isNull())     cfg.mist_on     = constrain(doc["mist_on"].as<float>(),   10.0f, 99.0f);
    if (!doc["mist_off"].isNull())    cfg.mist_off    = constrain(doc["mist_off"].as<float>(),  10.0f, 100.0f);
    if (!doc["roof_on"].isNull())     cfg.roof_on     = constrain(doc["roof_on"].as<float>(),   10.0f, 60.0f);
    if (!doc["roof_off"].isNull())    cfg.roof_off    = constrain(doc["roof_off"].as<float>(),  10.0f, 60.0f);
    if (!doc["light_on"].isNull())    cfg.light_on    = constrain(doc["light_on"].as<float>(),  0.0f, 100.0f);
    if (!doc["light_off"].isNull())   cfg.light_off   = constrain(doc["light_off"].as<float>(), 0.0f, 100.0f);
    if (!doc["water_min"].isNull())   cfg.water_min   = constrain(doc["water_min"].as<float>(), 5.0f, 80.0f);
    if (!doc["pump_lock"].isNull())   cfg.pump_lock   = parseBoolVariant(doc["pump_lock"]);
    if (!doc["soil_dry"].isNull())    cfg.soil_dry    = constrain(doc["soil_dry"].as<int>(),    0, 4095);
    if (!doc["soil_wet"].isNull())    cfg.soil_wet    = constrain(doc["soil_wet"].as<int>(),    0, 4095);
    if (!doc["water_dry"].isNull())   cfg.water_dry   = constrain(doc["water_dry"].as<int>(),   0, 4095);
    if (!doc["water_wet"].isNull())   cfg.water_wet   = constrain(doc["water_wet"].as<int>(),   0, 4095);
    if (!doc["ldr_dark"].isNull())    cfg.ldr_dark    = constrain(doc["ldr_dark"].as<int>(),    0, 4095);
    if (!doc["ldr_bright"].isNull())  cfg.ldr_bright  = constrain(doc["ldr_bright"].as<int>(),  0, 4095);
    if (!doc["servo_close"].isNull()) cfg.servo_close = constrain(doc["servo_close"].as<int>(), 0, 180);
    if (!doc["servo_open"].isNull())  cfg.servo_open  = constrain(doc["servo_open"].as<int>(),  0, 180);
    if (!doc["sched_en"].isNull())    cfg.sched_en    = parseBoolVariant(doc["sched_en"]);
    if (!doc["light_h_on"].isNull())  cfg.light_h_on  = constrain(doc["light_h_on"].as<int>(),  0, 23);
    if (!doc["light_h_off"].isNull()) cfg.light_h_off = constrain(doc["light_h_off"].as<int>(), 0, 23);

    servoTestUntil = 0; // Langsung terapkan sudut kalibrasi baru
    saveConfigToNVS();
    sampleSensors();
    evaluateControlAndSafety();
    applyHardwareOutputs();

    currentLcdPage = 0;
    lastLcdRotateMs = millis();
    updateLcdDisplay();

    publishConfigState();
    publishState();
  }
}

float round1Dec(float val) {
  return roundf(val * 10.0f) / 10.0f;
}

void safeCopyStr(char* dst, size_t dstSize, const char* src) {
  if (dstSize == 0) return;
  snprintf(dst, dstSize, "%s", src ? src : "");
}

String htmlEscapeAttr(const char* src) {
  String out;
  if (!src) return out;
  for (const char* p = src; *p; p++) {
    switch (*p) {
      case '&':  out += F("&amp;");  break;
      case '\'': out += F("&#39;");  break;
      case '"':  out += F("&quot;"); break;
      case '<':  out += F("&lt;");   break;
      case '>':  out += F("&gt;");   break;
      default:   out += *p;          break;
    }
  }
  return out;
}

bool parseBoolVariant(JsonVariantConst v) {
  if (v.is<bool>()) return v.as<bool>();
  if (v.is<int>() || v.is<long>() || v.is<float>()) return v.as<int>() != 0;
  if (v.is<const char*>()) {
    const char* s = v.as<const char*>();
    if (!s) return false;
    return (strcmp(s, "1") == 0 || strcmp(s, "true") == 0 || strcmp(s, "TRUE") == 0 ||
            strcmp(s, "on") == 0 || strcmp(s, "ON") == 0);
  }
  return false;
}
