#pragma once

// ============================================================================
// SMART GREENHOUSE INDUSTRIAL IoT - HARDWARE & NETWORK CONFIGURATION
// Target MCU : ESP32 DevKit V1 (30-Pin)
// Broker     : EMQX Cloud Serverless (MQTTS Port 8883)
// ============================================================================

// ---------------------------- 1. WI-FI CREDENTIALS --------------------------
// Kredensial default (bisa juga diubah tanpa reflash lewat Portal Wi-Fi Setup)
#define WIFI_SSID               "GANTI_NAMA_WIFI"
#define WIFI_PASSWORD           "GANTI_PASSWORD_WIFI"

// Portal Setup Wi-Fi Otomatis jika Wi-Fi utama gagal > 30 detik
#define SETUP_AP_SSID           "SmartGreenhouse-Setup"
#define SETUP_AP_PASS           "greenhouse123"
#define WIFI_FAIL_PORTAL_MS     30000UL

// ------------------------ 2. EMQX CLOUD SERVERLESS --------------------------
// Contoh host EMQX Serverless: "xxxx.ala.asia-southeast1.emqxsl.com"
#define MQTT_BROKER_HOST        "xxxx.ala.asia-southeast1.emqxsl.com"
#define MQTT_BROKER_PORT        8883
#define MQTT_USERNAME           "gh01_device"
#define MQTT_PASSWORD           "StrongPassword123!"
#define GREENHOUSE_ID           "gh01"

// Set ke true untuk validasi sertifikat Root CA (DigiCert Global Root G2 - EMQX Cloud)
#define MQTT_VERIFY_TLS_CERT    true

// ----------------------------- 3. MQTT TOPICS -------------------------------
#define TOPIC_TELEMETRY         "greenhouse/" GREENHOUSE_ID "/telemetry"
#define TOPIC_STATE             "greenhouse/" GREENHOUSE_ID "/state"
#define TOPIC_CONFIG_STATE      "greenhouse/" GREENHOUSE_ID "/config/state"
#define TOPIC_COMMAND           "greenhouse/" GREENHOUSE_ID "/command"
#define TOPIC_CONFIG_SET        "greenhouse/" GREENHOUSE_ID "/config/set"
#define TOPIC_STATUS            "greenhouse/" GREENHOUSE_ID "/status"

// -------------------- 4. HARDWARE PINOUT (ESP32 30-PIN) ---------------------
// Sensor Digital
#define PIN_DHT                 4     // DHT11 (Suhu & Kelembapan Udara)
#define DHT_TYPE                DHT11
#define PIN_DS18B20             13    // DS18B20 Waterproof (Suhu Tanah, Pull-up 4.7k ke 3.3V)

// Sensor Analog (WAJIB ADC1 agar tidak bentrok dengan Wi-Fi ESP32)
#define PIN_LDR                 32    // ADC1_CH4 - LDR Photocell
#define PIN_SOIL_MOIST          34    // ADC1_CH6 - Soil Moisture HW-103 (Input Only)
#define PIN_WATER_LEVEL         35    // ADC1_CH7 - Water Level Sensor Red PCB (Input Only)

// Modul Relay 4-Channel (Active-HIGH: HIGH = ON, LOW = OFF)
#define PIN_RELAY_PUMP          23    // Relay IN1 - Pompa Air DC 5V
#define PIN_RELAY_FAN           26    // Relay IN2 - Exhaust Fan 12V
#define PIN_RELAY_LIGHT         27    // Relay IN3 - LED Grow Light 12V
#define PIN_RELAY_MIST          19    // Relay IN4 - Mist Maker 5V

#define RELAY_ACTIVE_STATE      HIGH
#define RELAY_INACTIVE_STATE    LOW

// Aktuator PWM & Output Indikator
#define PIN_SERVO_ROOF          18    // Micro Servo SG90 (0 deg = Tutup, 90 deg = Buka)
#define SERVO_ANGLE_CLOSED      0
#define SERVO_ANGLE_OPEN        90

#define PIN_I2C_SDA             21    // LCD 16x2 I2C SDA
#define PIN_I2C_SCL             22    // LCD 16x2 I2C SCL
#define LCD_I2C_ADDR_PRIMARY    0x27  // Alamat standar PCF8574
#define LCD_I2C_ADDR_FALLBACK   0x3F  // Alamat alternatif PCF8574A

#define PIN_BUZZER              33    // Active Buzzer 5V (Active-HIGH)

// --------------------- 5. SENSOR & STABILITY PARAMETERS ---------------------
#define TELEMETRY_INTERVAL_MS   2500UL  // Interval kirim telemetri (2.5 detik)
#define CONTROL_INTERVAL_MS     250UL   // Evaluasi kontrol & safety loop (250 ms)
#define LCD_ROTATE_INTERVAL_MS  3000UL  // Rotasi halaman LCD 16x2 (3 detik)
#define BUZZER_BEEP_INTERVAL_MS 500UL   // Pola beep alarm air kritis
#define RECONNECT_INTERVAL_MS   4000UL  // Interval percobaan reconnect non-blocking
#define RELAY_STAGGER_MS        250UL   // Jeda nyala antar relay (anti-brownout inrush)
#define I2C_TIMEOUT_MS          50      // Batas tunggu I2C agar LCD longgar tidak bikin hang
#define WDT_TIMEOUT_SEC         20      // Hardware Watchdog Timer (auto-reboot jika hang)
#define SENSOR_FAULT_LIMIT      3       // Jumlah gagal baca beruntun sebelum flag fault

#define ADC_SAMPLES             16      // Multisampling ADC untuk reduksi noise

// NTP Timezone (WIB = UTC+7)
#define NTP_GMT_OFFSET_SEC      (7 * 3600)
#define NTP_DAYLIGHT_OFFSET_SEC 0
#define NTP_SERVER_1            "pool.ntp.org"
#define NTP_SERVER_2            "time.google.com"

// ------------------- 6. DEFAULT NVS CONFIGURATION VALUES --------------------
#define DEFAULT_LCD_L1          "Greenhouse Pro"
#define DEFAULT_LCD_L2          "Unit 01 - Zona A"
#define DEFAULT_PUMP_ON         40.0f
#define DEFAULT_PUMP_OFF        65.0f
#define DEFAULT_FAN_ON          31.0f
#define DEFAULT_FAN_OFF         29.0f
#define DEFAULT_MIST_ON         60.0f
#define DEFAULT_MIST_OFF        75.0f
#define DEFAULT_ROOF_ON         32.0f
#define DEFAULT_ROOF_OFF        29.5f
#define DEFAULT_LIGHT_ON        35.0f
#define DEFAULT_LIGHT_OFF       55.0f
#define DEFAULT_WATER_MIN       20.0f
#define DEFAULT_PUMP_LOCK       false   // false = Bebas (tidak auto-lock), true = Kunci saat air kritis
#define DEFAULT_SOIL_DRY        3200
#define DEFAULT_SOIL_WET        1400
#define DEFAULT_WATER_DRY       0       // ADC saat tandon kosong (0%)
#define DEFAULT_WATER_WET       2600    // ADC saat tandon penuh (100%)
#define DEFAULT_LDR_DARK        3800    // ADC saat kondisi gelap (0%)
#define DEFAULT_LDR_BRIGHT      400     // ADC saat kondisi terang (100%)
#define DEFAULT_SERVO_CLOSE     SERVO_ANGLE_CLOSED  // Sudut servo atap tertutup (0-180 deg)
#define DEFAULT_SERVO_OPEN      SERVO_ANGLE_OPEN    // Sudut servo atap terbuka (0-180 deg)
#define DEFAULT_SCHED_EN        false   // Photoperiod Grow Light (aktifkan untuk batas jam kerja lampu)
#define DEFAULT_LIGHT_H_ON      6       // Jam mulai Grow Light diizinkan menyala (06:00 WIB)
#define DEFAULT_LIGHT_H_OFF     20      // Jam berhenti Grow Light (20:00 WIB -> fase gelap tanaman)

// DigiCert Global Root G2 (Root CA resmi untuk EMQX Cloud Serverless)
static const char EMQX_ROOT_CA[] PROGMEM = R"EOF(
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh
MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3
d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH
MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT
MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j
b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG
9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI
2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx
1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ
q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz
tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ
vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP
BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV
5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY
1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4
NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG
Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91
8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe
pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=
-----END CERTIFICATE-----
)EOF";
