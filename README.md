# Industrial-Grade Smart Greenhouse IoT & Interactive SCADA Web Dashboard (v3.0)

Sistem **Smart Greenhouse IoT v3.0** berstandar industri untuk Tugas Akhir / Skripsi bidang **Mekatronika & IoT**. Menggunakan protokol **MQTT ISO/IEC 20922** terenkripsi *end-to-end* (**TLS 8883** pada ESP32 & **WSS 8084** pada Web Dashboard) melalui **EMQX Cloud Serverless**, dilengkapi kalibrasi OTA berbasis **NVS (`Preferences`)**, kontrol histeresis *closed-loop*, **Hardware Watchdog**, **Relay Staggering**, **Portal Wi-Fi Setup tanpa reflash**, jadwal fotoperiode **NTP WIB**, serta antarmuka **PWA SCADA** dengan **Live Digital Twin SVG** & **VPD Meter**.

---

## Struktur Direktori Proyek

```text
d:\GreenHouse\
├── platformio.ini                         # Konfigurasi PlatformIO (ESP32 DevKit V1 + Library)
├── firmware\
│   └── smart_greenhouse\
│       ├── config.h                       # Konfigurasi Wi-Fi, EMQX TLS, Pinout, & Default NVS
│       └── smart_greenhouse.ino           # Firmware utama v3.0 non-blocking (PlatformIO & Arduino IDE)
├── dashboard\
│   ├── index.html                         # SPA SCADA Dashboard v3.0 + Live Digital Twin + Simulator
│   ├── manifest.json                      # PWA Web App Manifest (Mode Aplikasi HP Standalone)
│   └── icon.svg                           # Ikon Vektor Aplikasi PWA (Android / iOS / Desktop)
└── README.md                              # Dokumentasi perangkat keras, protokol, & instalasi
```

---

## Spesifikasi Pinout Perangkat Keras (ESP32 DevKit V1 30-Pin)

> **Catatan Penting Perangkat Keras:**
> - **GPIO 14 & GPIO 25 TIDAK DIGUNAKAN** (pin rusak). Aktuator **Mist Maker (Relay IN4)** berada di **GPIO 19** dan **Pompa Air (Relay IN1)** dipindahkan ke **GPIO 23**.
> - Seluruh sensor analog menggunakan jalur **ADC1** (`GPIO 32, 34, 35`) sehingga bebas dari konflik *driver* Wi-Fi ESP32.
> - Tidak menggunakan *strapping pins* (`GPIO 0, 2, 12, 15`) demi mencegah gagal *booting*.
> - Pastikan **GND catu daya eksternal (5V/12V)** terhubung bersama (*Common Ground*) dengan **GND ESP32** untuk jalur kontrol PWM Servo & Buzzer.

| Kategori | Komponen | Pin ESP32 | Antarmuka / Catatan Teknis |
| :--- | :--- | :---: | :--- |
| **Sensor 1** | DHT11 (Suhu & RH Udara) | **GPIO 4** | Digital 1-Wire |
| **Sensor 2** | DS18B20 Waterproof (Suhu Tanah) | **GPIO 13** | Dallas OneWire + Pull-up `4.7 kΩ` ke `3.3V` |
| **Sensor 3** | Soil Moisture HW-103 | **GPIO 34** | `ADC1_CH6` (Input Only, 12-Bit `0–4095`) |
| **Sensor 4** | Water Level Sensor (Red PCB) | **GPIO 35** | `ADC1_CH7` (Input Only, 12-Bit `0–4095`) |
| **Sensor 5** | LDR Photocell | **GPIO 32** | `ADC1_CH4` (12-Bit `0–4095`) |
| **Aktuator 1** | Pompa Air DC 5V (Relay IN1) | **GPIO 23** | Digital Output (*Active-HIGH*: `HIGH` = ON) |
| **Aktuator 2** | Exhaust Fan 12V (Relay IN2) | **GPIO 26** | Digital Output (*Active-HIGH*: `HIGH` = ON) |
| **Aktuator 3** | LED Grow Light 12V (Relay IN3) | **GPIO 27** | Digital Output (*Active-HIGH*: `HIGH` = ON) |
| **Aktuator 4** | Mist Maker 5V (Relay IN4) | **GPIO 19** | Digital Output (*Active-HIGH*: `HIGH` = ON) |
| **Aktuator 5** | Micro Servo SG90 (Atap Otomatis) | **GPIO 18** | Hardware PWM (`0°` Tutup, `90°` Buka) |
| **Display** | LCD 16×2 I2C (PCF8574 `0x27`/`0x3F`) | **GPIO 21 / 22** | `SDA = GPIO 21`, `SCL = GPIO 22` |
| **Alarm** | Active Buzzer 5V | **GPIO 33** | Digital Output (Aktif saat Tandon `≤ water_min`) |

---

## Arsitektur Topik MQTT (EMQX Cloud Serverless)

| Topik MQTT | Arah | QoS | Retain | Fungsi |
| :--- | :---: | :---: | :---: | :--- |
| `greenhouse/gh01/telemetry` | ESP32 → Web | 0 | No | Akuisisi 5 sensor, ADC raw (Soil/Water/LDR), *sensor fault*, RSSI, uptime, jam NTP WIB, & *runtime* aktuator setiap `2.5 detik` |
| `greenhouse/gh01/state` | ESP32 → Web | 1 | **Yes** | Umpan balik *closed-loop* status aktuator, mode (`MANUAL` saat boot), timer pompa, & RTT `ack_id` |
| `greenhouse/gh01/config/state` | ESP32 → Web | 1 | **Yes** | Sinkronisasi nilai histeresis, kalibrasi ADC lengkap, `pump_lock`, jadwal NTP, & teks LCD dari Flash NVS |
| `greenhouse/gh01/command` | Web → ESP32 | 1 | No | Perintah ganti mode (`AUTO`/`MANUAL`), sakelar aktuator, timer siram (`duration_s`), `emergency_stop`, & `mute_buzzer` |
| `greenhouse/gh01/config/set` | Web → ESP32 | 1 | No | Simpan seluruh parameter kalibrasi, jadwal lampu, & teks LCD secara OTA ke NVS |
| `greenhouse/gh01/status` | ESP32 → Broker | 1 | **Yes** | *Last Will and Testament* (LWT, KeepAlive 10s): `online` / `offline` |

---

## Fitur Keandalan & Proteksi v3.0
- **Safe Boot & Zero-Reset Reconnect:** Saat pertama kali menyala, ESP32 selalu mulai di mode **MANUAL** dengan seluruh 5 aktuator **OFF** (Atap `0°`). Saat Wi-Fi/MQTT putus lalu tersambung kembali, mode dan status aktuator **tidak pernah di-reset**.
- **Hardware Watchdog (20s) & I2C Timeout (50ms):** Melindungi ESP32 dari *hang* akibat kabel LCD longgar atau gangguan jaringan.
- **Relay Staggering (250ms):** Menyalakan relay secara bertahap untuk mencegah lonjakan arus (*brownout*), sementara mematikan relay (*Emergency Stop*) berjalan instan `0ms`.
- **Wi-Fi Captive Setup Portal:** Jika Wi-Fi gagal tersambung `> 30 detik`, ESP32 otomatis memancarkan AP **`SmartGreenhouse-Setup`** (password: `greenhouse123`, IP: `192.168.4.1`) agar SSID/broker dapat diganti lewat HP tanpa *reflash*. Ketik `resetwifi` di Serial Monitor untuk kembali ke default `config.h`.
- **Toggleable Pump Lock (`pump_lock`):** Default **Nonaktif** (`false`) — pengguna bebas memilih lewat halaman **Kalibrasi & LCD** apakah pompa dikunci saat tandon kritis atau tetap diizinkan menyala.

---

## Panduan Instalasi & Menjalankan Sistem

### 1. Persiapan Broker EMQX Cloud Serverless
1. Buat *deployment* gratis di **EMQX Cloud Serverless**.
2. Buka menu **Access Control → Authentication**, tambahkan kredensial pengguna (misal `gh01_device` untuk ESP32 dan `gh01_web` untuk Web Dashboard).
3. Catat alamat **Address/Host** deployment Anda (contoh: `xxxx.ala.asia-southeast1.emqxsl.com`).
   - Port TLS ESP32: `8883`
   - Port WSS Web Dashboard: `8084` dengan path `/mqtt`

### 2. Upload Firmware ke ESP32
1. Buka `firmware/smart_greenhouse/config.h` lalu sesuaikan:
   - `WIFI_SSID` & `WIFI_PASSWORD`
   - `MQTT_BROKER_HOST`, `MQTT_USERNAME`, & `MQTT_PASSWORD`
2. **Opsi A — PlatformIO (Direkomendasikan):**
   - Buka folder `d:\GreenHouse` di VS Code dengan ekstensi PlatformIO.
   - Seluruh *library* dan *flag* `MQTT_MAX_PACKET_SIZE=1536` akan terpasang otomatis dari `platformio.ini`.
   - Jalankan `pio run -t upload` lalu pantau Serial Monitor (`115200 baud`).
3. **Opsi B — Arduino IDE:**
   - Buka `firmware/smart_greenhouse/smart_greenhouse.ino` di Arduino IDE 2.x (kompatibel ESP32 Core 2.x & 3.x).
   - Pilih board **DOIT ESP32 DEVKIT V1**.
   - Instal *library* berikut melalui Library Manager:
     - `PubSubClient` (Nick O'Leary)
     - `ArduinoJson` (Benoit Blanchon v6 atau v7)
     - `DHT sensor library` + `Adafruit Unified Sensor` (Adafruit)
     - `OneWire` (Paul Stoffregen) & `DallasTemperature` (Miles Burton)
     - `ESP32Servo` (Kevin Harrington / John K. Bennett)
     - `LiquidCrystal I2C` (Marco Schwartz / Frank de Brabander)

### 3. Menjalankan Web Dashboard SCADA & Mode Aplikasi HP (PWA)
1. Buka `dashboard/index.html` melalui browser modern (Chrome, Edge, Safari) atau *host* statis (GitHub Pages / Netlify / Vercel / Live Server).
2. Untuk menginstal sebagai **Aplikasi Layar Penuh di HP (PWA)**: buka URL HTTPS dashboard di Chrome Android (**Tambahkan ke Layar Utama / Install App**) atau Safari iOS (**Share → Add to Home Screen**).
3. Klik tombol **Broker MQTT** di navbar, masukkan kredensial EMQX Cloud, centang **Auto-Connect saat Dashboard Dibuka**, lalu klik **Hubungkan**.
