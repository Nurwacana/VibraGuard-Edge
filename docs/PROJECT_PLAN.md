# Rancangan Project — VibraGuard-Edge

**Mata Kuliah:** Internet of Things (`ELT60226`) — S1 Teknik Elektro UNY  
**Topik:** Predictive Maintenance Motor / Mesin Berbasis Analisis Getaran (Edge FFT / RMS)  
**Target Nilai:** 86–100 (Memenuhi seluruh poin Borang Penilaian UAS)

---

## 1. Pemetaan Sistem terhadap Ketentuan Soal UAS

| Komponen Soal | Implementasi pada **VibraGuard-Edge** |
|---|---|
| **Sensing Layer (Input)** | Sensor Akselerometer **SparkFun LSM6DSO** (I2C/Qwiic: `SDA=GPIO21`, `SCL=GPIO22`) membaca getaran 3-axis berkecepatan tinggi pada motor **PG45** yang dipasangi rotor imbalance `cross_pg45_10cm`. |
| **Actuating Layer (Output)** | 1. **Relay / MOSFET Driver** (`GPIO26`) untuk kendali ON/OFF Motor PG45.<br>2. **Buzzer + LED Status** (`GPIO27` / `GPIO2`) sebagai indikator alarm getaran abnormal. |
| **Edge Computing (Soal 3b)** | ESP32 DevKit v1 menghitung **RMS getaran** dan **FFT (Peak Frequency)** secara lokal (256 sampel @ 1000 Hz). Jika **RMS > ambang bahaya**, ESP32 otomatis memutus motor & menyalakan alarm **meski internet terputus**. |
| **Adaptif Wi-Fi (Soal 3a)** | Menggunakan **WiFiManager** (Captive Portal) agar SSID & password dapat diatur via HP tanpa *hard-code* / *compile* ulang. |
| **Network Layer (Soal 2a-b)** | Koneksi ke Broker MQTT **`iotku.org`** via protokol aman **WSS (WebSocket Secure)** + **Passkey**. |
| **Topik MQTT / iotku.org** | - **Telemetry (Publish - ID `00868`):** `VibraGuard_Telemetry` (JSON: `rms`, `vel_mms`, `peak_hz`, `vbus_v`, `current_ma`, `status`, `motor`, `alarm`)<br>- **Command (Subscribe - ID `00870`):** `VibraGuard_Command` (`ON`, `OFF`, `REV`, `PWM:<0-255>`, `RESET`)<br>- **Passkey:** `123123` (via WSS `iotku.org:443`) |
| **Application Layer (Soal 2c)** | **Dashboard Web** (atau Kodular) terhubung langsung ke `iotku.org` via WSS untuk memantau angka RMS, Peak Frequency (Hz), status mesin *real-time*, dan tombol kendali aktuator. |

---

## 2. Rencana Pinout ESP32 DevKit v1

| Perangkat | Pin Modul | Pin ESP32 DevKit v1 | Keterangan |
|---|---|---|---|
| SparkFun LSM6DSO (Sensor Getaran) | 3V3 / GND | 3V3 / GND | Catu daya 3.3V |
| SparkFun LSM6DSO (I2C/Qwiic) | SDA / SCL | GPIO 21 / GPIO 22 | Komunikasi I2C (400 kHz) |
| Relay / MOSFET Driver PG45 | IN / SIG | GPIO 26 | Kontrol ON/OFF Motor PG45 |
| Buzzer / LED Alarm | + | GPIO 27 | Indikator bahaya getaran berlebih |
| LED Built-in | — | GPIO 2 | Indikator status koneksi Wi-Fi / MQTT |

---

## 3. Tahapan Pengerjaan (Berurutan sesuai Petunjuk Soal 1–8)

### Fase 1: Persiapan Mekanik & Hardware (Soal 1)
1. Cetak 3D `3d_design/cross_pg45_10cm.stl` (PLA, 5–6 walls, 40–60% Gyroid infill) dan pasang ke shaft motor PG45.
2. Rakit ESP32 DevKit v1, SparkFun LSM6DSO, Relay/MOSFET motor PG45, dan Buzzer di breadboard secara rapi.
3. **Uji Lokal (*Offline Test*):** Jalankan firmware pembacaan SparkFun LSM6DSO + perhitungan RMS/FFT di Serial Monitor serta uji kendali ON/OFF motor dan buzzer sebelum terhubung ke internet.

### Fase 2: Firmware Edge FFT/RMS & Integrasi MQTT WSS (Soal 2 & 3)
1. Tambahkan pustaka `SparkFun Qwiic 6DoF LSM6DSO`, `WiFiManager`, dan klien MQTT over WSS (`WebSocketsClient` + `PubSubClient` / `ArduinoMqttClient`) di `fw_VibraGuard-Edge/platformio.ini`.
2. Implementasikan *captive portal* **WiFiManager** untuk konfigurasi jaringan dinamis.
3. Implementasikan koneksi **WSS + Passkey** ke `iotku.org` dengan Topik Telemetry (QoS 0 untuk uji *packet loss*, dan opsi QoS 1 / retry untuk alarm kritis).
4. Implementasikan **Edge Protection Logic**: auto-cutoff relay + buzzer aktif jika `RMS > threshold` walaupun Wi-Fi/internet mati.

### Fase 3: Antarmuka Pengguna / Dashboard (Soal 2c)
1. Bangun Dashboard Web ringan (HTML/JS menggunakan `mqtt.js` via WSS ke `iotku.org` + Passkey) di folder `dashboard/` (atau aplikasi Kodular).
2. Pastikan angka RMS, frekuensi puncak (Hz), status (`NORMAL` / `WARNING` / `DANGER`), dan tombol ON/OFF motor berfungsi dua arah secara *real-time*.

### Fase 4: Pengujian & Pengambilan Data Eksperimen (Soal 5)
1. **Uji Latensi (5× percobaan):** Ukur waktu dari tombol aplikasi ditekan hingga motor/aktuator merespons, lalu hitung rata-ratanya.
2. **Simulasi Packet Loss (QoS 0):** Matikan hotspot/Wi-Fi selama 10 detik saat motor berjalan, nyalakan kembali, dan catat perilaku data selama terputus.
3. **Simulasi Keandalan / Edge Resilience:** Putuskan koneksi internet saat sistem aktif, pasang beban imbalance pada `cross_pg45_10cm`, dan catat respons *auto-cutoff* lokal ESP32.
4. Dokumentasikan 1–2 kendala teknis (*troubleshooting*) yang ditemui beserta solusinya.

### Fase 5: Penyusunan Laporan & Persiapan Demo (Soal 4, 6, 7, 8)
1. Susun laporan Bab 1–4 di `docs/`:
   - **Bab 1:** Arsitektur Sistem (Blok Diagram Publish-Subscribe & rincian Topik MQTT).
   - **Bab 2:** Perangkat Keras & Kode Program (Foto rangkaian asli, tabel GPIO, potongan logika program).
   - **Bab 3:** Jawaban 5 pertanyaan analisis teori (MQTT WSS vs HTTP, QoS 0 vs QoS 1, QoS 2, Payload JSON vs Biner, dan RTC internal vs jam server).
   - **Bab 4:** Hasil Uji & Analisis (Tabel uji latensi 5×, hasil simulasi QoS 0, hasil simulasi Edge Resilience, serta *troubleshooting*).
2. Lampirkan **Borang Penilaian (Ceklis Kelengkapan Mandiri)** di halaman terakhir laporan.
3. Lakukan simulasi **Live Demo** dan persiapan tanya jawab konsep sebelum presentasi.
