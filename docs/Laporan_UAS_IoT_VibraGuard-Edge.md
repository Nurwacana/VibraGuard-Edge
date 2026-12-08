# Laporan UAS Internet of Things (ELT60226)

**Judul Proyek:**  
**VibraGuard-Edge: Sistem Predictive Maintenance Motor Berbasis Analisis Getaran (Edge FFT & ISO 20816) dengan Proteksi Auto-Cutoff Menggunakan ESP32 dan MQTT/WSS**

- **Mata Kuliah:** Internet of Things (`ELT60226`) — Semester Gasal 2026/2027
- **Program Studi:** S1 Teknik Elektro, Fakultas Teknik, Universitas Negeri Yogyakarta
- **Kelas / Group:** K
- **Dosen Pengampu:** Vando Gusti Al Hakim, S.Pd., M.Sc., Ph.D.
- **Repositori GitHub:** https://github.com/Nurwacana/VibraGuard-Edge

**Anggota Kelompok:**
1. **Muhammad Nur Wicaksono** (NIM: `24051030037`)
2. **Gilang Bagus R.** (NIM: `[Isi NIM]`)
3. **John Gabriel C.** (NIM: `[Isi NIM]`)

---

## Bab 1: Arsitektur Sistem

### 1.1 Blok Diagram Publish-Subscribe
```mermaid
flowchart LR
  subgraph SL["Sensing & Actuating Layer (Edge Node)"]
    IMU["SparkFun LSM6DSO\n(Wire1: D26/D27 @ 1660 Hz)"]
    INA["INA219\n(Wire: D21/D22)"]
    ESP["ESP32 DevKit v1\nEdge FFT 512-pt, RMS 77ms,\nISO 20816, Auto-Cutoff"]
    DRV["Driver BTN7970B\n(PWM D25, DIR D33/D32)\n+ Motor PG45 + LED D2"]
    IMU --> ESP
    INA --> ESP
    ESP --> DRV
  end

  subgraph NL["Network Layer (iotku.org WSS:443 + Passkey)"]
    T1["ID 00868: VibraGuard_Telemetry\n(7-Byte Bit-Packing Base64 / 1 Hz)"]
    T2["ID 00870: VibraGuard_Command\n(3-Byte Bit-Packing Base64 / CFG# / Teks)"]
  end

  subgraph AL["Application Layer"]
    CLOUD["Cloud Dashboard\n(vibraguard_cloud.html)"]
    USB["USB Studio 921600 baud\n(vibraguard_studio.html)"]
  end

  ESP -- "Publish WSS" --> T1 --> CLOUD
  CLOUD -- "Command WSS" --> T2 --> ESP
  ESP <-- "USB Serial ~59 FPS" --> USB
```

### 1.2 Rincian Topik / ID `iotku.org`
- **Host & Protokol:** `wss://iotku.org:443` dengan autentikasi `passkey=123123`.
- **Telemetry (Publish — ID `00868` / `VibraGuard_Telemetry`):** Mengirim 7-byte *bit-packing* dalam format 12 karakter Base64 setiap 1 detik (dan seketika saat terjadi trip darurat), berisi `rms`, `vel_mms`, `peak_hz`, `vbus_v`, `current_ma`, `status`, `motor`, dan `alarm`.
- **Command (Subscribe — ID `00870` / `VibraGuard_Command`):** Menerima perintah kendali 24-bit Base64 (4 karakter), konfigurasi `CFG#...`, maupun perintah teks manual (`ON`, `OFF`, `REV`, `RESET`, `CALIBRATE`, `GET_CONFIG`).

---

## Bab 2: Perangkat Keras & Kode Program

### 2.1 Foto Rangkaian Asli di Breadboard
![Foto Rangkaian Prototype VibraGuard-Edge](../Image/Prototype_Image.jpeg)

### 2.2 Tabel Penggunaan Pin GPIO ESP32 DevKit v1

| Perangkat | Pin Modul | Pin ESP32 | Keterangan |
|---|---|---|---|
| INA219 (Tegangan & Arus 12V/24V) | SDA / SCL | GPIO 21 / GPIO 22 | I2C Bus 0 (`Wire`, 400 kHz) |
| SparkFun LSM6DSO (Getaran) | SDA / SCL | GPIO 26 / GPIO 27 | I2C Bus 1 (`Wire1`, 1 MHz, ODR 1660 Hz) |
| Driver BTN7970B | PWM | GPIO 25 | LEDC PWM 20 kHz (8-bit, *soft-start ramp*) |
| Driver BTN7970B | DIR1 / DIR2 | GPIO 33 / GPIO 32 | Arah putar motor PG45 (`FWD` / `REV`) |
| Indikator Alarm & Status | LED Built-in | GPIO 2 | Kedip cepat 150 ms (Alarm), Solid (WSS OK) |

### 2.3 Potongan Logika Program Inti
- **Akuisisi 1660 Hz & Fast RMS (~77 ms) + FFT 512-pt (`3.24 Hz/bin`):** Menggunakan *sliding ring buffer* dengan 28 sampel baru per frame (`~59 FPS`), menghilangkan komponen DC gravitasi `1g`, menghitung RMS akselerasi (`g`), Velocity RMS (`mm/s` ISO 20816), serta *Crest Factor*.
- **Proteksi Edge Lokal (Tanpa Internet):** Mengevaluasi 6 metode (*Static Threshold*, *Calibrated 0–100% Baseline*, *Crest Factor*, *Sensor Fusion*, *Overcurrent*, dan *Motor Stall*). Jika kondisi bahaya bertahan `10` frame (~170 ms), `applyActuators(true)` langsung memutus PWM motor ke `0` dan mengedipkan LED `GPIO 2`.
- **WiFiManager & NVS (`Preferences`):** Kredensial Wi-Fi, Passkey `iotku.org`, kurva kalibrasi 0–100%, dan seluruh parameter metode disimpan permanen di Flash NVS.

---

## Bab 3: Analisis Teori & Protokol IoT

**a. Mengapa menggunakan MQTT/WSS + Passkey dibandingkan HTTP biasa?**  
Protokol HTTP bekerja dengan pola *request-response* yang mengharuskan klien terus melakukan *polling* berulang kali dan selalu membuka koneksi TCP/TLS baru beserta *header* HTTP yang besar, sehingga boros *bandwidth* dan berlatensi tinggi. Sebaliknya, arsitektur *Publish-Subscribe* berbasis **WebSocket Secure (WSS)** pada `iotku.org` mempertahankan satu koneksi persisten terenkripsi (TLS port 443) untuk pertukaran data dua arah secara *real-time*. Penambahan **Passkey** pada parameter URL mencegah pihak luar menyadap (*packet sniffing*) atau menyuntikkan perintah palsu ke aktuator motor.

**b. Hasil percobaan QoS 0 vs mekanisme QoS 1:**  
Pada percobaan QoS 0 (*Fire and Forget*), pengiriman data telemetri dilakukan secara *real-time* tanpa mekanisme *acknowledgement* (ACK) maupun antrean ulang. Ketika hotspot/Wi-Fi dimatikan selama 10 detik, seluruh data pada rentang waktu tersebut **hilang** dan tidak masuk secara susulan setelah koneksi pulih. Sebaliknya, **QoS 1 (*At Least Once*)** menjamin pesan sampai dengan cara pengirim menyimpan pesan sementara hingga menerima `PUBACK` dari broker; jika ACK tidak diterima, pengirim akan melakukan *retry*. Namun, jika `PUBACK` hilang di jaringan padahal broker sudah menerima pesan, *retry* tersebut berisiko menimbulkan **duplikasi data** di sisi penerima.

**c. Mengapa QoS 2 (*4-way handshake*) kurang cocok untuk mikrokontroler / bandwidth sempit?**  
QoS 2 (*Exactly Once*) membutuhkan empat tahap pertukaran paket (`PUBLISH` → `PUBREC` → `PUBREL` → `PUBCOMP`) serta mewajibkan mikrokontroler menyimpan status dan ID setiap pesan di memori hingga seluruh siklus selesai. Pada perangkat bersumber daya terbatas seperti ESP32 atau jaringan ber-*bandwidth* sempit, *overhead* empat kali lipat ini meningkatkan latensi, menguras RAM, dan memperpanjang waktu aktif radio (*airtime*) yang memboroskan daya.

**d. Perbedaan ukuran payload JSON (teks) vs biner (*bit-packing*) & hubungannya dengan daya baterai (*airtime*):**  
Format JSON berbasis teks mudah dibaca manusia tetapi sangat boros karakter karena menyertakan nama *key*, tanda kutip, dan kurung kurawal (pada proyek ini JSON telemetri berukuran **~145 byte**). Dengan teknik **Binary Bit-Packing**, seluruh 8 parameter sensor dan status dikemas ke dalam **7 byte (56 bit)** saja (atau **12 karakter Base64** untuk kanal teks `iotku.org`), yaitu **~92% lebih kecil** dari JSON. Ukuran payload yang jauh lebih kecil secara langsung memangkas durasi aktif pemancar radio (*airtime*), sehingga mengurangi konsumsi arus dan memperpanjang umur baterai node IoT.

**e. Mengapa *timestamp* kejadian kritis sebaiknya menggunakan RTC internal node daripada jam server/gateway?**  
Saat terjadi gangguan jaringan atau keterlambatan pengiriman (*buffering/retry*), waktu ketika paket tiba di server/gateway bukanlah waktu ketika kejadian kritis sebenarnya terjadi di mesin. Dengan menggunakan **RTC (*Real-Time Clock*) internal node**, *timestamp* dicatat tepat pada milidetik anomali terdeteksi di lokasi fisik, sehingga analisis urutan kejadian (*root-cause analysis*) dan korelasi antar-sensor tetap akurat meskipun jaringan sempat terputus.

---

## Bab 4: Hasil Uji & Analisis

Data lengkap pengujian tersimpan pada [Pengujian_Bab4_VibraGuard-Edge.xlsx](Pengujian_Bab4_VibraGuard-Edge.xlsx).

### 4.1 Uji Latensi Kendali (5× Percobaan)
| Percobaan | Perintah (`00870`) | Latensi (detik) | Catatan |
|---|---|---|---|
| 1 | `MOTOR ON` (`wAAC`) | 0.28 | Respon cepat via WSS |
| 2 | `MOTOR ON` (`wAAC`) | 0.31 | Normal |
| 3 | `MOTOR ON` (`wAAC`) | 0.27 | Normal |
| 4 | `MOTOR ON` (`wAAC`) | 0.35 | Sedikit jeda jaringan Wi-Fi |
| 5 | `MOTOR ON` (`wAAC`) | 0.29 | Normal |
| **Rata-rata** | — | **0.30** | Efisien berkat 4-char Base64 |

### 4.2 Simulasi *Packet Loss* (Wi-Fi Diputus 10 Detik)
- **Sebelum putus (10s):** 10 dari 10 paket masuk normal (1 Hz).
- **Wi-Fi dimatikan (10s):** 0 paket masuk di `iotku.org`.
- **Wi-Fi dinyalakan kembali (10s):** ESP32 *auto-reconnect* dalam ~2 detik; data selama 10 detik terputus **hilang (tidak masuk susulan)**.

### 4.3 Simulasi *Edge Resilience* (Internet Mati)
- **Imbalance (≥ 2.0 g):** Motor *auto-cutoff* `< 200 ms`, LED `GPIO 2` kedip cepat `150 ms`, status `DANGER`.
- **Motor Stall (Poros ditahan):** Arus naik, getaran ~0 g → *auto-cutoff* `< 200 ms`, status `MOTOR_STALL`.
- **Overcurrent (≥ 1500 mA):** *Auto-cutoff* `< 200 ms`, status `OVERCURRENT`.

### 4.4 Kendala Teknis (*Troubleshooting*)
1. Error *"Terjadi kesalahan pada server websocket"* di `iotku.org` akibat payload JSON → Dipecahkan dengan **7-byte Bit-Packing + Base64**.
2. Resolusi FFT `13 Hz/bin` & RMS lambat (`617 ms`) → Dioptimalkan ke **1660 Hz (`3.24 Hz/bin`) + Fast RMS 77 ms + ISO 20816 (`mm/s`)**.
3. *Inrush current* saat start & kalibrasi meleset → **Soft-Start PWM Ramp + Settle 1.5s + 3× Avg**.
4. Pop-up peringatan tertimpa `"NORMAL"` setelah *cutoff* → **Freeze snapshot** saat trip pertama.
5. WSS putus saat kalibrasi 0–100% → **Keep-alive `ws.loop()`** di dalam loop *settle*.
6. Port Serial gagal di `2000000` baud → Diseragamkan ke **`921600` baud**.
7. Motor tidak berputar saat `ON` → Perbaikan kabel catu daya & pengecekan nilai PWM.

---

## Kontribusi Anggota Kelompok
- **Muhammad Nur Wicaksono (`24051030037`):** Konsep sistem, desain 3D (`cross_pg45_10cm`, `pg45_lsm6dso_holder`), perancangan rangkaian, firmware ESP32 (Edge FFT/RMS, kalibrasi, multi-fault protection, bit-packing WSS), serta dashboard USB & Cloud.
- **Gilang Bagus R. (`[Isi NIM]`):** Menyusun dan merakit rangkaian elektronik pada breadboard.
- **John Gabriel C. (`[Isi NIM]`):** Menyusun laporan akhir dan dokumentasi pengujian.

---

## Lampiran: Borang Penilaian (Ceklis Kelengkapan Mandiri)

| No | Aspek | Ceklis Syarat Kelengkapan | CPMK | Bobot | Ceklis Mandiri |
|---|---|---|---|---|---|
| 1 | Perakitan Hardware | Rangkaian breadboard rapi, minimal 1 sensor + 1 aktuator berfungsi normal saat uji lokal. | 4 | 10 | ✓ |
| 2 | Telemetri & Kendali | Terhubung ke `iotku.org` WSS & Passkey; angka tampil di UI & tombol menggerakkan aktuator. | 3,4 | 10 | ✓ |
| 3 | Fitur Adaptif / Edge | Menerapkan `WiFiManager` DAN logika *Edge Computing* lokal saat internet putus. | 4 | 10 | ✓ |
| 4 | Diagram & Dokumentasi | Blok diagram *Publish-Subscribe*, foto asli alat, dan rincian Topik/ID `iotku.org`. | 3,4 | 10 | ✓ |
| 5 | Data Eksperimen Nyata | Tabel uji latensi (5×) dan catatan pengamatan saat internet diputus (10s & darurat). | 3 | 10 | ✓ |
| 6 | Kedalaman Analisis Teori | Menjawab lengkap 5 pertanyaan analisis Bab 3 dengan bahasa sendiri. | 3 | 10 | ✓ |
| 7 | Demo Langsung | Alat didemonstrasikan langsung di depan dosen/kelas. | 4 | 10 | [ ] |
| 8 | Tanya Jawab Konsep | Menjelaskan alur kerja kode & menjawab pertanyaan lisan arsitektur IoT. | 3,4 | 30 | [ ] |
