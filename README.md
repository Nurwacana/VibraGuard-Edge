# VibraGuard-Edge

Sistem **Predictive Maintenance Motor / Mesin Berbasis Analisis Getaran (Edge FFT / RMS)** untuk pemantauan kondisi mesin secara real-time di perangkat edge.

## Filosofi Nama
- **Vibra** (*Vibration*): Fokus pada analisis sinyal getaran mesin (amplitudo RMS & spektrum frekuensi FFT) untuk mendeteksi anomali seperti *imbalance*, *misalignment*, dan keausan mekanik.
- **Guard** (*Predictive Maintenance*): Berfungsi sebagai penjaga preventif dengan deteksi dini sebelum kerusakan fatal terjadi.
- **Edge** (*Edge Computing*): Komputasi FFT dan RMS dilakukan langsung di mikrokontroler (*edge node*) untuk efisiensi bandwidth dan latensi rendah.

## Struktur Direktori
```text
VibraGuard-Edge/
├── 3d_design/          # Desain mekanik 3D (STL, STEP, SolidCraft .sc)
│   ├── cross_pg45_10cm.*   # Rotor/imbalance holder Cross 10 cm (lebar 18 mm, 2 cutout/lengan)
│   ├── cross_pg45_15cm.*   # Rotor/imbalance holder Cross 15 cm (3 cutout/lengan)
│   └── plang_pg45_10cm.*   # Prototipe awal Plang 10 cm
├── fw_VibraGuard-Edge/ # Firmware PlatformIO (ESP32 DevKit v1 - Edge FFT / RMS)
├── docs/               # Dokumentasi sistem, skematik, dan laporan
├── LICENSE             # Lisensi MIT
└── README.md
```

## Desain Mekanik (`3d_design/`)
Seluruh komponen didesain untuk cetak 3D **PLA** (*single component*, tanpa baut untuk penguncian ke shaft motor **PG45**):
- **Shaft Mount:** Lubang Ø 10.2 mm dengan *key tab* terintegrasi (3.8 mm × 1.8 mm) yang mengunci langsung ke *keyway* shaft PG45.
- **Imbalance Test Rig (`cross_pg45_10cm`):** Bentuk *cross* 100 mm × 100 mm, tebal 10 mm, lebar lengan 18 mm, dilengkapi 2 lubang holder ber-cutout samping per lengan (R = 26 mm & R = 40 mm) yang aman untuk simulasi beban tak seimbang hingga ~2000 RPM (`5 kgf·cm`).

## Lisensi
Proyek ini menggunakan lisensi [MIT](LICENSE).  
Repositori: [https://github.com/Nurwacana/VibraGuard-Edge](https://github.com/Nurwacana/VibraGuard-Edge)
