# PID Stabilization Trainer — Propeller Arm (Praktikum Sistem Kendali)

Alat bantu pembelajaran kendali PID (dengan Complementary Filter) untuk sistem *single-axis propeller arm stabilization*, dipakai di Praktikum Sistem Kendali.

## Isi Repo

| File | Deskripsi |
|---|---|
| `arduino_cf_pid_v4_calib.ino` | Firmware Arduino (Uno/Nano). Berisi PID + Complementary Filter + kalibrasi MPU6050 dalam satu sketch. |
| `SkripsiFinalV52.pde` | Dashboard Processing: kontrol PID real-time, simulasi Ziegler-Nichols, Auto-Tune, dan tab kalibrasi MPU6050. |

## Kebutuhan

**Hardware**
- Arduino Uno/Nano (ATmega328)
- Sensor MPU6050 (I2C: SDA=A4, SCL=A5)
- ESC + motor brushless, sinyal ke pin D9
- Lengan propeller 1 sumbu (single-axis)

**Software**
- [Arduino IDE](https://www.arduino.cc/en/software) untuk upload firmware `.ino`
- [Processing](https://processing.org/download) (3.x/4.x) untuk menjalankan dashboard `.pde`
  - Library `Serial` (bawaan Processing)

## Cara Pakai

1. Buka `arduino_cf_pid_v4_calib.ino` di Arduino IDE, pilih board & port yang sesuai, lalu upload ke Arduino.
2. Buka `SkripsiFinalV5.pde` di Processing, jalankan (Run).
3. Dashboard akan otomatis mencoba connect ke port serial (atau pilih manual lewat tombol Serial di bar atas / tekan `C`).
4. Urutan penggunaan yang disarankan:
   - **Tab Kalibrasi** → kalibrasi offset MPU6050 dulu sebelum terbang/stabilisasi.
   - **Tab Control** → atur Kp/Ki/Kd manual, step test setpoint.
   - **Tab Simulasi ZN** → cari Ku secara aman lewat simulasi fisika sebelum coba di hardware asli.
   - **Tab Auto-Tune** → tuning otomatis metode Ziegler-Nichols di hardware.

## Catatan Keselamatan

- Pastikan propeller **tidak mengarah ke siapa pun** saat ESC arming / motor menyala.
- Jangan sentuh propeller saat `ESC:RDY` / sistem `RUNNING`.
- Selalu mulai dari Kp kecil saat tuning manual untuk menghindari osilasi berlebih.

## Lisensi

Dibuat untuk keperluan pembelajaran (Praktikum Sistem Kendali). Silakan digunakan dan dimodifikasi untuk tujuan pendidikan.
