# Haptic Knob — ESP32-S3 + L298N + CoppeliaSim

Implementasi sistem **Haptic Knob** dua arah (bidirectional) sesuai `task.md` dan `spec.md`:
- **Mikrokontroler**: ESP32-S3 WROOM (`ESP32S3 Dev Module`)
- **Motor Driver**: L298N
- **Aktuator**: Motor DC 12V (RS365) + Power Supply 12 VDC
- **Sensor**: Magnetic Encoder I2C (AS5600, `0x36`)
- **Komunikasi**: USB Serial (`115200` baud) <-> Python <-> CoppeliaSim ZeroMQ Remote API (`port 23000`)

---

## 1. Struktur Proyek

- `firmware/firmware.ino` — Firmware ESP32-S2 WROOM (pembacaan encoder I2C AS5600, kendali PWM + arah L298N, watchdog 500 ms).
- `python/haptic_bridge.py` — Bridge dua arah antara ESP32-S2 dan CoppeliaSim via ZeroMQ Remote API.
- `python/test_hardware.py` — Uji mandiri perangkat keras (virtual centering spring) tanpa perlu membuka CoppeliaSim.
- `python/requirements.txt` — Dependensi Python (`coppeliasim-zmqremoteapi-client`, `pyserial`).

---

## 2. Wiring (ESP32-S2 WROOM)

Pin default pada `firmware/firmware.ino` (dapat diubah di bagian `Pin Configuration`):

| Komponen | Pin Komponen | Pin ESP32-S2 WROOM | Keterangan |
|---|---|---|---|
| **AS5600 Encoder** | `VCC` | `3V3` | Catu daya 3.3V |
| **AS5600 Encoder** | `GND` | `GND` | Common ground |
| **AS5600 Encoder** | `SDA` | `GPIO 8` | I2C Data (400 kHz) |
| **AS5600 Encoder** | `SCL` | `GPIO 9` | I2C Clock (400 kHz) |
| **L298N Driver** | `ENA` | `GPIO 10` | PWM 20 kHz (lepas jumper ENA pada L298N) |
| **L298N Driver** | `IN1` | `GPIO 11` | Arah putaran 1 |
| **L298N Driver** | `IN2` | `GPIO 12` | Arah putaran 2 |
| **L298N Driver** | `12V` & `GND` | PSU `12V+` & `GND` | **Wajib satukan GND PSU 12V dengan GND ESP32-S2** |
| **Motor DC 12V** | `OUT1`, `OUT2` | Motor `+`, `-` | Jika arah torsi terbalik, tukar kabel motor atau `IN1`/`IN2` |

---

## 3. Protokol Komunikasi Serial (`115200` baud)

- **ESP32-S2 -> PC (100 Hz)**:
  ```text
  K,<angle_deg>,<velocity_dps>,<raw_12bit>
  ```
- **PC -> ESP32-S2**:
  - `T,<torque_norm>` (`-1.0` s.d. `1.0`) — Mengatur arah dan PWM motor DC.
  - `Z` — Reset/tare posisi sudut knob menjadi `0.0` derajat.
  - `S` — Stop motor segera (`PWM = 0`).

---

## 4. Setup CoppeliaSim Scene

1. Buka **CoppeliaSim** (versi 4.4+ sudah menyertakan ZeroMQ Remote API secara default di port `23000`).
2. Tambahkan sebuah **Revolute Joint** pada scene dan beri nama `/Revolute_joint` (atau sesuaikan argumen `--joint`).
3. Pada *Joint Properties*:
   - Mode: **Dynamic** (atau **Kinematic** jika hanya menguji arah Hardware -> CoppeliaSim).
   - Aktifkan **Motor enabled** dan **Control loop enabled (Position control)** agar joint mengikuti `sim.setJointTargetPosition`.
4. Tambahkan lengan/link pada joint serta objek penghalang (*static cuboid/wall*) di jalur geraknya agar saat lengan menabrak penghalang, terjadi selisih posisi (`actual_rad - target_rad`) dan gaya reaksi (`sim.getJointForce`) yang dikirim balik sebagai hambatan torsi ke Haptic Knob.

---

## 5. Cara Menjalankan

1. **Flash Firmware**:
   Buka `firmware/firmware.ino` di Arduino IDE, pilih board **ESP32S3 Dev Module** (`Tools > Board > esp32 > ESP32S3 Dev Module`, atur *USB CDC On Boot* sesuai port USB yang dipakai), lalu upload.
2. **Install Dependensi Python**:
   ```powershell
   cd python
   pip install -r requirements.txt
   ```
3. **Cek Port Serial**:
   ```powershell
   python haptic_bridge.py --list-ports
   ```
4. **Uji Hardware Saja (Opsional, Tahap Awal)**:
   ```powershell
   python test_hardware.py --port COM5
   ```
5. **Jalankan Bridge CoppeliaSim**:
   Pastikan CoppeliaSim sudah terbuka dengan scene Anda, lalu jalankan:
   ```powershell
   python haptic_bridge.py --port COM5 --joint /Revolute_joint --mode physics
   ```
   Untuk uji coba simulasi tanpa perangkat keras fisik:
   ```powershell
   python haptic_bridge.py --mock-serial --mock-sim --mode physics --max-steps 50
   ```

---

## 6. Tabel Keterangan Nilai & Parameter

### A. Nilai Output Terminal (`haptic_bridge.py`)

| Kolom | Satuan | Rentang / Tipe | Keterangan |
|---|---|---|---|
| `knob` | `deg` (derajat) | `float` (multi-turn, mis. `-720.00` s.d. `+720.00`) | Sudut putaran Haptic Knob yang dibaca dari sensor magnetik AS5600 (relatif terhadap titik nol `0°` saat program mulai). |
| `sim_actual` | `deg` (derajat) | `float` | Sudut aktual joint pada simulasi CoppeliaSim (`sim.getJointPosition`). Jika berbeda jauh dari `knob`, artinya joint tertahan/menabrak objek. |
| `force` | `N·m` | `float` | Gaya/torsi reaksi pada joint CoppeliaSim (`sim.getJointForce`). Nilai membesar saat joint mendorong beban atau menabrak penghalang. |
| `cmd_torque` | Normalisasi (`-`) | `-1.000` s.d. `+1.000` (dibatasi `--max-torque`) | Perintah torsi yang dikirim ke ESP32-S3 untuk menggerakkan motor DC via L298N (`+` = satu arah, `-` = arah berlawanan, `0` = mati). |

### B. Parameter Tuning (`haptic_bridge.py`)

| Argumen CLI | Default | Fungsi | Efek Jika Diperbesar / Diperkecil |
|---|---|---|---|
| `--mode` | `physics` | Mode umpan balik haptik (`physics`, `spring`, `wall`, `detent`) | `physics` = mengikuti tabrakan/gaya CoppeliaSim; `spring` = pegas ke `0°`; `wall` = batas keras `±90°`; `detent` = efek klik tiap `30°`. |
| `--max-torque` | `0.45` | Batas maksimum torsi motor (`0.0` – `1.0`) | Diperbesar = dorongan motor lebih kuat (maks `1.0` = 100% PWM); diperkecil = lebih lembut dan aman. |
| `--error-gain` | `0.45` | Penguatan selisih sudut (`sim_actual - knob`) | Diperbesar = terasa lebih kaku/keras saat lengan menabrak penghalang; beri tanda `-` jika arah torsi terbalik. |
| `--force-gain` | `0.03` | Penguatan sinyal `sim.getJointForce` | Diperbesar = motor lebih sensitif terhadap gaya beban di CoppeliaSim; terlalu besar bisa membuat motor bergetar. |
| `--damping-gain` | `0.015` | Redaman viskos (berdasarkan kecepatan putar) | Diperbesar = knob terasa lebih berat/kental seperti di dalam cairan, membantu meredam osilasi. |
| `--error-deadband` | `3.0` | Zona mati selisih sudut (derajat) | Diperbesar = putaran bebas makin terasa ringan dan tidak terpengaruh delay USB/ZeroMQ; diperkecil = respons tabrakan lebih rapat. |
| `--smoothing` | `0.35` | Faktor filter *low-pass* torsi (`0.05` – `1.0`) | Diperkecil (mis. `0.2`) = perubahan torsi lebih halus/tidak menyentak; `1.0` = tanpa filter (langsung). |
| `--scale` | `1.0` | Rasio sudut knob ke joint simulasi | Mis. `2.0` = putar knob `45°` menggerakkan joint CoppeliaSim `90°`. |
| `--hz` | `100.0` | Frekuensi loop kontrol (Hz) | `100` Hz = 1 siklus setiap `10 ms`. |

