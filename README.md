# SAFMC 2027 — Man-Machine 3D WebGL Flight Simulator

Simulator terbang 3D berbasis WebGL murni (tanpa build step, siap deploy langsung ke Vercel) untuk latihan **SAFMC 2027 Category Man-Machine Challenge v2.0**.

## Halaman
- `/` (`index.html`) — **Fullscreen 6-DoF Quad-X RC Flight Simulator** dengan 6-magnet hex ring, kamera FPV 90° (`Hidung Depan` / `Tengah Perut`), 6 target lingkaran merah (`≥ 60%` overlap), penjepit GSE anti-downwash, efek fisik kesenggol + tabrakan domino, preset ketinggian 3-posisi ala ArduPilot (`-1` Manual / `0` = `1.00 m` / `+1` = `0.15 m`), timer misi 15:00, dan dukungan remote RC via **Web Gamepad API**.
- `/arena` (`arena.html`) — Viewer interaktif arena 20×20 m 3D & simulasi rute payload.
- `/diagrams` (`diagrams.html`) — Blueprint SVG mekanisme pickup & GSE.
- `ardupilot_alt_preset.lua` — Template skrip Lua onboard ArduCopter untuk switch ketinggian 3-posisi (wajib uji di SITL/Mission Planner dulu sebelum terbang fisik).

## Kontrol Keyboard
| Tombol | Fungsi |
|---|---|
| `W / S` | Throttle |
| `A / D` | Yaw |
| `↑ ↓ ← →` | Pitch / Roll |
| `E` | Kunci Magnet (Ambil payload) |
| `C` | Ganti slot magnet EM1–EM6 |
| `Space` | Drop 1-1 di udara |
| `Z` | Siklus Altitude Preset (`MAN` / `1.00 m` / `0.15 m`) |
| `T` | Toggle Tilt Kamera |
| `M` | Toggle `ANGLE` / `ACRO` |
| `R` | Arm / Disarm |
| `F` | Fullscreen |

Remote RC USB (EdgeTX/OpenTX/Xbox) bisa langsung dikalibrasi lewat tombol **`RC`** di pojok kanan atas (konfigurasi tersimpan di `localStorage` browser).

## Koneksi ke Mission Planner (Read-Only Telemetry Mirror)
1. Install dependensi Python (sekali saja):
   ```powershell
   pip install pymavlink websockets
   ```
2. Jalankan bridge lokal di folder repo ini:
   ```powershell
   # Mode live dari Mission Planner (Ctrl+F -> MAVLink -> forward UDP 127.0.0.1:14550)
   python tools/mp_bridge.py

   # Atau tes langsung tanpa membuka Mission Planner
   python tools/mp_bridge.py --demo
   ```
3. Buka `https://alskit.vercel.app` → **`Panel`** → **`Mission Planner Link`** → **`Connect`** (`ws://localhost:8765`), lalu tekan **`Set Origin=H`** untuk menyejajarkan posisi drone ke Launchpad.

## Deploy ke Vercel
1. Push repo ini ke GitHub.
2. Di [Vercel](https://vercel.com), klik **Add New → Project**, pilih repo ini.
3. Biarkan **Framework Preset: Other** dan **Output Directory** kosong (static HTML), lalu klik **Deploy**.
