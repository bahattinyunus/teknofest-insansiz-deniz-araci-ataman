# SUNGUR-D Gazebo Simülasyon Ortamı / Gazebo Simulation Guide

Bu dizin, **SUNGUR-D** otonom insansız deniz aracının (İDA) **Gazebo Garden / Ignition** tabanlı SDF 1.9 modelini ve **TEKNOFEST İDA** yarışma parkurunu içerir.

This directory contains the SDF 1.9 catamaran USV model for **SUNGUR-D** and the **TEKNOFEST İDA** marine competition arena for **Gazebo Garden / Ignition**.

---

## 📁 Dizin Yapısı / Directory Layout

```text
simulation/
├── models/
│   └── sungur_d/
│       ├── model.config            # Gazebo model metadata (SDF 1.9)
│       └── model.sdf               # Twin-hull catamaran, T200 thrusters & sensors
├── worlds/
│   └── teknofest_ida_arena.sdf     # Parkur 1 (GN1) + Parkur 2 + Parkur 3 world
└── README.md
```

---

## 🚀 Simülasyonu Başlatma / Launching the Simulation

Gazebo'nun `model://sungur_d` URI referansını çözebilmesi için `GZ_SIM_RESOURCE_PATH` ortam değişkenine `simulation/models` dizinini ekleyin:

```bash
# Ubuntu 22.04 + Gazebo Garden (gz sim)
export GZ_SIM_RESOURCE_PATH="$(pwd)/simulation/models:${GZ_SIM_RESOURCE_PATH}"
gz sim simulation/worlds/teknofest_ida_arena.sdf
```

Headless (GUI olmadan) test çalıştırması için:

```bash
gz sim -s -r simulation/worlds/teknofest_ida_arena.sdf
```

ROS 2 Humble köprüsü (`ros_gz_bridge`) ile sensör/itki konularını bağlamak için örnek komut:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  /sungur_d/rplidar_a3/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  /sungur_d/imu@sensor_msgs/msg/Imu[gz.msgs.IMU \
  /sungur_d/gps/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat \
  /sungur_d/thrusters/left/cmd_thrust@std_msgs/msg/Float64]gz.msgs.Double \
  /sungur_d/thrusters/right/cmd_thrust@std_msgs/msg/Float64]gz.msgs.Double
```

---

## 📡 Sensör ve İtki Konuları / Sensor & Actuator Topics

**Fiziksel Özellikler / Physical Specs:** `1.20 m` boy × `0.85 m` en, `18.0 kg` toplam kütle, `0.60 m` itki açıklığı (BlueRobotics T200 çift itki).

| Bileşen / Component | SDF Link / Joint | Gazebo Tipi / Plugin | Gazebo Topic |
| :--- | :--- | :--- | :--- |
| **ZED2i Stereo Kamera** | `zed2i_camera_link` | `rgbd_camera` (1280×720, 30 Hz) | `/sungur_d/zed2i/rgbd` |
| **RPLidar A3** | `rplidar_a3_link` | `gpu_lidar` (360°, 0.2–25 m, 10 Hz) | `/sungur_d/rplidar_a3/scan` |
| **IMU** | `imu_link` | `imu` (100 Hz, Gaussian noise) | `/sungur_d/imu` |
| **GPS (NavSat)** | `gps_link` | `navsat` (10 Hz, ENU WGS84) | `/sungur_d/gps/fix` |
| **Sol T200 İtici (Port)** | `left_thruster_joint` | `gz::sim::systems::Thruster` | `/sungur_d/thrusters/left/cmd_thrust` |
| **Sağ T200 İtici (Starboard)** | `right_thruster_joint` | `gz::sim::systems::Thruster` | `/sungur_d/thrusters/right/cmd_thrust` |

---

## 🗺️ TEKNOFEST İDA Parkur Koordinatları / Arena Coordinate Layout

Tüm parkur `config/params.yaml` içinde tanımlı `40 m × 40 m` geofence (`x ∈ [0, 40]`, `y ∈ [0, 40]`) içinde yer alır. Araç `+X` yönünde ilerler (`+Y` iskele / port, `-Y` sancak / starboard).

| Bölge / Zone | Açıklama / Description | Koordinatlar `(x, y)` [m] |
| :--- | :--- | :--- |
| **Başlangıç / Start Station** | `sungur_d` başlangıç konumu (`yaw = 0`) | `(3.0, 20.0)` |
| **Parkur 1 — Gate 1 (GN1)** | Kırmızı (İskele) / Yeşil (Sancak) şamandıra kapısı | `(8.0, 22.0)` / `(8.0, 18.0)` |
| **Parkur 1 — Gate 2 (GN1)** | Kırmızı / Yeşil şamandıra kapısı (hafif S-eğrisi) | `(13.0, 22.5)` / `(13.0, 18.5)` |
| **Parkur 1 — Gate 3 (GN1)** | Kırmızı / Yeşil şamandıra kapısı | `(18.0, 22.0)` / `(18.0, 18.0)` |
| **Parkur 2 — Engel Sahası** | Sarı ve siyah yüzer statik engeller (Costmap + A*) | `x ∈ [23.0, 30.0]`, `y ∈ [17.5, 22.5]` |
| **Parkur 3 — Yanaşma İskelesi** | 3 yanaşma gözü: Bay 1 (Kırmızı), Bay 2 (Yeşil), Bay 3 (Mavi) | `(36.0, 20.0)` (Bay Y: `22.4`, `20.0`, `17.6`) |

---

## ✅ Doğrulama Testleri / Validation Tests

XML/SDF şema ve bileşen doğrulama testlerini çalıştırmak için:

```bash
python -m pytest tests/test_simulation_assets.py -v
```
