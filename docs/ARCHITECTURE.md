# 🏛 Sistem Mimarisi (System Architecture)

> [!NOTE]
> **Kapsam:** Bu doküman, SUNGUR-D İnsansız Deniz Aracı'nın uçtan uca ROS2 Humble düğüm/topic mimarisini, TF2 koordinat ağacını, donanım ve güç izolasyonu topolojisini, yazılım paket yapısını ve NVIDIA Jetson Orin Nano saha kurulum / uçuş öncesi (*pre-flight*) kontrol listesini tanımlar.

---

## 🌐 Uçtan Uca ROS2 Humble Topolojisi ve Topic Akışı

SUNGUR-D yazılım yığını, **ROS2 Humble Hawksbill** üzerinde Fast-DDS ara katmanıyla modüler düğümler (*nodes*) halinde çalışır. Algılama, navigasyon, hibrit görev yönetimi ve kontrol katmanları saf Python çekirdek kütüphaneleri (`src/ida_*`) üzerine kurulu ROS2 köprü düğümleri (`src/ida_ros2/`) aracılığıyla haberleşir.

```mermaid
flowchart LR
    subgraph SENSORS["Sensör Sürücüleri (Drivers)"]
        ZED_N["zed2i_node<br/>(ZED SDK)"]
        LIDAR_N["rplidar_node<br/>(RPLidar A3)"]
        MAV_N["mavros_node<br/>(Pixhawk 6C)"]
    end

    subgraph PERCEPTION["Algılama Katmanı (ida_perception / ida_ros2)"]
        YOLO_N["buoy_perception_node<br/>(YOLOv10s FP16 + Kapı Tespiti)"]
        SOR_N["lidar_filter_node<br/>(SOR + Temporal Persistence)"]
        EKF_N["marine_ekf_node<br/>(5-Durumlu Marine EKF)"]
    end

    subgraph AUTONOMY["Navigasyon & Hibrit Görev (ida_navigation / ida_mission)"]
        CM_N["costmap_planner_node<br/>(2-Katmanlı Costmap + Enhanced A*)"]
        HYB_N["hybrid_mission_node<br/>(Parkur 1/2/3 + Reflex Guard + Watchdog)"]
    end

    subgraph CONTROL["Kontrol & İtki (ida_control / ida_ros2)"]
        CTRL_N["thruster_control_node<br/>(PID + T200 Diferansiyel Mikser)"]
    end

    ZED_N -->|"/zed/rgb/image_rect_color<br/>/zed/depth/depth_registered"| YOLO_N
    ZED_N -->|"/zed/odom"| EKF_N
    LIDAR_N -->|"/scan"| SOR_N
    MAV_N -->|"/mavros/imu/data<br/>/mavros/global_position/local"| EKF_N
    MAV_N -->|"/mavros/battery"| HYB_N

    SOR_N -->|"/scan/filtered"| CM_N
    SOR_N -->|"/scan/filtered"| HYB_N
    YOLO_N -->|"/perception/buoy_gates"| HYB_N
    EKF_N -->|"/odometry/filtered"| CM_N
    EKF_N -->|"/odometry/filtered"| HYB_N
    EKF_N -->|"/odometry/filtered"| CTRL_N

    CM_N -->|"/plan<br/>/costmap/grid"| HYB_N
    HYB_N -->|"/cmd_vel<br/>/mission/state"| CTRL_N
    CTRL_N -->|"/mavros/rc/override<br/>(/thrusters/pwm)"| MAV_N
```

### Temel ROS2 Topic Özeti

| Topic | Mesaj Tipi | Yayıncı | Aboneler | Frekans |
| :--- | :--- | :--- | :--- | :--- |
| `/scan` | `sensor_msgs/LaserScan` | `rplidar_node` | `lidar_filter_node` | 10 Hz |
| `/scan/filtered` | `sensor_msgs/LaserScan` / `PointCloud2` | `lidar_filter_node` | `costmap_planner_node`, `hybrid_mission_node` | 10 Hz |
| `/zed/rgb/image_rect_color` | `sensor_msgs/Image` | `zed2i_node` | `buoy_perception_node` | 30 Hz |
| `/perception/buoy_gates` | `geometry_msgs/PoseArray` | `buoy_perception_node` | `hybrid_mission_node` | 15–30 Hz |
| `/odometry/filtered` | `nav_msgs/Odometry` | `marine_ekf_node` | `costmap_planner_node`, `hybrid_mission_node`, `thruster_control_node` | 20 Hz |
| `/plan` | `nav_msgs/Path` | `costmap_planner_node` | `hybrid_mission_node` | 1–2 Hz (Event) |
| `/cmd_vel` | `geometry_msgs/Twist` | `hybrid_mission_node` | `thruster_control_node` | 15 Hz |
| `/thrusters/pwm` | `std_msgs/Int16MultiArray` | `thruster_control_node` | `mavros_node` / ESC Köprüsü | 20 Hz |
| `/mission/state` | `std_msgs/String` | `hybrid_mission_node` | Telemetri / Yer İstasyonu | 5 Hz |

---

## 🧭 TF2 Koordinat Çerçevesi Ağacı (TF Tree)

REP-105 denizcilik / mobil robotik standardına uygun olarak sağ-el ENU (*East-North-Up*) koordinat sistemi kullanılır (`X`: ileri/pruva, `Y`: iskele/sol, `Z`: yukarı):

```mermaid
flowchart TD
    MAP["map<br/>(Yarışma Parkuru Sabit ENU Çerçevesi)"] -->|"marine_ekf_node / GPS hizalama"| ODOM["odom<br/>(Sürekli Yerel Odometri Çerçevesi)"]
    ODOM -->|"marine_ekf_node (20 Hz)"| BASE["base_link<br/>(Katamaran Ağırlık Merkezi)"]

    BASE -->|"static_transform_publisher"| LIDAR["lidar_link<br/>(RPLidar A3 — Pruva Üst Direk)"]
    BASE -->|"static_transform_publisher"| ZED["zed2i_camera_link<br/>(ZED 2i — Pruva Ön Panel)"]
    BASE -->|"static_transform_publisher"| IMU["imu_link<br/>(Pixhawk 6C — Gövde Merkezi)"]
    BASE -->|"static_transform_publisher"| GPS["gps_link<br/>(GNSS Anteni — Üst Direk)"]
    BASE -->|"static_transform_publisher"| TL["left_thruster_link<br/>(İskele T200, y = +0.30 m)"]
    BASE -->|"static_transform_publisher"| TR["right_thruster_link<br/>(Sancak T200, y = -0.30 m)"]
```

---

## ⚡ Donanım ve Güç İzolasyonu Mimarisi

Deniz araçlarında yüksek akım çeken su altı iticilerinin ani kalkış akımları aviyonik sistemlerde gerilim düşümüne (*brown-out*) ve IMU/pusula manyetik parazitine yol açabilir. SUNGUR-D bu riski fiziksel **güç hattı ayrımı** ve **acil kesici (Kill Switch)** ile önler:

```mermaid
flowchart TB
    subgraph POWER["Güç Dağıtım & İzolasyon (Power Architecture)"]
        LIPO["4S LiPo Ana Batarya<br/>(14.8V Nominal / 16.8V Tam Şarj)"]
        ESTOP["Fiziksel Acil Durdurma<br/>(External Kill Switch + RF E-Stop)"]
        PDB["Güç Dağıtım Kartı (PDB)<br/>+ Akım/Voltaj Sensörü"]
        BEC1["İzole DC-DC Regülatör 1<br/>(12V / 5A — Jetson Orin Nano)"]
        BEC2["İzole DC-DC Regülatör 2<br/>(5V / 5A — Pixhawk 6C & RPLidar)"]
    end

    subgraph ACTUATION["Yüksek Akım İtki Hattı"]
        ESC_L["Basic ESC (İskele)"]
        ESC_R["Basic ESC (Sancak)"]
        T200_L["BlueRobotics T200 (Sol)"]
        T200_R["BlueRobotics T200 (Sağ)"]
    end

    subgraph AVIONICS["Aviyonik & Hesaplama Hattı"]
        JETSON["NVIDIA Jetson Orin Nano<br/>(Ubuntu 22.04 + ROS2 Humble)"]
        PIX["Pixhawk 6C<br/>(IMU + GPS + PWM Çıkış)"]
        ZED_HW["ZED 2i Stereo Kamera<br/>(USB 3.2 Gen1)"]
        LIDAR_HW["RPLidar A3<br/>(USB-UART)"]
    end

    LIPO --> ESTOP --> PDB
    PDB -->|"Doğrudan 4S (Yüksek Akım)"| ESC_L --> T200_L
    PDB -->|"Doğrudan 4S (Yüksek Akım)"| ESC_R --> T200_R
    PDB --> BEC1 --> JETSON
    PDB --> BEC2 --> PIX
    BEC2 --> LIDAR_HW

    ZED_HW <-->|"USB 3.2"| JETSON
    LIDAR_HW <-->|"USB Serial"| JETSON
    JETSON <-->|"UART / USB MAVLink"| PIX
    PIX -->|"PWM (1100-1900 µs)"| ESC_L
    PIX -->|"PWM (1100-1900 µs)"| ESC_R
```

### Donanım Bileşen Özeti

| Alt Sistem | Bileşen | Arayüz | Güç Beslemesi | Sorumluluk |
| :--- | :--- | :--- | :--- | :--- |
| **Ana Bilgisayar** | NVIDIA Jetson Orin Nano (8 GB) | USB 3.2, UART, Wi-Fi/RF | İzole 12V / 5A | YOLOv10s TensorRT (GPU), Costmap/A*/Hibrit Otonomi (CPU) |
| **Uçuş/Araç Kontrolcüsü** | Pixhawk 6C | MAVLink (USB/TELEM2) | İzole 5V Power Module | IMU, GNSS, donanımsal failsafe, ESC PWM üretimi |
| **Stereo Kamera** | Stereolabs ZED 2i | USB 3.2 Type-C | USB Bus (5V) | RGB-D derinlik, görsel odometri, şamandıra/sembol tespiti |
| **2B Lazer Tarayıcı** | Slamtec RPLidar A3 | USB-UART | İzole 5V | 360° / 25 m engel algılama (10 Hz) |
| **İtki Sistemi** | 2× BlueRobotics T200 + Basic ESC | PWM (`1100–1900 µs`) | Doğrudan 4S LiPo (Kill Switch sonrası) | Diferansiyel itki ve dönüş kontrolü |
| **Enerji Kaynağı** | 4S LiPo Batarya | XT90 / PDB | 16.8V max / 13.6V kritik | Tüm sistem enerjisi, gerilim telemetrisi |

---

## 📦 Yazılım Paket Yapısı (Package Overview)

| Paket / Dizin | Rol ve İçerik |
| :--- | :--- |
| `src/ida_perception/` | `lidar_filter.py` (SOR + zamansal kararlılık), `ekf_fusion.py` (5-durumlu Marine EKF), `buoy_detector.py` (kırmızı/yeşil şamandıra kapı eşleştirme ve orta nokta hesabı). |
| `src/ida_navigation/` | `costmap.py` (2-katmanlı Static+Dynamic Costmap ve $O(1)$ Inflation Layer), `astar.py` (Enhanced A* küresel planlayıcı), `local_planner.py` (15 Hz yerel yol takip ve DWA/reaktif engel sakınma). |
| `src/ida_control/` | `pid.py` (Anti-windup ve heading wrap-around PID), `thruster_mixer.py` (T200 diferansiyel mikser, deadband/slew-rate/voltaj kompanzasyonu), `usv_simulator.py` (Fossen 3-DOF katamaran hidrodinamik modeli). |
| `src/ida_mission/` | `state_machine.py` (deterministik görev durum makinesi & Safety Watchdog), `mission_profiles.py` (TEKNOFEST görev profilleri ve waypoint takibi), `hybrid_autonomy.py` (Parkur 1/2/3 hibrit otonomi yürütücüsü). |
| `src/ida_ros2/` | Çekirdek algoritmaları ROS2 Humble düğümlerine bağlayan yaşam döngüsü/topic köprü paketi (`package.xml`, ROS2 node sarmalayıcıları ve mesaj dönüşümleri). |
| `src/ida_description/` | Katamaran gövde geometrisi, sensör montaj ofsetleri ve URDF/Xacro tanımları. |
| `launch/` | ROS2 Humble sistem başlatma (*bringup*) ve simülasyon launch dosyaları (`sungur_bringup.launch.py` vb.). |
| `simulation/` | Gazebo Garden / Ignition dünyaları, TEKNOFEST parkur modelleri (şamandıralar, engeller, yanaşma iskelesi) ve simülasyon köprü yapılandırmaları. |
| `config/` | `params.yaml` (tüm alt sistem parametreleri) ve `nav2_costmap.yaml` (ROS2 Nav2 uyumlu costmap şeması). |
| `scripts/` | `run_full_mission_sim.py` (uçtan uca 3 parkur simülasyonu), `benchmark_navigation.py` (A* + Costmap gecikme kıyaslaması), `telemetry_viewer.py` (CSV telemetri analizi), `setup.sh`. |
| `tests/` | `pytest` birim ve entegrasyon test paketi (algılama, navigasyon, kontrol, görev ve hibrit otonomi doğrulamaları). |

---

## 🚀 Jetson Orin Nano Dağıtım ve Saha Öncesi Kontrol Listesi

### 1. Jetson Orin Nano Kurulum Adımları

```bash
# 1. Performans profilini maksimuma sabitle (15W / MAXN) ve fanı etkinleştir
sudo nvpmodel -m 0
sudo jetson_clocks

# 2. ROS2 Humble çalışma alanını derle
cd ~/ida_ws
rosdep install -i --from-path src --rosdistro humble -y
colcon build --symlink-install
source install/setup.bash

# 3. Python çekirdek bağımlılıklarını ve testleri doğrula
pip install -e .
python -m pytest -v

# 4. YOLOv10s modelini TensorRT FP16 motoruna dönüştür (ilk kurulumda bir kez)
# trtexec --onnx=yolov10s.onnx --saveEngine=yolov10s_fp16.engine --fp16
```

### 2. Suya İndirme Öncesi Kontrol Listesi (Pre-Flight Checklist)

- [ ] **Mekanik & Su Sızdırmazlık:** Elektronik kutu contaları, kablo rakorları ve gövde tahliye tapaları kontrol edildi.
- [ ] **Güç & Acil Durdurma:** 4S LiPo hücre voltajları dengeli (`~16.6–16.8 V`); fiziksel Kill Switch ve RF E-Stop kesme testi doğrulandı.
- [ ] **İzolasyon Kontrolü:** T200 motorlarına kısa süreli düşük PWM testi uygulanırken Jetson ve Pixhawk besleme gerilimlerinde düşüm olmadığı gözlemlendi.
- [ ] **Sensör Akışı:** `ros2 topic hz` ile `/scan` (~10 Hz), `/zed/rgb/image_rect_color` (~30 Hz), `/odometry/filtered` (~20 Hz) doğrulandı.
- [ ] **TF & Yön Doğrulaması:** Araç elle sağa/sola çevrildiğinde IMU/EKF baş açısı $\psi$ ve T200 dönüş yönleri ENU standardıyla uyumlu.
- [ ] **Güvenlik Limitleri:** `config/params.yaml` içinde yarışma havuzu/parkuru için `geofence` sınırları, `warning_voltage_v` (`14.4 V`) ve `critical_voltage_v` (`13.6 V`) değerleri güncellendi.
- [ ] **Kuru Test (Dry Run):** Motorlar devre dışı (*disarmed*) iken `launch/` üzerinden sistem başlatılıp Hibrit Otonomi durum geçişleri doğrulandı.

---

### İlgili Dokümanlar
- [🔀 Hibrit Görev Mimarisi](HYBRID_AUTONOMY.md)
- [🧠 Algılama Sistemi](PERCEPTION.md)
- [🗺 Navigasyon ve Yol Planlama](NAVIGATION.md)
- [⚙️ İtki Sistemi ve Kontrol](PROPULSION.md)
