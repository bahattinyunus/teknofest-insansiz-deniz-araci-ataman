<!-- TEKNOFEST-REPOSITORY-NAME:START -->
> **Canonical repository:** `teknofest-insansiz-deniz-araci-korfez`
<!-- TEKNOFEST-REPOSITORY-NAME:END -->

<div align="center">

<a href="https://www.teknofest.org/">
  <img src="https://img.shields.io/badge/TEKNOFEST_PROJECT-ARAT_DYNAMICS-0B3D91?style=for-the-badge" alt="TEKNOFEST Project by Arat Dynamics" />
</a>

<br/><br/>

<img src="docs/assets/korfez_hero_banner.svg" alt="KÖRFEZ Otonom İnsansız Deniz Aracı Hero Banner" width="100%" />

<br/><br/>

[![ROS2 Humble](https://img.shields.io/badge/ROS2-Humble-0A66C2?style=for-the-badge&logo=ros&logoColor=white)](https://docs.ros.org/en/humble/index.html)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![NVIDIA Jetson Orin Nano](https://img.shields.io/badge/Compute-Jetson_Orin_Nano-76B900?style=for-the-badge&logo=nvidia&logoColor=white)](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/)
[![Gazebo Garden](https://img.shields.io/badge/Sim-Gazebo_Garden_SDF_1.9-FF6F00?style=for-the-badge)](simulation/README.md)
[![Tests 93 Passing](https://img.shields.io/badge/Tests-93%20Passing-00C853?style=for-the-badge&logo=pytest&logoColor=white)](tests/)
[![License: MIT](https://img.shields.io/badge/License-MIT-B91C1C?style=for-the-badge)](LICENSE)

<p>
  <strong>KÖRFEZ</strong>, TEKNOFEST İnsansız Deniz Aracı (İDA) yarışması için uçtan uca tasarlanmış;<br/>
  <strong>Hibrit 3-Parkur Otonomi</strong>, <strong>Sıcak Katmanlı Costmap2D</strong>, <strong>Geliştirilmiş A* + DWA</strong>,<br/>
  <strong>5-Durumlu Marine EKF</strong> ve <strong>ROS2 Humble + Gazebo Garden</strong> entegrasyonuna sahip otonom deniz aracı yazılım yığınıdır.
</p>

<p>
  <a href="#-hibrit-3-parkur-görev-mimarisi">Hibrit Otonomi</a> •
  <a href="#-uçtan-uca-simülasyon-raporu">Simülasyon Raporu</a> •
  <a href="#-costmap--geliştirilmiş-a-performans-analizi">Benchmark</a> •
  <a href="#-donanım-mimarisi--cad-blueprint">Donanım</a> •
  <a href="#-yazılım-yığını--modül-envanteri">Modüller</a> •
  <a href="#-hızlı-başlangıç-testler--ros2-bringup">Kurulum &amp; Çalıştırma</a>
</p>

</div>

---

## 🎯 Öne Çıkan Mühendislik Kabiliyetleri

| Kabiliyet | Teknik Yaklaşım | Doğrulanmış Sonuç |
| :--- | :--- | :--- |
| **Hibrit 3-Parkur Otonomi** | Parkur 1'de düşük gecikmeli **Geometri + PID** (arka planda sıcak Costmap), Parkur 2'de **Costmap2D + Geliştirilmiş A* + DWA**, Parkur 3'te **Hassas Yanaşma** | **3/3 kapı geçişi**, **0 çarpışma**, **0.55 m** final yanaşma hatası |
| **Deniz Ortamı Gürültü Bastırma** | RPLidar A3 için **Statistical Outlier Removal (SOR)** + **Zamansal Kalıcılık (Temporal Persistence)** + Costmap dinamik katman sönümleme (`decay`) | Dalga serpintisi ve hayalet yansımaların filtrelenmesi |
| **O(1) Maliyetli Geliştirilmiş A*** | Engel yakınlık cezası (`InflationLayer`) önceden hücre maliyetlerine işlenir; A* genişletmesinde sıfırdan mesafe hesaplanmaz | Saf Python/NumPy'da bile **DWA ~1.1 ms**, **Update+Infl ~13–19 ms** |
| **5-Durumlu Marine EKF** | `[x, y, ψ, v, ω]` durum vektörü, Joseph-form kovaryans güncellemesi ve Mahalanobis/Öklid LiDAR–Kamera füzyonu | Açı sarma (`[-π, π]`) korumalı sayısal kararlı durum kestirimi |
| **Diferansiyel T200 Kontrol** | Anti-windup & açılı PID + yaw öncelikli desatürasyon, deadband, slew-rate sınırlama ve 4S LiPo voltaj kompanzasyonu | **16.0V** nominal, **14.4V** RTH uyarısı, **13.6V** failsafe duruş |
| **Çift Çalışma Modu (ROS2 + Saf Python)** | `src/ida_ros2/` düğümleri ROS2 Humble'da native çalışır; ROS2 olmayan ortamlarda saf Python adaptörleriyle CI/test çalıştırılır | **93 / 93 birim & entegrasyon testi** + GitHub Actions CI |

---

## 🔀 Hibrit 3-Parkur Görev Mimarisi

> Detaylı tasarım ve durum geçiş analizi: **[docs/HYBRID_AUTONOMY.md](docs/HYBRID_AUTONOMY.md)**

KÖRFEZ, her parkurda tek tip ağır bir planlayıcı zorlamak yerine **görev profiline en uygun kontrol stratejisini** deterministik bir durum makinesi (`HybridAutonomyController`) üzerinden seçer:

1. **Parkur 1 — GN1 Şamandıra Kanalı (`GEOMETRIC_GATE`)**
   - Kırmızı (iskele) ve yeşil (sancak) şamandıralardan kapı merkezi ve geçiş açısı `GateDetector` ile hesaplanır; EMA yumuşatma ile dalga kaynaklı hedef zıplamaları bastırılır.
   - `HeadingPIDController` + `PIDController` ile deterministik ve sıfır gecikmeli kanal hizalaması yapılırken, ön sektörde yakın engel algılanırsa refleks güvenlik freni devreye girer.
   - **Sıfır Soğuk Başlangıç (Warm Costmap):** Parkur 1 boyunca motor komutlarını doğrudan geometri+PID üretse de `Costmap2D` arka planda sürekli beslenir; Parkur 2'ye geçildiği anda harita **hazır** olur.
2. **Parkur 2 — Engel Parkuru (`COSTMAP_ASTAR`)**
   - Arka planda ısınmış `Costmap2D` üzerine `EnhancedAStarPlanner` (global rota) ve `LocalObstacleAvoidance` (DWA yerel kaçınma) devralınır.
   - Dinamik engellerde milisaniye mertebesinde yerel manevra üretilir; rota kapandığında global A* yeniden planlama yapar.
3. **Parkur 3 — Hassas Liman Yanaşması (`PRECISION_DOCKING`)**
   - İki aşamalı yaklaşma koridoru, açı hizalama kontrolü ve ölü-bölge (deadband) kompanzasyonlu mikro itki ile minimum çarpma şiddetiyle duruş.

```mermaid
stateDiagram-v2
    [*] --> STANDBY: Sistem Başlatma & Watchdog OK
    STANDBY --> GEOMETRIC_GATE: Görev Emri (Parkur 1)
    note right of GEOMETRIC_GATE
        Geometri + EMA + PID
        + Arka Planda Sıcak Costmap
        + Yakın Mesafe Refleks Koruması
    end note
    GEOMETRIC_GATE --> COSTMAP_ASTAR: 3/3 GN1 Kapısı Geçildi (Parkur 2)
    note right of COSTMAP_ASTAR
        Sıcak Costmap2D + Enhanced A*
        + Vectorized DWA Local Planner
    end note
    COSTMAP_ASTAR --> PRECISION_DOCKING: Engel Bölgesi Geçildi (Parkur 3)
    PRECISION_DOCKING --> COMPLETED: Yanaşma & Duruş Tamamlandı
    GEOMETRIC_GATE --> EMERGENCY_STOP: Watchdog / Kritik Batarya / Geofence
    COSTMAP_ASTAR --> EMERGENCY_STOP: Watchdog / Kritik Batarya / Geofence
    PRECISION_DOCKING --> EMERGENCY_STOP: Watchdog / Kritik Batarya / Geofence
    COMPLETED --> [*]
```

---

## 📊 Uçtan Uca Simülasyon Raporu

`scripts/run_full_mission_sim.py` aracı; 3-DOF katamaran hidrodinamiği (`USVSimulator`), 180-ışınlı gürültülü LiDAR + dalga parıltısı (glint) aykırı değerleri, `SOR` + `TemporalPersistenceFilter`, `MarineEKF`, `HybridAutonomyController` ve `T200ThrusterMixer` bileşenlerini **tek kapalı döngüde** çalıştırır.

<div align="center">
  <img src="docs/reports/mission_sim_report.png" alt="KÖRFEZ 3-Parkur Uçtan Uca Simülasyon Raporu" width="96%" />
</div>

### Doğrulanmış Görev Karnesi (`--seed 42`)

| Metrik | Sonuç | Durum |
| :--- | :---: | :---: |
| **Parkur 1 — GN1 Kapı Geçişi** | `3 / 3` | ✅ |
| **Parkur 1 → 2 Geçişi (Warm Costmap)** | `Adım 272` (`536` sıcak hücre) | ✅ |
| **Parkur 2 → 3 Geçişi** | `Adım 573` | ✅ |
| **Minimum Engel Açıklığı** | `1.28 m` (güvenlik marjı `0.50 m`) | ✅ |
| **Çarpışma Sayısı** | `0` | ✅ |
| **Final Yanaşma Hatası / Açı / Hız** | `0.55 m` / `4.9°` / `0.13 m/s` | ✅ |
| **Toplam Görev Süresi** | `83.1 s` (`831` adım, `dt = 0.1 s`) | ✅ **PASS** |

---

## ⚡ Costmap + Geliştirilmiş A* Performans Analizi

> Detaylı analiz ve gerçek su ortamı stratejisi: **[docs/NAVIGATION.md](docs/NAVIGATION.md)**

Küresel yol planlayıcı (`EnhancedAStarPlanner`), engellerden güvenli marj bırakmak için aşağıdaki maliyet fonksiyonunu optimize eder:

$$f(n) = g(n) + h(n) + w_{\text{obs}} \cdot \hat{c}_{\text{costmap}}(n)$$

- **Neden Jetson Orin Nano CPU'sunu Yormaz?**
  1. **GPU / CPU Ayrımı:** YOLOv10s (TensorRT FP16) ve ZED 2i derinlik hesabı Jetson GPU üzerinde koşar; CPU navigasyon ve kontrol için boştur.
  2. **$O(1)$ Önceden Hesaplanmış Maliyet:** Engel uzaklık cezası $\hat{c}_{\text{costmap}}(n)$ her düğüm genişletmede sıfırdan hesaplanmaz; `InflationLayer` üzerinde önceden şişirilmiş `uint8` matrisinden tek bellek okumasıyla alınır.
  3. **Global / Local Frekans Ayrımı:** A* yalnızca rota başlangıcında veya yol kapandığında (~1–2 Hz) çalışır; anlık kaçınma 10–15 Hz'de çok küçük yerel pencerede çalışan DWA tarafından yürütülür.

### Tekrarlanabilir Benchmark Sonuçları (`python scripts/benchmark_navigation.py`)

*Saf Python 3.12 + NumPy ortamında (C++ / ROS2 Nav2 derlemesi olmadan), senaryo başına 5 çalıştırmanın ortalaması:*

| Senaryo | Izgara Boyutu | Şamandıra / Engel | Update + Inflation | A* Global Plan | Genişletilen Düğüm | Rota Uzunluğu | DWA Local |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `50×50m @ 0.20m` | `250×250` | `45` | `13.27 ms` | `107.53 ms` | `10,568` | `63.8 m` | **`1.22 ms`** |
| `100×100m @ 0.25m` | `400×400` | `90` | `18.76 ms` | `278.83 ms` | `19,513` | `134.1 m` | **`1.15 ms`** |
| `200×200m @ 0.50m` | `400×400` | `125` | `14.68 ms` | `52.71 ms` | `2,878` | `274.4 m` | **`1.02 ms`** |
| `100×100m @ 0.20m` | `500×500` | `90` | `27.46 ms` | `197.02 ms` | `17,343` | `133.2 m` | **`1.37 ms`** |

---

## 🛠 Donanım Mimarisi & CAD Blueprint

> Detaylı sistem topolojisi, TF2 ağacı ve güç izolasyonu: **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)** • **[docs/PROPULSION.md](docs/PROPULSION.md)**

<div align="center">
  <img src="docs/assets/korfez_hardware_blueprint.svg" alt="KÖRFEZ Katamaran İDA Donanım Blueprint" width="96%" />
</div>

| Alt Sistem | Bileşen | Teknik Spesifikasyon | Görev |
| :--- | :--- | :--- | :--- |
| **Gövde** | Çift Gövdeli Katamaran | `1.20 m` boy × `0.85 m` en · `18.0 kg` | Yüksek yanal stabilite ve düşük hidrodinamik sürükleme |
| **Yapay Zeka & Ana Bilgisayar** | **NVIDIA Jetson Orin Nano** | Ubuntu 22.04 LTS · ROS2 Humble · TensorRT FP16 | YOLOv10s, EKF, Costmap2D, A* / DWA, Görev Otonomisi |
| **Uçuş / Seyir Kontrolcüsü** | **Pixhawk 6C** | Dahili IMU + EKF stabilizasyon | Düşük seviye yönelim kestirimi ve PWM çıkışı |
| **Görsel Algılama** | **Stereolabs ZED 2i** | `1280×720 @ 30 FPS` · RGB-D | Şamandıra renk/derinlik tespiti ve kapı merkezleme |
| **Lazer Tarayıcı** | **RPLidar A3** | `360°` · `0.2–25.0 m` · `10 Hz` | 2B engel tespiti, SOR + zamansal filtre beslemesi |
| **İtki Sistemi** | **2× BlueRobotics T200** | `5.1 kgf @ 16V` · `0.60 m` motor açıklığı · `1100–1900 µs` | Diferansiyel sürüş, deadband & slew-rate korumalı kontrol |
| **Güç & Güvenlik** | **4S LiPo + İzole DC-DC + Kill Switch** | `16.0V` nominal · `14.4V` RTH · `13.6V` failsafe | Motor akım sıçramalarından izole sensör/hesaplama beslemesi |

---

## 🧩 Yazılım Yığını & Modül Envanteri

```mermaid
graph LR
    subgraph SENS["Sensörler & Algılama (ida_perception)"]
        L["RPLidar A3 /scan"] --> SOR["SOR + Temporal Filter"]
        Z["ZED 2i /zed2i/buoys"] --> GD["GateDetector"]
        I["IMU / GPS"] --> EKF["5-State MarineEKF"]
        SOR --> FUS["SensorFusionTracker"]
        GD --> FUS
    end

    subgraph NAV["Navigasyon & Görev (ida_navigation + ida_mission)"]
        FUS --> CM["Costmap2D + InflationLayer"]
        EKF --> HYB["HybridAutonomyController"]
        GD --> HYB
        CM --> AS["EnhancedAStarPlanner"]
        AS --> DWA["LocalObstacleAvoidance"]
        DWA --> HYB
        WD["SafetyWatchdog"] --> HYB
    end

    subgraph CTRL["Kontrol & İcra (ida_control)"]
        HYB --> PID["PID + HeadingPID"]
        PID --> MIX["T200ThrusterMixer"]
        MIX --> T200["2× T200 PWM (1100-1900 µs)"]
    end

    style CM fill:#0F294A,stroke:#00E5FF,color:#fff
    style HYB fill:#1E1B4B,stroke:#A78BFA,color:#fff
    style MIX fill:#064E3B,stroke:#00FF9C,color:#fff
```

| Paket | Modüller | Temel Sınıflar / İşlevler |
| :--- | :--- | :--- |
| **[`src/ida_perception`](src/ida_perception/)** | `lidar_filter.py`, `buoy_detector.py`, `ekf_fusion.py` | `LidarScan`, `polar_to_cartesian`, `StatisticalOutlierRemoval`, `TemporalPersistenceFilter`, `GateDetector`, `MarineEKF`, `SensorFusionTracker` |
| **[`src/ida_navigation`](src/ida_navigation/)** | `costmap.py`, `astar.py`, `local_planner.py` | `Costmap2D`, `InflationLayer`, `EnhancedAStarPlanner`, `PlanResult`, `LocalObstacleAvoidance` |
| **[`src/ida_control`](src/ida_control/)** | `pid.py`, `thruster_mixer.py`, `usv_simulator.py` | `PIDController`, `HeadingPIDController`, `T200ThrusterMixer`, `estimate_thrust_kgf`, `USVSimulator` |
| **[`src/ida_mission`](src/ida_mission/)** | `state_machine.py`, `mission_profiles.py`, `hybrid_autonomy.py` | `MissionStateMachine`, `SafetyWatchdog`, `Geofence`, `BuoyChannelMission`, `ObstacleAvoidanceMission`, `AutonomousDockingMission`, `HybridAutonomyController` |
| **[`src/ida_ros2`](src/ida_ros2/)** | `perception_node.py`, `navigation_node.py`, `control_node.py` | `KorfezPerceptionNode`, `KorfezNavigationNode`, `KorfezControlNode` (`ROS2_AVAILABLE` korumalı) |

---

## 🤖 ROS2 Humble Topolojisi & Gazebo Garden Simülasyonu

### ROS2 Düğüm ve Topic Matrisi (`korfez_autonomy`)

| Düğüm | Abonelikler (Subscriptions) | Yayınlar (Publishers) |
| :--- | :--- | :--- |
| **`korfez_perception_node`** | `/scan`, `/imu/data`, `/zed2i/buoys` | `/korfez/filtered_obstacles`, `/korfez/odometry`, `/korfez/active_gate` |
| **`korfez_navigation_node`** | `/korfez/filtered_obstacles`, `/korfez/odometry`, `/goal_pose` | `/korfez/global_path`, `/cmd_vel` |
| **`korfez_control_node`** | `/cmd_vel`, `/korfez/odometry`, `/battery_state` | `/thrusters/pwm` |

### Gazebo Garden / Ignition SDF 1.9 Dünyası

- **Araç Modeli:** [simulation/models/korfez/model.sdf](simulation/models/korfez/model.sdf) — 18.0 kg katamaran, 2× `gz::sim::systems::Thruster`, `rgbd_camera` (ZED 2i), `gpu_lidar` (RPLidar A3), `imu`, `navsat` (GPS).
- **Yarışma Sahası:** [simulation/worlds/teknofest_ida_arena.sdf](simulation/worlds/teknofest_ida_arena.sdf) — 40×40 m geofenced su alanı (`1025 kg/m³` kaldırma kuvveti, DART 250 Hz fizik), Parkur 1 (3× 4.0 m kırmızı/yeşil GN1 kapısı), Parkur 2 (5 engel), Parkur 3 (3 bölmeli yanaşma iskelesi).
- Detaylı simülasyon rehberi: **[simulation/README.md](simulation/README.md)**.

---

## 🚀 Hızlı Başlangıç, Testler & ROS2 Bringup

### 1️⃣ Saf Python Kurulumu, Testler & Benchmark (ROS2 Gerektirmez)

```bash
git clone https://github.com/bahattinyunus/teknofest-insansiz-deniz-araci-korfez.git
cd teknofest-insansiz-deniz-araci-korfez
pip install -r requirements.txt

# Tüm birim ve entegrasyon testlerini çalıştır (93 test)
python -m pytest -v

# Uçtan uca 3-parkur kapalı döngü görev simülasyonu ve rapor üretimi
python scripts/run_full_mission_sim.py --no-show --output-plot docs/reports/mission_sim_report.png

# Costmap + Enhanced A* + DWA CPU/gecikme benchmark'ı
python scripts/benchmark_navigation.py

# Telemetri özeti ve grafik dışa aktarımı
python scripts/telemetry_viewer.py --input docs/reports/sim_telemetry_001.csv --no-show
```

### 2️⃣ ROS2 Humble Workspace Derleme & Bringup (Ubuntu 22.04 / Jetson Orin Nano)

```bash
mkdir -p ~/ida_ws/src && cd ~/ida_ws/src
git clone https://github.com/bahattinyunus/teknofest-insansiz-deniz-araci-korfez.git korfez_autonomy
cd ~/ida_ws
rosdep install -i --from-path src --rosdistro humble -y
colcon build --symlink-install
source install/setup.bash

# KÖRFEZ otonomi yığınını başlat
ros2 launch korfez_autonomy korfez_bringup.launch.py use_sim_time:=false
```

### 3️⃣ Gazebo Garden Yarışma Sahasını Başlatma

```bash
export GZ_SIM_RESOURCE_PATH="$(pwd)/simulation/models:${GZ_SIM_RESOURCE_PATH}"
gz sim simulation/worlds/teknofest_ida_arena.sdf
```

---

## 📁 Proje Yapısı

```text
teknofest-insansiz-deniz-araci-korfez/
├── .github/workflows/ci.yml              # GitHub Actions CI (Python 3.10 & 3.12)
├── config/
│   ├── params.yaml                       # Algılama, navigasyon, PID, T200, batarya & geofence
│   └── nav2_costmap.yaml                 # ROS2 Nav2 Global/Local Costmap + Smac2D + DWB
├── docs/
│   ├── ARCHITECTURE.md                   # ROS2 topic/TF2 ağacı, donanım & Jetson checklist
│   ├── HYBRID_AUTONOMY.md                # Hibrit 3-parkur stratejisi & warm costmap analizi
│   ├── NAVIGATION.md                     # Costmap2D, O(1) inflation, A* & CPU analizi
│   ├── PERCEPTION.md                     # YOLOv10s FP16, SOR, temporal filtre & Marine EKF
│   ├── PROPULSION.md                     # PID anti-windup, T200 mikser & 3-DOF katamaran
│   ├── assets/                           # Vektörel SVG hero banner ve donanım CAD blueprint
│   └── reports/                          # Kapalı döngü simülasyon & telemetri raporları
├── launch/
│   └── korfez_bringup.launch.py          # ROS2 Humble sistem başlatma dosyası
├── scripts/
│   ├── run_full_mission_sim.py           # Uçtan uca 3-parkur görev simülatörü
│   ├── benchmark_navigation.py           # Costmap + A* + DWA gecikme benchmark'ı
│   ├── telemetry_viewer.py               # Headless CLI telemetri analiz aracı
│   └── setup.sh                          # Ubuntu 22.04 ROS2 Humble kurulum betiği
├── simulation/
│   ├── README.md                         # Gazebo Garden çalıştırma rehberi
│   ├── models/korfez/                    # SDF 1.9 katamaran modeli (model.sdf & model.config)
│   └── worlds/teknofest_ida_arena.sdf    # TEKNOFEST 3-parkur yarışma dünyası
├── src/
│   ├── ida_perception/                   # Lidar SOR/temporal, buoy/gate detector, Marine EKF
│   ├── ida_navigation/                   # Costmap2D, InflationLayer, Enhanced A*, DWA
│   ├── ida_control/                      # PID, HeadingPID, T200ThrusterMixer, USVSimulator
│   ├── ida_mission/                      # FSM, SafetyWatchdog, MissionProfiles, HybridAutonomy
│   └── ida_ros2/                         # ROS2 Humble düğüm sarmalayıcıları
├── tests/                                # 7 test modülü · 93 birim & entegrasyon testi
├── package.xml                           # ROS2 ament_python (format 3) manifesti
├── pyproject.toml                        # Python paket & pytest yapılandırması
└── requirements.txt                      # Bağımlılıklar
```

---

## 📚 Dokümantasyon Merkezi

| Doküman | İçerik |
| :--- | :--- |
| **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)** | ROS2 Humble düğüm/topic grafiği, REP-105 TF2 ağacı, güç izolasyonu ve Jetson saha kontrol listesi |
| **[docs/HYBRID_AUTONOMY.md](docs/HYBRID_AUTONOMY.md)** | Parkur 1 (Geometri+PID + Warm Costmap) → Parkur 2 (A*+DWA) → Parkur 3 (Yanaşma) mimarisi |
| **[docs/NAVIGATION.md](docs/NAVIGATION.md)** | 2 katmanlı Costmap2D, O(1) inflation, Geliştirilmiş A* ve Jetson Orin Nano CPU analizi |
| **[docs/PERCEPTION.md](docs/PERCEPTION.md)** | ZED 2i + YOLOv10s FP16, deniz LiDAR gürültü filtreleme (SOR + temporal) ve 5-durumlu Marine EKF |
| **[docs/PROPULSION.md](docs/PROPULSION.md)** | Anti-windup PID, T200 diferansiyel mikser, voltaj kompanzasyonu ve 3-DOF katamaran dinamiği |
| **[simulation/README.md](simulation/README.md)** | Gazebo Garden SDF 1.9 katamaran modeli, sensör topic'leri ve yarışma sahası koordinatları |

---

## 📅 Proje Takvimi (Roadmap)

- [x] **Faz 1:** Sistem Mimarisi, Donanım Seçimi & Güç İzolasyon Tasarımı
- [x] **Faz 2:** Gazebo Garden SDF 1.9 Katamaran Modeli & 3-Parkur Yarışma Sahası
- [x] **Faz 3:** Çekirdek Otonomi Yığını, Hibrit 3-Parkur Kontrolcüsü, ROS2 Düğümleri & 93 Testlik CI Doğrulaması
- [ ] **Faz 4:** Gerçek Su Saha Testleri, Sensör Kalibrasyonu, Dalga/Yansıma Filtre İnce Ayarı & Yarışma Optimizasyonu

---

## 🤝 Katkı (Contribution)

Pull request göndererek, issue açarak veya simülasyon/saha geri bildirimlerinizi paylaşarak projeye katkıda bulunabilirsiniz.

---

<div align="center">
  <p><i>Milli Teknoloji Hamlesi yolunda, denizlerin otonom muhafızı...</i> 🇹🇷</p>
</div>

---

<!-- ARAT-DYNAMICS-BRAND -->
<div align="center">

<a href="https://github.com/ARAT-DYNAMICS">
  <img src="https://img.shields.io/badge/ARAT_DYNAMICS-ENGINEERING%20%26%20OPEN%20SOURCE-0B1F3A?style=for-the-badge" alt="Arat Dynamics" />
</a>

<br/><br/>

<img src="https://img.shields.io/badge/PROJECT%20FOCUS-TEKNOFEST-163A5F?style=for-the-badge" alt="Project focus: TEKNOFEST" />
<img src="https://img.shields.io/badge/OPEN%20SOURCE-ARAT%20DYNAMICS-8B6F47?style=for-the-badge" alt="Open source by Arat Dynamics" />

<br/><br/>

<sub><strong>BUILDING WHAT COMES NEXT</strong></sub><br/>
<sub>Designed &amp; engineered by</sub><br/>
<a href="https://github.com/ARAT-DYNAMICS"><strong>Arat Dynamics</strong></a>
&nbsp;&middot;&nbsp;
<strong>Bahattin Yunus ÇETİN</strong>

</div>
<!-- /ARAT-DYNAMICS-BRAND -->
