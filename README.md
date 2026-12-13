<!-- TEKNOFEST-REPOSITORY-NAME:START -->
> **Canonical repository:** `teknofest-insansiz-deniz-araci-korfez`
<!-- TEKNOFEST-REPOSITORY-NAME:END -->

<p align="center">
  <a href="https://www.teknofest.org/">
    <img src="https://img.shields.io/badge/TEKNOFEST_PROJECT-ARAT_DYNAMICS-0B3D91?style=for-the-badge" alt="TEKNOFEST Project by Arat Dynamics" />
  </a>
</p>

<div align="center">

# 🌊 SUNGUR-D: OTONOM İNSANSIZ DENİZ ARACI
### 🚀 TEKNOFEST İnsansız Deniz Aracı (İDA) Komuta Merkezi

[![ROS2 Humble](https://img.shields.io/badge/ROS2-Humble-blue?style=for-the-badge&logo=ros)](https://docs.ros.org/en/humble/index.html)
[![Python 3.10](https://img.shields.io/badge/Python-3.10-yellow?style=for-the-badge&logo=python)](https://www.python.org/)
[![NVIDIA Jetson](https://img.shields.io/badge/Hardware-NVIDIA_Jetson-green?style=for-the-badge&logo=nvidia)](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/)
[![License: MIT](https://img.shields.io/badge/License-MIT-red.svg?style=for-the-badge)](https://opensource.org/licenses/MIT)

*"Denizlerin Otonom Muhafızı: Algıla, Karar Ver, Uygula. Sadece bir araç değil, suyun üzerindeki irademiz."*

> [!NOTE]
> **PROJE VİZYONU:** Bu çalışma, sadece bir yarışma projesi değil; otonom sistemlerin karmaşık deniz ekosistemlerinde nasıl bir 'bilinç' geliştirebileceğinin teknik bir manifestosudur. Algoritmalarımız soğuk matematiksel işlemlerden ibaret değil, her şamandıra geçişinde vatanın denizlerine bırakılan birer dijital imzadır.

---

[📖 Dokümantasyon](docs/) | [🏛 Mimari](docs/ARCHITECTURE.md) | [🔀 Hibrit Otonomi](docs/HYBRID_AUTONOMY.md) | [🧠 Algılama](docs/PERCEPTION.md) | [🗺 Navigasyon](docs/NAVIGATION.md) | [⚙️ İtki](docs/PROPULSION.md) | [💻 Kaynak Kod](src/)

</div>

## ⚡ Operasyonel Kontrol Paneli (Dashboard)

```text
[SYSTEM STATUS: ELITE / OVERDRIVE]
[PERCEPTION: ONLINE] >> ZED2i Stereo Vision / RPLidar A3 - "Gözlerimiz keskin, algılarımız derin."
[NAVIGATION: ONLINE] >> A* Dynamic Path Planning - "Hata payı sıfır, rota net."
[PROPULSION: READY]  >> BlueRobotics T200 Dual Configuration - "Sessiz ve güçlü."
[MISSION: STANDBY]   >> TEKNOFEST 2025 Mission Profiles - "Zafere odaklı."
```

---

## 🏗 Sistem Mimarisi (Topoloji)

Aşağıdaki diyagram, aracın bilişsel mimarisini ve veri akış şemasını temsil etmektedir:

```mermaid
graph TD
    subgraph "ALGILAMA (Perception)"
        ZED["ZED2i Stereo Camera"] --> YOLO["YOLOv10 / TensorRT"]
        LIDAR["RPLidar A3"] --> SLAM["Fast-SLAM / Gmapping"]
    end

    subgraph "KARAR MEKANİZMASI (Cognitive Core)"
        YOLO --> NAV["Dynamic Path Planner (A*)"]
        SLAM --> NAV
        NAV --> MISSION["Mission Manager"]
    end

    subgraph "KONTROL & İCRA (Actuation)"
        MISSION --> PID["PID Controller"]
        PID --> THRUST["Thruster Management System"]
        THRUST --> T200["T200 Brushless Thrusters"]
    end

    style ZED fill:#1a2b3c,stroke:#00d2ff,color:#fff
    style NAV fill:#2d1a3c,stroke:#ff00d2,color:#fff
    style T200 fill:#1a3c22,stroke:#00ff8c,color:#fff
```

---

## 🌌 Bilişsel Mimari (Cognitive Architecture)

Bir İDA'nın hayatta kalması, veriyi ne kadar hızlı "anlamlandırdığına" bağlıdır. Bizim sistemimiz sadece "görmez", "idrak eder".

*   **Algısal Katman:** Stereo kameralardan gelen derinlik haritası, bir insanın mekânsal farkındalığına eşdeğer bir hassasiyetle işlenir.
*   **Sentetik Zeka:** YOLOv10'un nöral ağları, her bir pikseli potansiyel bir risk veya fırsat olarak değerlendirir.
*   **Otonom İrade:** Karar mekanizmamız, sadece engelden sakınmakla kalmaz; aynı zamanda enerji optimizasyonu ve görev önceliği arasında dinamik bir denge kurar.

### 📊 Operasyonel İş Akışı (Sequence)
```mermaid
sequenceDiagram
    participant S as Sensörler (ZED/Lidar)
    participant P as Algılama (YOLOv10)
    participant N as Navigasyon (A*)
    participant C as Kontrol (PID)
    participant A as İcra (Motorlar)

    S->>P: Ham Veri Aktarımı (RGB-D / Scan)
    P->>N: Nesne Koordinatları & Derinlik Bilgisi
    Note right of N: f(n) = g(n) + h(n) Maliyet Analizi
    N->>C: Hedef Hız & Açı (Setpoint)
    C->>A: PWM Sinyalleri (Thrust)
    A-->>S: Hareket Geri Bildirimi
```

### 🧠 Görev Durum Makinesi (State Machine)
```mermaid
stateDiagram-v2
    [*] --> Standby: Sistem Başlatma
    Standby --> Searching: Görev Emri
    Searching --> Navigation: Engel Tespiti Yok
    Searching --> ObstacleAvoidance: Engel Tespit Edildi
    ObstacleAvoidance --> Navigation: Yol Temiz
    Navigation --> MissionTask: Hedef Bölgeye Varış
    MissionTask --> Returning: Görev Tamamlandı
    Returning --> [*]: Final Stop
```

---

## 🛠 Teknik Spesifikasyonlar

### 🧠 Yazılım Yığını (Software Stack)
*   **İşletim Sistemi:** Ubuntu 22.04 LTS (Real-time Kernel)
*   **Middleware:** ROS2 Humble Hawksbill
*   **Görüntü İşleme:** YOLOv10 (Object Detection), OpenCV (Classical Vision)
*   **Simülasyon:** Gazebo Garden / Ignition
*   **İletişim:** Fast-DDS

### 🔋 Donanım Bileşenleri (Hardware)
| Birim | Bileşen | Fonksiyon |
| :--- | :--- | :--- |
| **Compute Engine** | NVIDIA Jetson Orin Nano | Yapay Zeka & Sensör Füzyonu |
| **Flight Controller** | Pixhawk 6C | IMU & EKF Stabilizasyonu |
| **Visual Sensor** | ZED 2i | Derinlik Algılama & SLAM |
| **Range Finder** | RPLidar A3 | 25m Menzilli Engel Sakınma |
| **Thrusters** | 2x BlueRobotics T200 | Diferansiyel İtki Sistemi |

---

## 🏁 Görev Profilleri

### 1️⃣ Otonom Seyir & Şamandıra Takibi
Kırmızı ve yeşil şamandıralar arasından en kısa rotayla geçiş. Lidar ve Kameradan gelen veri füzyonu ile kapı merkezleme.

### 2️⃣ Dinamik Engel Sakınma
Yol üzerindeki statik ve hareketli engellerin tespiti, Costmap üzerinde işaretlenmesi ve real-time rota güncellenmesi.

### 3️⃣ Hassas Liman Yanaşması
QR kod veya sembol tanıma algoritmaları ile belirlenen iskeleye çarpma şiddeti minimum olacak şekilde otonom yanaşma.

---

## 📂 Proje Yapısı (Repository Structure)

```text
teknofest_insansiz_deniz_araci/
├── src/
│   ├── ida_navigation/      # 2-katmanlı Costmap, O(1) Inflation, Enhanced A* & Local Planner
│   ├── ida_perception/      # SOR & Zamansal Lidar Filtresi, 5-Durumlu Marine EKF, Şamandıra Kapı Tespiti
│   ├── ida_control/         # Anti-Windup PID, T200 Diferansiyel Mikser, 3-DOF Katamaran Simülatörü
│   ├── ida_mission/         # Hibrit Görev Mimarisi, Durum Makinesi, Safety Watchdog, Batarya & Geofence
│   ├── ida_ros2/            # ROS2 Humble düğüm sarmalayıcıları ve topic/TF2 köprüleri
│   └── ida_description/     # URDF / Gövde tanımları
├── launch/                  # ROS2 Humble bringup ve simülasyon başlatma dosyaları
├── simulation/              # Gazebo Garden dünyaları, parkur modelleri ve simülasyon yapılandırmaları
├── config/
│   ├── params.yaml          # Merkezi algılama, navigasyon, kontrol ve görev parametreleri
│   └── nav2_costmap.yaml    # ROS2 Nav2 uyumlu global/local costmap yapılandırması
├── docs/
│   ├── ARCHITECTURE.md      # Uçtan uca ROS2 topic/TF ağacı, donanım & güç izolasyonu, Jetson dağıtımı
│   ├── HYBRID_AUTONOMY.md   # Parkur 1/2/3 Hibrit Görev Mimarisi ve gerçek su gürültü korumaları
│   ├── NAVIGATION.md        # Costmap, Enhanced A*, Jetson CPU analizi ve gerçek su değerlendirmeleri
│   ├── PERCEPTION.md        # ZED 2i/YOLOv10, Lidar SOR, Marine EKF ve kapı tespiti
│   ├── PROPULSION.md        # PID, T200 mikser (deadband/slew-rate/voltaj) ve 3-DOF dinamik model
│   └── reports/             # Simülasyon telemetri kayıtları ve analiz grafikleri
├── scripts/
│   ├── run_full_mission_sim.py  # Parkur 1-2-3 uçtan uca Hibrit Otonomi tam görev simülasyonu
│   ├── benchmark_navigation.py  # Enhanced A* + Costmap performans ve gecikme kıyaslama aracı
│   ├── telemetry_viewer.py      # Simülasyon telemetri görselleştirme aracı
│   └── setup.sh                 # Ortam kurulum betiği
└── tests/                   # Birim ve entegrasyon test paketi (pytest)
```

---

## 🚀 Hızlı Başlangıç (Quick Start)

### 📦 Depoyu Klonlayın & Yapılandırın
```bash
# Workspace kurulumu
mkdir -p ~/ida_ws/src
cd ~/ida_ws/src
git clone https://github.com/bahattinyunus/teknofest_insansiz_deniz_araci.git .

# Bağımlılıkları yükleyin
cd ..
rosdep install -i --from-path src --rosdistro humble -y

# Derleme
colcon build --symlink-install
source install/setup.bash
```

### 🧪 Test & Benchmark

Algoritmalar (algılama filtreleri, Marine EKF, Costmap + Enhanced A*, PID + T200 mikser ve görev güvenlik katmanı) simülasyon ortamında birim ve entegrasyon testleriyle doğrulanmaktadır:

```bash
# Tüm birim ve entegrasyon testlerini çalıştırın
pytest

# Ayrıntılı test çıktısı için
pytest -v

# Enhanced A* + 2-katmanlı Costmap gecikme ve düğüm genişletme benchmark'ı
python scripts/benchmark_navigation.py
```

### 🌊 Uçtan Uca Simülasyon & ROS2 Bringup

Parkur 1 (GN1 Şamandıra Kanalı), Parkur 2 (Engel Parkuru) ve Parkur 3 (Hassas Yanaşma) aşamalarını kapsayan [Hibrit Görev Mimarisi](docs/HYBRID_AUTONOMY.md) tek komutla uçtan uca doğrulanabilir:

```bash
# Başsız (headless / CI uyumlu) uçtan uca tam görev simülasyonu
python scripts/run_full_mission_sim.py --no-show

# ROS2 Humble üzerinde SUNGUR-D düğümlerini başlatma (launch/ ve src/ida_ros2/)
source install/setup.bash
ros2 launch launch/sungur_bringup.launch.py
```

> Detaylı ROS2 topic/TF2 topolojisi, donanım/güç izolasyonu ve Jetson Orin Nano saha kurulumu için [Sistem Mimarisi](docs/ARCHITECTURE.md) dokümanını inceleyin.

---

## 🏛 Mühendislik Felsefesi (Engineering Philosophy)

Bu proje, sadece bir yarışma gereksinimi değil, otonom sistemlerin deniz ekosistemlerindeki varlığına dair teknik bir önermedir. "SUNGUR-D"nin arkasındaki üç temel sütun şunlardır:

### 1️⃣ Stratejik Mükemmeliyet (Strategic Excellence)
Teknofest ekosisteminde başarı, sadece kodun çalışmasıyla değil, sistemin profesyonel bir disiplinle sunulmasıyla gelir. Bu depo; modüler mimari, derinlemesine dokümantasyon ve standartlara uygun (ROS2/Python) yapısıyla, mühendislik ciddiyetini en üst perdeden temsil eder. **"Girilmemiş her dizin, yazılmamış her satır dokümantasyon; potansiyel bir risk faktörüdür."**

### 2️⃣ Bilişsel Entegrasyon (Cognitive Integration)
Aracımız sadece "görmez", çevresini "idrak eder". Stereo görme ve Lidar verilerinin **EKF (Extended Kalman Filter)** ile füzyonlanması, bir canlının mekânsal farkındalığına eşdeğer bir algı düzeyi hedefler. Algoritmalarımız soğuk matematiksel işlemlerden ziyade, suyun üzerindeki kolektif irademizin dijital yansımasıdır.

### 3️⃣ Veri Temelli Evrim (Data-Driven Evolution)
Projemiz "yaşayan" bir sistemdir. Entegre telemetri araçlarımız ve simülasyon kayıtlarımız sayesinde, her operasyon bir öğrenme sürecine dönüşür. **"Ölçemediğiniz hiçbir şeyi kontrol edemezsiniz."** ilkesiyle, sistemimizin her hareketini analiz ediyor ve optimize ediyoruz.

---

### 🗺 Navigasyon Tasarımı (Global Planner)
Küresel yol planlama için özelleştirilmiş **A*** algoritması kullanılmaktadır. Hedef fonksiyonumuz, aracın engellerden maksimum mesafede kalmasını sağlar:

$$f(n) = g(n) + h(n) + \text{weight} \cdot \text{distance\_to\_obstacle}^{-1}$$

Detaylı analiz için [Navigasyon Dokümanı](docs/NAVIGATION.md) sayfasını ziyaret edin.

---

## 📅 Proje Takvimi
- [x] **Faz 1:** Sistem Mimarisi & Donanım Seçimi
- [x] **Faz 2:** Simülasyon Ortamının Hazırlanması
- [/] **Faz 3:** Otonom Seyir Algoritmalarının Geliştirilmesi *(Çekirdek algılama, navigasyon, kontrol ve görev algoritmaları simülasyon ortamında doğrulandı)*
- [ ] **Faz 4:** Gerçek Su Saha Testleri, Donanım Kalibrasyonu & Algoritma Optimizasyonu

---

## 👨‍💻 Proje Sorumlusu / Project Lead

<div align="left">

**Bahattin Yunus Çetin**  
*IT Architect | Öğrenci (Trabzon Of)*

Bu proje, Bahattin Yunus Çetin tarafından geliştirilmekte ve yönetilmektedir.

[![GitHub](https://img.shields.io/badge/GitHub-bahattinyunus-black?style=for-the-badge&logo=github)](https://github.com/bahattinyunus)
[![LinkedIn](https://img.shields.io/badge/LinkedIn-Bahattin%20Yunus%20Çetin-blue?style=for-the-badge&logo=linkedin)](https://www.linkedin.com/in/bahattinyunus/)

</div>

## 🤝 Katkı (Contribution)
Pull request göndererek veya issue açarak projeye destek olabilirsiniz!

---

<div align="center">
    <p><i>Milli Teknoloji Hamlesi yolunda, denizlerin efendisi olmak için...</i> 🇹🇷</p>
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
