# 🔀 Hibrit Görev Mimarisi (Hybrid Autonomy Architecture)

> [!NOTE]
> **Doğrulama Durumu:** Bu dokümanda açıklanan Hibrit Görev Mimarisi (`src/ida_mission/hybrid_autonomy.py`) ve üç parkuru uçtan uca kapsayan tam görev simülasyonu (`scripts/run_full_mission_sim.py`) **simülasyon ortamında** doğrulanmıştır (Faz 3). Gerçek su koşullarında parametre ince ayarı ve saha doğrulaması **Faz 4** kapsamında gerçekleştirilecektir.

---

## 🎯 Neden Hibrit Mimari?

TEKNOFEST İnsansız Deniz Aracı (İDA) yarışması, birbirinden farklı algısal ve kinematik gereksinimlere sahip üç ardışık parkurdan oluşur:

1. **Parkur 1 (GN1 Şamandıra Kanalı):** Kırmızı-yeşil şamandıra kapıları arasından hızlı, pürüzsüz ve deterministik geçiş.
2. **Parkur 2 (Engel Parkuru):** Yoğun statik/dinamik engeller arasında küresel rota planlama ve yerel engel sakınma.
3. **Parkur 3 (Hassas Yanaşma):** Düşük hızda, yüksek konum ve baş açısı hassasiyetiyle hedef iskeleye yumuşak yanaşma.

Tek bir planlama paradigmasının (ör. tüm parkurlarda yalnızca A* + Costmap veya yalnızca reaktif PID) kullanılması gereksiz gecikme, ızgara kuantizasyon salınımı ya da karmaşık engellerde yerel minimuma sıkışma sorunlarına yol açar. **SUNGUR-D Hibrit Görev Mimarisi**, her parkur için en uygun kontrol stratejisini seçerken arka planda tüm algılama ve haritalama katmanlarını sürekli güncel tutar.

```mermaid
flowchart TD
    SENS["Sensörler<br/>(ZED 2i + RPLidar A3 + Pixhawk 6C IMU/GPS)"] --> PERC["Algılama Katmanı<br/>(SOR + Temporal Persistence + Marine EKF + Kapı Tespiti)"]
    PERC --> CM_BG["Arka Plan Costmap2D<br/>(Sürekli Sıcak / Warm Update)"]
    PERC --> EXEC["Hibrit Otonomi Yürütücüsü<br/>(src/ida_mission/hybrid_autonomy.py)"]
    CM_BG --> EXEC

    EXEC -->|"Parkur 1: GN1 Kanalı"| M1["Doğrudan Geometri + Lidar + IMU + PID<br/>(EMA Kapı Merkezi + Düşük Gecikme)"]
    EXEC -->|"Parkur 2: Engel Parkuru"| M2["Costmap2D + Enhanced A* + DWA Local Planner<br/>(Sıfır Soğuk Başlangıç Gecikmesi)"]
    EXEC -->|"Parkur 3: Hassas Yanaşma"| M3["Hassas Yanaşma Kontrolörü<br/>(Koridor Hizalama + Yavaşlatılmış Mikro-İtki)"]

    M1 --> GUARD["Yakın Mesafe Refleks Koruması<br/>(Reactive Reflex Guard & Safety Watchdog)"]
    M2 --> GUARD
    M3 --> GUARD

    GUARD --> CTRL["PID + T200 Diferansiyel Mikser<br/>(Deadband + Slew-Rate + Voltaj Kompanzasyonu)"]
```

---

## 1️⃣ Parkur 1: GN1 Şamandıra Kanalı (Doğrudan Geometri + Lidar + IMU + PID)

### Neden Doğrudan Geometrik Takip?
Parkur 1'de görev, kırmızı (iskele) ve yeşil (sancak) şamandıra çiftlerinin oluşturduğu kapıların merkezinden en kararlı ve hızlı şekilde geçmektir. Bu aşamada tam küresel ızgara araması (A*) yerine doğrudan geometrik yaklaşım tercih edilir:

- **Ultra Düşük Gecikme:** Kapı orta noktası $\mathbf{p}_{\text{mid}} = \frac{\mathbf{p}_{\text{red}} + \mathbf{p}_{\text{green}}}{2}$ ve hedef baş açısı $\psi_{\text{hedef}} = \text{atan2}(y_{\text{mid}} - y,\; x_{\text{mid}} - x)$ doğrudan analitik olarak hesaplanır; ızgara çözünürlüğü ($0.25\text{ m}$) kaynaklı merdiven etkisi oluşmaz.
- **Deterministik Davranış:** Aynı sensör girdisi her zaman aynı yönelim ve itki komutunu üretir; ani rota sıçramaları (*path flipping*) yaşanmaz.
- **Saha Ayarı Kolaylığı:** Yarışma günü rüzgar veya dalga durumuna göre yalnızca ileri hız hedefi ve PID kazançları (`config/params.yaml`) ayarlanarak hızlı kalibrasyon yapılır.
- **IMU/EKF Destekli Yönelim Kararlılığı:** 5-durumlu Marine EKF (`src/ida_perception/ekf_fusion.py`) üzerinden gelen baş açısı $\psi$ ve dönüş hızı $\omega$, geçici kamera kayıplarında dahi aracın kanal eksenini korumasını sağlar.

### 🔥 Sıcak Arka Plan Costmap (Zero Cold-Start Delay)
Parkur 1 sırasında direksiyon komutları doğrudan geometrik PID üzerinden üretilse de **Costmap2D (`src/ida_navigation/costmap.py`) pasif bırakılmaz**:

- Filtrelenmiş RPLidar A3 taramaları her döngüde arka planda dinamik katmana (*Dynamic Layer*) yazılır ve $O(1)$ şişirme haritası (*Inflation Layer*) güncel tutulur.
- Bu sayede araç Parkur 1'den Parkur 2'ye geçtiği anda Costmap zaten çevredeki engellerle doludur; **soğuk başlangıç (*cold-start*) gecikmesi sıfırdır** ve ilk planlama çevriminde güvenli küresel rota üretilir.

---

## 2️⃣ Parkur 2: Engel Parkuru (Costmap2D + Enhanced A* + DWA Local Planner)

Araç GN1 şamandıra kanalını tamamlayıp engel bölgesine girdiğinde (veya algılama katmanı kanal dışında yoğun engel kümesi tespit ettiğinde), Hibrit Otonomi Yürütücüsü kesintisiz biçimde **Costmap2D + Enhanced A* + DWA Local Planner** moduna geçiş (*handoff*) yapar:

1. **Kesintisiz Geçiş (Seamless Handoff):**
   - Önceki modun PID integral birikimleri sıfırlanarak geçiş anında ani tork sıçraması (*bumpless transfer*) engellenir.
   - Arka planda sıcak tutulan `Costmap2D` üzerinden anında ilk **Enhanced A*** küresel rotası çıkarılır.
2. **Enhanced A* Küresel Planlayıcı (`src/ida_navigation/astar.py`):**
   - Maliyet fonksiyonu $f(n) = g(n) + h(n) + w(n)$ ile engellerden güvenli açıklık (*clearance*) bırakarak dar geçitlerin ortasından geçen rotalar üretir.
   - Olay tetiklemeli / düşük frekanslı (~1–2 Hz) çalışarak Jetson Orin Nano CPU yükünü düşük tutar.
3. **DWA / Reaktif Yerel Planlayıcı (`src/ida_navigation/local_planner.py`):**
   - 15 Hz kontrol frekansında aracın kinematik hız ($v_{\max}, v_{\min}$) ve açısal hız ($\omega_{\max}$) sınırları içinde dinamik olarak erişilebilir yörüngeleri değerlendirir.
   - Küresel rotayı takip ederken ani çıkan veya hareket eden engellere karşı gerçek zamanlı kaçınma manevrası üretir.

---

## 3️⃣ Parkur 3: Hassas Yanaşma (Precision Docking)

Engel parkurunun ardından araç hedef iskele/yanaşma bölgesine yönelir. Bu fazda çarpma enerjisini minimize etmek ve hedef sembol/koridor hizasını korumak için çok aşamalı bir yaklaşım uygulanır:

1. **Yaklaşma Koridoru Hizalama (Approach Alignment):** İskele merkezinin önünde güvenli bir ön-hizalama noktasına (*pre-dock waypoint*) yönelinir; gövde iskele normaline paralel hizalanır.
2. **Hız Kademelendirme (Velocity Ramp-Down):** Hedefe kalan mesafe azaldıkça hedef ileri hız $v_{\text{target}}$ kademeli olarak düşürülür (`min_velocity_mps` ve altına inilerek yumuşak yaklaşma sağlanır).
3. **Mikro-İtki ve Ölü Bölge Telafisi:** Düşük hız komutları `src/ida_control/thruster_mixer.py` içindeki **±30 µs ölü bölge (deadband) kompanzasyonu** ile hassas biçimde T200 motorlarına aktarılır.
4. **Durma ve Konum Koruma:** `goal_tolerance_m` içine girildiğinde itki nötr (`1500 µs`) seviyesine çekilir ve görev `COMPLETED` durumuna geçirilir.

---

## 🌊 Gerçek Su Gürültü Azaltma ve Güvenlik Katmanları

Açık su koşullarında kamera sallanması, su serpintisi, güneş parlaması ve rüzgar/akıntı sürüklenmesi otonomiyi doğrudan etkiler. Hibrit mimari dört savunma hattı içerir:

### 1. Şamandıra Orta Noktası EMA Yumuşatma (Buoy Midpoint EMA Smoothing)
Dalga kaynaklı yalpa (*roll/pitch*) nedeniyle şamandıra tespitleri ardışık karelerde birkaç on santimetre titreşebilir. Ham kapı orta noktası doğrudan PID'ye verilmek yerine Üstel Hareketli Ortalama (**EMA**) filtresinden geçirilir:

$$\mathbf{p}_{\text{ema}}[k] = \alpha \cdot \mathbf{p}_{\text{raw}}[k] + (1 - \alpha) \cdot \mathbf{p}_{\text{ema}}[k-1], \qquad \alpha \in (0, 1]$$

Bu filtre yüksek frekanslı algılama titreşimlerini bastırırken aracın gerçek ilerleme hızına uyumlu düşük faz gecikmesi sunar.

### 2. Lidar SOR + Zamansal Kararlılık (Temporal Persistence)
`src/ida_perception/lidar_filter.py` içindeki iki aşamalı filtre:
- **SOR (Statistical Outlier Removal):** Tekil su serpintisi ve güneş parlaması (*glint*) yansımalarını komşuluk istatistiğiyle eler (`k_neighbors: 6`, `std_ratio: 1.5`).
- **Temporal Persistence:** Bir noktanın Costmap'e kalıcı engel olarak işlenebilmesi için uzamsal tolerans (`0.35 m`) içinde ardışık en az `3` taramada doğrulanmasını zorunlu kılar.

### 3. Yakın Mesafe Refleks Koruması (Reactive Close-Range Reflex Guard)
Hangi parkurda veya hangi planda olunursa olunsun, filtrelenmiş en yakın engel mesafesi kritik eşiğin (`emergency_stop_distance_m: 0.85 m`) altına düştüğünde **Refleks Koruması** üst katman komutlarını anında devralır:
- Engel doğrudan pruvadaysa ileri itki kesilir, kısa geri frenleme (*reverse braking*) ve en açık tarafa kaçınma dönüşü uygulanır.
- Tehlike mesafesi aşıldığında kontrol sorunsuz biçimde aktif parkur kontrolörüne geri verilir.

### 4. Görev Güvenlik Bekçisi (Safety Watchdog)
`src/ida_mission/state_machine.py` içindeki deterministik durum makinesi ve watchdog katmanı her döngüde şunları denetler:
- **4S LiPo Batarya Koruması:** Uyarı eşiğinde eve dönüş (*Return-to-Home*), kritik eşikte acil durdurma (`EMERGENCY_STOP`).
- **Geofence Sınır İhlali:** Parkur sınırları dışına taşma riskinde otomatik güvenlik müdahalesi.
- **Heartbeat / Sensör Zaman Aşımı:** Komut veya sensör akışı kesildiğinde güvenli duruş (`HOLD_STOP`).

---

## 💻 Kod ve Uçtan Uca Simülasyon Referansları

| Bileşen | Dosya Yolu | Açıklama |
| :--- | :--- | :--- |
| **Hibrit Otonomi Yürütücüsü** | `src/ida_mission/hybrid_autonomy.py` | Parkur 1 (Geometri+PID), Parkur 2 (Costmap+A*+DWA) ve Parkur 3 (Hassas Yanaşma) mod yöneticisi, EMA yumuşatma, sıcak arka plan Costmap güncellemesi ve yakın mesafe refleks koruması. |
| **Tam Görev Simülasyonu** | `scripts/run_full_mission_sim.py` | 3-DOF katamaran dinamiği üzerinde Parkur 1 → Parkur 2 → Parkur 3 uçtan uca kapalı döngü doğrulama ve telemetri/grafik üretimi. |
| **Durum Makinesi & Watchdog** | `src/ida_mission/state_machine.py` | Deterministik durum geçişleri, geofence, batarya ve heartbeat güvenlik denetimi. |
| **Costmap & Enhanced A*** | `src/ida_navigation/costmap.py`, `src/ida_navigation/astar.py` | İki katmanlı Costmap, $O(1)$ Inflation Layer ve Enhanced A* küresel planlayıcı. |
| **Yerel Planlayıcı** | `src/ida_navigation/local_planner.py` | Yüksek frekanslı yerel yörünge takibi ve dinamik engel sakınma. |
| **Algılama Filtreleri** | `src/ida_perception/lidar_filter.py`, `src/ida_perception/buoy_detector.py`, `src/ida_perception/ekf_fusion.py` | SOR + zamansal kararlılık, kırmızı/yeşil kapı tespiti ve 5-durumlu Marine EKF. |

### Uçtan Uca Simülasyonu Çalıştırma

```bash
# Başsız (headless / CI uyumlu) uçtan uca 3 parkur simülasyonu
python scripts/run_full_mission_sim.py --no-show

# Etkileşimli grafik çıktısı ile çalıştırma
python scripts/run_full_mission_sim.py
```

Detaylı sistem topolojisi, ROS2 düğümleri ve donanım mimarisi için [Sistem Mimarisi Dokümanı](ARCHITECTURE.md) sayfasına bakınız.
