<!-- TEKNOFEST-REPOSITORY-NAME:START -->
> **Canonical repository:** `teknofest-insansiz-deniz-araci-korfez`
<!-- TEKNOFEST-REPOSITORY-NAME:END -->

<div align="center">

<a href="https://www.teknofest.org/">
  <img src="https://img.shields.io/badge/TEKNOFEST_PROJECT-ARAT_DYNAMICS-0B3D91?style=for-the-badge" alt="TEKNOFEST Project by Arat Dynamics" />
</a>

<br/><br/>

# 🦅 ATAMAN
### *Denizlerin Keskin Görüşlü Otonom Muhafızı — TEKNOFEST İnsansız Deniz Aracı (İDA)*

<br/>

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-0A66C2?style=for-the-badge&logo=ros&logoColor=white)](https://docs.ros.org/en/humble/index.html)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![NVIDIA Jetson Orin Nano](https://img.shields.io/badge/Compute-NVIDIA_Jetson_Orin_Nano-76B900?style=for-the-badge&logo=nvidia&logoColor=white)](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/)
[![Pixhawk 6C](https://img.shields.io/badge/Autopilot-Pixhawk_6C-1F2937?style=for-the-badge&logo=px4&logoColor=white)](https://px4.io/)
[![TEKNOFEST İDA](https://img.shields.io/badge/TEKNOFEST-İDA_2026%2F2027-C8102E?style=for-the-badge)](https://www.teknofest.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-0F766E?style=for-the-badge)](LICENSE)

<br/>

<img src="assets/ataman_hero.jpg" alt="ATAMAN Otonom Katamaran İnsansız Deniz Aracı" width="100%" />

<br/><br/>

<p>
  <strong>ATAMAN</strong>, TEKNOFEST İnsansız Deniz Aracı (İDA) yarışması için millî mühendislik disipliniyle geliştirilen;<br/>
  <strong>Deniz Durumu-2</strong> koşullarında tam otonom görev icra edebilen, <strong>%100 araç üstü sensör füzyonu</strong>,<br/>
  <strong>dinamik engel sakınma</strong> ve <strong>sıfır yanlış temas korumalı kamikaze angajman</strong> kabiliyetli katamaran İDA platformudur.
</p>

<p>
  <a href="#-vizyon-ve-mühendislik-manifestosu">Vizyon</a> •
  <a href="#-teknofest-ida-görev-profilleri--puanlama-stratejisi-315-puan">Görev Profilleri (315 Puan)</a> •
  <a href="#-sistem-mimarisi--bilişsel-topoloji">Sistem Mimarisi</a> •
  <a href="#-donanım--sensör-envanteri-bom">Donanım (BOM)</a> •
  <a href="#-algılama-navigasyon--kontrol-matematiği">Algoritmalar</a> •
  <a href="#-şartname-uyumluluk--emniyet-matrisi">Emniyet &amp; RF</a> •
  <a href="#-zorunlu-3-dosya-veri-kayıt-mimarisi">Veri Kaydı</a> •
  <a href="#-hızlı-kurulum-ve-telemetri-analizi">Kurulum</a>
</p>

</div>

---

### 🛰️ Komuta & Platform Durum Kartı *(Hedef Mimari — TEKNOFEST 2026 V1.2 / 2027)*

```text
┌────────────────────────────────────────────────────────────────────────────────────────┐
│  PLATFORM        : ATAMAN (Elektrikli Çift Gövdeli Otonom Katamaran İDA)               │
│  ŞARTNAME HEDEFİ : TEKNOFEST İDA 2026 (V1.2) / 2027 — Tam 3 Parkur + Opsiyonel İHA     │
│  GELİŞTİRME FAZI : AKTİF GELİŞTİRME — Mimari, Dokümantasyon & ROS 2 Yazılım Yığını     │
│  HESAP MİMARİSİ  : NVIDIA Jetson Orin Nano (%100 Onboard) + Pixhawk 6C (GNSS/IMU EKF)  │
│  ALGILAMA YIĞINI : ZED 2i Stereo (IP66) + RPLidar A3 (Su Geçirmez Kubbe) + YOLOv10s    │
│  İTKİ & GÜÇ      : 2× BlueRobotics T200 (Fırçasız, Parmak Korumalı Nozul) · 4S LiPo    │
│  RF & EMNİYET    : Wi-Fi/4G Kapalı · Görüntü Aktarımı Yok · Fiziksel + RF Güç Kesici   │
└────────────────────────────────────────────────────────────────────────────────────────┘
```

---

## 🦅 Vizyon ve Mühendislik Manifestosu

> *"Mavi Vatan'ın dinamik ve öngörülemez sularında; yalnızca komut alan değil, gören, idrak eden ve deterministik emniyet sınırları içinde karar veren bir otonomi."*

**ATAMAN**, adını Türk devlet ve denizcilik geleneğinde öncü liderliği, sarsılmaz kararlılığı ve bağımsız iradeyi simgeleyen *ataman* unvanından alır. Deniz ortamı; dalga salınımı, güneş parıltısı (*sun glint*), yağmur, tuzlu su serpintisi ve sürekli değişen akıntı vektörleriyle kara ve hava robotiğinden kökten ayrılır. Bu gerçeklikten hareketle **ATAMAN** mimarisi üç temel mühendislik sütunu üzerine inşa edilmiştir:

1. **%100 Araç Üstü (Onboard) Hesaplama Egemenliği:** Görüntü işleme, sensör füzyonu, yerel haritalama ve otonomi karar mekanizmasının tamamı araç üzerindeki **NVIDIA Jetson Orin Nano** ve **Pixhawk 6C** üzerinde koşar. Yer Kontrol İstasyonuna (YKİ) hiçbir şekilde görüntü aktarımı yapılmaz; yasaklı frekanslara ihtiyaç duyulmaz.
2. **Sıfır Müdahale & Deterministik Emniyet:** Parkur-1, Parkur-2 ve Parkur-3 arasındaki tüm geçişler kullanıcı müdahalesi olmadan otomatik olarak yönetilir. Fiziksel kırmızı acil durdurma butonu, uzaktan güç kesici RF kontaktör, batarya voltaj izleme ve watchdog korumaları sistemin çekirdeğine gömülüdür.
3. **Veri Temelli Mühendislik & Tekrarlanabilirlik:** *"Ölçemediğiniz hiçbir şeyi kontrol edemezsiniz."* Görev boyunca işlenmiş sensör verileri, telemetri kayıtları ve yerel maliyet haritaları zaman damgalı olarak kaydedilir; her seyir bir sonraki optimizasyon döngüsüne doğrudan veri sağlar.

---

## 🎯 TEKNOFEST İDA Görev Profilleri & Puanlama Stratejisi (315 Puan)

<div align="center">
  <img src="assets/ataman_tactical.jpg" alt="ATAMAN TEKNOFEST İDA 3 Parkur Taktik Harekat Şeması" width="100%" />
  <br/>
  <sub><i>Şekil 1: ATAMAN 3 Parkurlu Taktik Harekat Profili — (Sol) Parkur-1 Turuncu Kenar Dubası Slalomu · (Orta) Parkur-2 Sarı Engel Sakınma &amp; LiDAR Tarama · (Sağ) Parkur-3 Kamikaze Hedef Kilidi &amp; Kıyı İHA Rölesi</i></sub>
</div>

<br/>

**ATAMAN** görev yöneticisi, ödül sıralamasına girmek için zorunlu olan **Parkur-1 + Parkur-2** barajını yüksek güvenlik marjıyla aşmayı ve **145 puanlık Parkur-3 (+İHA)** etabında dereceye oynayacak hassasiyeti yakalamayı hedefler:

| Bileşen | Maks. Puan | Ağırlık | Parkur / Hedef Unsuru (V1.2) | ATAMAN Otonomi & Kontrol Stratejisi |
| :--- | :---: | :---: | :--- | :--- |
| **KTR — Kritik Tasarım Raporu** | **15** | %4,8 | Maks. 30 sayfa mühendislik raporu | Sistem mimarisi, mekanik/hidrodinamik analiz, güç/E-Stop şeması, RF planı ve test doğrulamaları |
| **Parkur-1: Nokta Takibi** | **55** | %17,5 | **Turuncu (`RAL 2003`)** armut tip kenar dubaları | GNSS/IMU EKF + görsel/LiDAR kapı merkezleme + düşük gecikmeli yaw PID; geçiş sırasında dinamik costmap beslemesi |
| **Parkur-2: Engelli Ortamda Nokta Takibi** | **100** | %31,7 | **Sarı (`RAL 1026`)** armut tip engel dubaları | Ön-haritalamasız `Rolling Costmap` + **Enhanced A\*** + **LOS** yerel kaçınma ile sıfır temas ve sıfır müdahale |
| **Parkur-3: Kamikaze Angajmanı** | **100** | %31,7 | **Siyah (`RAL 9005`) / Kırmızı (`RAL 3026`) / Yeşil (`RAL 6037`)** büyük hedef dubaları (`Ø640 × 950 mm`) | Çok çerçeveli renk + stereo boyut doğrulaması, **TS3 sıfır yanlış temas koruması** ve terminal fiziksel angajman |
| **Parkur-3 Bonus: İHA ile Hedef Tespiti** | **+45** | %14,3 | Kıyı bölgesindeki renkli plakanın İHA tarafından otonom tespiti | ≤5 kg İHA üzerinde onboard renk tespiti → video aktarımsız hafif telemetri ile YKİ rölesi üzerinden İDA'ya aktarım |
| **TOPLAM HEDEF PUAN** | **315** | **%100** | *+15 puan opsiyonel ilk gönüllü bonusu* | **Kesintisiz tek seferde 3 parkur tam otonom icra** |

### 🧭 Parkur Bazlı İcra Kuralları ve Tasarım Kararları

- **Parkur-1 — Nokta Takibi (`55 Puan`):**
  - USB ile `dd.ddddddd` ondalık derece formatında yüklenen görev noktaları yerel ENU koordinatlarına dönüştürülür.
  - Şartname gereği görev noktaları her zaman iki kenar dubasının tam ortasında olmayabileceğinden ve dubalar deniz koşullarında sürüklenebileceğinden, **ATAMAN** sabit duba sayısına bağımlı kalmadan **Turuncu (RAL 2003)** armut tip kenar dubalarını algılayıp dinamik kapı merkezleme uygular.
- **Parkur-2 — Engel Bulunan Ortamda Nokta Takibi (`100 Puan`):**
  - Parkur-1 bitiminde **hiçbir YKİ/RC komutu olmadan** otomatik olarak Parkur-2'ye geçilir.
  - Konumları önceden bilinmeyen **Sarı (RAL 1026)** armut tip engel dubaları, `SOR` + zamansal filtreli LiDAR ve stereo kamera füzyonuyla dinamik costmap'e işlenir. Aynı dubaya 30 sn sürekli temas (2 çarpma cezası) ve 40 sn parkur dışı kalma (2 çıkış cezası) riskine karşı koridor sınırı ve kurtarma (*recovery*) manevraları tanımlıdır.
- **Parkur-3 — Kamikaze Angajmanı (`100 Puan`) + Opsiyonel İHA (`+45 Puan`):**
  - Yanlış hedefe temas cezası (**TS3**) son derece ağırdır (*0 yanlış temas = 100 puan, 1 yanlış temas = 50 puan, 2 yanlış temas = 5 puan*). Bu nedenle terminal angajman fazında **yalnızca doğrulanan hedef duba** costmap'ten çıkarılır (`safety_margin = 0.0 m`); diğer iki renkteki hedef dubaları için kaçınma marjı artırılır.
  - İHA'sız senaryoda hedef renk bilgisi görev başlamadan önce İDA'ya yüklenir ve hareket anında kilitlenir. İHA'lı senaryoda kıyı uçuş bölgesi içinde kalan ≤5 kg İHA, hedef rengini araç üstünde otonom tespit edip YKİ rölesiyle İDA'ya iletir.

---

## 🏛 Sistem Mimarisi & Bilişsel Topoloji

**ATAMAN**, tüm algılama, haritalama, karar ve kontrol döngülerini **araç üzerinde** çalıştırır. Aşağıdaki mimari, donanım ve yazılım katmanları arasındaki deterministik veri ve emniyet akışını göstermektedir:

```mermaid
graph TD
    subgraph SENS["Araç Üzeri Sensör Katmanı (Onboard Sensors)"]
        ZED["Stereolabs ZED 2i (IP66) — RGB-D 1280x720 @ 30 FPS"]
        LIDAR["RPLidar A3 (Su Geçirmez Kubbe) — 360° Lazer @ 10 Hz"]
        PIX_S["Pixhawk 6C — GNSS + Pusula + IMU EKF"]
    end

    subgraph COMPUTE["Jetson Orin Nano — ROS 2 Humble (%100 Onboard)"]
        YOLO["YOLOv10s (TensorRT FP16) — Duba & Hedef Tespiti"]
        SOR["SOR + Zamansal Filtre — Dalga & Parlama Bastırma"]
        EKF["Marine EKF — Konum, Hız & Yönelim Kestirimi"]
        CM["Dynamic Rolling Costmap — Ön-Haritalamasız Yerel Harita"]
        PLAN["Enhanced A* Global + LOS Yerel Kaçınma"]
        PID["Kapalı Döngü PID — Hız & Yaw (Anti-Windup + Wrap)"]
        ALLOC["Diferansiyel İtki Tahsisi — Deadband, Slew-Rate, V-Komp."]
        LOG["Zorunlu 3-Dosya Kayıtçısı — Kamera MP4, LiDAR MP4, CSV, Costmap"]
    end

    subgraph ACT["İtki & Eyleyici Katmanı"]
        ESC["2x BlueRobotics Basic ESC (1100-1900 us PWM)"]
        T200["2x BlueRobotics T200 Fırçasız İtici (Parmak Korumalı Nozul)"]
    end

    subgraph SAFETY["Emniyet, Güç & Sub-GHz Haberleşme"]
        RF["Kanal Seçilebilir Sub-GHz (433/868/915 MHz) Telemetri & RC"]
        ESTOP["Fiziksel Kırmızı E-Stop + Uzaktan RF Güç Kesici (Kontaktör/Röle)"]
        BAT["4S LiPo (14.8V Nominal) + İzole Aviyonik DC-DC"]
    end

    ZED --> YOLO
    ZED --> EKF
    LIDAR --> SOR
    PIX_S --> EKF

    YOLO --> CM
    SOR --> CM
    EKF --> CM
    EKF --> PLAN
    EKF --> PID

    CM --> PLAN
    PLAN --> PID
    PID --> ALLOC
    ALLOC -->|"MAVLink / PWM"| PIX_S
    PIX_S -->|"PWM"| ESC
    ESC --> T200

    YOLO --> LOG
    SOR --> LOG
    CM --> LOG
    EKF --> LOG

    RF <-->|"Telekomut / Telemetri (Video Yok)"| PIX_S
    RF -.->|"YKİ Harita & Mod İzleme"| COMPUTE
    BAT --> ESTOP
    ESTOP -->|"Ana İtki Güç Hattı"| ESC
    BAT -->|"İzole Regülatör"| COMPUTE
    BAT -->|"İzole Regülatör"| PIX_S
```

### Deterministik Görev Durum Makinesi

```mermaid
stateDiagram-v2
    [*] --> STANDBY: Sistem Açılışı & Sensör Kontrolü
    STANDBY --> MISSION_UPLOAD: YKİ GUI Görev (dd.ddddddd) & Hedef Renk Yükleme
    MISSION_UPLOAD --> PARKUR_1: Kablosuz Başlatma (Post-Start Komut Kilidi Aktif)

    state PARKUR_1 {
        [*] --> Nokta_Takibi: Turuncu (RAL 2003) Kapı Merkezleme
    }
    PARKUR_1 --> PARKUR_2: Otomatik Geçiş (Sıfır YKİ Müdahalesi)

    state PARKUR_2 {
        [*] --> Engel_Kacinma: Sarı (RAL 1026) Dinamik Costmap + Enhanced A*
    }
    PARKUR_2 --> PARKUR_3_KAMIKAZE: Son Kapı Geçişi Tamam (Otomatik Geçiş)

    state PARKUR_3_KAMIKAZE {
        [*] --> Hedef_Dogrulama: RAL 9005 / 3026 / 6037 + 640x950 mm Boyut Kilidi
        Hedef_Dogrulama --> Terminal_Angajman: TS3 Korumalı Fiziksel Temas
    }

    PARKUR_3_KAMIKAZE --> MANUAL_RETURN: Angajman Tamamlandı (RC Manuel Dönüş)
    MANUAL_RETURN --> STANDBY: Karaya Alım & 20 Dk USB 3-Dosya Teslimi

    STANDBY --> E_STOP: Fiziksel / Uzaktan Güç Kesme
    MISSION_UPLOAD --> E_STOP: Fiziksel / Uzaktan Güç Kesme
    PARKUR_1 --> E_STOP: Güç Kesme / Kritik Batarya / Watchdog
    PARKUR_2 --> E_STOP: Güç Kesme / Kritik Batarya / Watchdog
    PARKUR_3_KAMIKAZE --> E_STOP: Güç Kesme / Kritik Batarya / Watchdog
    MANUAL_RETURN --> E_STOP: Fiziksel / Uzaktan Güç Kesme
    E_STOP --> STANDBY: Donanımsal Reset & Emniyet Onayı
```

---

## 🛠 Donanım & Sensör Envanteri (BOM)

| Alt Sistem | Bileşen | Teknik Spesifikasyon | Görev & Şartname Uyumu |
| :--- | :--- | :--- | :--- |
| **Görev Bilgisayarı** | **NVIDIA Jetson Orin Nano** | ARM Cortex-A78AE + Ampere GPU · Ubuntu 22.04 LTS · ROS 2 Humble · TensorRT FP16 | %100 araç üstü algılama, yerel haritalama, otonomi ve veri kaydı *(dahili Wi-Fi/BT kapalı)* |
| **Otopilot & Durum Kestirimi** | **Pixhawk 6C + GNSS / Pusula** | STM32H7 · Yedekli IMU · Harici GNSS + Manyetometre · MAVLink v2 | EKF yönelim/konum kestirimi, RC manuel dönüş, PWM üretimi ve donanımsal failsafe |
| **Stereo RGB-D Kamera** | **Stereolabs ZED 2i** | IP66 sızdırmaz gövde · `1280×720 @ 30 FPS` · Stereo derinlik haritası | Duba renk/sınıf tespiti, metrik boyut doğrulaması ve mesafe ölçümü |
| **2B Lazer Tarayıcı** | **Slamtec RPLidar A3** *(Su Geçirmez Kubbe)* | `360°` tarama · `25 m` menzil · Optik şeffaf yağmur/serpinti muhafazası | 360° engel algılama, kümeleme ve ön-haritalamasız dinamik costmap beslemesi |
| **Elektrikli İtki Sistemi** | **2× BlueRobotics T200 (Fırçasız)** + Basic ESC | Fırçasız su altı iticisi · Köreltilmiş pervane + **parmak korumalı nozul** · `1100–1900 µs` PWM | Yüksek manevralı diferansiyel tahrik (ileri/geri asimetri ve voltaj kompanzasyonlu) |
| **Enerji & İzolasyon** | **4S LiPo Batarya + İzole DC-DC** | **14.8 V nominal** (`16.8 V` tam dolu) · Sızdırmaz batarya bölmesi · İzole aviyonik hattı | İtki akım sıçramalarından yalıtılmış kararlı Jetson/Pixhawk beslemesi |
| **RF Telemetri & RC** | **Kanal Seçilebilir Sub-GHz (433 / 868 / 915 MHz)** | 2.4–2.8 GHz ve 5.15–5.85 GHz bantları dışında seçilebilir frekans kanalı | Hakem frekans tahsisine tam uyum, telekomut/telemetri ve YKİ harita takibi |
| **Acil Durdurma (E-Stop)** | **Fiziksel Kırmızı Anahtar + Uzaktan RF Güç Kesici** | Gövde üstü kırmızı buton + yüksek akımlı kontaktör/röle kesici devresi | Motor/aktüatör **ana gücünü** (yalnızca PWM sinyali değil) anında fiziksel kesme |

---

## 🧠 Algılama, Navigasyon & Kontrol Matematiği

### 1. TEKNOFEST 2026 V1.2 Duba RAL Renk & Geometri Matrisi

Parkur içerisinde **yalnızca Armut tip** dubalar kullanılır; parkur dışındaki güvenlik çitinde yer alan **beyaz sosis tip** dubalar algılama hattında dışlanır (*false-positive filtering*):

| Duba Sınıfı | Parkur Rolü | Tip & Fiziksel Ölçüler (V1.2) | Standart RAL Kodu | Algılama & Doğrulama Yöntemi |
| :--- | :--- | :--- | :--- | :--- |
| **Parkur Kenar Dubası** | Parkur-1 & Parkur-2 sınır kapıları | Armut tip · Çap `30 cm` · Yükseklik `50 cm` *(bayrak hariç)* | **Turuncu** (`RAL 2003`) | YOLOv10s + ZED 2i derinlik + kapı çifti eşleştirme |
| **Engel Dubası** | Parkur-2 dinamik engel kaçınma | Armut tip · Çap `30 cm` · Yükseklik `50 cm` *(bayrak hariç)* | **Sarı** (`RAL 1026`) | RPLidar A3 (SOR + kümeleme) + YOLOv10s füzyonu |
| **Hedef Dubaları** | Parkur-3 Kamikaze angajmanı | Büyük hedef dubası · Çap `640 mm` · Yükseklik `950 mm` | **Siyah** (`RAL 9005`), **Kırmızı** (`RAL 3026`), **Yeşil** (`RAL 6037`) | Çok çerçeveli sınıf/renk oylaması + stereo metrik boyut doğrulaması |
| **Dış Güvenlik Çiti** | Parkur dışı emniyet çemberi | Sosis tip *(yalnızca parkur dışında)* | **Beyaz** | Parkur içi navigasyon/hedef sınıflarından hariç tutulur |

> [!TIP]
> Dubaların suya batma yüksekliği dalga ve akıntı şartlarına göre değiştiğinden, algılama boru hattı sabit piksel yüksekliğine değil **stereo derinlik + LiDAR kümeleme füzyonuna** dayanır. Detaylar: [docs/PERCEPTION.md](docs/PERCEPTION.md)

### 2. Dinamik Yol Planlama (Ön-Haritalamasız Rolling Costmap + Enhanced A\*)

Ön-haritalama yasağı gereği statik harita kullanılmaz; araç çevresinde sürekli güncellenen **Dynamic Rolling Costmap** üzerinde **Enhanced A\*** küresel planlayıcı aşağıdaki sayısal kararlı maliyet fonksiyonunu optimize eder:

$$f(n) = g(n) + h(n) + \frac{w}{d_{\text{obs}}(n) + \epsilon}$$

- $g(n)$: Başlangıçtan $n$ düğümüne kat edilen gerçek yol maliyeti.
- $h(n)$: Hedefe olan sezgisel (*heuristic*) mesafe.
- $d_{\text{obs}}(n)$: En yakın engele olan metrik mesafe; $\epsilon > 0$ sıfıra bölme (*singularity*) korumasıdır.
- $w$: Engelden uzaklaşma ağırlığı; aracı dar kapı geçişlerinde ve engel koridorlarında doğal olarak güvenli orta hatta çeker. Detaylar: [docs/NAVIGATION.md](docs/NAVIGATION.md)

### 3. Kapalı Döngü Kontrol & Diferansiyel İtki Tahsisi

İleri hız (*surge*) ve baş açısı (*yaw*) kontrolü, ayrık zamanlı PID kontrolörleriyle yürütülür:

$$u[k] = K_p e[k] + I[k] + K_d \frac{e[k] - e[k-1]}{\Delta t}$$

- **Açı Sarma Koruması (*Angle Wrapping*):** $\pm 180^\circ$ geçişinde istemsiz dönmeyi (Otonomi Videosu eleme sebebi) önlemek için $e_\psi[k] = \operatorname{atan2}(\sin(\psi_{\text{hedef}} - \psi[k]),\, \cos(\psi_{\text{hedef}} - \psi[k])) \in [-\pi, \pi]$.
- **Anti-Windup & Eğim Sınırlama:** İntegral doygunluk koruması ($I[k] \in [-I_{\max}, I_{\max}]$), ESC ölü bölge telafisi, slew-rate sınırlaması ve 4S LiPo voltaj kompanzasyonu uygulanır. Detaylar: [docs/PROPULSION.md](docs/PROPULSION.md)

---

## 🛡️ Şartname Uyumluluk & Emniyet Matrisi

| Kategori | TEKNOFEST İDA Şartname Kriteri | ATAMAN Uyum & Uygulama Politikası |
| :--- | :--- | :--- |
| **Boyut & Ağırlık (§4.2)** | Gövde min `75×75×30 cm`, toplam maks `150×200×200 cm`, ağırlık **`< 50 kg`** | Katamaran gövde zarfı, yuvarlatılmış keskin kenarsız hatlar, en az 1 çeki demiri, iskele/sancak/kıç 3 bölgede ≥%50 boyutlu takım adı |
| **Deniz & Hava Şartları (§4.1–4.2)** | **Deniz Durumu-2** ve yağmur altında kesintisiz görev | Sızdırmaz batarya ve aviyonik bölmeleri, IP66 ZED 2i, su geçirmez kubbe içi RPLidar A3, esnek gerinim azaltmalı yalıtımlı kablolama |
| **RF & Wi-Fi Disiplini (§4.1, §5.5.4.3.2)** | `2.4–2.8 GHz`, `5.15–5.85 GHz` ve `4G/LTE` **yasak** (-55 puan); başka takım yarışırken RF açık bırakma **-150 puan**; görüntü aktarımı yasak | Jetson dahili Wi-Fi/BT kapalı, `ROS_LOCALHOST_ONLY=1`, yalnızca hakem tahsisli kanal seçilebilir Sub-GHz telemetri/RC, saha RF susturma kontrol listesi |
| **Çift Katmanlı E-Stop (§4.2)** | Araç üstü kırmızı buton + YKİ/RC uzaktan güç kesme *(sadece PWM kesmek yetersiz)* | Motor/aktüatör ana güç beslemesini doğrudan kesen fiziksel kırmızı anahtar ve uzaktan RF kontaktör/röle devresi |
| **Görev & Komut Akışı (§5.5.3.1)** | YKİ GUI ile görev yükleme, yalnızca kablosuz başlatma, hareket sonrası komut yasağı | Başlatma sonrası yalnızca uzaktan güç kesme aktif; tüm otonomi kararları ve parkur geçişleri araç üstünde kilitli |
| **Otonomi Gösterimi Videosu (§3.3)** | 3 bölmeli senkron ekran (YKİ + canlı hız/yaw/kuvvet grafikleri + dış kamera), 4 noktalı dikdörtgen, E-Stop & kuru kapak kanıtı | Tek çekim kesintisiz 720p+ (2–5 dk) YouTube gösterimi; gerçek hız/yaw + setpoint + thruster kuvvet talepleri canlı senkronize |

---

## 💾 Zorunlu 3-Dosya Veri Kayıt Mimarisi (20 Dk USB Teslimi)

Şartname §4.2 ve §5.5.4.3.5 uyarınca, İDA'nın karaya alınmasından itibaren **20 dakika içinde** takımın kendi USB belleği ile teslim edilmesi gereken 3 veri dosyası *(eksik her dosya için -5 ceza puanı)* araç üstünde $\ge 1\text{ Hz}$ frekansla kaydedilir:

| Dosya | Şartname Tanımı | Zorunlu Format & İçerik |
| :--- | :--- | :--- |
| **Dosya 1a — İşlenmiş Kamera** | Otonomi Sensörleri Veri Seti (Kamera) | **MP4** ($\ge 1\text{ Hz}$) · Her karede zaman etiketi + tespit/takip çerçeveleri (bbox) + sınıf etiketleri |
| **Dosya 1b — Diğer Sensörler (LiDAR)** | Her ek otonomi sensörü için ayrı dosya | **MP4** ($\ge 1\text{ Hz}$) · Zaman etiketli + kümeleme / ayırma (*clustering/segmentation*) görselleştirmesi |
| **Dosya 2 — Araç Telemetrisi** | İlk satırı başlık (*header*) olan tablo | **CSV** ($\ge 1\text{ Hz}$) · `lat`, `lon`, yer hızı (`ground_speed`), `roll`, `pitch`, `heading`, `speed_setpoint`, `heading_setpoint` |
| **Dosya 3 — Yerel Harita** | Lokal harita / costmap / engel haritası | **$\ge 1\text{ Hz}$** · Zaman damgalı dinamik lokal costmap / engel haritası çıktısı |

---

## 📁 Dizin Yapısı

```text
teknofest-insansiz-deniz-araci-korfez/
├── assets/                          # ATAMAN proje görselleri ve medya varlıkları
│   ├── ataman_hero.jpg            # Ana platform görseli (16:9)
│   └── ataman_tactical.jpg        # 3 parkurlu taktik harekat şeması (16:9)
├── config/
│   └── params.yaml                  # ROS 2 uyumlu V1.2 sensör, navigasyon, PID, RF & E-Stop parametreleri
├── docs/
│   ├── PERCEPTION.md                # V1.2 RAL duba algılama, SOR/kümeleme ve 5-durumlu Marine EKF
│   ├── NAVIGATION.md                # Ön-haritalamasız Rolling Costmap, Enhanced A*, LOS & ENU projeksiyonu
│   ├── PROPULSION.md                # Çift T200 fırçasız itki, anti-windup PID & fiziksel/RF E-Stop
│   └── reports/                     # Kapalı döngü simülasyon telemetri kayıtları (CSV & PNG)
├── scripts/
│   ├── setup.sh                     # Ubuntu 22.04 + ROS 2 Humble + RF Wi-Fi kilidi kurulum betiği
│   ├── run_mission_sim.py           # Uçtan uca kapalı döngü 3-parkur (P1->P2->P3 Kamikaze) simülatörü
│   └── telemetry_viewer.py          # §3.3 Otonomi Videosu 3-panelli grafik & telemetri analiz aracı
├── src/
│   ├── ida_description/urdf/        # ATAMAN katamaran URDF/Xacro modeli (1.30×0.90×0.65 m, 22 kg)
│   ├── ida_perception/              # buoy_specs.py (RAL V1.2), lidar_filter.py (SOR), ekf_fusion.py
│   ├── ida_navigation/              # geo_utils.py (dd.ddddddd), costmap.py, astar.py, los_guidance.py
│   ├── ida_control/                 # pid.py, thruster_mixer.py (E-Stop kilitli), usv_simulator.py
│   ├── ida_mission/                 # state_machine.py (otomatik 3-parkur & TS3 korumalı kamikaze)
│   └── ida_logger/                  # competition_logger.py (20 dk USB 3-dosya kayıt & CSV doğrulayıcı)
├── tests/
│   └── test_ataman_stack.py       # Tüm modülleri ve kapalı döngü 3-parkur görevini doğrulayan pytest paketi
├── package.xml                      # ROS 2 ament_python paket manifesti (ataman_autonomy)
├── setup.py / pyproject.toml        # Python & ROS 2 derleme yapılandırması
├── requirements.txt                 # Python bağımlılıkları
├── LICENSE                          # MIT Lisansı
└── README.md                        # ATAMAN ana proje dokümantasyonu
```

---

## 🚀 Hızlı Kurulum ve Telemetri Analizi

### 1. Depoyu Klonlama ve Ortam Hazırlığı (Ubuntu 22.04 / ROS 2 Humble)

```bash
git clone https://github.com/bahattinyunus/teknofest-insansiz-deniz-araci-korfez.git
cd teknofest-insansiz-deniz-araci-korfez

# ROS 2 Humble temel ortam kurulumu (Ubuntu 22.04)
chmod +x scripts/setup.sh
./scripts/setup.sh
```

> [!IMPORTANT]
> Yarışma sahasında araç üstü **NVIDIA Jetson Orin Nano** üzerinde dahili Wi-Fi/Bluetooth donanımsal/yazılımsal olarak kapatılmalı (`sudo rfkill block all`) ve ROS 2 ağ trafiği araç içine sınırlandırılmalıdır (`export ROS_LOCALHOST_ONLY=1`).

### 2. Kapalı Döngü Simülasyon, Testler ve Telemetri Görselleştirme

```bash
pip install -r requirements.txt

# Tüm birim ve kapalı döngü entegrasyon testlerini çalıştır
python -m pytest -v

# 3-parkurlu TEKNOFEST 2026 kapalı döngü görev simülasyonunu çalıştır (CSV + costmap üretir)
python scripts/run_mission_sim.py

# §3.3 Otonomi Videosu 3-panelli (Hız/Yaw Setpoint + Thruster Kuvveti) grafiğini oluştur
python scripts/telemetry_viewer.py --input docs/reports/sim_telemetry_001.csv --no-show
```

<div align="center">
  <img src="docs/reports/sim_telemetry_001.png" alt="ATAMAN Örnek Telemetri Analiz Grafiği" width="85%" />
  <br/>
  <sub><i>Şekil 2: <code>scripts/telemetry_viewer.py</code> ile üretilen örnek seyir hızı, yönelim ve güç profili çıktısı</i></sub>
</div>

---

## 🗺️ Geliştirme Yol Haritası

- [x] **Faz 1 — Sistem Mimarisi & Konsept Tasarım:** Katamaran gövde konsepti, donanım seçimi (Jetson Orin Nano, Pixhawk 6C, ZED 2i, RPLidar A3, 2× T200), şartname boşluk analizi ve **ATAMAN** kimlik dönüşümü.
- [x] **Faz 2 — ROS 2 Paket Altyapısı & Dijital İkiz:** `package.xml`/`setup.py`/`pyproject.toml`, ROS 2 uyumlu `params.yaml`, katamaran URDF/Xacro, 3-DOF simülatör ve 3-dosya veri kayıt paketi (`ida_logger`).
- [x] **Faz 3 — Otonomi Yığını & Parkur Algoritmaları:** V1.2 RAL duba doğrulama, SOR/kümeleme, 5-durumlu Marine EKF, `dd.ddddddd` ENU yükleyici, dinamik rolling costmap, Enhanced A\* + LOS, anti-windup PID, E-Stop kilitli T200 mikser ve Parkur-3 TS3 korumalı durum makinesi (`pytest` doğrulamalı).
- [ ] **Faz 4 — Fiziksel Entegrasyon, Deniz Testleri & Yarışma Hazırlığı:** Jetson Orin Nano + Pixhawk 6C donanım entegrasyonu, fiziksel + RF güç kesici E-Stop, sub-GHz kanal testleri, Deniz Durumu-2 saha kalibrasyonu, 3 bölmeli **Otonomi Gösterimi Videosu (§3.3)** ve opsiyonel İHA hedef rölesi doğrulaması.

---

<div align="center">
  <p><i>Millî Teknoloji Hamlesi yolunda, denizlerin keskin görüşlü otonom muhafızı: <strong>ATAMAN</strong></i> 🇹🇷</p>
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
