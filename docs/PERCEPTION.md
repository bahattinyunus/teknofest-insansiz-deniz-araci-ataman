# 🧠 Algılama Sistemi (Perception System)

> [!NOTE]
> **Doğrulama Durumu:** Algılama hattındaki Lidar gürültü filtreleme (SOR + zamansal kararlılık), 5-durumlu Deniz EKF sensör füzyonu ve kırmızı/yeşil şamandıra kapı tespiti algoritmaları **simülasyon ortamında** doğrulanmıştır (Faz 3). Gerçek deniz suyu parlaması, değişken ışık ve dalga koşullarında saha kalibrasyonu **Faz 4** kapsamında yapılacaktır.

---

## 🏗 Algılama Veri Akışı

```mermaid
flowchart LR
    ZED["ZED 2i Stereo Kamera<br/>(RGB-D)"] --> YOLO["YOLOv10s / TensorRT FP16<br/>(Jetson GPU)"]
    YOLO --> GATE["Kırmızı/Yeşil Şamandıra<br/>Kapı Tespiti"]
    LIDAR["RPLidar A3<br/>(2B Lazer Tarama)"] --> SOR["SOR + Zamansal Kararlılık<br/>Filtresi"]
    IMU["Pixhawk 6C IMU / GPS"] --> EKF["5-Durumlu Marine EKF<br/>[x, y, ψ, v, ω]"]
    ZED --> EKF
    SOR --> NAV["Navigasyon Costmap"]
    GATE --> NAV
    EKF --> NAV
```

---

## 👁 Görsel Algı (Visual Perception)

Sistem, **ZED 2i Stereo Kamera** aracılığıyla yalnızca 2B renk görüntüsü değil, gerçek zamanlı derinlik haritası (*depth map*) ve görsel odometri de üretir.

### YOLOv10 & TensorRT Optimizasyonu
- **Model:** YOLOv10 (Small) — NMS-free (Non-Maximum Suppression gerektirmeyen) uçtan uca mimari ile düşük çıkarım gecikmesi.
- **Donanım Hızlandırma:** NVIDIA Jetson Orin Nano üzerinde **TensorRT FP16** motoru ile GPU üzerinde çalıştırılır; böylece navigasyon ve kontrol döngülerinin kullandığı CPU çekirdeklerini meşgul etmez.
- **Giriş Çözünürlüğü:** `640×640 px` (kamera akışı `1280×720 @ 30 FPS`).
- **Hedef Sınıflar:** Kırmızı Şamandıra (İskele), Yeşil Şamandıra (Sancak), Sarı/Siyah Engel Şamandıraları, İskele / Yanaşma Sembolleri, Diğer Deniz Araçları.

---

## 📡 Deniz Lidar Gürültü Filtreleme (SOR & Temporal Persistence)

RPLidar A3'ten gelen 360° lazer taramaları açık deniz ortamında su serpintisi, dalga sıçramaları ve güneş parlaması (*glint*) kaynaklı aykırı yansımalar içerir. Bu sahte ölçümlerin Costmap'e "hayalet engel" olarak yansımasını önlemek için `src/ida_perception/` altında iki aşamalı bir filtre uygulanır:

### 1. Statistical Outlier Removal (SOR)
- Tarama içindeki her nokta $p_i$ için en yakın $k$ komşusuna olan ortalama Öklid mesafesi $\bar{d}_i$ hesaplanır.
- Tüm noktaların komşu mesafe dağılımının ortalaması $\mu$ ve standart sapması $\sigma$ kullanılarak eşik değeri belirlenir:

$$\bar{d}_i > \mu + \alpha \cdot \sigma \implies \text{Aykırı Nokta (Elenir)}$$

- Su serpintisi gibi tekil veya seyrek yansımalar yüksek $\bar{d}_i$ değerine sahip olduğundan güvenle temizlenir; gerçek şamandıra ve iskele yüzeyleri yoğun komşulukları sayesinde korunur.

### 2. Zamansal Kararlılık Filtresi (Temporal Persistence Filtering)
- Tek bir tarama karesinde beliren anlık dalga tepesi SOR filtresini geçse bile, bir sonraki taramada aynı konumda bulunmaz.
- Zamansal kararlılık filtresi, belirli bir uzamsal eşik içinde ardışık $N_{\text{min}}$ tarama boyunca (ör. `min_consecutive_frames: 3`) doğrulanan noktaları **kalıcı engel** olarak onaylar; doğrulanmayan geçici yansımaları eler.

---

## 🧭 5-Durumlu Deniz EKF Sensör Füzyonu (Marine EKF)

Su üzerindeki aracın konum, yönelim ve hız kestirimi için `src/ida_perception/` içerisinde **5-durumlu Extended Kalman Filter (Marine EKF)** uygulanır.

### Durum Vektörü
$$\mathbf{x}_k = \begin{bmatrix} x & y & \psi & v & \omega \end{bmatrix}^T$$

- $x, y$: Küresel veya yerel kuzey-doğu çerçevesindeki 2B konum (m)
- $\psi$: Baş açısı / heading (rad, $[-\pi, \pi]$ normalize)
- $v$: İleri yönlü doğrusal hız / surge velocity (m/s)
- $\omega$: Açısal dönüş hızı / yaw rate (rad/s)

### Tahmin ve Güncelleme Döngüsü
- **Tahmin (Predict — CTRV Kinematik Modeli):** Sabit dönüş hızı ve hız (*Constant Turn Rate and Velocity*) hareket modeli ile durum ve kovaryans matrisi $\mathbf{P}$ ileri taşınır; $\omega \approx 0$ durumunda doğrusal limit formu kullanılarak sayısal kararlılık korunur.
- **Güncelleme (Update):**
  - **GPS / Görsel Odometri:** Konum $(x, y)$ ve hız $(v)$ ölçümlerini füzyonlar.
  - **Pixhawk 6C IMU:** Baş açısı $(\psi)$ ve dönüş hızı $(\omega)$ ölçümlerini yüksek frekansta günceller.
  - **Açısal Sarma (Wrap-Around) Koruması:** İnovasyon vektöründeki açı farkı $\Delta \psi = \text{atan2}(\sin(\psi_{\text{meas}} - \psi_{\text{pred}}), \cos(\psi_{\text{meas}} - \psi_{\text{pred}}))$ formülüyle $[-\pi, \pi]$ aralığında tutulur; $\pm \pi$ geçişlerinde filtre sapması oluşmaz.

---

## 🚩 Kırmızı / Yeşil Şamandıra Kapı Tespiti (Buoy Gate Detection)

TEKNOFEST İDA otonom seyir görevinde araç, kırmızı (iskele / port) ve yeşil (sancak / starboard) şamandıralardan oluşan kapıların tam ortasından geçmelidir (`src/ida_perception/`).

### Algoritma Adımları
1. **Algılama & Konumlandırma:** ZED 2i derinlik haritası ve/veya Lidar kümelemesi ile kırmızı ve yeşil şamandıraların araç çerçevesindeki $(x, y)$ koordinatları çıkarılır.
2. **Çift Eşleştirme (Gate Pairing):** Her kırmızı şamandıra ile en uyumlu yeşil şamandıra; minimum/maksimum kapı genişliği sınırları (`min_gate_width`, `max_gate_width`) ve denizcilik taraf doğrulaması (kırmızı solda, yeşil sağda) dikkate alınarak eşleştirilir.
3. **Kapı Merkezi ve Geçiş Yönelimi:** Doğrulanan kapı için hedef ara nokta (midpoint) ve kapı normal vektörü (geçiş baş açısı $\psi_{\text{gate}}$) hesaplanır:

$$\mathbf{p}_{\text{mid}} = \frac{\mathbf{p}_{\text{red}} + \mathbf{p}_{\text{green}}}{2}, \qquad \psi_{\text{gate}} = \text{atan2}(\Delta y_\perp, \Delta x_\perp)$$

4. **Navigasyona Aktarım:** Hesaplanan kapı merkezi ve geçiş açısı, küresel/yerel planlayıcıya bir sonraki hedef waypoint olarak iletilir.

---

## 📦 Modül ve Yapılandırma Referansı

| Dosya | Görev |
| :--- | :--- |
| `src/ida_perception/lidar_filter.py` | 2B Lidar taramaları için Statistical Outlier Removal (SOR) ve zamansal kararlılık (*temporal persistence*) gürültü filtresi. |
| `src/ida_perception/ekf_fusion.py` | 5-durumlu Deniz EKF (`[x, y, ψ, v, ω]`) tahmin ve GPS/IMU/görsel odometri sensör füzyonu. |
| `src/ida_perception/buoy_detector.py` | Kırmızı (iskele) ve yeşil (sancak) şamandıra eşleştirme, kapı genişliği doğrulama ve orta nokta/yönelim hesabı. |
| `config/params.yaml` | Kamera, Lidar, SOR, EKF ve şamandıra kapı parametrelerinin merkezi tanımı (`perception:` bölümü). |
