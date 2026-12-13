# 🗺 Navigasyon ve Yol Planlama (Navigation & Path Planning)

> [!NOTE]
> **Doğrulama Durumu:** Bu dokümanda açıklanan iki katmanlı Costmap, Geliştirilmiş A* (Enhanced A*) küresel planlayıcı ve yerel yol takip modülleri **simülasyon ortamında** doğrulanmıştır (Faz 3). Gerçek su koşullarında parametre ince ayarı ve saha doğrulaması **Faz 4** kapsamında gerçekleştirilecektir.

---

## 🏗 Navigasyon Mimarisi Genel Bakış

SUNGUR-D navigasyon yığını, yüksek güvenlikli küresel rota üretimi ile düşük gecikmeli yerel engel sakınmayı birbirinden ayıran **hiyerarşik (Global + Local)** bir mimari kullanır:

```mermaid
flowchart LR
    L["RPLidar A3 + ZED 2i<br/>(Filtrelenmiş Engel Noktaları)"] --> DYN["Dynamic Layer<br/>(TTL / Decay)"]
    MAP["Parkur Haritası<br/>(Sınırlar & Sabit Yapılar)"] --> STA["Static Layer"]
    STA --> CM["2-Katmanlı Costmap<br/>(Static + Dynamic)"]
    DYN --> CM
    CM --> INF["Inflation Layer<br/>(Önceden Hesaplanmış O(1) Tablo)"]
    INF --> ASTAR["Enhanced A*<br/>Global Planner (~1-2 Hz / Event)"]
    ASTAR --> LP["Local Planner<br/>(10-20 Hz Reaktif Takip)"]
    LP --> CTRL["PID & Thruster Mixer"]
```

---

## 📉 İki Katmanlı Costmap ve Inflation Layer

ROS2 `nav2` yaklaşımıyla uyumlu olarak tasarlanan maliyet haritası (`src/ida_navigation/costmap.py`), üç temel bileşenden oluşur:

1. **Static Layer (Statik Katman):** Yarışma parkuru sınırlarını (geofence), sabit iskeleleri ve görev öncesinde bilinen kalıcı engelleri tutar. Görev süresince değişmez; yalnızca başlangıçta yüklenir.
2. **Dynamic Layer (Dinamik Katman):** RPLidar A3 ve ZED 2i algılama hattından gelen filtrelenmiş anlık engel gözlemlerini işler. Hareketli tekneler, şamandıralar veya geçici engeller bu katmana yazılır ve belirli bir sönümlenme süresi (*decay / TTL*) sonunda otomatik olarak temizlenir.
3. **Inflation Layer (Şişirme Katmanı — `O(1)` Maliyet Sorgusu):** Hem statik hem dinamik katmandaki işgal edilmiş hücrelerden dışa doğru bir güvenlik halosu (*inflation radius*) oluşturur.
   - Aracın gövde yarıçapı (*inscribed radius*) içindeki hücreler **ölümcül engel (lethal / non-traversable)** olarak işaretlenir.
   - Güvenlik marjı bölgesindeki hücrelere, en yakın engele olan mesafeye göre üstel olarak azalan bir ceza maliyeti atanır:

$$w(n) = C_{\text{max}} \cdot \exp\left(-k \cdot \max(0,\; d(n) - r_{\text{inscribed}})\right)$$

- Bu ceza haritası, **Costmap güncellendiğinde tek seferde** önceden hesaplanır (precomputed). A* araması sırasında herhangi bir düğümün engel cezası $w(n)$ hesaplanırken en yakın engel taranmaz; yalnızca 2B diziden **`O(1)` doğrudan indeksleme** ile okunur.

---

## 🛠 Geliştirilmiş A* (Enhanced A*) Küresel Planlayıcı

Küresel yol planlayıcı (`src/ida_navigation/astar.py`), klasik A* algoritmasını deniz araçlarının kinematik gereksinimlerine ve güvenlik marjlarına göre genişletir:

$$f(n) = g(n) + h(n) + w(n)$$

| Terim | Tanım | Açıklama |
| :--- | :--- | :--- |
| $g(n)$ | Gerçek yol maliyeti | Başlangıçtan $n$ hücresine kadar kat edilen 8-yönlü (ortogonal `1.0`, diyagonal $\sqrt{2}$) mesafe maliyeti. |
| $h(n)$ | Sezgisel (Heuristic) maliyet | Mevcut hücreden hedefe olan Öklid (*Euclidean*) veya Octile mesafe tahmini. |
| $w(n)$ | Engel yakınlık cezası | Inflation Layer üzerinden **`O(1)`** sürede okunan önceden hesaplanmış güvenlik maliyeti. |

### Temel Özellikler
- **8-Yönlü Hareket & Köşe Kesme Koruması:** Diyagonal geçişlerde komşu ortogonal hücrelerin her ikisinin de güvenli olması doğrulanarak aracın engel köşelerine sürtünmesi engellenir.
- **Güvenli Orta Hat Eğilimi:** $w(n)$ cezası sayesinde planlayıcı, iki şamandıra veya dar geçit arasından geçerken duvarlara yapışmak yerine doğal olarak kanalın merkezine yönelir.
- **Waypoint Sadeleştirme / Yumuşatma:** Izgara kaynaklı zikzaklar temizlenerek yerel planlayıcıya pürüzsüz ara hedefler aktarılır.

---

## ⚡ Jetson Orin Nano Üzerinde Neden CPU Darboğazı Oluşturmaz?

Gömülü sistemlerde A* + Costmap mimarisinin işlemciyi aşırı yükleyeceği endişesi, yanlış mimari varsayımlardan kaynaklanır. SUNGUR-D mimarisinde dört temel tasarım kararı sayesinde CPU kullanımı düşük ve öngörülebilir kalır:

1. **GPU / CPU İş Yükü Ayrımı (Hardware Workload Split):**
   - Ağır derin öğrenme çıkarımı (**YOLOv10 + TensorRT FP16**) ve ZED 2i stereo derinlik işleme tamamen Jetson Orin Nano'nun **1024 çekirdekli Ampere GPU** biriminde yürütülür.
   - Navigasyon yığını (Costmap + Enhanced A* + Local Planner) saf sayısal dizi işlemleriyle **6 çekirdekli ARM Cortex-A78AE CPU** üzerinde çalışır; GPU kuyruğuyla kaynak yarışına girmez.
2. **Önceden Hesaplanmış `O(1)` Şişirme Maliyetleri (Precomputed Inflation Lookup):**
   - Saf uygulamalarda her A* düğüm genişletmesinde tüm engellere mesafe hesaplamak $O(N \cdot M)$ maliyete yol açar.
   - SUNGUR-D'de engel cezaları Inflation Layer içinde tek geçişte önceden hesaplandığı için A* iç döngüsündeki her maliyet sorgusu sabit zamanlı **`O(1)`** dizi erişimidir.
3. **Küresel ve Yerel Planlayıcı Frekans Ayrımı (Frequency Split):**
   - **Global Planner (Enhanced A*):** Sürekli 20–30 Hz'de koşmaz; yalnızca görev başlangıcında, yeni hedef atandığında veya mevcut rota üzerinde yeni bir engel belirdiğinde (**olay tetiklemeli / ~1–2 Hz**) çalışır.
   - **Local Planner:** Küresel rotayı takip etmek ve ani engellere tepki vermek için hafif geometrik hesaplamalarla **10–20 Hz** frekansında çalışır.
4. **Izgara Çözünürlüğü Optimizasyonu (Grid Resolution Tuning):**
   - ~1.0 m genişliğindeki bir İDA için **0.20 m – 0.25 m** hücre çözünürlüğü, manevra hassasiyeti ile arama uzayı boyutu arasında ideal dengeyi kurar.
   - Örneğin `40 m × 40 m` bir yarışma parkuru `0.25 m` çözünürlükte yalnızca `160 × 160` (`25.600` hücre) boyutundadır; bu ölçekte Enhanced A* planlama süresi milisaniyeler mertebesinde tamamlanır.

---

## 📦 Modül ve Yapılandırma Referansı

| Dosya | Görev |
| :--- | :--- |
| `src/ida_navigation/costmap.py` | İki katmanlı (Static + Dynamic) maliyet haritası, dinamik katman zaman aşımı (decay) ve `O(1)` erişimli Inflation Layer. |
| `src/ida_navigation/astar.py` | Geliştirilmiş A* küresel yol planlayıcı (`f = g + h + w`), 8-yönlü arama, köşe kesme koruması ve yol çıkarımı. |
| `src/ida_navigation/local_planner.py` | Yüksek frekanslı yerel yol takibi (lookahead / Pure Pursuit tabanlı hedef yönelim ve hız üretimi) ile reaktif engel sakınma. |
| `config/nav2_costmap.yaml` | ROS2 `nav2` uyumlu global/local costmap, `static_layer`, `obstacle_layer` ve `inflation_layer` yapılandırması. |
| `config/params.yaml` | Navigasyon, costmap çözünürlüğü, A* ağırlıkları ve yerel planlayıcı parametrelerinin merkezi tanımı. |
| `scripts/benchmark_navigation.py` | Farklı ızgara boyutları ve engel yoğunluklarında A* planlama gecikmesini (ms), genişletilen düğüm sayısını ve throughput performansını ölçen kıyaslama aracı. |

### Benchmark Çalıştırma

Navigasyon performansını kendi donanımınızda veya Jetson üzerinde doğrulamak için:

```bash
python scripts/benchmark_navigation.py
```

---

## 🌊 Gerçek Su Ortamı Değerlendirmeleri (Faz 4 Hazırlığı)

Karadaki otonom araçlardan farklı olarak, deniz yüzeyinde çalışan bir İDA'nın navigasyon sistemi şu çevresel etkenlere karşı dayanıklı olmalıdır:

- **Dalga ve Güneş Parlaması (Wave / Glint) Filtrelemesi:** Su sıçramaları ve dalga tepeleri Lidar üzerinde geçici sahte engeller oluşturabilir. Bu gürültüler Costmap'e yazılmadan önce `src/ida_perception/` katmanındaki **Statistical Outlier Removal (SOR)** ve **zamansal kararlılık (temporal persistence)** filtrelerinden geçirilir.
- **Dinamik Katman Sönümlenmesi (Dynamic Layer Decay):** Dinamik katmandaki her engel hücresi bir yaşam süresi (*decay / TTL*) taşır. Sensör tarafından tekrar doğrulanmayan geçici su yansımaları veya uzaklaşan hareketli tekneler haritada kalıcı "hayalet engel" (*ghost obstacle*) bırakmadan otomatik olarak silinir.
- **Akıntı ve Rüzgar Sürüklenmesi (Drift) Marjı:** Yan akıntı ve rüzgar altında aracın rotadan hafifçe sapması doğaldır. Bu nedenle `inflation_radius` değeri yalnızca gövde yarıçapına göre değil, beklenen yanal sürüklenme payını da kapsayacak şekilde tanımlanır ve yerel planlayıcı sürekli baş açısı düzeltmesi uygular.
