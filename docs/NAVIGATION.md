# SUNGUR-D — Otonom Navigasyon ve Dinamik Yol Planlama

## 1. USB Waypoint Yükleme ve ENU Projeksiyonu (`src/ida_navigation/geo_utils.py`)
- TEKNOFEST hakem çadırından alınan `dd.ddddddd` ondalık derece koordinat dosyası yerel metrik **ENU** düzlemine dönüştürülür.
- Ön-haritalama yasağı gereği statik harita kullanılmaz; tüm engeller görev sırasında dinamik olarak haritalanır.

## 2. Ön-Haritalamasız Dynamic Rolling Costmap (`src/ida_navigation/costmap.py`)
- Araç merkezli `40 m × 40 m` (`0.25 m` çözünürlüklü) kayan maliyet haritası, `3.0 s` TTL sönümlemesi ile sürüklenen dubalara ve anlık yansımalara uyum sağlar.
- Parkur-3 Kamikaze terminal fazında yalnızca **doğrulanan hedef duba** costmap'ten muaf tutulur; hedef dışı iki renkli duba için **TS3 yanlış temas cezasını** önlemek amacıyla ekstra kaçınma marjı eklenir.

## 3. Geliştirilmiş A\* ve LOS Güdümü (`astar.py`, `los_guidance.py`)
Küresel yol planlayıcı 8-yönlü arama ve köşe kesme koruması ile şu sayısal kararlı maliyet fonksiyonunu minimize eder:

$$f(n) = g(n) + h(n) + \frac{w}{d_{\text{obs}}(n) + \epsilon}$$

Üretilen rota, **Line-of-Sight (LOS)** güdüm katmanı tarafından kapalı döngü kontrolör için `(speed_setpoint, heading_setpoint)` referanslarına dönüştürülür.
