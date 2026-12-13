# SUNGUR-D — İtki, Kapalı Döngü Kontrol ve Güç Kesme Mimarisi

## 1. Elektrikli İtki Sistemi (`src/ida_control/thruster_mixer.py`)
- **Motorlar:** 2× **BlueRobotics T200 fırçasız (brushless)** su altı iticisi; köreltilmiş pervane uçları ve **parmak korumalı nozul** içinde.
- **Asimetrik İtki Karakteristiği:** ~50.0 N ileri (~5.1 kgf) / ~40.2 N geri (~4.1 kgf) (@16V) diferansiyel katamaran tahriki.
- **Batarya:** Sızdırmaz bölme içinde **4S LiPo (14.8 V nominal, 16.8 V tam dolu)** + Jetson/Pixhawk için izole DC-DC regülatörler.
- **Donanım Korumaları:** ESC `±30 µs` ölü bölge telafisi, `2.0 s⁻¹` slew-rate sınırlaması ve 4S LiPo voltaj kompanzasyonu.

## 2. Ayrık Zamanlı PID Kontrol (`src/ida_control/pid.py`)
- **Hız (Surge) & Yönelim (Yaw) PID:** Koşullu anti-windup, türev alçak geçiren filtresi ve $\pm 180^\circ$ geçişinde istemsiz dönmeyi önleyen `atan2(sin, cos)` açı sarma koruması içerir.

## 3. Fiziksel ve Uzaktan Güç Kesme (E-Stop — §4.2)
- Gövde üstü **kırmızı fiziksel acil durdurma anahtarı** ve YKİ/RC üzerinden tetiklenen **uzaktan RF kontaktör/röle kesici**, yalnızca PWM sinyalini değil doğrudan **motor ana güç hattını** keser.
- Yazılım tarafında `T200ThrusterMixer.set_estop()` kilidi ile tüm çıkışlar anında `0 N` / `1500 µs` nötr duruma çekilir.
