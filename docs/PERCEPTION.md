# SUNGUR-D — Algılama ve Sensör Füzyonu (TEKNOFEST 2026 V1.2)

## 1. Stereo Görsel Algılama ve V1.2 Duba Sınıflandırması
- **Kamera:** Stereolabs **ZED 2i** (IP66 sızdırmaz, `1280×720 @ 30 FPS`).
- **Derin Öğrenme:** NVIDIA Jetson Orin Nano üzerinde **YOLOv10s (TensorRT FP16, `640×640`)** %100 araç üstü çalışır; yere görüntü aktarımı yapılmaz.
- **V1.2 Duba Sınıfları (`src/ida_perception/buoy_specs.py`):**
  - **Parkur Kenar Dubası:** Armut tip, **Turuncu (`RAL 2003`)**, Ø 30 cm × 50 cm (bayrak hariç).
  - **Engel Dubası:** Armut tip, **Sarı (`RAL 1026`)**, Ø 30 cm × 50 cm (bayrak hariç).
  - **Parkur-3 Hedef Dubaları:** Büyük hedef dubası, **Siyah (`RAL 9005`) / Kırmızı (`RAL 3026`) / Yeşil (`RAL 6037`)**, Ø 640 mm × 950 mm.
  - **Dış Güvenlik Çiti:** Beyaz sosis tip dubalar yalnızca parkur dışındadır ve algılama hattında dışlanır.

## 2. 2B LiDAR Gürültü Filtreleme ve Kümeleme (`src/ida_perception/lidar_filter.py`)
- **Sensör:** **RPLidar A3** (yağmur ve deniz serpintisine karşı optik şeffaf su geçirmez kubbe içinde).
- **SOR (Statistical Outlier Removal):** Deniz serpintisi ve güneş parlaması kaynaklı izole noktaları eler.
- **Öklid Kümeleme & Zamansal Kararlılık:** Ardışık `min_consecutive_frames = 3` karede doğrulanan kümeler dinamik costmap'e ve Dosya 1b LiDAR MP4 kaydına aktarılır.

## 3. 5-Durumlu Marine EKF (`src/ida_perception/ekf_fusion.py`)
- Durum vektörü $\mathbf{x} = [x, y, \psi, v, \omega]^T$ üzerinden GNSS, Pixhawk 6C IMU ve görsel odometri verilerini $\pm\pi$ açı sarma korumasıyla birleştirir.
