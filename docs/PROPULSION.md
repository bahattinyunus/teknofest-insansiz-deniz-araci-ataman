# ⚙️ İtki Sistemi ve Kontrol (Propulsion & Control)

> [!NOTE]
> **Doğrulama Durumu:** Kapalı döngü PID kontrolörler, diferansiyel T200 itki mikseri ve 3-DOF katamaran dinamik simülatörü (`src/ida_control/`) **simülasyon ortamında** doğrulanmıştır (Faz 3). Gerçek su hidrodinamik katsayı tanımlaması ve saha PID ayarı **Faz 4** kapsamında yapılacaktır.

---

## 🚤 Mekanizma ve Donanım Karakteristiği

Aracımız, katamaran gövde arkasına simetrik olarak yerleştirilmiş iki adet **BlueRobotics T200** fırçasız su altı motoru ile diferansiyel sürüş (*differential thrust*) prensibinde çalışır.

| Parametre | Değer |
| :--- | :--- |
| **Motor Modeli** | 2× BlueRobotics T200 (Brushless Thruster) |
| **Nominal Besleme Gerilimi** | 16.0 V (4S LiPo — tam şarj 16.8 V, kritik eşik 13.6 V) |
| **Maksimum İtki (Motor Başına)** | ~5.1 kgf @ 16 V (ileri), ~4.1 kgf @ 16 V (geri) |
| **ESC Kontrol Sinyali** | Standart PWM: `1100 µs` (tam geri) — `1500 µs` (nötr) — `1900 µs` (tam ileri) |
| **Konfigürasyon** | Katamaran arkası çift motor (eksen açıklığı $B \approx 0.60\text{ m}$) |

### ⚡ Güç Yönetimi ve İzolasyon
Elektronik işlem birimleri (NVIDIA Jetson Orin Nano, Pixhawk 6C, ZED 2i, RPLidar A3) ana itki bataryasından izole edilmiş voltaj regülatörleri (veya ayrı aviyonik besleme hattı) üzerinden beslenir. Böylece T200 motorlarının ani kalkışlarda çektiği yüksek akım darbeleri sensör verilerinde gerilim düşümü (*brown-out*) veya elektromanyetik parazit oluşturmaz.

---

## 🎮 Kapalı Döngü PID Kontrolör Mimarisi

İDA'nın ileri hızı (*surge/thrust*) ve yönelimi (*yaw/heading*), ayrık zamanlı kapalı döngü PID kontrolörler (`src/ida_control/`) tarafından yönetilir:

$$u[k] = K_p e[k] + I[k] + K_d \frac{e[k] - e[k-1]}{\Delta t}$$

### 1. İntegral Doygunluk Koruması (Anti-Windup)
Su direnci veya keskin dönüşler sırasında kontrol çıktısı aktüatör limitlerine ($u_{\min}, u_{\max}$) ulaştığında integral teriminin kontrolsüz büyümesini engellemek için **Anti-Windup (Clamping / Conditional Integration)** uygulanır:
- İntegral birikimi `[-integral_limit, +integral_limit]` aralığında sınırlandırılır.
- Çıkış doygunluktayken hatanın doygunluğu artıracak yöndeki integrasyonu durdurulur; böylece hedefe ulaşıldığında aşırı aşım (*overshoot*) ve salınım engellenir.

### 2. Baş Açısı Sarma Koruması (Heading Wrap-Around)
Yaw PID kontrolöründe hedef açı $\psi_{\text{hedef}}$ ile mevcut açı $\psi$ arasındaki fark doğrudan çıkarma yerine en kısa açısal yola normalize edilir:

$$e_\psi = \text{atan2}\left(\sin(\psi_{\text{hedef}} - \psi),\; \cos(\psi_{\text{hedef}} - \psi)\right) \in [-\pi, \pi]$$

Bu sayede araç örneğin $+178^\circ$ yöneliminden $-178^\circ$ hedefine geçerken ters yönde $356^\circ$ dönmek yerine doğrudan $4^\circ$ dönüş gerçekleştirir.

---

## 🔀 BlueRobotics T200 Diferansiyel İtki Mikseri (Thruster Mixer)

PID kontrolörlerinden gelen normalize ileri itki ($u_{\text{surge}} \in [-1, 1]$) ve dönüş ($u_{\text{yaw}} \in [-1, 1]$) komutları, sol ve sağ motor komutlarına dönüştürülür (`src/ida_control/`):

$$T_{\text{sol}} = u_{\text{surge}} + u_{\text{yaw}}, \qquad T_{\text{sağ}} = u_{\text{surge}} - u_{\text{yaw}}$$

Komutlar $[-1, 1]$ sınırını aşarsa, manevra kontrolünü kaybetmemek için oransal ölçekleme (*desaturation*) uygulanır. Ardından gerçek donanım fiziksel kısıtları için üç koruma katmanı devreye girer:

1. **Ölü Bölge (Deadband) Kompanzasyonu:** BlueRobotics Basic ESC sürücüleri nötr `1500 µs` etrafında yaklaşık `±25–35 µs` ölü bölgeye sahiptir. Sıfır dışı küçük kontrol komutları doğrudan ölü bölge dışına haritalanarak düşük hızda hassas konumlandırma (liman yanaşması vb.) sağlanır.
2. **Eğim Hızı Sınırlama (Slew-Rate Limiting):** Motor komutunun saniyedeki değişim hızı $\left|\frac{\Delta u}{\Delta t}\right| \le r_{\max}$ ile kısıtlanır. Bu sayede:
   - Ani ileri-geri geçişlerinde ESC aşırı akım koruması tetiklenmez.
   - Pervane kavitasyonu ve ani gövde yalpalaması azaltılır.
3. **Gerilim Kompanzasyonu (Voltage Compensation):** 4S LiPo batarya görev boyunca `16.8 V` seviyesinden `14.0 V` civarına indikçe aynı PWM değerinde üretilen itki kuvveti düşer. Mikser, anlık ölçülen batarya gerilimi $V_{\text{bat}}$ ile nominal gerilim $V_{\text{nom}}$ oranını kullanarak ölçekleme uygular:

$$u_{\text{comp}} = \text{clip}\left(u \cdot \frac{V_{\text{nom}}}{V_{\text{bat}}},\; -1,\; 1\right)$$

Son olarak telafi edilmiş komutlar `[1100, 1900] µs` PWM aralığına dönüştürülerek Pixhawk 6C çıkışlarına aktarılır.

---

## 🌊 3-DOF Katamaran Dinamik Simülatörü

Kontrol ve navigasyon algoritmalarını gerçek su testlerinden önce kapalı döngü olarak doğrulamak için `src/ida_control/` altında Fossen formülasyonuna dayalı düzlemsel **3-DOF (Surge $u$, Sway $v$, Yaw $r$)** katamaran dinamik modeli geliştirilmiştir:

$$\mathbf{M}\dot{\boldsymbol{\nu}} + \mathbf{C}(\boldsymbol{\nu})\boldsymbol{\nu} + \mathbf{D}(\boldsymbol{\nu})\boldsymbol{\nu} = \boldsymbol{\tau}_{\text{itki}} + \boldsymbol{\tau}_{\text{çevre}}$$

- **Durumlar:** Gövde ekseninde ileri hız $u$, yanal sürüklenme hızı $v$, dönüş hızı $r$ ile dünya ekseninde konum $(x, y, \psi)$.
- **Kütle ve Ek Kütle ($\mathbf{M} = \mathbf{M}_{RB} + \mathbf{M}_A$):** Katamaran gövde kütlesi, atalet momenti $I_z$ ve suyun gövdeyle birlikte ivmelenen hidrodinamik ek kütle bileşenleri.
- **Doğrusal ve Karesel Sönümleme ($\mathbf{D}(\boldsymbol{\nu})$):** Düşük hızlarda viskoz doğrusal direnç ile yüksek hızlarda hızın karesiyle artan hidrodinamik sürüklenme.
- **Diferansiyel İtki Girişi ($\boldsymbol{\tau}_{\text{itki}}$):** Sol ve sağ motor itkilerinden ($F_L, F_R$) üretilen toplam ileri kuvvet $F_x = F_L + F_R$ ve motor açıklığı $B$ üzerinden üretilen dönüş momenti $M_z = \frac{B}{2}(F_L - F_R)$.
- **Çevresel Bozucu Etkiler ($\boldsymbol{\tau}_{\text{çevre}}$):** Simülasyon senaryolarında rüzgar ve su akıntısı bozucu kuvvet/momentleri eklenerek PID kontrolörlerin dayanıklılığı test edilir.

---

## 📦 Modül ve Yapılandırma Referansı

| Dosya | Görev |
| :--- | :--- |
| `src/ida_control/pid.py` | Anti-windup korumalı ve baş açısı sarma (*heading wrap-around*) destekli kapalı döngü hız ve yönelim PID kontrolörleri. |
| `src/ida_control/thruster_mixer.py` | BlueRobotics T200 diferansiyel itki mikseri; ölü bölge kompanzasyonu, eğim hızı sınırlama (*slew-rate*), gerilim kompanzasyonu ve PWM haritalama. |
| `src/ida_control/usv_simulator.py` | Fossen formülasyonlu 3-DOF (Surge, Sway, Yaw) katamaran hidrodinamik simülatörü. |
| `config/params.yaml` | PID kazançları, T200 mikser limitleri ve batarya güvenlik eşiklerinin merkezi tanımı (`control:` ve `mission:` bölümleri). |
