# 1B Dikey Hover ve İniş PID Modeli — Matematiksel Türetme

Bu belge, önceki çalışmam olan `fpv-hover-pid` deposunun `v1.0.0` sürümünde kullanılan fiziksel hareket denklemlerini, PID kontrol yasasını, analitik katsayı türetmesini ve sayısal çözüm adımlarını içerir. Tüm hesaplar SI birimlerinde (`kg`, `m`, `s`, `N`) yapılır; gaz yüzdesi ve kütle gösterimlerinde pratik birimlere dönüştürülür.

---

## 1. Koordinat Sistemi ve 1B Hareket Denklemi

Yukarı yön pozitif dikey eksen ($+z$) ve zemin $z = 0$ kabul edilir. Hava direnci ve motor gecikmesi `v1.0` kapsamında sıfır alındığında, Newton'un ikinci yasasından tek boyutlu hareket denklemi:

$$m \ddot{z} = F(t) - m g$$

Burada $m$ toplam kalkış kütlesi (`kg`), $g = 9.81\text{ m/s}^2$ yerçekimi ivmesi ve $F(t)$ dört motorun ürettiği toplam dikey itkidir (`N`). Durum vektörü $x = [z,\; v]^T$ ($v = \dot{z}$) olarak tanımlandığında iki birinci mertebe denklem elde edilir:

$$\dot{z} = v, \qquad \dot{v} = \frac{F(t)}{m} - g$$

### Zemin Kısıtı (Elastik Olmayan Temas)

Dron yerin altına inemez ($z \ge 0$):

1. $z \le 0$ ve $v < 0$ ise zemin teması (iniş) gerçekleşir; dokunuş hızı $v_{\text{iniş}} = |v|$ olarak kaydedilir, ardından $z = 0$ ve $v = 0$ yapılır.
2. $z = 0$ ve $F(t) \le m g$ ise yer normal tepkisi net kuvveti dengeler; $\dot{v} = 0$, $v = 0$ ve $z = 0$ korunur. Dron yalnızca $F(t) > m g$ olduğunda havalanır.

---

## 2. Yerçekimi İleri Beslemeli PID Kontrolcüsü

İrtifa hatası $e(t) = z_{\text{ref}}(t) - z(t)$ olmak üzere ham kuvvet komutu:

$$F_{\text{cmd}}(t) = m_{\text{est}} g + K_p e(t) + K_i I(t) + K_d \big(v_{\text{ff}}(t) - \dot{z}(t)\big)$$

Burada:

* **$m_{\text{est}} g$ (yerçekimi ileri beslemesi):** Kontrolcünün bildiği kütleyi dengeler. Nominal durumda $m_{\text{est}} = m = 0.650\text{ kg}$ (`6.3765 N`) olur.
* **Türev vuruşunu (*derivative kick*) önleme:** Hedef irtifa basamak şeklinde değiştiğinde $\dot{z}_{\text{ref}}$ yerine $v_{\text{ff}} = 0$ seçilir; türev terimi yalnızca $-K_d \dot{z}$ olarak ölçüm hızına uygulanır.
* **Rampa iniş hızı notu:** Kontrollü rampa inişte ($v_{\text{iniş}} = 1.0\text{ m/s}$), $v_{\text{ff}} = 0$ bırakılırsa $K_i = 0$ için $\Delta z_{\text{lag}} = \frac{2 \zeta}{\omega_n} v_{\text{iniş}}$ kadar sabit takip gecikmesi oluşur ($\zeta = 1.0, \omega_n = 2.0$ için `1.0 m`). Bu nedenle rampa segmentinde isteğe bağlı olarak $v_{\text{ff}}(t) = \dot{z}_{\text{ref}}(t)$ uygulanır (`config.json` içinde `use_ramp_velocity_ff`).

### İntegral ve Anti-Windup (*Clamping*)

İntegral terimi normalde $\dot{I}(t) = e(t)$ olarak güncellenir. Çıkış fiziksel doygunluğa çarptığında integralin kontrolsüz büyümesini (*windup*) önlemek için *clamping* kuralı uygulanır:

* Komut üst sınıra çarpmışsa ($F_{\text{cmd}} > F_{\max}$) ve $e(t) > 0$ ise integral güncellenmez.
* Komut alt sınıra çarpmışsa ($F_{\text{cmd}} < 0$) ve $e(t) < 0$ ise integral güncellenmez.
* Aksi hâllerde integral güncellenmeye devam eder.

---

## 3. Fiziksel İtki Doygunluğu ve Gaz Eşlemesi

Standart FPV dronlar (ters pervane / 3D modu hariç) aşağı yönde itki üretemez. Yukarı yönde ise `Endercrep/fpv-flight-calc` tezgâh verisi (`4 x T-Motor V2207 V3 1950KV + T5143S-3`, `23.4–24.0 V`) toplam itkiyi sınırlar:

$$F(t) = \text{clip}\big(F_{\text{cmd}}(t),\; 0,\; F_{\max}\big)$$

* **Baz ağırlık ($m = 0.650\text{ kg}$):** $mg = 6.3765\text{ N}$
* **Maksimum toplam itki ($6290.0\text{ g}$):** $F_{\max} = 6.290 \times 9.81 = 61.7049\text{ N}$ ($T/W = 9.68$)
* **Yukarı maksimum ivme:** $(F_{\max} - mg)/m = 85.12\text{ m/s}^2$ (yaklaşık `8.68 g`)
* **Aşağı maksimum ivme (gaz kapalı):** $-g = -9.81\text{ m/s}^2$

Gaz yüzdesi dönüşümünde `veri/motor_thrust_curve.csv` tablosu üzerinden doğrusal interpolasyon (`numpy.interp`) kullanılır. En düşük tezgâh ölçümü %20 gazda motor başına `224.2 g` (toplam `896.8 g`, yani `8.80 N`) olduğundan, bunun altındaki her itki noktası grafik ve raporlarda **%20 altı ekstrapolasyon** olarak işaretlenir.

---

## 4. Analitik Kazanç Türetmesi ve Kapalı Form Çözümler

Doygunluksuz bölgede, $K_i = 0$ ve $m_{\text{est}} = m$ için hareket denklemi ikinci mertebe lineer sabit katsayılı bir sisteme iner:

$$\ddot{z} + \frac{K_d}{m}\dot{z} + \frac{K_p}{m}z = \frac{K_p}{m} z_{\text{ref}}$$

Standart biçim olan $\ddot{z} + 2 \zeta \omega_n \dot{z} + \omega_n^2 z = \omega_n^2 z_{\text{ref}}$ ile katsayılar eşleştirilirse:

$$K_p = m \omega_n^2, \qquad K_d = 2 \zeta m \omega_n$$

Baz kurulum ($m = 0.650\text{ kg}$, $\omega_n = 2.0\text{ rad/s}$) için türetilen kazançlar:

| Sönüm Rejimi | $\zeta$ | $K_p$ (N/m) | $K_d$ (N·s/m) | Teorik Aşma |
|---|---:|---:|---:|---:|
| Eksik sönümlü | `0.5` | `2.60` | `1.30` | %16.3 |
| Kritik sönümlü | `1.0` | `2.60` | `2.60` | %0.0 |
| Aşırı sönümlü | `1.5` | `2.60` | `3.90` | %0.0 |

### Doğrulama İçin Kapalı Form Basamak Yanıtları ($z(0) = 0, \dot{z}(0) = 0$)

`betik/denetim.py`, RK4 çözücüsünü aşağıdaki analitik çözümlerle karşılaştırır:

1. **Eksik sönümlü ($\zeta < 1$, $\omega_d = \omega_n \sqrt{1 - \zeta^2}$):**
   $$z(t) = z_{\text{ref}} \left[ 1 - e^{-\zeta \omega_n t} \left( \cos(\omega_d t) + \frac{\zeta}{\sqrt{1 - \zeta^2}} \sin(\omega_d t) \right) \right]$$
   Teorik yüzde aşma: $M_p = 100 \cdot \exp\big(-\frac{\pi \zeta}{\sqrt{1 - \zeta^2}}\big)$ ($\zeta = 0.5$ için %16.3).

2. **Kritik sönümlü ($\zeta = 1$):**
   $$z(t) = z_{\text{ref}} \left[ 1 - (1 + \omega_n t) e^{-\omega_n t} \right]$$

3. **Aşırı sönümlü ($\zeta > 1$, $s_{1,2} = -\omega_n (\zeta \mp \sqrt{\zeta^2 - 1})$):**
   $$z(t) = z_{\text{ref}} \left( 1 + \frac{s_2 e^{s_1 t} - s_1 e^{s_2 t}}{s_1 - s_2} \right)$$
   $\zeta = 1.5, \omega_n = 2.0\text{ rad/s}$ için kutuplar $s_1 \approx -0.764\text{ rad/s}$ ve $s_2 \approx -5.236\text{ rad/s}$ olur.

### Doygunluk Kontrolü (`5 m` Basamak Seçimi)

Eksik sönümlü basamak yanıtında en küçük ivme $\ddot{z}_{\min} = -z_{\text{ref}} \omega_n^2 \exp\big(-\frac{\zeta}{\sqrt{1-\zeta^2}}(\pi - 2\arcsin\zeta)\big)$ değerinde oluşur. $\zeta = 0.5, \omega_n = 2.0\text{ rad/s}$ için:

* `z_ref = 10 m`: $\ddot{z}_{\min} \approx -11.94\text{ m/s}^2 < -9.81\text{ m/s}^2$ (alt doygunluk tetiklenir).
* `z_ref = 5 m`: $\ddot{z}_{\min} \approx -5.97\text{ m/s}^2 > -9.81\text{ m/s}^2$, $F_{\min} \approx 2.50\text{ N} > 0$, tepe komut $F_{\text{cmd}}(0) = 6.3765 + 2.60 \times 5 = 19.38\text{ N}$ (%31.4 $F_{\max}$). Doygunluksuz analitik bölge korunur.

### Kütle Sapmasında Kalıcı Hata ve $K_i$ Kararlılık Sınırı

Gerçek kütle $m$ ile kontrolcünün bildiği $m_{\text{est}}$ farklı olduğunda ve $K_i = 0$ (yalnızca P+D) kullanıldığında, kalıcı durumda ($\ddot{z} = 0, \dot{z} = 0$) kuvvet dengesi:

$$e_{\text{ss}} = \frac{(m - m_{\text{est}}) g}{K_p}$$

Örneğin $m = 0.850\text{ kg}$, $m_{\text{est}} = 0.650\text{ kg}$ ve $K_p = 2.60\text{ N/m}$ için dron hedefin `0.75 m` altında asılı kalır (`e_ss = +0.755 m`).

`I` terimi eklendiğinde kapalı çevrim karakteristik denklemi $m s^3 + K_d s^2 + K_p s + K_i = 0$ olur. Routh–Hurwitz kararlılık koşulu (doygunluksuz bölgede):

$$0 < K_i < \frac{K_d K_p}{m}$$

Nominal kazançlarda ($\omega_n = 2.0, \zeta = 1.0$) bu üst sınır $m = 0.650\text{ kg}$ için `10.40 N/(m·s)`, $m = 0.850\text{ kg}$ için `7.95 N/(m·s)` düzeyindedir; `v1.0` nominal $K_i = 1.0\text{ N/(m·s)}$ ile geniş kararlılık marjında çalışır. Doygunluk ve *anti-windup* farkını görünür kılan ek senaryoda (`10 m` basamak, $\omega_n = 3.5\text{ rad/s}$) ilk an komutu $86.0\text{ N} > F_{\max}$ olduğundan üst doygunluk bilinçli olarak tetiklenir.

---

## 5. Sayısal Çözüm: 4. Mertebe Runge–Kutta (RK4)

Sabit zaman adımı $h = \Delta t = 0.005\text{ s}$ (`200 Hz`) ile durum güncellemesi:

$$k_1 = f(t_n, x_n), \qquad k_2 = f\left(t_n + \frac{h}{2}, x_n + \frac{h}{2} k_1\right)$$

$$k_3 = f\left(t_n + \frac{h}{2}, x_n + \frac{h}{2} k_2\right), \qquad k_4 = f(t_n + h, x_n + h k_3)$$

$$x_{n+1} = x_n + \frac{h}{6}(k_1 + 2 k_2 + 2 k_3 + k_4)$$

İntegral terimi ve *clamping* bayrağı her adımda kontrolcü katmanında güncellenir.

---

## 6. `v1.0` Varsayımları ve Kapsam Dışı Etkiler

* **Sıfır aerodinamik sürüklenme ($C_d A = 0$):** Dikey iniş/tırmanışta hava direnci ihmal edilmiştir.
* **Anlık motor/ESC yanıtı ($\tau_m = 0$):** Pervane devir ataleti ve ESC gecikmesi modellenmemiştir.
* **Sabit voltaj / sabit itki sınırı:** Pil voltaj düşüşünün (*sag*) maksimum itkiyi uçuş boyunca azaltması kapsam dışıdır.
* **Gürültüsüz ideal durum geri beslemesi:** IMU/barometre gürültüsü, gecikme ve rüzgâr/yer etkisi (*ground effect*) eklenmemiştir.
* **Saha doğrulaması yok:** Bu çalışma gerçek uçuş testi yerine analitik kapalı form çözümle doğrulanan sayısal kontrol laboratuvarıdır.
