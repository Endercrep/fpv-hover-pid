# Sonuçlar, Doğrulama ve Sınırlar — `fpv-hover-pid` (`v1.0.0`)

Bu belge, `betik/denetim.py` ve `betik/grafik.py` çalıştırmalarından elde edilen sayısal sonuçları, analitik sınama hatalarını ve model sınırlarını özetler. İtki sınırları ve baz kütle bağlamı için `Endercrep/fpv-flight-calc` tezgâh verisi referans alınmıştır.

---

## 1. Analitik Doğrulama (`Ki = 0`, Doygunluksuz `5 m` Basamak)

Sabit adımlı RK4 (`dt = 0.005 s`, ZOH) çözücüsü, ikinci mertebe sistemin kapalı form basamak yanıtıyla karşılaştırılmıştır (`m = 0.650 kg`, `omega_n = 2.0 rad/s`):

| Rejim | `zeta` | `Kp` (N/m) | `Kd` (N·s/m) | Maks. \|RK4 − Analitik\| (m) |
|---|---:|---:|---:|---:|
| Eksik sönümlü | `0.5` | `2.60` | `1.30` | `1.509e-02` |
| Kritik sönümlü | `1.0` | `2.60` | `2.60` | `9.496e-03` |
| Aşırı sönümlü | `1.5` | `2.60` | `3.90` | `6.963e-03` |

---

## 2. Nominal Hover ve Rampa İniş (`0 → 5 m`, `1.0 m/s` İniş)

| `zeta` | Aşma (%) | %2 Yerleşme Süresi (s) | İniş Dokunuş Hızı (m/s) | Doygunluk Oranı (%) | Hover Gazı (Not) |
|---:|---:|---:|---:|---:|---|
| `0.5` | `16.40` | `4.04` | `1.00` | `0.0` | `%14.5` (`%20` altı ekstrapolasyon) |
| `1.0` | `0.00` | `2.92` | `0.98` | `0.0` | `%14.5` (`%20` altı ekstrapolasyon) |
| `1.5` | `0.00` | `5.33` | `0.97` | `0.0` | `%14.5` (`%20` altı ekstrapolasyon) |

![Adım ve İniş Yanıtı](gorsel/adim_ve_inis_yaniti.png)

---

## 3. Kütle Sapması ve İntegral Etkisi (`0.85 kg` Gerçek vs. `0.65 kg` Tahmin)

| Kontrolcü | Hover Sonu Hata (m) | İniş Dokunuş Hızı (m/s) | Yorum |
|---|---:|---:|---|
| `P+D` (`Ki = 0`) | `+0.755` | `1.00` | İleri besleme eksikliğinden kalıcı irtifa açığı |
| `PID` (`Ki = 1.0`, clamping) | `-0.023` | `0.97` | Kalıcı hata büyük ölçüde kapanır |

![Kütle Sapması ve Anti-Windup Kıyas](gorsel/ki_antiwindup_kiyas.png)
![Hover ve İniş Animasyonu](gorsel/hover_inis_animasyon.gif)

---

## 4. Kapsam ve Sınırlar

* **Saha doğrulaması yok:** Gerçek FPV uçuş logu veya kapalı döngü test tezgâhı kullanılmamıştır.
* **Ekstrapolasyon uyarısı:** Baz hover itkisi (`6.38 N`), tezgâh tablosundaki en düşük ölçümün (`%20` gaz) altındadır.
* **İhmal edilen etkiler:** Dikey sürüklenme (`Cd = 0`), motor/ESC gecikmesi (`tau_m = 0`), pil voltaj düşüşü (*sag*), rüzgâr/yer etkisi ve sensör gürültüsü `v1.0` kapsamı dışındadır.
