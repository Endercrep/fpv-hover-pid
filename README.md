# fpv-hover-pid

Reproducible 1D vertical hover and controlled descent PID simulator (`RK4` + clamping anti-windup) for a 4-motor FPV drone using thrust bounds from `fpv-flight-calc`.

Dört motorlu bir FPV dronun dikey (`z`) ekseninde hedef irtifaya (hover) ve kontrollü rampa inişe verdiği yanıtı; sönüm oranı (`zeta`), kütle sapması ve itki doygunluğu (`anti-windup`) açısından inceleyen yeniden üretilebilir Python simülatörü.

![Hover ve İniş Animasyonu](gorsel/hover_inis_animasyon.gif)
*`zeta = 1.0`, `omega_n = 2.0 rad/s`, `0 -> 5 m` hover ve `1.0 m/s` rampa iniş akışı (`gorsel/` çıktısı model simülasyonudur; itki üst sınırı T-Motor tezgâh verisine dayanır).*

## Problem

650 g sınıfı 4 motorlu bir FPV dronun dikey ekseninde, yerçekimi ileri beslemeli PID kontrolcüsü farklı sönüm oranlarında nasıl davranır; (a) aşma ve yerleşme süresi nasıl değişir, (b) kütle sapmasında `I` terimi ve *anti-windup* ne işe yarar, (c) itki talebi tezgâh verisine göre hangi bölgede kalır?

## Kısa Sonuç (`v1.0.0`)

- **Analitik doğrulama (`dt = 0.005 s`, ZOH):** `RK4` ile kapalı form basamak yanıtı arasındaki en büyük fark `zeta = 0.5` için `0.0151 m`, `zeta = 1.0` için `0.0095 m`, `zeta = 1.5` için `0.0070 m` olmuştur.
- **Nominal `0 -> 5 m` + `1.0 m/s` iniş:** `zeta = 1.0` `%0` aşma ve `2.92 s` yerleşme süresiyle en dengeli yanıtı vermiştir (`zeta = 0.5` `%16.40` aşma, `zeta = 1.5` `5.33 s` yerleşme).
- **Kütle sapması (`0.85 kg` gerçek vs. `0.65 kg` tahmin):** `P+D` hover sonunda `+0.755 m` hata bırakırken `PID (Ki = 1.0, clamping)` hatayı `-0.023 m` seviyesine indirmiştir.

## Belgeler ve Görseller

- Türetme: [`turetme.md`](turetme.md)
- Detaylı tablolar ve sınırlar: [`sonuc.md`](sonuc.md)
- ![Adım ve İniş Yanıtı](gorsel/adim_ve_inis_yaniti.png)
- ![Kütle Sapması ve Anti-Windup Kıyas](gorsel/ki_antiwindup_kiyas.png)

## Kaynak ve Atıf

- Motor-pervane itki sınırları ve baz kütle bağlamı için [`Endercrep/fpv-flight-calc`](https://github.com/Endercrep/fpv-flight-calc) (`v1.0.0`, T-Motor VELOX V2207 V3 1950KV + T5143S-3) referans alınmıştır.
- Bağımsız çalışmadır, hakem denetiminden geçmemiştir.

## Not

Çalışmada Github sayfası ve doküman düzenlemesi için yapay zekadan destek alınmıştır

## Çalıştırma

```cmd
set PYTHONPATH=betik
python betik/denetim.py
python betik/grafik.py
