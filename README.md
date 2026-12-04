# Lotus Quadcopter: Simulink Modeli ve Python Simülasyonu

LOTUS çok rotorlu İHA'sı için hazırlanan **6 serbestlik dereceli quadcopter modeli ve PID kontrolcüsü**. Orijinal çalışma MATLAB/Simulink'te yapıldı. Model bu depoda blok blok **Python'a aktarıldı**, modeli uçuramayan hatalar bulundu ve düzeltilmiş hali simüle edildi. Ardından modele **x–y konum kontrolü** eklendi ve araç kare bir rotada uçuruldu ([Konum kontrolü](#konum-kontrolü-kademeli-kontrol)).

<p align="center">
  <img src="docs/images/lotus_ucus.gif" width="95%" alt="Lotus quadcopter uçuş animasyonu">
</p>
<p align="center"><sub>Düzeltilmiş model: 2 m'ye kalkış, sapma (yaw), yuvarlanma (roll) ve yunuslama (pitch) komutları. Sağda irtifa, açılar ve motor hızları.</sub></p>

## Kontrol yapısı

```mermaid
flowchart LR
    R["Referanslar<br/>z = 2 m<br/>φ, θ, ψ darbeleri"] --> E((−))
    E --> PZ[PID z]
    E --> PF[PID φ]
    E --> PT[PID θ]
    E --> PS[PID ψ]
    PZ --> FF["+ m·g<br/>÷ cosφ·cosθ"]
    FF --> MX["Mikser<br/>4 kanal → ω₁²…ω₄²"]
    PF --> MX
    PT --> MX
    PS --> SAT[Sınır] --> MX
    MX --> MOT["Motorlar<br/>0 ≤ ω ≤ ω_max"]
    MOT --> U["U₁ itki<br/>U₂, U₃, U₄ torklar<br/>Ωr rotor hızı"]
    U --> PL["6-DOF gövde<br/>dinamiği"]
    PL -->|z, φ, θ, ψ| E
```

Dört bağımsız döngü vardır: irtifa (z), yuvarlanma (φ), yunuslama (θ) ve sapma (ψ). Her PID paralel formdadır ve türev terimi N = 100 filtresiyle süzülür. Mikser, istenen kuvvet ve torkları X düzenindeki (kollar 45°) dört motorun hız karesine dağıtır.

## Model

**Motorlar ve kuvvetler** (b: itki katsayısı, d: sürüklenme torku katsayısı, l: kol uzunluğu):

```
U₁ = b(ω₁² + ω₂² + ω₃² + ω₄²)                     toplam itki
U₂ = b·sin45°·(ω₁² − ω₂² − ω₃² + ω₄²)             yuvarlanma
U₃ = b·sin45°·(ω₁² + ω₂² − ω₃² − ω₄²)             yunuslama
U₄ = d(ω₁² − ω₂² + ω₃² − ω₄²)                     sapma
Ωr = ω₁ − ω₂ + ω₃ − ω₄                            jiroskopik etki için
```

**Dönme dinamiği** (rotor jiroskopik terimi Jr dahil):

```
φ̈ = [ l·U₂ + Jr·Ωr·θ̇ + θ̇ψ̇(Iyy − Izz) ] / Ixx
θ̈ = [ l·U₃ − Jr·Ωr·φ̇ + φ̇ψ̇(Izz − Ixx) ] / Iyy
ψ̈ = [ U₄ + θ̇φ̇(Ixx − Iyy) ] / Izz
```

**Öteleme dinamiği:**

```
ẍ = (U₁/m)(cosφ·sinθ·cosψ + sinφ·sinψ)
ÿ = (U₁/m)(cosφ·sinθ·sinψ − sinφ·cosψ)
z̈ = (U₁/m)·cosφ·cosθ − g
```

Bunlar standart ZYX dönüşümünden gelen denklemlerdir. Orijinal modelde ẍ denklemindeki sinθ teriminin işareti terstir (bkz. hata 5).

| Parametre | Değer |
|---|---|
| Kütle m | 2,16 kg |
| Kol uzunluğu l | 0,225 m |
| Ixx, Iyy, Izz | 0,1002 · 0,0888 · 0,0642 kg·m² |
| b, d, Jr | 0,04439 · 6,194·10⁻⁵ · 5,0·10⁻⁵ |
| Simülasyon | 60 s, değişken adımlı RK45, maks. adım 5 ms |

## Orijinal modelde bulunan hatalar

`Lotus_SON.slx` olduğu gibi çalıştırıldığında araç kalkamaz ve **serbest düşüşe geçer**: 60 saniyede −17 km. Modeldeki Scope4 penceresinin kayıtlı eksen aralığı da (−190 km'ye kadar) bunu gösterir. Python'a aktarılmış model bu davranışı birebir tekrarlıyor. Sebepler:

1. **Motor hızı sınırı ±1,6.** Bu sınırla maksimum itki b·4·1,6² = 0,45 N, ağırlık ise 21,2 N. Havada kalmak için gereken hız ω ≈ 10,9.
2. **Signed Sqrt + simetrik sınır.** Mikser negatif ω² istediğinde motor "ters dönüyor" ve yine pozitif itki üretiyor. Bu, torkun işaretini bozuyor.
3. **İrtifa döngüsü kararsız.** PID (P = 1, I = 1, D = 0) ve yerçekimi telafisi yok. Kapalı döngü karakteristiği m·s³ + Kp·s + Ki; s² terimi olmadığı için Routh ölçütüne göre kararlı olamaz.
4. **Sapma döngüsü sönümsüz.** D = 0. Ayrıca d çok küçük olduğu için 0,2 rad'lık sapma komutu motorları doyuruyor ve irtifayı da bozuyor.
5. **X ivmesi bloğunda işaret hatası.** Modelde ẍ = (U₁/m)(sinφ·sinψ − cosφ·sinθ·cosψ) olarak kurulmuş. ÿ denklemi standart dönüşümle uyumluyken x denklemindeki sinθ teriminin işareti ters. Bu hata x ve y eksenlerini birbirine uyumsuz hale getirir: istenen ivmeden açı referansı hesaplayan dönüşüm ψ = 45°'de tekilleşir ve konum kontrolü kurulamaz. Açı ve irtifa sonuçlarını etkilemez, yalnızca yatay hareketi etkiler.

`Lotus_SON.m` betiğinde de üç hata var: var olmayan `Lotus_Usman` modelini çağırıyor; `7.5*10-7` ifadesi 7,5·10⁻⁷ değil 68 ediyor; `b1` formülü ters (m·g/4 / ω² olmalı). Bu değişkenler modelde kullanılmadığı için sonucu etkilemiyorlar.

## Düzeltmeler

| | Orijinal | Düzeltilmiş |
|---|---|---|
| Motor hızı sınırı | ±1,6 | 0 … 16 (itki/ağırlık ≈ 2,1) |
| Motor komutu | signed √ω² | √max(ω², 0): motor ters dönemez |
| İrtifa kontrolü | PID(1, 1, 0) | PID(5, 1, 3) + m·g ileri besleme |
| Sapma kontrolü | PID(1,8, 0,2, 0) | PID(1,8, 0,2, 0,6) + ±0,03 N·m sınır |
| Yuvarlanma / yunuslama | PID(1,55, 0,35, 0,56) | aynı |
| X ivmesi | −cosφ·sinθ·cosψ | +cosφ·sinθ·cosψ (standart ZYX) |

Mikser yapısı ve referans sinyalleri değiştirilmedi. Gövde dinamiğinde yalnızca x denklemindeki işaret düzeltildi.

## Sonuçlar

<p align="center">
  <img src="docs/images/irtifa_karsilastirma.png" width="95%" alt="Orijinal ve düzeltilmiş modelde irtifa">
</p>

| Ölçüt | Değer |
|---|---|
| İrtifa | 2 m'ye ~2 s'de çıkış, ilk aşma 2,70 m, 30–60 s aralığında hata < 3 mm |
| Yuvarlanma takibi (0,199 rad) | oturduktan sonra hata < 2 mrad, aşma ~%25 |
| Yunuslama takibi (0,199 rad) | oturduktan sonra hata < 1 mrad |
| Sapma takibi (0,2 rad) | ~1 s gecikme, hata < 0,025 rad |

<p align="center">
  <img src="docs/images/aci_takibi.png" width="80%" alt="Açı takibi">
</p>

Komut geçişlerinde motorlar kısa süreli olarak sınıra (0 veya 16) dayanır; bu, d katsayısının küçüklüğünden gelen sınırlı sapma yetkisini gösterir.

<p align="center">
  <img src="docs/images/motor_hizlari.png" width="80%" alt="Motor hızları">
</p>

**Yatay kayma bir hata değildir.** Orijinal senaryoda x–y konum kontrolü yoktur ve araç 30 s boyunca 0,2 rad eğik tutulur. İtkinin yatay bileşeni aracı yaklaşık 2 km sürükler. Bu sorun bir sonraki bölümdeki konum kontrolüyle çözülüyor.

<p align="center">
  <img src="docs/images/yorunge_3b.png" width="60%" alt="3B yörünge">
</p>

## Konum kontrolü (kademeli kontrol)

<p align="center">
  <img src="docs/images/lotus_konum_kontrolu.gif" width="95%" alt="Konum kontrolüyle kare rota uçuşu">
</p>

Orijinal modelde yalnızca irtifa ve açılar kontrol ediliyordu. Mevcut açı PID'lerinin dışına bir **x–y konum döngüsü** eklendi. Dış döngü konum hatasından istenen ivmeyi hesaplar ve bunu iç döngünün takip edeceği yuvarlanma ve yunuslama açılarına çevirir.

```mermaid
flowchart LR
    W["Hedef nokta<br/>(x_r, y_r)"] --> E((−))
    E --> PD["Dış döngü<br/>PD konum<br/>a = Kp·e − Kd·v"]
    PD --> INV["Ters dönüşüm<br/>a → φ_r, θ_r<br/>(ψ'ye göre)"]
    INV --> LIM["Eğim sınırı<br/>±0,30 rad"]
    LIM --> IN["İç döngü<br/>φ, θ PID'leri<br/>+ mikser"]
    IN --> PL["Gövde<br/>dinamiği"]
    PL -->|x, y, ẋ, ẏ| E
    PL -->|φ, θ| IN
```

**Dış döngü:** Konum hatasına orantısal, hıza türevsel etki uygulanır. İstenen ivme ±3 m/s² ile sınırlanır.

```
a_x = Kp·(x_r − x) − Kd·ẋ ,   a_y = Kp·(y_r − y) − Kd·ẏ         Kp = 1,0   Kd = 2,0
```

**Ters dönüşüm:** Küçük açılarda öteleme denklemleri ẍ ≈ g(θ·cosψ + φ·sinψ), ÿ ≈ g(θ·sinψ − φ·cosψ) olur. Bu doğrusal sistem çözülerek açı referansları elde edilir:

```
θ_r = (a_x·cosψ + a_y·sinψ) / g
φ_r = (a_x·sinψ − a_y·cosψ) / g
```

Sapma açısı (ψ) hesaba katıldığı için araç hangi yöne bakarsa baksın doğru yöne eğilir. İç döngünün kazançları ve mikser değiştirilmedi. Dış döngü kazançları, iç döngüden yaklaşık 4 kat yavaş olacak şekilde, aşma ile oturma süresi arasında tarama yapılarak seçildi.

**Senaryo:** Araç 2 m'ye kalkar ve 8 s'de bir 3 m × 3 m'lik kare rotanın köşelerine sırayla gidip her birinde bekler: (0,0) → (3,0) → (3,3) → (0,3) → (0,0).

<p align="center">
  <img src="docs/images/konum_kontrolu.png" width="95%" alt="Kare rota: üstten görünüm ve konum takibi">
</p>

| Ölçüt | Değer |
|---|---|
| Aşma (3 m'lik her adımda) | 2,8 cm |
| Oturma süresi (±5 cm) | 5,3 s |
| Rotadan sapma (dik eksende) | < 2,3 cm |
| Uçuş sonunda konum hatası (t = 50 s) | 1,4 cm |
| Rota boyunca irtifa sapması (t > 12 s) | < 2 cm |
| En büyük eğim açısı | 0,21 rad (≈ 12°), sınır 0,30 rad |

<p align="center">
  <img src="docs/images/konum_ic_dongu.png" width="80%" alt="Dış döngünün istediği ve gerçekleşen açılar, irtifa">
</p>

İç döngü, dış döngünün istediği açıları ~0,35 s gecikmeyle izliyor. Hareket başlarken araç ivmelenmek için eğiliyor, hedefe yaklaşırken frenlemek için ters yöne eğiliyor. 1/(cosφ·cosθ) telafisi sayesinde eğimli uçuşta irtifa korunuyor.

## Kontrolcü parametreleri

Tüm PID'ler Simulink'in paralel formundadır; türev terimi N = 100 filtresiyle süzülür:

```
u = Kp·e + Ki·∫e dt + Kd · N·s/(s + N) · e
```

| Döngü | Kp | Ki | Kd | ωn [rad/s] | ζ | Ek |
|---|---|---|---|---|---|---|
| İrtifa (z) | 5,0 | 1,0 | 3,0 | 1,52 | 0,46 | + m·g ileri besleme, ÷ cosφ·cosθ eğim telafisi |
| Yuvarlanma (φ) | 1,55 | 0,35 | 0,56 | 3,93 | 0,71 | iç döngü |
| Yunuslama (θ) | 1,55 | 0,35 | 0,56 | 4,18 | 0,75 | iç döngü |
| Sapma (ψ) | 1,8 | 0,2 | 0,6 | 5,30 | 0,88 | çıkış ±0,03 N·m ile sınırlı |
| Konum (x, y) | 1,0 | – | 2,0 (hız geri beslemesi) | 1,00 | 1,00 | dış döngü · ivme ±3 m/s² · eğim ±0,30 rad |

ωn ve ζ, integral terimi ihmal edilerek her döngünün kapalı döngü ikinci derece yaklaşımından hesaplandı: ωn = √(Kp / J), ζ = Kd / (2·J·ωn). Burada J ilgili eksenin ataleti, irtifa için m, konum için 1'dir. Konum döngüsü (ωn = 1) iç açı döngülerinden (ωn ≈ 4) yaklaşık 4 kat yavaş; kademeli kontrolde iç döngünün dış döngüden belirgin şekilde hızlı olması gerekir. İrtifa döngüsündeki düşük sönüm (ζ = 0,46), kalkıştaki 2,70 m'lik aşmanın nedenidir.

Motor sınırı: 0 ≤ ω ≤ 16 (model birimi). Mikser, istenen itki ve torkları ω₁² … ω₄²'ye dağıtır.

## Sınırlamalar

- `b` ve `d` katsayıları model birimindedir (gerçek pervane verisinden değil). Motor hızı ve tork değerleri fiziksel rpm olarak okunmamalıdır.
- Motor dinamiği (ESC gecikmesi), sensör gürültüsü ve rüzgâr modellenmedi. Ax, Ay, Az sürüklenme katsayıları 0'dır.
- Euler açısı modeli küçük açılar için uygundur; büyük manevralarda kuaterniyon gerekir.
- Python aktarımı Simulink'in kendisiyle değil, model dosyasından okunan blok parametreleri ve bağlantılarıyla doğrulandı.

## Çalıştırma

```bash
cd python
pip install -r requirements.txt
python quad_sim.py     # orijinal ve düzeltilmiş modeli karşılaştırır
python plots.py        # docs/images altındaki grafikler
python anim.py         # docs/images/lotus_ucus.gif
python anim_konum.py   # docs/images/lotus_konum_kontrolu.gif
```

`quad_sim.py` içindeki `CONFIG` sözlüğünde üç mod var: `"original"` Simulink dosyasındaki parametreleri, `"fixed"` düzeltilmiş hali, `"position"` ise konum kontrolünü içerir. Kare rotanın köşe noktaları `WAYPOINTS` listesindedir.

## Dosyalar

| Dosya | İçerik |
|---|---|
| `simulink/Lotus_SON.slx`, `Lotus_SON.m` | Ana model: tam 6-DOF gövde, motorlar, 4 PID, mikser, referans sinyalleri |
| `simulink/Lotus_1.slx`, `Lotus_pid.slx`, `Lotus_Param.m` | İlk sürümler: kazanç bloklarıyla kurulmuş PID |
| `simulink/Lotus_BlokPid.slx` | 2 serbestlik dereceli PID bloğu denemesi |
| `simulink/Lotus_VD.slx` | Düzlemsel (y–z–φ) basitleştirilmiş model |
| `python/quad_sim.py` | Python'a aktarılmış model ve simülasyon |
| `python/plots.py`, `python/anim.py`, `python/anim_konum.py` | Grafikler ve uçuş animasyonları |

İlgili donanım çalışması: [flight_controller](https://github.com/hazalkara/flight_controller): LOTUS için STM32F407 tabanlı uçuş kontrol kartı.

---

**[Hazal Kara](https://github.com/hazalkara)**
