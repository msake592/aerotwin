# AeroTwin güçlendirme planı (G1–G8)

İncelenen sürüm: `main` @ `8eddfae` ve birleşmemiş `fix/m3-gps-callback-lifetime` @ `d41c975` (PR #32). Tarih: 22 Aralık 2026.

Bu dosya [M0–M7 yol haritasının](MILESTONES.md) yerine geçmez; ana milestone durumu için o dosya ve [ROADMAP.md](ROADMAP.md) esas alınır. Mevcut numaraları, bağımlılıkları ve M3.4 kapısını olduğu gibi bırakır; araya giren küçük işleri **G1–G8** adıyla tanımlar. Her biri tek başına birleştirilebilir ve geri alınabilir. Hiçbiri bağımsız C++ core, adapter sınırı veya mevcut public API'yi değiştirmez.

## Genel değerlendirme

Temel sağlam. Core gerçekten ROS'tan bağımsız, zaman ve covariance sözleşmeleri kodda uygulanıyor, hatalar açık tiplerle dönüyor ve ground truth estimator'a sızmıyor. Zayıf taraf matematik kodu değil: filtre yalnızca çok kolay bir senaryoda sınanmış, M3 tek bir kapıda bekliyor ve bazı kanıtlar kalıcı bir yerde durmuyor.

| Kontrol (Linux x86_64, GCC 13.3, Python 3.13) | Sonuç |
| --- | --- |
| C++ Debug, Release ve ASan+UBSan | Her birinde 230/230 test geçti |
| Python testleri ve Ruff | 196/196 geçti, Ruff temiz |
| Core satır kapsamı | %93 |
| Python satır kapsamı | %60; `m3_clock_validation.py` ve `m3_source_wire_validation.py` %0 |
| PR #32 callback kapısı testi, TSan ve ASan+UBSan | 5/5 grup geçti |

Çalıştırılmayanlar: Docker, PX4, Gazebo ve ROS 2 oturumları, PR #32'nin gerçek PX4 derlemesi ve observer testleri. macOS'ta da test yapılmadı.

## Öne çıkan bulgular

1. **Filtre manevrada kendine fazla güveniyor.** Demo 4 saniyelik sabit hızlı uçuş ve 5 GPS ölçümü kullanıyor. Süreç gürültüsü `FusionEvaluation.hpp` içinde 0.01 m²/s³ olarak sabit. İnceleme sırasında 60 saniyelik, 300 seed'li ek bir deney yaptım:

   | Senaryo | Süreç gürültüsü | Ort. NIS (beklenen ≈3) | Ort. NEES (beklenen ≈6) | Konum RMSE |
   | --- | ---: | ---: | ---: | ---: |
   | Sabit hız | 0.01 | 2.67 | 3.17 | 0.93 m |
   | ±2 m/s² manevra | 0.01 | 22.76 | 472.78 | 3.69 m |
   | Sabit hız | 1 | 1.94 | 3.40 | 1.42 m |
   | ±2 m/s² manevra | 1 | 4.79 | 8.26 | 1.64 m |

   M4 kararları bu covariance'a dayanacağı için bu, M4'ten önce çözülmesi gereken en önemli teknik konu. Repo'nun kendi raporu da ivmeli senaryoda NEES'i 71.5 olarak kaydediyor.

2. **Aykırı ölçüme karşı koruma yok.** Tek bir 50 m'lik GPS sıçraması, 0.01 ayarıyla tahmini o anda ortalama 18 m, 1 ayarıyla 38 m saptırıyor. Core'da innovation gating yok; sensör modelinde bias, kesinti ve aykırı değer de yok.

3. **M3 kanıtları kaybolabilir.** Raporlar ham kanıt için Mac'teki `/private/tmp` klasörünü gösteriyor. Runtime imajı da yalnızca yerel bir Docker snapshot'ı; repo tam bir imaj tarifinin henüz olmadığını yazıyor.

4. **PR #32, bulunan callback ömrü hatasını (R1) onarıyor ama `main`'e girmedi.** Raporu, canlı kullanımdan önce bağımsız bir kabul incelemesi istiyor.

5. **Predict/update akışının sahibi yok.** Sıralama iki örnek programda ayrı ayrı yazılmış: `FusionEvaluation.cpp` ve `timing_sensitivity/main.cpp`. İlk adapter üçüncü kopyayı doğurur.

6. **Belgeler ve CI geride.** README hiçbir runtime yeteneğinin uygulanmadığını ve Python paketinin yalnızca `package_name()` sunduğunu söylüyor; ikisi de artık yanlış. CI Release'i, sanitizer'ları ve native observer testlerini çalıştırmıyor.

## Sıra ve bağımlılıklar

| Kod | İş | Bağlı olduğu yol haritası | Önkoşul | Boyut | Core değişir mi? |
| --- | --- | --- | --- | --- | --- |
| G1 | M3 kanıtlarını kalıcılaştır | M3 | Yok | Küçük | Hayır |
| G2 | Belgeleri ve CI'ı güncelle | M0 bakımı | Yok | Küçük | Hayır |
| G3 | PR #32'yi karara bağla | M3.3-F.4 | G1 | Orta | Hayır |
| G4 | Manevra senaryoları ve filtre tutarlılığı | M2 devamı, M5 hazırlığı | Yok | Orta | Hayır |
| G5 | Tek estimator akışı | M3.4 hazırlığı | G4 | Orta | Yalnızca ekleme |
| G6 | Sensör arızaları ve aykırı değer reddi | M5 hazırlığı | G4, G5 | Orta | Yalnızca ekleme |
| G7 | Çevrimdışı frame ve geodezi dönüşümleri | M3.4 hazırlığı | Yok | Orta | Hayır |
| G8 | İlk navigasyon kapsamı kararı | M4 hazırlığı | G4, G6 | Küçük | Hayır, yalnızca ADR |

Önerilen sıra: G1, G2, sonra G3 ile G4 paralel. M3 kapısı beklerken G4–G7 ilerleyebilir, çünkü canlı runtime istemezler.

## G1: M3 kanıtlarını kalıcılaştır

**Neden önce bu:** Kaybolan kanıt geri üretilemez ve sonraki her M3 kararı ona dayanıyor.

- [ ] `/private/tmp/aerotwin-*` klasörlerinden kalanları repo dışında kalıcı bir yere taşı; kayıp olanları açıkça yaz.
- [ ] Orijinal, F.3 ve onarılmış Docker imajlarını dışa aktar ve dosya hash'lerini kaydet.
- [ ] Repo'ya yalnızca küçük bir manifest ekle: dosya adı, SHA-256, ait olduğu rapor.
- [ ] Runtime imajının sıfırdan nasıl kurulacağını, bilinmeyen adımları işaretleyerek yaz.

**Tamamlanma ölçütü:** Raporlardaki her kanıt yolu ya manifestte bulunur ya da "kayıp" olarak işaretlidir. En az bir imaj yedekten yüklenmiş ve kimliği doğrulanmıştır.

**Kapsam dışı:** Büyük dosyaları Git'e koymak, imajı yeniden derlemek.

## G2: Belgeleri ve CI'ı güncelle

- [ ] README, `overview.md`, `module-boundaries.md`, `data-flow.md` ve CHANGELOG'u gerçek duruma getir.
- [ ] README'deki adım adım geçmişi ROADMAP'e bırak; README'de tek bir güncel durum tablosu kalsın.
- [ ] CI'a Ubuntu üzerinde bir Release işi ve bir ASan+UBSan işi ekle.
- [ ] `EstimationMetricsTest.cpp:459` satırındaki tek GCC uyarısını gider.

**Tamamlanma ölçütü:** Yeni CI işleri yeşil. Belgelerde uygulanmış bir özelliği "planlanan" diye anlatan ifade kalmamış.

**Kapsam dışı:** Uyarıları hataya çevirmek, kapsam eşiği koymak, toplu yeniden biçimlendirme.

## G3: PR #32'yi karara bağla

- [ ] Yamayı yazan ajandan bağımsız bir inceleme yap. Odak: 14 abonelik, kapanış sırası ve başlatma hatası yolu.
- [ ] Callback kapısı testini CI'a ekle; PX4 istemeden derlenip geçtiği bu incelemede görüldü.
- [ ] Callback girişinde HRT okumasından önce eklenen maliyetin nasıl ölçüleceğini yaz.
- [ ] PR'ı birleştir ya da gerekçesiyle kapat.
- [ ] Canlı qualification için ayrı bir karar ver. Mevcut sınırlar değişmez: en fazla 2 deneme, akış başına 0.5 ms.

**Tamamlanma ölçütü:** R1 kapalı veya gerekçesiyle açık. Canlı denemeye geçilip geçilmeyeceği yazılı.

**Durma kuralı:** İki deneme bütçeyi kanıtlayamazsa üçüncüsü yapılmaz. ADR 0011'deki C seçeneği (doğrudan Gazebo sensörü) ayrı bir onay konusu olur.

**Kapsam dışı:** Production GPS adapter'ı. M3.4, kendi ölçütleri sağlanana kadar BLOCKED kalır.

## G4: Manevra senaryoları ve filtre tutarlılığı

- [ ] Deney katmanına en az 60 saniyelik üç senaryo ekle: sabit hız, parçalı ivme, dönüş.
- [ ] Süreç gürültüsünü bu deneylerde parametre yap; mevcut demonun varsayılanını ve CSV çıktısını koru.
- [ ] NIS/NEES kabul aralığını ve seed sayısını sonuçları görmeden yaz.
- [ ] Aynı seed'lerle birkaç süreç gürültüsü değerini karşılaştır ve raporla.
- [ ] Filtrenin hangi hız ve ivme aralığında geçerli olduğunu belgele.

**Tamamlanma ölçütü:** Seçilen değer önceden yazılmış ölçütle gerekçelidir. Ölçütün sağlanmadığı senaryolar raporda açıkça görünür.

**Dikkat:** Yüksek değer her durumda daha iyi değil. 10 saniyelik GPS kesintisinin sonunda hata 0.01 ile 2.3 m, 1 ile 9.9 m çıktı. Bu yüzden tek bir senaryoya göre ayar yapılmamalı.

**Kapsam dışı:** EKF, IMU füzyonu, uyarlamalı filtre. Sabit hız modeli yetersiz kalırsa sonuç, bunlardan birini açan bir ADR'dir.

## G5: Tek estimator akışı

- [ ] Core'a predict ve update adımlarını doğru sırayla çağıran küçük bir sınıf ekle. Mevcut `KalmanPredictor` ve `GpsKalmanUpdater` değişmesin.
- [ ] Başlatma, epoch değişimi, geç gelen ve aynı zamanlı ölçüm için davranışı tanımla. Hatalı girdi state'i değiştirmesin.
- [ ] Fusion demosunu bu sınıfa geçir. Timing deneyini, sonuçları birebir aynı kalıyorsa taşı.

**Tamamlanma ölçütü:** Demo CSV'si aynı makinede öncekiyle bayt bayt aynıdır. Yeni sınıf ROS, simülatör veya ground truth tiplerini içermez.

**Kapsam dışı:** Rollback, sırasız ölçüm düzeltmesi, thread'ler, genel bir plugin sistemi.

## G6: Sensör arızaları ve aykırı değer reddi

- [ ] Deney katmanında GPS kesintisi, sabit bias ve tek seferlik sıçrama üret. Mevcut `GpsSensor` davranışı değişmesin.
- [ ] G5 akışına varsayılanı kapalı bir NIS kapısı ekle. Reddedilen ölçümleri nedenleriyle say.
- [ ] Uzun süre reddetme halinde ne olacağını tanımla; filtre sessizce GPS'siz kalmamalı.
- [ ] RMSE'yi her zaman kabul ve ret sayılarıyla birlikte raporla.

**Tamamlanma ölçütü:** Sıçrama senaryosunda hata azalır, arızasız senaryolarda yanlış ret oranı önceden yazılan sınırın altındadır.

**Neden G4'ten sonra:** Bugünkü ayarla manevrada ortalama NIS 22.8. Üç serbestlik derecesi için %99 eşiği 11.3 olduğundan, kapı şimdi eklenirse doğru ölçümleri de reddeder.

**Dikkat:** `computeGpsNis` validation modülünde. Estimation'ın validation'a bağımlı olmaması için ortak hesap estimation tarafında durmalı.

**Kapsam dışı:** Bias'ı state'e eklemek, IMU arızaları, tam M5 benchmark'ı.

## G7: Çevrimdışı frame ve geodezi dönüşümleri

- [ ] NED→ENU ve FRD→FLU dönüşümlerini, covariance dahil, adapter tarafında saf fonksiyonlar olarak yaz.
- [ ] WGS84'ten yerel ENU'ya dönüşümü açık bir origin ile ekle.
- [ ] Bağımsız referans değerleri, gidiş-dönüş ve geçersiz girdi testleri yaz.
- [ ] Bilinmeyen covariance veya origin durumunda dönüşümü reddet.

**Tamamlanma ölçütü:** Testler ROS kurulmadan CI'da çalışır. Formüller `m3-adapter-boundary.md` ile uyumludur.

**Kapsam dışı:** ROS node'u, abonelik, zaman damgası eşlemesi. Bu iş M3.4 kapısını açmaz.

## G8: İlk navigasyon kapsamı kararı

- [ ] Tek bir problem seç. Öneri: bilinen bir engele yaklaşırken belirsizliğe göre hız veya mesafe ayarlamak.
- [ ] Girdi, çıktı, güncelleme hızı, kısıtlar ve güvenli geri dönüş davranışını yaz.
- [ ] Belirsizliği kullanmayan bir baseline ve karşılaştırma metriği tanımla.

**Tamamlanma ölçütü:** Kabul edilmiş bir ADR. M4 kodu, yol haritasındaki M3 bağımlılığı kapanmadan veya bu bağımlılık ayrıca değiştirilmeden başlamaz.

## Şimdilik önerilmeyenler

| Adım | Neden bekletilmeli |
| --- | --- |
| EKF veya IMU füzyonu | Önce G4 sabit hız modelinin sınırını ölçmeli. Yeni state, orientation ve bias modeli gerektirir. |
| Doğrudan Gazebo sensör yolu | ADR 0011 bunu, mevcut yol nitelenemezse devreye girecek yedek olarak tutuyor. |
| Strong types'a toplu geçiş | ADR 0006 bilinçli olarak erteledi; incelemede bu yüzden çıkmış bir hata görmedim. |
| C++/Python binding | Mevcut süreçler arası akış yeterli. |
| RL, Unity, Isaac Lab | `AGENTS.md` bu aşamada dışarıda tutuyor. |

## Ölçüm notu

Ek deney: 1 Hz GPS, eksen başına 1 m standart sapma, 0–299 seed'leri, ilk 10 saniye metriklerin dışında. Manevra yalnızca x ekseninde ve ivme her 5 saniyede işaret değiştiriyor. Sıçrama 30. saniyede, kesinti 30–39. saniyelerde. NEES bütün saniyelerde, NIS yalnızca güncellemelerde hesaplandı. Sonuçlar bu kurulum için geçerlidir ve istatistiksel kabul testi yerine geçmez. Deney repo'nun production kodunu çağıran geçici bir programla yapıldı ve repoda yer almıyor; G4 kalıcı ve tekrarlanabilir karşılığını ekler.
