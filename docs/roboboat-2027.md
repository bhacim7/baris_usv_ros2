# RoboBoat 2027: görevler, değişenler ve yol haritası

Kaynaklar (6 Kasım 2026'da okundu):
- **RoboBoat 2027 Primer & Task Ideas** (22 sayfa). 2027'nin tek resmî belgesi şimdilik bu.
  "Primer ve görev fikirleri" düzeyinde: puanlar, ölçüler, RoboCommand 2027 protokolü
  henüz yok. Ayrıntılı el kitabı (handbook) daha sonra çıkacak.
- **RoboBoat 2026 Resources** (geçen yılın el kitabı, 110 sayfa): RoboCommand, eleme, araç
  ve güvenlik kuralları, çoklu tekne. 2027'de değişebilir ama en iyi tahminimiz bunlar.
- **RobotX 2026 belgeleri**: RoboBuoy, Light Beacon (ışıklı işaretçi), Color Indicator (renk
  göstergesi), Docking Bay Structure (yanaşma yapısı). 2027 Primer'ın çizimlerindeki unsurlar
  bunlara çok benziyor; ölçüler ve davranışlar için en iyi kaynak şimdilik bunlar.

Bu belgede **kesin** olanlar Primer'da yazanlar. **Yorum** ya da **tahmin** olanlar öyle
işaretlendi; el kitabı çıkınca gözden geçirilecek.

---

## 1. Ne değişti (2026 → 2027)

| Konu | 2026 | 2027 |
|---|---|---|
| Tarih, yer | Şubat 2026, Nathan Benderson Park | **18–23 Şubat 2027**, yine Nathan Benderson Park |
| Tema | Storm Response (fırtına sonrası) | "Discover the Unknown"; ada limanı ve marina |
| Görev sayısı | 6 (kanal + 5) | **5 görev**, görevler "misyon"ların parçası |
| Puan yapısı | Görev başına puan | Görevler + **Mission Badge** (bir çalışmada belli görev/seviye bileşimini tamamlayınca rozet; sıralamaya katkı) |
| Elemeye giriş | Yerinde eleme turu (2 görev temel, 2 görev ileri, 2 görev art arda, heartbeat) | **Proof of Readiness**: yarışmadan önce gönderilen kanıt. Otonom geçiş videosu (iki kapı setinden geçiş, çarpma yok, iyi otonom kontrol) + güvenlik sistemleri foto/video (kill switch, uzaktan kumanda, çekme halatı bağlantısı, pervane koruyucuları) |
| İtki testi | Vardı | **Kaldırıldı** |
| Tasarım belgeleri | TDR, site, tanıtım videosu, sunum, sistem değerlendirme | **Mission Readiness**: 6 sayfalık TDR, site, 1 sayfalık "Engineering in Action", poster, 15 dk teknik mülakat, 15 dk sistem değerlendirmesi |
| Kayıt ücreti | — | 1500 $ (gözlemci takım 750 $) |
| Döngü | Yıllık | **İki yıllık**: 2027 alan yarışmaları, 2028'de ortak RobotX etkinliği |
| Tekne sayısı | En fazla 2 | En fazla 2 (değişmedi). 2027'de **iki teknenin birlikte çalışması görevlerin içine girdi** |
| RoboCommand | Yalnız raporlama (tekneden hakeme) | **Hakemden tekneye görev mesajları da var** (Task 4, Task 5). Protokol henüz yayımlanmadı |

**En önemli tarih:** Primer'daki takvimde yarışma öncesi teslimler "Ocak" diye geçiyor
(belgede "JAN 2026" yazıyor, büyük olasılıkla "Ocak 2027" demek istiyorlar). Proof of
Readiness videosu da bu teslimlerin içinde olmalı. Yani **gerçek teknenin suda otonom kapı
geçişini Ocak 2027'ye kadar videoya alması** gerekiyor (6 Kasım'da yazıldı).

---

## 2. Parkurdaki unsurlar (neye benziyorlar)

### RoboBuoy (görev şamandırası)
- Yüzen, beyaz plastik (coroplast) kaplı bir **piramit**. Taban paneli 17 inç (~43 cm),
  panel yüksekliği 12 inç (~30 cm). Altında havuz köpüğünden yüzdürücü kare çerçeve.
- Dört yüzünde **siyah sembol**, türünü gösteriyor:
  - **elmas** (RobotX'te Task 1, parkur başına 10 adet),
  - **daire** (RobotX'te Task 2, 2 adet),
  - **harf** (parkur sınır işaretleri, 4 adet).
- Tepesine iki şeyden biri takılıyor:
  - **Light Beacon (ışıklı işaretçi):** ~9 cm çapında PVC boru, etrafında adreslenebilir RGB LED
    şerit (her renk, yanıp sönme, parlaklık ayarlı; ESP32 ile Wi-Fi'den kumanda). Üstünde
    güneşi kesen 25 cm'lik siyah şapka. İçinde yukarı bakan ayna koni (drondan görünsün diye).
  - **Color Indicator (renk göstergesi):** 3D yazıcıda basılmış silindir; servo kanatları
    döndürüp **yalnız kırmızı ya da yeşil** gösteriyor, 360° yatay görünür. 2026 RoboBoat'taki
    göstergenin aynısı (bizim simülasyonda zaten olan `indicator`).
- 2027 Primer çizimlerinde Task 1 şamandıralarının tepesinde **kırmızı, yeşil, mavi ve
  "siyah" (sönük)** ışıklar var; Task 2'de numaralı (1, 2, 3) RoboBuoy'ların tepesinde küçük
  kırmızı/yeşil işaretler.

### Polyform şamandıralar
- Bildiğimiz yuvarlak renkli şamandıralar. Task 2 çiziminde: yeşil, beyaz, kırmızı, mavi,
  sarı, siyah.

### Akustik pinger
- Suya ses yayan cihaz. Task 2'nin ileri seviyelerinde başlangıç/bitiş yerini **yalnız sesle**
  bulmak gerekiyor → teknede **hidrofon dizisi** gerekir (2026'nın Task 6 "Harbor Alert"
  ses görevinin yerini almış gibi).

### Marina ve yanaşma yapısı (Docking Bay Structure)
- Yüzer iskele küplerinden (50×50 cm) **3 yanaşma bölmesi**. RobotX ölçüsüyle iskele 6,6 m
  uzunluğunda, bölmeler ~1,5 m genişliğinde, ~2 m derinliğinde. (Bizim teknenin gövdesi
  0,78 m geniş, 1,7 m uzun: sığıyor ama her yanda ~0,35 m pay var.)
- Her bölmede **iki pencereli küçük bir "bina"**: pencereler 16×16 RGB LED panel (renk ve
  sıra gösterebilir). Bölmeye bakan tabanda bir **renk göstergesi** (yeşil = boş bölme).
- Binanın önünde **su toplama sistemi**: 4 litrelik bidon, akış sensörü; hedef ağzı
  21×28 cm. "Yangını söndürmek" = **suyu bu hedefe püskürtmek** (akış sensörü ölçüyor).
- 2027 marina çiziminde ayrıca bir iskeleye dizili numaralı (1, 2, 3) yapılar ve "distractor"
  (şaşırtmaca) tekneler var.

### Coroplast tekneler (Task 4)
- Sarı ya da siyah gövdeli küçük maket tekneler, "yelken" yerinde beyaz levha üzerinde
  **dört şekilden biri: artı (cruciform), daire, kare, üçgen**. Su teslimatı hedefi.

---

## 3. Görevler tek tek

Her görevin üç seviyesi var: **Core** (temel), **Advanced** (ileri), **Disruptive** (en zor).

### Task 1: Safe Passage (güvenli geçiş)
**Ne isteniyor:** Limandaki enkaz alanında, ENTRY (giriş) noktasından EXIT (çıkış)
noktasına güvenli bir yol bulmak. Yol her seferinde rastgele kuruluyor.
1. ENTRY ve EXIT noktalarını, ayrıca kırmızı, yeşil ve siyah (sönük, "OFF") şamandıraları
   bulup sınıflandırarak **raporlamak**.
2. ENTRY şamandırasının etrafında **saat yönünde** tam tur atmak.
3. Alandan geçerken **yeşilleri teknenin soluna (port), kırmızıları sağına (starboard)**
   alarak geçmek; hiçbir şeye değmemek.
4. EXIT şamandırasının etrafında **saat yönünün tersine** tur atıp çıkmak.

**Seviyeler:**
- Core: yukarıdaki gibi.
- Advanced: tekne alandayken **EXIT şamandırası değişiyor**.
- Disruptive: EXIT ve en fazla iki şamandıra daha **renk değiştiriyor**.

**Yorumumuz:**
- Çizimde ENTRY ve EXIT'te mavi ışıklı şamandıralar var; büyük olasılıkla **mavi =
  giriş/çıkış**. (Tahmin, el kitabında bakılacak.)
- Kapı yok; her şamandıra tek başına "beni şu tarafına al" diyor. Yani kanaldaki "kapının
  ortasından geç" yerine **her şamandıra için yan kısıtı olan bir yol planı** gerekiyor.
- Renkler LED ışık: güneşte, uzaktan ve **sönük/yanık** ayrımıyla tanınması gerekiyor. YOLO
  kutusu + kutunun içindeki renk/parlaklık ölçümü gibi bir çözüm gerekebilir.
- Dikkat: 2026 kanalımızda kırmızı **sol**daydı (bizim parkur dosyası). 2027'de kırmızı
  **sağ**da (ABD kuralı "red right returning" ile aynı).

**Elimizde olan:** harita, A* (görünürlük grafiği), Circle (saat yönü ve tersi), engelden
kaçınma, takılma bekçisi. **Yeni gereken:** yan kısıtlı yol planı, ışıklı şamandıra
algılaması (renk + sönük), değişen renge göre yeniden planlama, rapor mesajları.

### Task 2: Emergency Response Sprint (acil müdahale sürati)
**Ne isteniyor:** Bir noktadan yardım gereken bir alana hızla gitmek (örneğin denizde
zorda bir yüzücü). Doğru START şamandırasına git, **doğru renkteki** polyform şamandıranın
etrafından dolan, sonra bitiş şamandırasına **süratle** git.

**Seviyeler:**
- Core: YEŞİL şamandıradan başla, doğru hedefin etrafından dön, alandan çık.
- Advanced: aynı, ama **akustik pingeri çalışan şamandıranın yanından** çık.
- Disruptive: START ve END yalnız akustik pingerle bulunabiliyor, gözle görülemiyor;
  atanan hedefin etrafından dön, END'in yanından çık.

**Yorumumuz:** "Doğru renk" nereden öğreniliyor belli değil (RoboCommand mesajı mı,
başlangıçtaki bir gösterge mi?). Sürat önemli, muhtemelen süre puanı var. 2026'nın Task 3'üne
(hız parkuru) benziyor.

**Elimizde olan:** Circle, DriveTo, renk sınıfları. **Yeni gereken:** hızlı sürüş ayarları,
**hidrofonla ses kaynağı bulma** (ileri seviyeler için donanım + yazılım).

### Task 3: Navigate the Marina (marina)
**Ne isteniyor:** Marinaya gir, **boş bölmeye** (yeşil gösterge) yanaş, bir iş yap.

**Seviyeler:**
- Core: yeşil göstergeli bölmeye yanaş.
- Advanced: yanaştıktan sonra **kırmızı ışıkla gösterilen "yangını söndür"**: pencerede
  kırmızı yanan hedefe su püskürt.
- Disruptive: ardından bölmedeki bir pencere **iki renkli bir ışık dizisi** yakar
  (kırmızı ya da mavi):
  - 1. renk ne teslim edileceği: **su (kırmızı)** ya da **raketbol topu (mavi)**;
  - 2. renk hangi distractor tekneye teslim edileceği.

Primer, iki teknenin bu işleri **ekip olarak** yapabileceğini söylüyor.

**Elimizde olan:** parkur modeli iskeleleri ve göstergeleri tanıyor (2026 Task 5 için
yazılmıştı), DriveTo, A*. **Yeni gereken:** dar bölmeye yanaşma (hassas manevra, durma),
**su topu (pompa + nozul + nişan)**, **top fırlatıcı**, LED panel renk/sıra okuma.

### Task 4: Delivery Run (teslimat)
**Ne isteniyor:** RoboCommand'dan gelen mesaj, belli bir şekilli (artı, daire, kare, üçgen)
coroplast tekneye **su teslim etmeyi** istiyor. Bu **acil** bir istek: tekne yaptığı işi
hemen bırakıp teslimatı yapmalı, sonra kaldığı yerden devam etmeli.

**Seviyeler:** Core 1 tekneye, Advanced 2 tekneye, Disruptive 3 tekneye su.

**Yorumumuz:** "Su teslim etmek" büyük olasılıkla Task 3'teki gibi su püskürtmek (2026
Task 4 "Supply Drop"a benziyor). İki büyük yazılım gereksinimi var: **RoboCommand'dan mesaj
almak** ve görevin ortasında **araya girip sonra devam edebilen bir görev yöneticisi**.

**Yeni gereken:** RoboCommand'dan gelen mesajı okumak, görev kesme ve devam etme,
levhadaki şekli tanıma, su topu.

### Task 5: Dynamic Response (dinamik müdahale)
**Ne isteniyor:** Başka bir iş yaparken RoboCommand'ın beklenmedik görevlendirmesine anında
cevap vermek.

**Seviyeler:**
- Core: işi bırakıp **istenen GPS noktasında toplan**.
- Advanced: **iki tekne birlikte**, koşunun başında RoboCommand'ın istediği bir Mission
  Badge'i yapar.
- Disruptive: aynı, ama istek tekneler başka işlere başladıktan sonra gelir.

**Yorumumuz:** Core kolay sayılır (RoboCommand mesajı + DriveTo). Advanced ve Disruptive
**iki tekne olmadan yapılamıyor**.

### Communications & Reporting (bütün görevler)
"Bütün tekneler RoboCommand ile etkileşebilmeli." Raporlama her görevin içinde.

---

## 4. Mission Badge'ler

Üç rozet var. Her biri için aynı üç görevin belli seviyelerde tamamlanması isteniyor:
**Safe Passage + Navigate the Marina + Dynamic Response**. Seviyeler henüz verilmedi.

| Rozet | Ölçtüğü yetenekler |
|---|---|
| Assessment and Discovery | Navigasyon, görsel tanıma, engelden kaçınma |
| Automated Logistics Support | Navigasyon, raporlama, görsel tanıma, altyapı etkileşimi (yanaşma, teslimat), iki adımlı davranışlar |
| Dynamic Tasking | Raporlama, altyapı etkileşimi, iki adımlı davranışlar; RoboCommand görevlendirmesine cevap |

**Yorumumuz:** Rozetlerin ortak noktası Task 1, 3 ve 5. Bu üçü öncelikli olmalı.

Primer'da ayrıca 2027'de değerlendirilecek davranışlar listeleniyor: navigasyon, engelden
kaçınma, **station keeping (yerinde durma)**, **akustik konum bulma**, raporlama, görsel
tanıma, altyapı etkileşimi, iki adımlı davranışlar.

---

## 5. RoboCommand nedir?

Hakemlerin bilgisayar sistemi. Teknenin ne gördüğünü ve ne yaptığını **hakeme bildirdiği**
kanal. 2026'da böyle çalışıyordu (2027 için henüz yayımlanmadı):

```
tekne ──(kendi telsiz/Wi-Fi bağlantın)──> kıyıdaki bilgisayar (OCS, operasyon çadırında)
      ──(çadırdaki RJ-45 Ethernet kablosu)──> RoboCommand sunucusu 10.10.10.1, TCP port 50000
```

- Senin hatırladığın **Ethernet bağlantısı** bu: kıyı bilgisayarı çadırdaki kabloya takılıyor,
  DHCP ile 10.10.10.100–200 arası bir adres alıyor. İnternet yok, kapalı ağ.
- **Mesaj biçimi:** Protocol Buffers (protobuf). RoboNation `report.proto` dosyasını, Python ve
  C++ örneklerini GitHub'da (`robonation/robocommand`) yayımlıyor. Her mesaj
  `$R` + 1 bayt uzunluk + protobuf içerik + `!!`.
- **Heartbeat:** 1 Hz "yaşıyorum" mesajı. 2026'da koşu bununla başlıyordu ve elemenin şartıydı.
- **Zaman damgası:** her mesajda olmalı; saat, sahadaki NTP sunucusuna (10.10.10.1)
  eşitleniyor. En fazla 5 mesaj/saniye.
- **2026 görev mesajları:** GatePass (kapı geçişi), ObjectDetected (nesne bulundu: tür, renk,
  konum), ObjectDelivery (teslimat), Docking (yanaşma), SoundSignal (ses).
- 2026'da veri **yalnız tekneden hakeme** akıyordu, ama tekne hakeme doğrudan bağlanmıyordu:
  tekne verisi GCS'ye geliyor, GCS'ye takılı Ethernet kablosuyla RoboCommand'a aktarılıyordu
  (Barış, 11 Kasım). 2026 kuralına göre tekne otonomken kıyıdan kontrol
  bilgisi alamaz, yalnız rapor gönderir.

**2027'de değişen:** Task 4 ve Task 5'te **hakem tekneye görev gönderiyor**. Yani bağlantı iki
yönlü olacak. Bunun nasıl olacağı (hangi mesajlar, kıyı bilgisayarı üzerinden mi) henüz
yayımlanmadı. Mimarimizi buna hazır tasarlamalıyız. Örnek bir yapı: teknede bir
`robocommand_bridge` düğümü, kıyıda bir aktarıcı; simülasyonda da sahte bir RoboCommand
sunucusu.

---

## 6. İki tekne ne demek?

**Kurallar** (2026; 2027'de büyük olasılıkla benzer):
- Her tekne ayrı ayrı boyut (1,8 × 0,9 × 0,9 m kutu) ve ağırlık (tüm sistem < 140 lb ≈ 63 kg)
  sınırına uyar; her birinin iki kill switch'i, uzaktan kumandası, çekme bağlantısı olur.
- Koşu başında her tekne önce giriş kapısından geçer (2026'da).
- Süre "sürü" gibi işler: biri kıyıya alınsa da diğeri sudayken süre akar.
- **Inter-Vehicle Communication (IVC)** ek puanı (2026): tek yönlü mesaj (temel), diğer teknenin
  onayı ya da tepkisi (ileri), iki yönlü koordineli davranış (en zor; örneğin iki teknenin
  iki boş bölmeyi bulup aynı anda yanaşması). Mesajlaşırken ışıkla göstermek ek puan.
  Kullanılan frekansı Discord'da duyurmak gerekiyor; koşu sonrası kayıtlarla kanıt.

**2027'de iki teknenin anlamı:**
- Task 5'in Advanced ve Disruptive seviyeleri **iki tekne olmadan yapılamıyor**.
- Task 3'te iki teknenin işleri bölüşmesi öneriliyor.
- Rozetler büyük olasılıkla iki tekneyle daha kolay toplanıyor.

**Yazılım için anlamı:**
- **Aynı yazılım iki teknede**, ROS 2'de ayrı isim alanlarında (seçilen: `/azure/...`,
  `/marine/...`, Adım 1). Bizim düğümler buna şimdiden uygun yazılmalı.
- **Tekneler arası bağlantı:** konum, harita ve görev paylaşımı; kim ne yapacak (görev dağıtımı).
- **Birbirine çarpmamak:** her tekne diğerini hareketli bir engel olarak görmeli (paylaşılan
  konumla ya da kamerayla).
- **RoboCommand:** her tekne kendi raporunu gönderir; görevlendirmeler hangi tekneye gidiyor,
  bakılacak.
- **Simülasyon:** Gazebo'da iki tekne (`sim.launch.py`'yi buna açmak).

**Donanım için anlamı:** iki tam tekne (iki Jetson, iki sensör seti, iki kill switch sistemi)
ya da biri daha basit ikinci bir tekne. Bu, bütçe ve zaman açısından takımın kararı.

### Bizim iki teknemiz: Azure ve Marine (Barış, 6 Kasım)

| | **Azure** (USV1) | **Marine** (USV2) |
|---|---|---|
| Görev bilgisayarı | Jetson AGX Thor | Jetson AGX Orin (elimizde) |
| Atış sistemi | yok | top fırlatıcı + su topu, 40-pin header'dan; tarette kendi ZED2i'si |
| 3D LiDAR | gelirse buna (şimdilik yokmuş gibi) | yok |
| Aynı olanlar | gövde, iticiler, Orange Cube, GPS, ZED kamera, bataryalar | aynı |

- Atış sistemi 2026'da ayrı bir Orin Nano'daydı (`atis_sistem.py`). 2027'de teknenin kendi
  bilgisayarında çalışacak, yani Marine'in iki gözü olacak: seyir kamerası ve taret kamerası.
- Bütün sınıflar tek veri setinde, iki tekne aynı modeli kullanıyor. Light beacon'lar da
  bugünkü indicator'lar gibi **gövde + ışık birlikte** etiketlenecek: ışığın rengi sınıfın
  içinde (örneğin `beacon_red`, `beacon_off`; adlar veri setiyle kesinleşir).
- ROS isim alanları teknelerin adıyla: `/azure/...`, `/marine/...`.

### Haberleşme (Barış, 6 Kasım)

```
RoboCommand (10.10.10.1:50000) ──Ethernet── GCS ──Ubiquiti (ana)──> Azure, Marine
                                                 ──RFD (yedek)────> Azure, Marine
```

- 2026'da GCS, RoboCommand'ın verdiği Ethernet kablosuna bağlıydı ve tekneden gelenleri
  aktarıyordu. Teknelere komut yalnız RFD ile gidiyordu.
- 2027'de RoboCommand'dan gelen görevler de bu kablodan GCS'ye gelecek (büyük olasılıkla). GCS
  bunları teknelere hem Ubiquiti hem RFD ile aktaracak.
- **Yazılım için anlamı:**
  - RoboCommand bağlantısı (heartbeat, protobuf, NTP) **GCS'de** çalışır.
  - Teknede bir **bağlantı düğümü**: raporları GCS'ye gönderir, görevleri alır.
  - GCS ile tekneler arasında kendi küçük mesajlarımız (UDP/TCP). ROS'un DDS trafiğini
    Wi-Fi'a açmıyoruz (önerimiz: daha az yük, bağlantı kopunca sorun çıkmaz).
  - Aynı mesaj iki yoldan gelebilir: mesaj numarasıyla tekrarlar ayıklanır. Görev mesajları
    RFD'ye sığacak kadar küçük tutulur.
  - GCS **yalnız RoboCommand'dan gelenleri** aktarır ve hepsini kaydeder (otonomken kıyıdan
    kontrol yasak; hakem sorarsa kanıt).
  - Tekneler arası mesajlar (IVC) da bu ağdan geçebilir.
- RFD teknede **Jetson'a** bağlı (Barış): teknedeki bağlantı düğümü RFD'yi seri porttan,
  Ubiquiti'yi ağdan dinler.
- GCS yazılımı: 2026'nın `GCSv1000.py`'sinden `gcs/gcs.py` (Adım 5b): iki tekne paneli, iki hat,
  RoboCommand; sıra numaralı komut kanalı (`cq` / `aq`) aynı.

---

## 7. Bugüne kadar yaptıklarımızdan neler işe yarıyor?

| Bizde olan | 2027'de |
|---|---|
| ROS 2 yapısı, Gazebo + VRX simülasyonu, raporlama ve yeniden oynatma araçları | Aynen. Parkur dosyaları 2027 unsurlarıyla yenilenecek |
| Kalıcı dünya haritası (D4–D7 temizlikleri) | Aynen; R3.5 (GPS kayması tahmini) hâlâ önemli |
| Hareketler: DriveTo (A*), Circle (saat yönü/tersi, çember genişlemesi), Search, takılma bekçisi | Task 1 (giriş/çıkış turu, engel), Task 2 (hedef etrafında dönüş), Task 5 (GPS noktasına git) doğrudan kullanır |
| PassGate, kanal, enkaz alanı (2026 Task 2) | Proof of Readiness videosundaki **kapı geçişi** için PassGate; enkaz taraması Task 1'e fikir veriyor |
| Task 1 giriş ve çıkış kapıları | Proof of Readiness'taki "iki kapı setinden geçiş" ile büyük olasılıkla aynı |
| Parkur modelinde iskele ve gösterge tanıma (2026 Task 5 için) | Task 3'ün başlangıcı |
| 13 sınıflı algılama | **Yeni sınıflar gerekecek:** ışıklı RoboBuoy (renk + sönük), elmas/daire/harf panelleri, numaralı şamandıralar, polyform renkleri, şekilli coroplast tekneler, LED pencere. YOLO veri seti ve eğitimi yeniden |
| TEKNOFEST kodu | Dokunulmuyor (altın testlerle korunuyor) |

---

## 8. Yol haritası (6 Kasım, Barış'la; 14 Kasım'da görev davranışlarıyla güncellendi)

**Zaman çizelgesi:** teslimler (Proof of Readiness videosu) Ocak 2027 → yarışma 18 Şubat 2027.

### Güncel durum (29 Aralık 2026)

**Şu anki iş: Faz 7, gerçek tekne (23 Aralık'ta başladı).** Plan ve durum aşağıda, "Faz 7: AGX
Thor": Thor'da bütün tekne karada çalıştı, üç radyo tek ağda. Radyolar kendi mesajlarımızla da
denendi, GCS'nin alışındaki kayıp düzeltildi; radyo Thor'da da çalıştı. AGX Orin'de (Marine) imaj, iki ZED ve Gazebo koşusu
tamam ("AGX Orin", aşağıda). Sırada Orin'de Orange Cube ve radyo, dışarıda GPS / pusula / harita, dümen servoları. Simülasyon
tarafında son durum:

Simülasyonda (Gazebo, iki tekne) çalışanlar; ayrıntı ve geçmiş ilgili adımda:
- **Görev yöneticisi** (`usv_core/mission.py`, Adım 6): plan `task1, marina, task2`
  (`roboboat.plan`), sonra HOME (başladığı yer; 2 m / 4 m yerinde durma bandı). Acil istek o anki
  görevi kenara koyar; kenara konan görev sonra hafızayla baştan başlar (yapılanı atlar). Bölmedeyken
  gelen acil istek tekne bölmeden çıkınca başlar. Hakemin istediği, bu koşuda zaten yapılmış görev
  **sıfırdan** yapılır (`forget`). Görev 360 s, koşu 1200 s sınırı.
- **Task 1 Safe Passage** (Adım 9; `safe_passage_task.py`, `side_path.py`, `safe_passage.py`):
  ENTRY etrafında saat yönünde tur, RobotX yan kuralıyla planlanan geçiş, EXIT etrafında ters tur;
  Core, Advanced, Disruptive. Bilinen sınır: EXIT görülmeden arama alanın ötesine taşabiliyor (el
  kitabını bekliyor, Adım 11b "Yapılacaklar").
- **Marina Core** (Adım 10, 11c; `marina_task.py`, `marina_model.py`): bölme renkleri üç bölmeyi
  birlikte gösteren kamera karelerinden (harita GPS kaymasıyla rengi komşuya geçirebiliyor), son
  metrelerde bölme kameradan ölçülür, 5 s bekleme, geri çıkış, bölme hattında 12 m açılma. Öbür
  tekne bölmelerdeyse 10 m'de bekler.
- **Task 2 Core** (Adım 12; `sprint_task.py`): START = yeşil numaralı RoboBuoy (`indicator_green`,
  marinanın ve Task 1'in yakınındakiler hariç), lacivert Polyform'un etrafında saat yönünün tersine
  1,08 tur, START'ın yanından süratle çıkış. Haritanın kayması kameradan ölçülür (`shift`); çıkışın
  bitiş noktası START'la kayar.
- **Task 5 Core, rally** (Adım 11, 11c; `mission_tasks.py`): GCS haritasında sağ tık "Judges'
  rally here..."; noktada 15 s, sonra kaldığı görev. Aynı nokta iki tekneye: ikincisi 5 m ötede.
- **Rozetler** (Task 5 Advanced/Disruptive yorumumuz; Adım 11c; `allocation.py`): GCS "Judges'
  task (test)" listesinde üç rozet (her biri task1 + marina; seviyeler yayımlanmadı) ve "Badge
  mode": **speed** (her görev bir tekneye) ya da **thorough** (her görev iki tekneye). GCS görevleri
  acil gönderir (`urgent 1`, `p: {badge}`): tekne o anki görevi bırakır.
- **İki tekne** (Adım 11b, 11c): telemetriyle birbirini duyar (`peers`, ~0,1 s), bulduğu görev
  yerlerini paylaşır (`found`). `exclusive: [task1, marina, task2]` + `stagger_s` 60 s: ikinci tekne
  aynı göreve öbürü başlayalı 60 s olunca başlar; en başta Marine, Azure Task 1'e başlayalı 40 s
  olunca (`start_stagger_s`, `follow:=task1`). Yollar öbür tekneyi 5 m'lik engel sayar (hareket
  ediyorsa 1,5 s ve 3 s sonraki yerleri de); kesişmede COLREG yol verme (öbürü ≥0,7 m/s hareketliyse);
  4 m içinde önde ileri itiş yok; öbür tekne 10 m içindeyken sprint yok.
- **Haberleşme** (Adım 5, 6d): GCS ↔ tekne Ubiquiti (UDP) + RFD aynı anda; raporlar tekne → GCS →
  RoboCommand (2026 protokolü, sahte sunucu). Simülasyonda `link:=true`.

**Son ölçüm, `thorough_s6` (23 Aralık):** rozet (thorough) 132–176 s arasında; iki marina da 2. (yeşil)
bölmede, dört Task 1'de yanlış taraf 0, Task 2 sprint 50,3 / 48,5 s; temas yok. Marinada pruva
iskeleye 0,09 m'ye kadar geliyor; değmesi sorun değil (Barış). Ayrıntı Bekleyenler'den önce.

**Açık kalanlar (kod dışı ya da el kitabını bekleyen):**
- 2027 el kitabı ve RoboCommand 2027 yok (§9; `baris-yapacaklar.md`): EXIT'in nasıl değiştiği,
  rozet seviyeleri, iki teknenin rozetin farklı görevlerini yapmasının sayılıp sayılmadığı, rozet
  bir görevin son bacağında gelirse (şimdi görev bırakılıp sonra baştan yapılıyor), Task 2'nin hedef
  rengi / tur yönü / çıkışı, çadırda RTK.
- GPS: simülasyonun kayması ±2,5 m, dakikada 2 m'ye kadar; gerçek alıcı ölçülmedi
  (`baris-yapacaklar.md` §1). Evde iki teknenin gövde merkezleri 3,3 m'ye kadar yaklaşabiliyor (plan 5 m).
- Simülasyonda kameralar öbür tekneyi görmüyor (yalnız telsizle biliniyor); ZED taklidi uzak
  kırmızıyı bazen yakın ölçüyor (hayalet kırmızı).
- Görevlerin hiçbiri suda denenmedi: Faz 7. Adım 7 (taret) donanımı bekliyor, Adım 8 (iki ZED) ölçüldü (28 Aralık); su/top
  isteyen seviyeler (Task 3 Advanced/Disruptive, Task 4) Adım 7'den sonra; pinger hidrofon
  kararından sonra.

Koşu ve rapor komutları: `docs/daily-startup.md` §6.6. Kayıtları yeniden oynatma:
`ws/tools/dev/task_replay.py` (marina, Task 2), `passage_replay.py` (Task 1).

**Durum (1 Aralık, tarihçe):** Adım 1–6 bitti: altyapı tamam (iki tekne, parkur, 2027 unsurları,
haberleşme, RoboCommand, görev yöneticisi, paylaştırma). Adım 9 (Task 1) yazıldı, üç seviyesi de
Gazebo'da koştu. O gün kalan görevler (marina, Task 5, Task 2, Task 4) yazılmamıştı.

**Karar (Barış, 14 Kasım):** sıradaki iş **görev davranışları, Gazebo'da** (Adım 9–12). Barış'ın
sınav haftası: boş zamanlarda simülasyonda ilerlenir, gerçek tekne (Faz 7) biraz bekler.
- Öncelik yine Faz 7'yi video için yetiştirmek. Tekne mekanik olarak hazır (14 Ekim videosundaki
  gibi yüzüyor).
- Yetişmezse yedek: video tekneyi süren eski kodla (2026 multiprocess) çekilir, ROS 2 sisteminden
  küçük düzeltmelerle.
- Faz 7'de yazılacaklar (o zaman ayrıca planlanır): `fc_bridge` (MAVLink, Orange Cube),
  `perception` (ZED + YOLO), teknede açılış (`boat.launch.py`), iskele testleri, suda readiness
  koşusu ve video.

**Şimdilik yapılmayacaklar:** gerçek tekne (Faz 7), MQTT, pinger (hidrofon kararı yok), 3D
LiDAR, su ya da top isteyen seviyeler (Task 3 Advanced/Disruptive, Task 4; Adım 7'den sonra).

### Adım 1. İki tekneye hazır kod (isim alanları)
- 8 dosyadaki 57 mutlak konu ve servis adı göreli olur (`'/usv/fix'` → `'fix'`).
- `sim.launch.py`, `boat:=azure|marine` argümanını alır (varsayılan `azure`). Düğümler
  `/azure/...` altında çalışır, frame adlarına önek gelir.
- Araçlar (replay, bag_read, raporlar) isim alanını ayar olarak alır. Eski kayıtlar
  (`/usv/...`) `--ns usv` ile okunur. Belgelerdeki komutlar güncellenir.
- Davranış değişmez; testler ve bir simülasyon koşusu bunu gösterir. TEKNOFEST mantığına
  dokunulmaz.
- Frame adlarına önek şimdilik yok: TF'yi yalnız RViz kullanıyor, tek tekne için. Önekler iki
  tekneli simülasyonla, iki teknenin ortak bir çerçevesiyle gelir.

### Adım 2. Tekne profilleri
- İki dosya: `ws/src/usv_nodes/config/boats/azure.yaml` ve `marine.yaml`. İçlerinde tekne
  numarası (`number`, GCS.deki `i`), bilgisayar, kameralar, LiDAR, su topu ve top sayısı var.
- `usv_core/boat.py` dosyayı okur; `can('water')` gibi sorulara cevap verir.
- Launch profili okur ve açılışta yazar (`Boat marine ... can: water, balls, turret_camera`).
  Görev yöneticisi "su sıkabilen tekne Marine" bilgisini buradan alacak.
- Yazıldı (10 Kasım).

### Adım 3. Tek parkur: roboboat_2027 (2026 Task 1–2 + 2027 parkuru)
- `roboboat_2026.yaml` dosyasının adı `roboboat_2027.yaml` olur.
  - 2026'nın Task 1 ve Task 2'si kalır: Proof of Readiness videosu için.
  - Task 3–6 unsurları (marina, sarı şamandıralar, tekneler) çıkar.
- 2027 parkuru aynı haritaya kurulur. Parktaki yerini Barış Gazebo'da seçer.
- İki başlangıç noktası:
  - `start:=competition` (varsayılan): 2027 parkurunun başı.
  - `start:=readiness`: eski Task 1'in önü.
- Navigatörde görev seçimi:
  - `mission:=roboboat_2027`: 2027 görevleri.
  - `mission:=readiness`: bugünkü Task 1 + Task 2.
  - 2026 görev kodu silinmez.
- **3a yazıldı (10 Kasım):** dosyalar `roboboat_2027.yaml` ve `roboboat_2027_far.yaml`.
  - Kalan: Task 1 direkleri, Task 2 kanalı ve enkaz alanı, enkazdaki siyah tekne.
  - Dosyada `starts` ve `missions` bölümleri; `course.select` birini seçer. Şimdilik yalnız
    `readiness` var ve varsayılan o. `competition` ve `roboboat_2027` yer seçilince ve
    Adım 6'da eklenir; varsayılan o zaman değişir.
  - Survey rotası kısaldı (~130 m, Task 2'den sonra başa döner): eski harita ölçümleriyle
    sayılar birebir karşılaştırılamaz.
  - Eski tam parkur: `ws/src/usv_sim/test/data/roboboat_2026_full.yaml` (iskele ve tekne
    testleri onu okur) ve git geçmişi (`4cf5496`).
- **3a ölçüldü (10 Kasım, `r27_s1`):** FINISHED 265 s, kapılar ve kanal temiz, temas 0.
  Video için dikkat: yeşil 349° döndü (haritada 0,16 m doğru yerde olduğu halde; kayma
  açıklaması burada yetmiyor), bir siyah şamandıraya en yakın geçiş +0,02 m.
- **3b yazıldı (10 Kasım):** `competition` başlangıcı Gazebo (-197,80; 809,98), batıya bakar
  (eski parkurla aynı yön; Barış seçti). Readiness başlangıcının ~137 m güneyi. Parkur boş;
  unsurlar Adım 4'te bu noktanın önüne çizilir. Varsayılan şimdilik `readiness` kalıyor: boş
  bir parkurda başlamak işe yaramaz; Adım 4'te unsurlar gelince `competition` olur.
- `roboboat_2026_far.yaml` yeni dosyanın bir varyantı olarak kalır. Testler, survey rotası ve
  raporlar yeni dosyaya göre güncellenir. Eski kayıtların gerçek konumlarla karşılaştırılması
  için eski dosya git geçmişinde duruyor.

### Adım 4. 2027 unsurları ve ışıklar (simülasyon)
- `course.py`'ye yeni unsurlar:
  - RoboBuoy: piramit, üstünde elmas, daire ya da harf panelleri.
  - Light Beacon: renk, sönük, yanıp sönme ve bir zaman çizelgesi (örneğin "tekne alana
    girince EXIT kırmızı olur").
  - Polyform şamandıralar.
  - Yanaşma yapısı: iki LED pencere, renk göstergesi, su hedefi.
  - Şekilli coroplast tekneler.
  - Pinger: şimdilik yalnız konum bilgisi.
- `fake_perception` sınıf adını ışığın o anki durumundan üretir (`beacon_red`, `beacon_off`
  gibi), Barış'ın veri seti gibi gövde + ışık tek sınıf olarak.
  - Yanıp sönmede bazı karelerde `off` döner.
  - Harita bir şamandıranın rengini tek bir kareye bakarak değiştirmemeli.
- Gazebo'da ışığın renginin değişmesi yalnız görsel bir ayrıntı; nasıl yapılacağı
  araştırılacak.
- Task 1 alanı için seed'li rastgele parkur üreteci: her koşuda farklı düzen, ama her zaman
  geçerli bir yol var.
- Sıra: Task 1, Task 3 marina, Task 5 toplanma, Task 2, Task 4.
- **4a (Task 1) yazıldı (10 Kasım):**
  - Sınıflar `beacon_red`, `beacon_green`, `beacon_blue`, `beacon_off` (Barış: şimdilik bu
    adlar, veri seti değişirse haber verecek). Liste alfabetik; eski sınıfların numaraları
    kaydı, kod adla çalışıyor.
  - VRX'te 2026 RoboBuoy modeli yok (yalnız eski `robotx_light_buoy_*`, 2022 iskele ve
    levhalar). Model RobotX 2026 yapım kılavuzunun ölçüleriyle üretildi
    (`usv_sim/robobuoy.py`, `scripts/make_robobuoy_mesh.py`): 17×12 inç paneller, 8 inç
    elmas, 3,5 inç ışık borusu, 10 inç şapka, havuz köpüğü çerçeve. Panellerin tepe genişliği,
    elmasın eni ve köpüğün rengi tahmin.
  - **21 Aralık, görünüş düzeltmesi** (Barış'ın RobotX 2026 fotoğrafları + yapım kılavuzunun panel
    çizimi): panelin üstü 7,25 inç (4 varsayılmıştı; şapkanın tepesi 0,46 m), elmas kare, turkuaz
    köpük taban, beyaz boruda beş sıra LED, Task 1'de elmasın içinde numara (şartnamede yok, yarışmada
    eklenmiş), Task 2 ve köşe şamandıralarında gerçek rakam / harf. Marina: iki pencere aynı boy
    (210x280 mm), iskele sudan 0,35 m, göstergenin siyah altlığı; iskele rengi bej kaldı.
  - Işık kuralı (RobotX 2026 Task 1): kırmızı, yeşil ve ENTRY mavisi 1 s yanık, 1 s sönük;
    EXIT mavisi sabit; sönük = engel. Çizimlerdeki "iki mavi farklı" sorusunun cevabı bu.
    `fake_perception` her karede ışığın o anki halinden sınıf üretir (yanıp sönen ışık sönük
    karelerde `beacon_off`). Gazebo ışığı başladığı renkte gösterir (Barış'la karar).
  - Harita: dört sınıf tek tür, `beacon`; renk son 2,5 s'deki yanık görülmelerden okunur,
    "sönük" yalnız o sürede hiç yanmadıysa.
  - Alan üreteci (`usv_sim/task1_field.py`): 10 şamandıra, 40×25 m, aralık ≥ 4 m (alan
    boyutu tahmin, el kitapları vermiyor). Önce ENTRY'den EXIT'e rastgele bir yol çizilir,
    yeşiller soluna, kırmızılar sağına konur: her düzende geçerli bir yol var. `layout:=<n>`
    ile başka düzen, `level:=advanced` ile EXIT tekne alanın ortasına gelince yer değiştirir,
    `level:=disruptive` ile ayrıca en fazla iki kırmızı/yeşil renk değiştirir.
  - Varsayılan başlangıç hâlâ `readiness`: 2027 görevi (Adım 6) yazılınca `competition` olur.
- **4b (marina) ve Primer yerleşimi yazıldı (10 Kasım):**
  - 2027 parkuru Primer'ın "Course layout" görseline göre kuruldu: görseldeki sol alttaki
    siyah tekne bizim `competition` başlangıcımız, görselin yukarısı ileri (parkta batı).
    Görsel ölçekli değil: 0,08 m/piksel tahmin (Task 1 şamandıraları ~10 m arayla, parkur
    ~86×70 m). Unsurlar gerçek boyutta, çizildikleri yerin ortasında.
  - Task 1: `layout: primer` görseldeki on şamandıra (ışınlı mavi = ENTRY yanıp sönen, ışınsız
    mavi = EXIT sabit); `layout:=<n>` rastgele alan (aynı bölgede, ENTRY'den doğuya 30×22 m).
  - Marina (`usv_sim/marina.py`), ölçüler RobotX 2026 "Docking Bay Structure" çizimlerinden
    (Barış'ın PDF'i): 500 mm küpler, 13×2 güverte, 4 küplük parmaklar (bölme 1,5×2,0 m),
    bina 1,0×0,75×1,0 m, pencereler 210×290 ve 280×360 mm (siyah çerçeve, arkada LED panel),
    tabanda renk göstergesi. Bölme 2 yeşil, bölme 3'te tekne var (kırmızı).
  - Pencere ışığı: tekne yeşil bölmede 3 s durunca pencere 2 kırmızı; `fire_out` olayı
    (şimdilik elle: `ros2 topic pub --once /azure/sim/event std_msgs/msg/String "{data:
    fire_out}"`, Adım 7'de taret) gelince 5 s yeşil, sonra sönük; `level: disruptive` ile
    ardından 60 s iki renkli dizi (1. renk 1 s, sönük 1 s, 2. renk 1 s, sönük 2 s).
  - Yeni sınıflar: `window_red|green|blue|off`, `buoy_blue`, `buoy_white` (Task 2 Polyform).
    Haritada pencereler `window` türü, renk ışıklar gibi zaman penceresinden.
  - Görselden ayrıca: Task 2'nin numaralı RoboBuoy'ları (tepede renk göstergesi, yüzlerde
    numara: `digit_1..3`) ve altı Polyform şamandıra, dört köşe işaretçisi (harfli; kamera
    sınıfı yok), Task 4 tekneleri (şimdilik eski sarı/üçgen, siyah/artı; şekiller 4e), Task 5
    bölgesi (`zones`, suda bir şey yok). Pinger yok.
  - Barış Gazebo'da baktı (10 Kasım): yerleşim ve marina sorunsuz. Commit `338b325`.
  - Algılama yöntemi (Barış'ın sorusu): pencere ve bölme göstergesi için YOLO + OpenCV renk
    okuması düşünülüyor (`~/Downloads/drone_color.py` deneyimi). Simülasyon algılamanın
    sonucunu (`window_red` gibi) üretir; yöntem algılama tarafının kararı, navigasyon
    değişmez.
- **4e (Task 4 tekneleri) yazıldı (10 Kasım):** 2027 teknesi, gövdenin ortasında yelken gibi
  duran beyaz bir levha ve iki yüzünde siyah şekil: `plus` (artı), `circle`, `square`,
  `triangle` (yeni sınıflar `circle`, `square`). Levha 60 cm, şekil 40 cm (tahmin). Parkurdaki
  dört tekneye birer şekil (görselde görünmüyor, tahmin), marinadaki teknede daire.
- **Adım 4'ten kalan:** pinger (Task 2 ileri seviyeler) simüle edilmedi: hidrofon kararı
  yok. Gerekirse yalnız konum ve frekans bilgisi eklenir.

### Adım 5. RoboCommand ve haberleşme
- **GCS tarafı:** RoboCommand bağlantısı.
  - TCP, `$R` + uzunluk + içerik + `!!`.
  - 1 Hz heartbeat, en fazla 5 mesaj/s, NTP.
  - Kodlayıcı ayrı bir dosya; 2027 protokolü gelince yalnız o değişir.
- **Tekne tarafı:** bağlantı düğümü. ROS içinde mesajlarımız sabit kalır:
  - giden raporlar: heartbeat, kapı, nesne, yanaşma, teslimat;
  - gelen `TaskRequest`: tür, parametreler, hangi tekne.
- **GCS ↔ tekne:** Ubiquiti ana yol, RFD yedek. Aynı mesajın iki kopyası ayıklanır.
- **Simülasyon:**
  - Sahte RoboCommand sunucusu: mesajları çözer, heartbeat'i denetler, parkur dosyasındaki
    zamanlamayla görev gönderir.
  - Sahte GCS aktarıcısı.
- **GCS uygulaması (`GCSv1000.py`)** repoya alınır ve düzenlenir:
  - harita küçülüp ortaya gelir; sağa, soldaki IDA paneli gibi ikinci bir panel (Marine)
    eklenir; iki teknenin verileri ayrı ayrı görünür;
  - İHA kısımları kapatılır (silinmez: başka yarışmalarda gerekebilir);
  - RFD'nin yanına Ubiquiti bağlantısı ve RoboCommand aktarıcısı eklenir.

**Kararlar (Barış, 10 Kasım):**
- Komutlar ve telemetri **iki hattan da** gider; RFD yalnız yedek değil, aynı veriyi taşır.
  Tekne her komutu bir kez uygular (numarasından), GCS her teknenin en yeni telemetrisini
  gösterir.
- Ubiquiti üzerinde UDP (TCP değil): kayıp paketin arkasında kimse beklemez, bağlantı kurmak
  gerekmez; komutların kendi yeniden gönderimi var.
- GCS ROS'suz, düz Python + PySide6 (ROS bir şey katarsa konuşulur). Görseller (`background.png`,
  `halat.png`, `roboboat.jpg`) depoya girer.
- Adresler şimdilik: GCS 192.168.1.10, Azure .11, Marine .12; portlar 15600 / 15601 / 15602.
- RFD'de telemetri 2026'daki gibi her tekne için 0,3 s; ölçülecek.

**5a yazıldı (10 Kasım): iki hatlı GCS bağlantısı.**
- `usv_core/gcs_link.py` (ROS'suz, kütüphanesiz; teknede ve GCS'de aynı kod): 2026 protokolü
  (kısa anahtarlar, `cq`/`aq`, `q`), satır toparlama, tekne tarafında kopya ayıklama
  (`CommandFilter`), GCS tarafında en yeni telemetri (`NewestFilter`), tekne başına numaralı
  yeniden gönderim (`ReliableSender`), UDP ve seri hat (pyserial'siz).
- Teknede `telemetry_bridge` düğümü: iki hattı dinler, komutları navigatörün servislerine
  çevirir, telemetriyi iki hattan yollar.
- Simülasyon: `sim.launch.py link:=true` (UDP bu bilgisayarda, RFD yerine
  `scripts/fake_radio.py`: kanal hızında, isteğe bağlı kayıplı sahte telsiz).
- `ws/tools/gcs_cli.py`: GUI gelene kadar metin GCS (izle, komut gönder; hat seçilebilir).

**5b yazıldı (10 Kasım): GCS depoda (`gcs/gcs.py`, `gcs/README.md`).**
- 2026 `GCSv1000.py`'den: solda IDA 1 Azure, sağda IDA 2 Marine paneli, harita ortada; komutlar,
  röle, hat istatistiği, klavye odağı tekne başına.
- Tek bağlantı iş parçacığı (`LinkWorker`), iki hat (`gcs_link`); Windows'ta RFD pyserial ile.
- 2026 haritasında ikinci teknenin işaretçisi ve izi hiç oluşturulmamıştı; eklendi.
- İHA kutusu gizlendi; harita listesinde yalnız görseli olan haritalar.
- ROS'suz; ana makinede sanal ortamda PySide6 ile çalışır.

**5c yazıldı (11 Kasım): iç görev mesajı.** `usv_interfaces/TaskRequest` (kaynak, görev adı,
acil mi, konum, anahtar/değer parametreleri). GCS hattında yeni komut `task`; `telemetry_bridge`
onu `task_request` konusuna yayınlar ve onaylar. Dışarıdaki protokol (RoboCommand 2027)
ne olursa olsun ROS içinde bu mesaj sabit kalır; görev yöneticisi (Adım 6) bunu dinleyecek.

**5d yazıldı (11 Kasım): RoboCommand, GCS tarafı (`gcs/robocommand/`).**
- RoboNation'ın resmi deposundan (`robonation/robocommand`, Apache 2.0) RoboBoat 2026
  `report.proto` ve üretilmiş kod. RobotX 2026 (kardeş yarışma) MQTT ile iki yönlü:
  hakemden OCS'ye `command` (koşu başlat, Task 4) ve `course`; RoboBoat 2027 büyük olasılıkla
  buna benzeyecek. MQTT taşıması 2027 el kitabı isterse eklenir (test için ayrıca bir MQTT
  sunucusu gerekiyor).
- Katmanlar: çerçeve (`$R` + uzunluk + içerik + `!!`), TCP (kendiliğinden yeniden bağlanır),
  kodlayıcı (heartbeat ve raporlar), köprü (her tekneye 1 Hz heartbeat, yalnız duyulan
  teknelere; en fazla 5 mesaj/s, önce heartbeat; tekne başına sıra numarası).
- GCS'de RoboCommand kutusu; kuralları denetleyen sahte sunucu.
- Teknenin rapor üretmesi (kapı, nesne, yanaşma) görev yöneticisiyle (Adım 6) gelir. Hakemden
  gelen görevler için yol hazır (`TaskRequest`, 5c); 2026 protokolünde böyle mesaj yok.

### Adım 6. Görev yöneticisi
- Sıradaki görevlerin yanında, acil görevle araya girip sonra kaldığı yerden devam etme
  (Task 4, Task 5).
- Görevleri profile göre tekneye dağıtma (su işi Marine'e).

**Kararlar (Barış, 11 Kasım):**
- Readiness koşusu (2026 Task 1 + 2, yalnız Proof of Readiness videosu için) eski
  `RoboBoatRun`'da **dondurulur**; görev yöneticisi ona dokunmaz. Navigatör açılışta
  `mission`'a bakar: `readiness` → eski koşu, `roboboat_2027` → görev yöneticisi. Video günü
  açılış komutuna `mission:=readiness` yazılır; varsayılan (Adım 6 bitince) yarışma.
- Askıya alınan görev baştan başlar, koşunun ortak hafızasıyla (yaptığını atlayabilir).
- Tekneler arası paylaştırmayı GCS yapar, otomatik: RoboCommand'dan gelen isteği kendisi
  çözüp tekneye iletir; operatör dokunmaz.
- Plan bitince ya da süre dolunca: başlangıç noktasına dön, orada dur (ayarlanabilir).
- Gazebo'da iki tekne 6e'de. İki tekne şu an tamamen aynı, aynı kodu çalıştırır; ileride
  birine LiDAR, birine atış sistemi gelir.

Parçalar: 6a çekirdek, 6b bağlantı (navigatör `task_request`'i dinler, plan parkur
dosyasından, durum GCS'de), 6c `rally` ve `hold`/eve dönüş (yerinde durma), 6d rapor yolu
(tekne → GCS → RoboCommand), 6e iki tekne arasında paylaştırma ve Gazebo'da iki tekne.

**6a yazıldı (11 Kasım): `usv_core/mission.py`.** Plan, kuyruk, acil istekte askıya alma ve
geri dönme (görev `start` ile yeniden başlar, hafıza ortak), yetenek denetimi (profil),
görev ve koşu zaman aşımı, HOME (şimdilik boşta durma; sürüş 6c'de), olay listesi. Görevler
fabrikalarla yaratılır, isteğin parametreleri göreve ulaşır.

**6b yazıldı (11 Kasım): bağlantı.** Navigatör açılışta `roboboat.mission`'a bakar:
`readiness` → dondurulmuş 2026 koşusu, `roboboat_2027` → görev yöneticisi (plan
`roboboat.plan`: task1, marina, task5, task2). Parkur dosyasında `mission:=roboboat_2027`.
Navigatör `task_request`'i dinler; tekne profilinin yetenekleri launch'tan gelir (Azure'a
su görevi reddedilir). Sıradaki görevler `NavStatus.task_queue` → telemetri `kq` → GCS
panelinde "SIRADAKİ". Henüz yazılmamış görevler (task1, marina, task5, task2, task4,
rally, hold) "not written yet" deyip atlanır.

**6c yazıldı (11 Kasım): `usv_core/mission_tasks.py`.** `rally` (lat, lon; isteğe bağlı
`hold_s`): noktaya git, orada dur (Task 5 Core). `hold`: olduğun yerde dur. HOME: koşunun
başladığı yere dön, orada dur. Yerinde durma bir bant: 2 m içinde motorlar boşta, sürüklenip
4 m'yi aşınca DriveTo ile geri (tahmin, Gazebo'da ölçülecek). Parametresi yanlış `rally`
sebebiyle atlanır. Barış Gazebo'da denedi: tekne noktaya gidip yerinde durdu, salınmadı.

**6d yazıldı (11 Kasım): rapor yolu.** Görevler rapor üretir (`take_reports`); görev
yöneticisi toplar; readiness koşusunda giriş/çıkış kapısı bitince "gate entry/exit" raporu.
Navigatör `task_report` (yeni `usv_interfaces/TaskReport`) yayınlar → `telemetry_bridge` rapor
paketi (`rp`, iki hattan) → GCS onaylar (`report_ack`), kopyaları atar, teknenin günlüğüne
yazar ve bu yılın protokolünde mesajı olanları RoboCommand'a verir (2026: kapı, nesne,
teslimat, yanaşma). Onay gelmeyen rapor tekneden her 1,2 s'de yeniden gönderilir. `rally`
varınca "arrived" raporu üretir (2026'da karşılığı yok: yalnız GCS günlüğünde).

**6e, birinci yarı yazıldı (12 Kasım): Gazebo'da iki tekne.** `sim.launch.py boats:=azure,marine`.
Dünya üreteci her tekneye `usv_boat` modelinin bir kopyasını koyar (`usv_azure`, `usv_marine`;
Gazebo konuları `/usv_<tekne>/...`), ikincisi başlangıcın 6 m sağında. Her teknenin kendi köprüsü,
sim_bridge'i, algılaması, yön kaynağı, haritası, navigatörü ve telemetri köprüsü; gürültü
tohumu her teknede farklı. İki tekne aynı sahte RFD kanalında. Tek tekneli koşu da artık
`usv_azure` adlı modelle (eskiden `usv_boat`). Bilinen eksik: teknenin kamerası öbür tekneyi
görmüyor (sınıfı yok), yalnız Gazebo'da çarpışırlar.
Marine Gazebo'da siyah (Barış). Ölçüm (12 Kasım, Barış'ın dizüstü): iki tekneyle Gazebo'nun
gerçek zaman oranı %34 (tek tekneyle %68; temiz bir container'da yeniden ölçüldü); işlemci toplamda %87 boşta, darboğaz Gazebo
sunucusunun tek çekirdeği (her teknenin gövde kaldırma kuvveti gövde ağı üzerinden
hesaplanıyor). Düğümlerimiz duvar saatiyle çalıştığı için yavaş simülasyonda zamanlar
uzar; davranış denemeleri için yeterli, süre ölçümleri aynı oranda karşılaştırılmalı.
(8 Aralık: artık bütün tekne düğümleri Gazebo saatiyle, `use_sim_time`; Adım 11b Parça 8.)

**6e, ikinci yarı yazıldı (12 Kasım): paylaştırma (`usv_core/allocation.py`, GCS kullanır).**
RoboCommand'dan gelen görevi GCS kendisi bir tekneye verir, her seferinde aynı kurallarla:
hakem bir tekne adlandırdıysa o (yapamıyorsa red); yoksa duyulan, otomatikteki ve görevi
yapabilen tekneler arasından önce boşta olan (HOME, WAIT_START), sonra sırada daha az görevi
olan, sonra küçük numara (Azure). Su gerektiren görev (task4) Marine'e. Atanamayan görev
sebebiyle GCS günlüğüne yazılır. Rozet (çok görev) sırayla, her atama yük sayılarak
paylaştırılır. 2026 protokolünde hakemden görev gelmediği için GCS'de "Hakem görevi (test)"
düğmesi: task4, toplanma (iki teknenin ortası + 20 m kuzey), task1. Bununla Adım 6 tamam.

### Adım 7. Atış sistemi (Marine)
**26 Aralık:** taret çizimde; yazılımını takımdan bir arkadaş Raspberry Pi'de yazıyor. Ateşlemeye başlayınca Orin'e
alınır; aşağıdaki plandan bize kalan: `turret` düğümü, görev yöneticisine bağlama, düzeltmelerin kontrolü.

- `usv_core/turret.py`: saf mantık.
- `turret` düğümü: Jetson sürücüsü ve sahte sürücü. Pinler, I2C ve kanallar ayar dosyasında.
- Görev yöneticisinden komut alır: nişanla, N saniye su, bir top. Taret kendi kendine hedef
  seçmez.
- `atis_sistem.py`'deki sorunlar düzeltilir:
  - step motor ayrı bir iş parçacığında döner;
  - takipte de ±100° sınırı uygulanır;
  - sıfırlama eklenir;
  - röle ancak nişan alınınca açılır;
  - aynı hedefe tekrar ateş edilmez;
  - kapanışta top düşürme kontrol edilir.
- ZED derinliği menzil ve BLDC hızı için kullanılır.
- Barış'a sorular: taretin sıfırlama için limit anahtarı var mı? `cleanup()` servoları 0'a
  çekince kalan toplar düşüyor mu?

### Adım 8. Marine'de iki ZED ölçümü (donanım, Barış)
- İki ZED2i aynı AGX Orin'de. ZED SDK birden çok kamerayı seri numarasıyla açabiliyor.
- Sınırlar: USB bant genişliği (kameralar ayrı USB 3 portlarına) ve GPU (iki derinlik + iki
  YOLO).
- Tahmin değil ölçüm: küçük bir betikle iki kamera açılır, çözünürlük ve derinlik modu
  denenerek FPS ve GPU yükü ölçülür.
- Sonuca göre: taret kamerasında derinlik yalnız hedef kutusunda hesaplanır ya da çözünürlük
  düşürülür. Kaldırmazsa taret kamerasında derinlik hiç alınmaz ya da yerine daha basit bir
  USB kamera (Logitech Brio gibi) takılır (Barış).
- Adım 7'den önce ya da onunla birlikte yapılır.
- **Ölçüldü (28 Aralık):** iki ZED derinlikle birlikte çalışıyor: seyir kamerası 1280 modeliyle 21, 1056 ile 25 fps, taret
  30 fps (50 W). USB kameraya gerek kalmadı. Tablo `tekne-bilgisayari-kurulumu.md` §5'te; taret görüntüsünde YOLO ölçülmedi.

### Adım 9. Task 1: Safe Passage (Gazebo)
Her adımın başında önce analiz ve plan, Barış kapsamı seçer; kod sonra.
- Başlarken: simülasyonun varsayılanı `competition` başlangıcı ve `roboboat_2027` görevi olur
  (readiness yalnız `mission:=readiness` ile; Adım 6'da böyle kararlaştırıldı).
- Parkur modeli 2027: haritadaki beacon'lardan ENTRY (yanıp sönen mavi) ve EXIT (sabit mavi),
  kırmızı, yeşil, sönük şamandıralar; görev alanının yeri (`competition` başlangıcının önünde).
- Yan kısıtlı yol: yeşil teknenin soluna (port), kırmızı sağına (starboard), sönük = engel;
  hiçbir şeye değmeden ENTRY'den EXIT'e. Elimizde: `roboboat_avoid` (engelden kaçan yol), A*,
  `PathFollower`.
- ENTRY etrafında saat yönünde, EXIT etrafında saat yönünün tersine tam tur (`Circle` var).
- Raporlar: ENTRY, EXIT ve şamandıraların türü ve rengi (`TaskReport` → GCS → RoboCommand).
- Seviyeler: Core (`layout: primer` ve rastgele `layout:=<n>`), sonra Advanced (EXIT yer
  değiştirir → yeniden planla), Disruptive (renkler değişir; tek kareye bakıp karar verme).
- Ölçüm: birkaç düzen ve seed, temas 0, her şamandıra doğru tarafta, süre.

**Kararlar (Barış, 1 Aralık; el kitabı henüz çıkmadı, RobotX 2026 + Primer'a göre):**
- ENTRY, teknenin başlangıcından 10–15 m: `competition` başlangıcı ENTRY'nin 11 m önüne, alanın
  dışına alındı (Primer'ın görev çizimindeki geliş yönü). İpucu isteğe bağlı ayar, tutmazsa arama.
- Yan kuralı, RobotX 2026: şamandıra **tam yan hizadayken o taraftaki en yakınsa** sayılır; sol ve
  sağ teknenin o anki burnuna göre. Ek olarak 7 m içindeki her kırmızı/yeşil de doğru tarafta.
  Bu yüzden yukarıdaki "ENTRY→EXIT yönüne göre duvar" fikri (§10) bırakıldı: Primer'ın çizdiği
  yol (gözle okunan noktalarla) kurala tam uyuyor, duvarlar onu yasaklardı.
- Yol: konum + burun yönü üzerinde A* (kural her adımda denetlenir). Deneme betiğinde, alan
  baştan biliniyorken, 100 Core ve 100 Disruptive rastgele düzenin hepsinde yol bulundu.
- Her kırmızı/yeşilin yanından geçmek aranmıyor (en kısa güvenli yol; §9'a soru eklendi).
- ENTRY'ye giderken de yan kuralı geçerli, alanın dışından gitmek tercih.

Parçalar: 9a ışıklar ve alan modeli, 9b planlayıcı ve denetleyici, 9c görev, 9d koşu raporu ve
Core ölçümü, 9e Advanced ve Disruptive.

**9a yazıldı (1 Aralık):** haritada beacon rengi `red`, `green`, `off`, `blue_flashing` (ENTRY),
`blue_steady` (EXIT), `blue` (hangisi belli değil) ya da boş (yeterince izlenmedi). Yalnız
izlendiği süre sayılır: karanlık saniyede bir bakış bilinen kırmızıyı "sönük" yapmaz. Mesaj
biçimi değişmedi (eski kayıtlar okunur). `usv_core/safe_passage.py`: haritadan ENTRY, EXIT,
kırmızı, yeşil, sönük, bilinmeyen.

**9b yazıldı (1 Aralık): `usv_core/side_path.py`.** Planlayıcı (konum + 16 yön üzerinde A*, 1 m
adım, 2,5 m dönüş yarıçapı) ve hakem (`Referee`: hareket eden teknenin her geçişini doğru ya da
yanlış diye yazar). Önce şamandıra merkezine 1,6 m, sığmazsa 1,2 m, o da olmazsa 7 m ek kuralı
olmadan dener. Arama döngülere bölünebilir (navigatör takılmaz). Ana makinede, alan baştan
biliniyorken: 200 Core ve 200 Disruptive düzenin hepsinde yol var; hakem Core'da hiç yanlış
bulmadı, Disruptive'de birinde 7 m ek kuralına uyulamadı (RobotX kuralına uyuldu).

**9c yazıldı (1 Aralık): görev (`usv_core/safe_passage_task.py`).** `find` (3,5 s bak, ipucuna
git, yoksa bakılmamış suya) → `approach` → `entry` (ENTRY etrafında saat yönünde, 3 m, seyir
hızının %60'ı: 20 °/s'den hızlı dönerken harita yeni şamandıra almıyor) → `transit` (EXIT
görülene kadar bilinen şamandıraların yakınındaki bakılmamış suya, yan kuralıyla; her saniye
yeniden plan; rengi bilinmeyen yakın şamandırada en çok 3 s bekle) → `exit`. Raporlar:
beacon'lar (renk, yer; ENTRY ve EXIT ayrıca) ve `entry_circled`, `exit_circled`. Haritada henüz
olmayıp kamerada görünen her şey engel. Kaba tekne modeliyle (GPS kayması yok) 200 rastgele
Core düzeni: 200'ü bitti, ortalama 81 s, şamandıra merkezine en yakın 1,13 m (0,65 m temas),
4 düzende transit sırasında yanlış taraf. Simülasyonun varsayılanı `competition` +
`roboboat_2027`; yalnız `mission:=readiness` yazmak readiness başlangıcını da seçer.

**9c'nin ilk Gazebo koşusu (`sp_s1`, 1 Aralık) ve düzeltmeler.** Görev `done` dedi, ama gerçek
konuma göre: EXIT turunda GPS hatası 2,7 m oynadı (simülasyonun kayması), tekne 5,3 m'ye açıldı
ve sonra EXIT'e değdi; keşif sırasında yeşil b yanlış tarafta kaldı. Düzeltmeler:
- `Placer`: kameranın o an gördüğü beacon'lar haritanın ne kadar kaydığını söyler; kayma görüş
  dışındakilere de (tur atılan şamandıra) uygulanır. Görünmesi gerekip görünmeyen kopya atılır.
  (Erteli R3.5'in Task 1'e özel hali; haritanın kendisi değişmedi.)
- Tur çemberi 4 m, 1,08 tur. ENTRY bir kez bulununca ENTRY kalır. Haritada belli olan mavi türü,
  kararsız bir bakışla değişmez.
- Planlayıcı önce 10 m içindekileri de doğru tarafta tutan yolu dener; yanlış yana aldıran dönüş
  pahalı (8 → 20).
Kaba benzetim (bu kez gerçek harita kodu, yanıp sönen ışıklar, yanlış sınıflar, geciken pusula,
GPS kayması 1 sigma, 40 s; Core):

| GPS sigma | Biten | Yanlış taraf (sayılan) olan koşu | Temas olan koşu |
|---|---|---|---|
| 0 | 120/120 | 0 | 0 |
| 0,5 m | 120/120 | 1 | 0 |
| 1,0 m (Gazebo'daki) | 160/160 | 6 | 5 |

Advanced ve Disruptive (84'er koşu, 0,5 m) bitiyor; sayılan yanlış 3 ve 7, temas 3 ve 5 (9e).
Gazebo %68 hızda çalıştığı, kayma duvar saatiyle yürüdüğü için oradaki kayma ayrıca ~1,5 kat
hızlı. Gerçek GPS'in kayması ölçülmedi (`baris-yapacaklar.md` §1).

**9d yazıldı (1 Aralık): `ws/tools/safe_passage_report.py`.** Kayıttan, Gazebo'nun gerçek
konumuyla: turlar, turlar arasındaki her geçiş (doğru/yanlış), gövdenin şamandıralara en yakın
mesafesi, haritanın sonu, `--svg` ile çizim. ROS'suz da çalışır.

**9d ölçümü, birinci tur (Gazebo, 1 Aralık; `sp2_*`):**

| Koşu | Süre (duvar saati) | Yanlış taraf | En yakın (gövde–şamandıra) |
|---|---|---|---|
| Primer düzeni (`sp2_s1`) | 159 s | 0 | 1,55 m |
| `layout:=4` (`sp2_l4`) | 130 s | 0 | 1,15 m |
| `layout:=7` (`sp2_l7`) | 193 s | 1 | 1,01 m; alanı **dışarıdan dolandı** |

`sp2_l7`: GPS hatası ENTRY turunda ~3 m oynadı; harita yanındaki yeşilin görülmelerini kırmızıya
yazdı, kırmızı "yeşil" oldu, planlayıcıya göre alanın içinden yol kalmadı. Düzeltmeler:
- **Haritada kayma düzeltmesi (R3.5, `world_map.py` D8):** her karede, kutuların çoğunu kendi
  türünden (ve rengi uyan) izlerin üstüne getiren kayma bulunur ve görülmelerden çıkarılır.
  Dokuz kayıttan yeniden kurulan haritalarda: iki kez çizilen nesne 29 → 4, olmayan yerde iz
  28 → 14, readiness koşularında ortalama konum hatası 0,54–1,04 → 0,31–0,46 m. **Yalnız 2027
  görevinde açık** (`sim.launch.py map_drift:=`); readiness haritası ölçüldüğü gibi kalır
  (açmak Barış'ın kararı).
- Alanın dışı (her şamandıraya 6 m'den uzak) planlayıcıda pahalı.
- Keşifte arkadaki noktalar ve şamandıra yanında yerinde dönüş pahalı.

Kaba benzetim (Core, 200'er koşu, hepsi bitti): GPS sigma 0 / 0,5 / 1,0 m → sayılan yanlış
2 / 2 / 2 koşu, temas 0 / 0 / 2 koşu (ikisi de kıl payı). Advanced (0,5 m): 9 yanlış, 6 temas;
Disruptive: 26 yanlış, 6 temas (200'er koşu; 9e).

**9d ikinci tur (Gazebo, 1 Aralık): Core tamam.** `sp3_l7` 164 s, `sp3_l12` 163 s, `sp3_s2` 149 s
(Primer): üçünde de iki tur tam, yanlış taraf 0, en yakın 0,90 / 1,00 / 1,33 m; yollar alanın
içinden.

**9e yazıldı (1 Aralık): Advanced ve Disruptive.**
- Bir ışık değişince (ya da sonunda belli olunca) plan 0,2 s içinde yenilenir (önce 1 s).
- Yol arkaya doğru başlıyorsa tekne önce durur (kısa tornistan), yerinde döner, sonra gider: yayla
  dönerken yanındaki şamandırayı yanlış tarafta bırakıyordu.
- Tur çemberi, yakında başka şamandıra varsa küçülür (4 → en az 2,5 m).

Kaba benzetim (200'er koşu, hepsi bitti; RobotX kuralına göre yanlış geçişi olan / teması olan):
Core 1,0 m GPS kayması 0 / 0; Advanced 0,5 m 9 / 1; Disruptive 0,5 m 11 / 4 (önce 30 / 2).
Disruptive'de renk, ışık söndüğü için en erken ~1-2 s sonra anlaşılıyor; teknenin hemen önündeki
değişince bir kısmı kaçınılmaz.

**9e ölçümü (Gazebo, 1 Aralık; commit `419af65`):** dört koşu da bitti, dördünde iki tur tam, temas 0.

| Koşu | Süre (duvar saati) | Geçişte yanlış taraf | En yakın (gövde–şamandıra) | Transit |
|---|---|---|---|---|
| `sa_l4` advanced | 198 s | 0 | 0,72 m | 60 m |
| `sa_l9` advanced | 169 s | 1 şamandıra (2 kez sayıldı) | 0,53 m | 61 m |
| `sd_l4` disruptive | 166 s | 0 | 0,96 m | 60 m |
| `sd_l6` disruptive | 131 s | 0 | 1,05 m | 35 m |

Değişiklikler gerçekten oldu (EXIT dördünde yer değiştirdi; `sd_l4`'te 1, `sd_l6`'da 2 şamandıra
renk değiştirdi) ve tekne değişen renklere göre doğru taraftan geçti.

**Task 1'de açık kalanlar (koda dokunulmadı; Barış "devam" deyince konuşulacak):**
1. EXIT'i arama: yer değiştiren EXIT haritanın 12 m menzilinin dışında kalınca tekne önce yanlış
   yöne gidiyor (`sa_l4`, `sd_l4`: alanın ucundan dolandı, transit 60 m; `sd_l6`'da 35 m). `sa_l9`'daki
   yanlış geçiş de bu: kırmızı 02'nin ötesine gidip geri döndü (107-113 s) ve onu 5,2 m solunda
   bıraktı.
2. Haritanın mutlak yeri: D8 haritayı ilk görülen andaki GPS hatasına göre kuruyor; izler
   gerçekten ortak 1,5-3 m kayık ve ENTRY ile alanın geri kalanı arasında 1-2 m fark var (`sa_l4`,
   `sd_l4`). Sürüşü bozmadı (tekne kameraya göre yerleştiriyor), ama RoboCommand'a giden konumlar
   bu kadar kayık. Kopya az da olsa var (`sd_l4` kırmızı 03).
3. Gövde–şamandıra payı 0,5-1,0 m: temas yok, rahat da değil (`sa_l9` 0,53 m).
4. Duraklamalar: yerinde dönüşler 2-6 s; süre puanı varsa kazanılacak yer.
5. Az ölçüm: düzen başına tek koşu; seed çeşitliliği yalnız kaba benzetimde.
6. Readiness'ta D8 açılsın mı (Barış'ın kararı; `map_drift:=true` ile ölçülür).

**EXIT arama, ilk deneme (2 Aralık; geri alındı).** Kayıtlar (`sa_l4`, `sa_l9`, `sd_l4`) oynatıldı
(`ws/tools/dev/passage_replay.py`): EXIT yer değiştirince keşif, alan boyunca ileriyi ödüllendirdiği
için tekneyi eski EXIT'in 9-10 m ötesine götürüyor, yeni EXIT ise alanın ucunda yanda kalıyor.
Ödülü bilinen son şamandıranın 4 m ötesinde kesmek benzetimde (`ws/tools/dev/passage_sim.py`, 300'er
koşu, GPS 0,5 m; sayılan yanlış / temas) Advanced'i iyileştirdi (15/1 → 8/0), Disruptive'i
kötüleştirdi (15/5 → 21/1), Core'u bozdu (0/0 → 2/0); 8 m ile 12/1, 18/3, 0/0; aynı dört
düzende geçiş süresi değişmedi. Toplamda fark yok: geri alındı. Benzetimin üreteci yeni EXIT'i
kendi tahminimizle seçiyor (alanın ucundaki bir sönük şamandıra); EXIT'in nasıl değiştiğini el
kitabı söyleyecek, arama ona göre yazılmalı. O zamana kadar açık 1 bilinen sınır olarak kalır.

Araçlar: `passage_replay.py` (kaydı görev koduna yeniden verir, her an ne düşündüğünü yazar),
`passage_sim.py` (kaba benzetimde yüzlerce koşu: iki sürümü aynı düzen ve gürültüde karşılaştırmak).

### Adım 10. Task 3 marina, Core (Gazebo)

**Kararlar (Barış, 2 Aralık):** marinanın yeri kıyıdan söylenmiş ipucu (başlangıca göre ileri/sol),
verilmezse ya da tutmazsa arama; bölmenin içinde 5 s durup geri çıkış; burun önde; yanaşmada
teknenin gerçek boyu (1,18 m, çizimdeki) kullanılır: bölmeye kameraya göre hizalanıp ortalanarak
girilecek (şamandıralar için konan 1,7 m'lik pay marinada yok).

Parçalar: 10a marina modeli (haritadan), 10b görev: bul, seç, bölmenin önüne hizalan, 10c kamerayla
yanaşma, bekleme, geri çıkış, rapor, 10d koşu raporu ve ölçüm.

**10a yazıldı (2 Aralık): `usv_core/marina_model.py`.** İskelenin kendi sınıfı yok: üç renk
göstergesinin (2,03 m arayla bir çizgide) dizisinden bölmeler, açıklık yönü (teknenin olduğu
taraf), numaralar (sudan bakınca soldan 1-3), boş bölme (yeşil ve içinde tekne şekli yok),
parmaklar ve iskele kenarı duvar olarak çıkarılır; pencereler sırayı seçmeye yardım eder (Task 2'nin
numaralı şamandıralarında da gösterge var, pencere yok). İki gösterge görülünce 2 ve 3 sayılır
(tahmin; `complete` değil). Parkura `marina` başlangıcı (2. bölmenin 10 m önü, ona bakar) ve
`marina` görevi (yalnız marina) eklendi: `start:=marina` yeter.
Gazebo'da (2 Aralık, `start:=marina`, tekne duruyor): üç gösterge 10 m'den doğru renkleriyle
haritada (206-250 görülme, aralar 2,04 / 2,01 m). Bir pencere sönükken "mavi"ydi (yanlış sınıf);
pencere rengine de beacon'daki gibi yanık oranı eşiği kondu.

**10b + 10c yazıldı (2 Aralık): `usv_core/marina_task.py`.** `find` (ipucu, başlangıca göre; yoksa
bakılmamış su; marinanın bir kısmı görüldüyse önüne gidip üçünü de görmek) → `approach` (seçilen
bölmenin ekseninde, parmakların 4 m önüne; parmaklar ve iskele kenarı planlayıcıda duvar) → `align`
(yerinde dön) → `dock` (yavaş, %35, eksen boyunca; burun iskeleye 0,4 m kalınca dur; eksenden 0,3 m
saparsa geri çık, en çok 3 deneme) → `hold` (5 s; yanaşma raporu: bölme numarası) → `out` (tornistan,
parmakların 1,5 m ötesine). Bölme kameranın o an gördüğü göstergelere ve pencerelere göre
yerleştirilir (`Placer`, burada "kutuların çoğunun uyduğu kayma" ile; göstergeler 2 m, pencereler
0,5 m arayla olduğundan tek kutu neyin ne olduğunu söylemez). Task 1'in yerleştirmesi değişmedi
(benzetimde birebir aynı sonuç). Kaba tekne modeliyle 9 test (dört yönden, GPS kayarken, yeşil
başka bölmedeyken, boş bölme yokken, ipucuyla uzaktan): hepsi yanaşıp çıkıyor, gövde (gerçek
boy) parmaklara değmiyor, içeride eksenden 0,3 m'den az. Parkur ipucu: yarışma görevinde
`34,-75`, marina görevinde `4,0`.

**10c'nin ilk Gazebo koşuları (`mr_s1`, `mr_s2`, 2 Aralık) ve düzeltmeler.** İkisinde de tekne önce uzun
süre dolaştı (`mr_s1`'de 120 s), sonra bölmeye girerken üç kez geri çekildi. Kayıtlardan:
- Dolaşma: Task 1'den gelen "görünmesi gereken yerde görünmüyorsa yok say" kuralı küçük
  göstergelerden birini attı; kalan iki gösterge yanlış bölme numaralarıyla tahmin edildi.
- Geri çekilme: tekne gerçekte eksenin 0,00-0,09 m yanındayken kendini 0,33-0,41 m sapmış sandı;
  bölmenin yeri GPS'li haritadan 0,3-1,3 m kayık geliyordu. Aynı kayıtlarda son 3 m'de kameranın
  o anki kutusuyla ölçülen sapmanın hatası ortalama 0,03 / 0,07 m (en çok 0,12 / 0,40), haritanınki
  0,85 / 0,99 m.

Düzeltmeler (Barış'la, 2 Aralık):
- Son metrelerde bölme tekneye göre ölçülür: bölmenin göstergesinin (ya da binasının iki
  penceresinin) kutusu eksi teknenin konumu; ikisi aynı GPS'ten, kayma birbirini götürür. Kutular
  arasında ölçüm teknenin hareketiyle taşınır. Haritadan yalnız bölmenin yönü alınır. Geri çekilme
  kuralı tek karelik sıçramaya değil, 0,6 s süren sapmaya bakar.
- Bölmeler göstergelerden ya da pencerelerden yerleştirilir: demirli teknenin arkasında kalan
  gösterge yerine binanın pencereleri (yüksekte) bölmeyi verir. Rengi görülmemiş bölme boş sayılmaz.
  Üç bölme görülmeden (ya da renkler eksikken) tekne marinanın 7 m önünde durup yavaşça sağa sola
  dönerek bakar, 30 s'den sonra başka yere bakar.
- Marinada "görünmüyorsa yok" kuralı kapalı; nesne haritada kalır, kaymayla birlikte düzeltilir.
- Harita (yalnız 2027 görevinde, D8 açıkken): göstergeler ve pencereler D7'nin "kopyaları
  birleştir" kuralından muaf; 2,03 m arayla duran iki komşu gösterge birleşip kırmızı-yeşil arasında
  gidip geliyordu.
- Testler gerçekçi kamerayla: küçük göstergeler uzakta seyrek, derinlik hatası, gerçek harita
  kodu; 15 test (gizli 3. gösterge, GPS kayması, dört gürültü) geçiyor.

**10d (2 Aralık): `ws/tools/marina_report.py` ve ölçüm.** Kayıttan, Gazebo'nun gerçek konumuyla: her
bölmeye girişte hangi bölme, ne kadar içeride kaldı, burnun iskeleye en yakını, eksenden sapma;
gövdenin (gerçek boy) parmaklara ve iskeleye en yakın mesafesi. Düzeltmelerden sonraki koşular:

| Koşu | Görev süresi | Bölme | İçeride | Eksenden sapma | Burun–iskele | Parmağa en yakın |
|---|---|---|---|---|---|---|
| `mr2_s1` | 41 s | 2 | 12,1 s | -0,01..+0,02 m | 0,20 m | 0,33 m |
| `mr2_s2` | 30 s | 2 | 10,2 s | -0,12..+0,00 m | 0,17 m | 0,25 m |

Geri çekilme yok, temas yok. Burun hedeflenen 0,4 m yerine 0,17-0,20 m'de durdu: durunca tekne
~0,2 m daha süzülüyor (`stop_m` büyütülebilir). Önceki `mr_s1` aynı araçla: bölmeye hiç
girmedi, parmağa 0,11 m. Rüzgâr ve akıntı simülasyonda yok.

Task 1 ve marina art arda denenmeden önce (2 Aralık): Task 1'in çıkışından marinaya giden yol Task 2'nin
3 numaralı şamandırasının 7 m yanından geçiyor; tepesindeki tek gösterge "marinanın bir kısmı"
sayılıp tekne orada bakınacaktı. Artık marinayı pencereler belli eder; gösterge ancak yanında
pencere ya da 2 m arayla ikinci bir gösterge varsa sayılır.

**Task 1 + marina art arda, ilk koşu (`full_s1`, 2 Aralık).** Task 1 kusursuz (iki tur, yanlış 0, en
yakın 1,18 m, 189 s). Marina görevi başladı ama tekne EXIT'te durdu: ipucu ~52 m ötede; planlayıcı
160 000 adımda yol bulamadı ve marina görevinde "yol yoksa düz git" yedeği yoktu. Sebep Task 1'in
"alanın dışı pahalı" kuralı: açık suda A*'ın düz-mesafe tahmini çok düşük kalıyor, arama şişiyor.
Düzeltmeler: marina bu kuralı kullanmıyor (aynı durumda 847 adımda yol); uzak hedef 20 m'lik ara
noktalarla planlanıyor (187 adım) ve ilerleme hedefe kalan mesafeyle ölçülüyor (yoksa "takıldım"
bekçisi tekne giderken geri çekiyordu); 10 s yol çıkmazsa engellerden kaçarak düz gidiş; takılınca
yeniden başlama. Test: 55 m öteden ipucuyla yanaşma. Task 1 benzetimde birebir aynı.

**Task 1 + marina art arda (`full_s2`, 2 Aralık):** Task 1 161 s (iki tur, yanlış 0, en yakın 1,13 m);
marinaya 54 m, 65 m'lik yolla durmadan; bölme 2'de 11,3 s, sapma ±0,06 m, temas yok.

Adım 10'un ilk planı (2 Aralık'ta yazıldı):
- Marinayı bul; bölme göstergelerinden boş (yeşil) bölmeyi seç.
- Dar bölmeye yanaşma: bölmenin ekseninde yavaş giriş, içeride durma (bölme 1,5 m, tekne
  0,78 m: her yanda ~0,35 m pay), sonra geri çıkış.
- Rapor: yanaşma (hangi bölme).
- Advanced (yangın: kırmızı pencereye su) ve Disruptive (ışık dizisi, top) Adım 7'den sonra.

### Adım 11. Task 5: Dynamic Response, Core (Gazebo)

**Kararlar (Barış, 2 Aralık):** toplandıktan sonra 15 s bekleyip kaldığı göreve dönsün
(`roboboat.rally_hold_s`; istek bir süre verirse o); `task5` plandan çıktı (plan `task1, marina,
task2`: Task 5 hakemin istediği an gelir); bölmedeyken gelen acil istek, tekne bölmeden çıkınca
başlar.

**11a yazıldı (2 Aralık):** görev yöneticisi, kesilmesi güvenli olmayan göreve (`safe_to_leave()`
False) `leave()` der, acil isteği o hazır olunca başlatır; marina bölmedeyse tornistanla çıkar
(yanaşmayı bitirdiyse görev biter, bitirmediyse sonra baştan). `ws/tools/rally_report.py`:
görev sırası (kenara konan ve devam eden), her toplanmada varış süresi ve beklerken noktaya en
uzak mesafe.

**11a ölçümü (`rally_s1`, 2 Aralık):** sıra task1 (89 s) → rally (Task 1 kenarda, 61 s) → task1 kaldığı
yerden (79 s, ENTRY turu tekrarlanmadı) → marina (98 s; istek bölmedeyken geldi, tekne yanaşmayı
bitirip çıktıktan sonra) → rally (38 s) → HOME. Toplanmalar: 32 m'den 45 s'de, 17 m'den 25 s'de
vardı; beklerken noktaya en çok 2,0 m (yerinde durma bandının iç sınırı). Task 1: iki tur, yanlış
0, temas yok; marina bölme 2'de, sapma +0,04 m. `safe_passage_report.py` artık kesilen Task 1'in
bütün parçalarını birlikte değerlendiriyor.
Gözlem: toplanma noktasından (alanın güneyi) devam eden geçiş kısa yoldan EXIT'e gitti (31 m, bir
yeşil; kesintisiz koşuda 57 m). Kural ihlali yok; kesilen geçişin nereden sürmesi gerektiği el
kitabında bakılacak (§9).

- Sürüş tarafı yazılı (`rally`, yerinde durma; 6c). Kalan: Task 1 ya da marina sürerken gelen
  toplanma isteğinde araya girip sonra devam etmenin uçtan uca denenmesi (GCS "Judges' task
  (test)" ile), varış raporu, yerinde durmanın Gazebo'da ölçülmesi (2 m / 4 m bandı tahmin).
  (14 Aralık yapıldı: Adım 11c, `rally_s3`; noktaya en çok 2,0 m.)
- Advanced/Disruptive (iki tekne birlikte rozet) 2027 protokolü ve rozet seviyeleri belli olunca.
  (Bizim yorumumuzla rozet iskeleti yazıldı: Adım 11c, Parça 2 ve sonrası.)

### Adım 11b. İki tekne, tekneler arası haberleşme (Gazebo)

**Neden 11b:** Adım 11 (Task 5 Core, tek tekne) bitti. Task 5'in Advanced/Disruptive tarafı
iki tekneyi birlikte istiyor; bunun için önce teknelerin birbirini duyması gerekiyor. Task 5'e
ait olduğu için 11b; Adım 12 (Task 2) numarası değişmesin diye. Parçalar 1, 2, 3 (ilk commit
mesajında "12a" geçiyor: parça 1 demek).

**Karar (Barış, 2 Aralık):** iki tekneli denemede ilk başlayan tekne "ilk görevimi bitirdim"
diye yayınlasın, diğeri bunu duyunca başlasın (jüri tekneler arası haberleşmeyi görmek
istiyor); tekneler birbirinin konumunu da bilsin, haberleşmeyi doldurmuyorsa. Yavaşlık sorun
değil.

**Maliyet:** konum için ek bayt yok. RFD tek kanal; iki tekne zaten 0,3 s'de bir telemetri
yayınlıyor (`la lo h k kq`, ~330 B, tekne başına ~1,1 kB/s, 57600 baud'un ~%19'u) ve diğer tekne
bunu duyuyor. Eklenen tek alan `kd` (bitirilen görevler, ~15 B): +%1. Ubiquiti'de telemetrinin
bir kopyası diğer tekneye de gider (önemsiz).

**Parça 1 yazıldı (2 Aralık, `0d88391`):**
- Görev yöneticisi `finished()`: bitirilen görevler sırayla (atlanan da sayılır: tekne o
  görevin alanından çıkmıştır; kesilip devam eden bir kez). `NavStatus.tasks_done` →
  telemetride `kd`. Durum tabanlı: kaybolan paketi sonraki tamamlar.
- `gcs_link.Peers`: diğer teknenin telemetrisinden konum, yön, görev, bitirdikleri, kalanlar;
  iki linkten gelen kopya `NewestFilter` ile elenir. `parse_peer('name=number[@host:port]')`.
- `telemetry_bridge`: `peers` parametresi (filonun hepsi, kendisi numarasıyla atlanır);
  Ubiquiti'de telemetri GCS'ye ve diğer teknelere; diğer teknenin her yeni paketi `peers`
  topic'inde (`usv_interfaces/Peer`). Loglar: `IVC: telling the other boats task1 finished`,
  `IVC: azure says task1 finished (rfd)`.
- `sim.launch.py link:=true`: `peers` profillerden (127.0.0.1, profilin `udp_port`'u).
- GCS `kd` alanını `tasks_done` olarak okur (ekranda gösterme sonra).

**Parça 1 ölçümü (2 Aralık):** TEKNOFEST dünyasında `boats:=azure,marine link:=true`:
`/marine/peers` Azure'u verdi (number 1, link udp, konum, yön, görev). İki köprü birbirini duyuyor.

**Parça 2 yazıldı (2 Aralık):**
- `roboboat.start_after: azure:task1` (MissionConfig.start_after): ön kontrolden sonra da
  WAIT_START'ta nötr kalır, durum `WAIT_PEER`; koşu süresi saymaz. Navigator `peers`'ı dinler,
  Azure'un `tasks_done`'ında task1 görünce `release()`: log `IVC: azure finished task1 (rfd): our
  turn`. Sinyal gelmezse GCS `set_task` ile elle başlatılır (kendiliğinden başlamaz); `set_task
  WAIT_START` yine bekletir.
- Launch: `follow:=task1` (link:=true ister): ilk tekneden sonrakiler ilk teknenin task1'ini
  bekler.
- `ws/tools/fleet_report.py BAG`: her teknenin görev sırası ve süreleri, Azure'un task1'den
  çıkışı ile Marine'in kalkışı arasındaki gecikme, iki tekne arası en yakın mesafe (ne zaman,
  hangi görevlerde).

**Parça 3 ölçümü (`fleet_s1`, 2 Aralık):** `boats:=azure,marine link:=true follow:=task1`.
İki tekneyle Gazebo yarı hızda (RTF %34), süreler duvar saatiyle ~2 kat.
- Haberleşme: Azure task1'den 347,6 s'de çıktı, Marine 347,8 s'de kalktı (**0,2 s**).
- Azure: task1 temiz (yanlış 0); marina bölme 2, ±0,03 m. Rally bölmede beklerken geldi:
  tekne çıktı, rally'den sonra marina baştan başladı ve **bölme 1'e (kırmızı) yanaştı**
  (bölme 2'nin penceresi, ilk yanaşmada yandığı için dolu görünüyordu).
- Marine: task1'in ENTRY turu tamam, yanlış 0; rally'de **`task1_green_c`'ye çarptı, 16 s
  takıldı**. Koşu Marine task1'deyken kapandı.
- Sebep: rally sırasında Marine'in GPS'i, tanıdık hiçbir şey görünmezken ~2 m kaydı. O sırada
  ilk kez görülen şamandıralar haritaya ~3 m kuzeye kaymış yerleşti (D8'in bilinen sınırı,
  sonra kendi kendini besledi). Kamera gerçek şamandırayı 7,7 m'den 1,1 m'ye kadar gördü;
  ama sürüş (DriveTo) yalnız 1 m içindeki harita nesnesini kameraya göre yerleştiriyordu,
  haritada karşılığı olmayan kutuyu hiç saymıyordu. Azure da marinaya çıkarken task1 EXIT'e
  sürttü (0,07 m, hızı 1,3'ten 1,0 m/s'ye düştü; haritada EXIT 1,1 m kaymıştı). Task 1
  raporu yalnız Task 1 sürelerine baktığı için ikisini de göstermedi.
- Tekneler birbirine hiç yaklaşmadı (başlangıçta yan yana 6 m, sonra en yakın 8,1 m).

**Kesmenin iki tekneye nasıl geleceği (Barış'ın sorusu, 3 Aralık):** kesin bilgi yok. Primer:
Core = "istenen GPS noktasında toplan"; Advanced/Disruptive = iki tekne birlikte bir Mission
Badge yapar (rally değil). RoboCommand protokolü yayımlanmadı; bizim düzenimizde GCS görevi
tek tekneye verir (`allocation.py`). Karar: uyarlanabilir kalsın. Her tekneye ayrı nokta da,
iki tekneye aynı nokta da çalışmalı.

**Parça 3 düzeltmeleri (3 Aralık):**
- `DriveTo(see=True)` (rally, hold, home): kameranın gördüğü ama yerleştirilmiş hiçbir harita
  nesnesinin açıklamadığı kutular 2 s engel (`seen_objects`); diğer tekneler de engel
  (`ctx.peers`, 0,95 m + pay; 3 s duyulmayan sayılmaz). Hazırlık koşusu (dondurulmuş) eskisi
  gibi (`see=False`). Testte: haritası 2,7 m kaymış şamandıraya `see=False` çarpıyor,
  `see=True` temiz geçiyor.
- Marina yolu da kameranın açıklanmamış kutularından uzak duruyor (marinanın kendi
  göstergeleri/pencereleri hariç).
- Aynı rally noktası: noktaya henüz varmamış tekne, diğerini noktanın 5 m yakınında ve
  noktaya kendisinden yakın duyarsa 5 m ötede, kendi tarafında bekler (`yielded_to`). İlk
  varan noktayı tutar; kural iki teknede aynı, mesaj gerekmez.
- Marina: yanaşma raporlandıysa (bölmeye girdi) yanaşma yapılmış sayılır
  (`memory['marina_docked']`); bekleme rally ile kesilse de görev biter, sonra tekrar
  başlarsa hemen biter.
- `WAIT_PEER`: tekne beklerken yerinde durur (hold görevi; suda sürüklenir).
- Raporlar: `fleet_report` başlangıçtaki yan yana duruşu ayrı söyler, iki teknenin bütün koşu
  boyunca şamandıra temaslarını görevle birlikte yazar (eşik `fleet_s1`'den: Marine 0,15 m'de
  takılıydı, `rally_s1` ENTRY'yi 0,20 m'den tam hızla geçti). `marina_report` kesilen
  marinanın bütün parçalarını gösterir.
- GCS: tekne kutusunda `DONE` satırı (bitirilen görevler, `kd`), tekne bir görevi bitirince
  günlüğe "FINISHED task1 (the other boat hears it)".

**Parça 4 ölçümü (`fleet_s2`, 3 Aralık):** uzun koşu, genelde iyi. Mesaj 0,3 s. Marine'in
Task 1'i temiz (EXIT turu tamam, yanlış geçiş 0, temas yok). Sorunlar:
- **Marinada çarpışma:** Azure marinada yanaşırken (henüz yanaşmamıştı, pruva iskeleye 1,12 m)
  Barış rally gönderdi; Azure çıktı, rally'yi yaptı, 710 s'de marinaya döndü. Marine 733 s'de
  Task 1'i bitirip o da marinaya başladı. İkisi ~10 m aralıkla yan yana gidip ikisi de
  2. bölmeyi seçti; 871 s'de merkezleri 1,1–1,4 m'ye indi ve koşu sonuna kadar takılı kaldılar.
  Marina yolu (SideDrive) diğer tekneyi bilmiyordu; görevler de birbirini beklemiyordu.
- **Rally aynı nokta denenemedi** (zamanlama: Marine 15 s bekleyip ayrıldığında Azure yoldaydı).
  Ama bir hata çıktı: Azure 40 m uzaktan Marine'e yol verdi ve Marine gittikten sonra da
  bütün beklemesini noktanın 5,8 m ötesinde geçirdi (yol verme hiç geri alınmıyordu).
- Hayalet kırmızı: Marine başlangıçta beklerken simülasyon ZED'i 33 m'deki kırmızıyı 13 m
  ölçtü (≈(−231, 814)). Simülasyonun derinlik hatası; açık kalanlara yazıldı.

**Parça 4 düzeltmeleri (3 Aralık, iki katman; Barış'ın iki önerisi birlikte):**
- **Bir görevde bir tekne** (asıl kural): `roboboat.exclusive` = `[task1, marina, task2,
  task4]`. Tekne böyle bir göreve geçerken önce onu "ister" (durum `WAIT:marina`, 1,5 s, öbür
  tekne duysun diye; telemetri 0,3 s'de bir). Son 5 s içinde duyulan diğer tekne o görevi
  yapıyorsa, ya da aynı anda isteyip numarası küçükse (Azure 1), bitirene kadar yerinde bekler
  (hold); görevin süresi beklerken işlemez. Duyulmayan tekne beklettirmez (tek tekne hiç
  beklemez). GCS `set_task` beklemez (operatör karar verdi); beklerken gelen rally hemen yapılır,
  sonra bekleme sürer. Rally bu listede yok (aynı nokta kuralı var).
- **Konumlar açılıştan beri** (emniyet ağı): her `DriveTo` (yalnız rally/hold/home değil) diğer
  tekneyi engel sayar; Task 1 ve marina yolları da (SideDrive) diğer tekneden 2,4 m uzak durur
  (`'wide'`). Testte marina yolunun ortasındaki tekneye 2,2 m'den fazla yaklaşmıyor (önce 0,3 m).
- **Rally yol vermesi geri alınır:** yol verilen tekne gidince (noktaya 7 m'den uzak ya da 3 s
  duyulmuyor) tekne asıl noktaya gider ve bekleme baştan başlar (`back_at`).

**Parça 5 ölçümü (`fleet_s3`, 3 Aralık):** bir görevde bir tekne çalıştı: Marine marinada 50 +
76 s bekledi (`WAIT:marina`), Azure çıkınca (540,9 s) 0,2 s sonra başladı; ikisi de bölme 2'ye
temiz yanaştı (iskeleye 0,19–0,22 m). Azure'a sonradan gönderilen marina da 13 s bekleyip
(yanaşılmış sayıldığı için) hemen bitti. Aynı nokta rally'si (60 s): Marine 5 m ötede bekledi,
Azure noktada; ikisinin beklemesi üst üste bindiği için geri dönüş bu koşuda denenmedi. Şamandıra
teması yok. Sorunlar:
- **Rally'den sonra yine çarpıştılar** (1074 s, merkezler 1,2 m; 40 s itişme). İki bekleme 3 s
  arayla bitti: Azure eve dönmek için yerinde dönmeye başladı, Marine 4,5 m kuzeyinden Task 1'e
  (güneybatı) kalktı. Marine'in yolu Azure'u görüyordu ama tam 2,4 m sınırından geçiyordu; Marine
  Azure'a dönük durduğundan (167°) yola dönerken (10 s'de 205°'ye) içeri kesti ve Azure'a girdi.
  Temastan sonra hiçbir kural ileri gazı kesmedi.
- Bekleme sırasında gönderilen ek istekler (marina, task1, marina) yığına aynı görevleri ikişer
  kez koydu.

**Parça 5 düzeltmeleri (3 Aralık):**
- **Çok yakın kuralı** (her görevde, görev yöneticisinde): son 3 s içinde duyulan diğer tekne
  4 m'den yakın ve pruvanın ±60°'sindeyse ileri gaz yok (dönmek serbest); 2,5 m'den yakınsa geri;
  8 s böyle kalırlarsa numarası büyük olan geri çekilir (birbirini sonsuza dek beklemesinler).
- Diğer tekneye pay büyüdü: yollarda 3,2 m (`'boat'`, önce 2,4), `DriveTo`'da 1,6 m + pay; zaten
  o paydan yakınken yol diğer tekneden uzaklaşacak şekilde planlanır (düz çizgi yerine).
  Testte fleet_s3'ün geometrisi (Marine'in yavaş dönüşüyle): eski payla 1,35 m, yeniyle 2,69 m.
- Aynı görev yeniden istenirse yığındaki/kuyruktaki eski kopyası atılır (`request_merged`).

**Parça 6 ölçümü (`fleet_s4`, 3 Aralık):** rally'ler iki tekneye aynı noktaya (Barış zamanladı).
- Çarpışma fırsatı oldu ve önlendi: rally'lerden sonra (772 s) Marine'in tam önünde (−1°) 4,1 m'de
  Azure vardı (`fleet_s3`'tekinin aynısı); Marine ileri gitmeden yerinde döndü, Azure arkasına
  geçince kalktı. En yakın 3,8 m.
- Azure'un Task 1'i süre dolduğu için atlandı (360 s; ENTRY turu tamam, EXIT'e giderken). Azure
  EXIT'i hiç görmedi (haritasında yok), aramada kuzeye gidip dolaştı. Süreler duvar saatiyle
  sayılıyor; iki tekneyle Gazebo ~%34 hızda, 360 s ≈ Gazebo'da 120 s. fleet_s1/s3'te de Task 1
  342–348 s sürmüştü.
- Marine'in rally'si `task1_red_a`'ya sürttü: rally geldiğinde kırmızının 1,9 m yanındaydı;
  haritada kırmızı 1,2 m kaymıştı. Kameranın kutusu haritadaki kırmızıya 1,5 m'den yakın olduğu
  için "o" sayıldı (ayrı engel değil), ama 1,0 m'den uzak olduğu için kırmızıyı da yerine çekmedi:
  sürüş kayık yere göre planladı. (Diğer tekneyle ilgisi yok.)

**Parça 6 düzeltmeleri (3 Aralık, Barış'la):**
- `DriveTo(see)` (rally, yerinde durma, eve dönüş): 8 m içinde görülen kutu, nesnesini 1,5 m'den
  yerine çeker (önce 1,0 m; açıklama sınırı da 1,5 m, arada boşluk kalmasın). Yeni manevra değil:
  engelin çizildiği yer, her karede %30 kayarak kameranın gördüğü yere gelir; harita aynı kalır.
  Görev sürüşleri (Task 1, marina) değişmedi. Testte 1,2 m kayık haritayla: önce 0,30 m'den
  geçiyordu, şimdi temiz.
- `sim.launch.py time_scale:=` (boş = tek tekne 1, iki tekne 2,5): navigator'ın süreleri ve
  beklemeleri (görev ve koşu süreleri, rally ve marina beklemesi) o kadar uzun. Asıl çözüm bütün
  düğümlerin Gazebo saatini kullanması (`use_sim_time`); `sim_bridge` ve sahte algılama kendi
  saatleriyle çalıştığı için sonraya.
- **EXIT arama incelendi (3 Aralık), kod değişmedi.** `fleet_s4` Azure'u `passage_replay` ile
  oynatıldı: ENTRY turundan sonra doğru yöne (green_c, doğu) bakmak istedi; o nokta 9,6 m'den
  "bakıldı" sayıldı (green_c ve EXIT daha ötede, görülmediler), keşif kuzeybatıya, bilinen
  şamandıraların (hepsi batı yarıda) ötesine döndü; bakılacak nokta dönüş ortasında değişince
  yol red_b ve red_a çevresinde döngü yaptı. Ama süre açısından: Primer düzeni kaba benzetimde
  Gazebo saatiyle ortalama 94 s, en çok 134 s (200 koşu, hepsi bitti); Azure'un 360 s'si iki
  tekneli Gazebo'da ~108 s. Yani Azure'u kesen arama değil, duvar saatiyle sayılan süreydi
  (`time_scale` ile 900 s). `LOOK_M` 10 → 8 benzetimde fark etmedi (Core 0/0, Advanced 9 → 7
  yanlış), 2 Aralık'taki deneme gibi. Arama, EXIT'in nasıl değiştiğini el kitabı söyleyince
  yazılacak; `fleet_s5` `time_scale` ile tekrar bakacak.

**Parça 7 ölçümü (`fleet_s5`, 3 Aralık; rally yok, tam koşu, `time_scale` 2,5):** Barış, Marine
marinadan eve dönerken kapattı. İki tekne de Task 1 ve marinayı bitirdi; şamandıra ve iskele
teması yok; tekneler hiç 6,8 m'den yaklaşmadı (görev sırası kuralları gerekmedi); mesaj 0,2 s.
- **Marine:** Task 1 321 s (duvar saati), yanlış geçiş 0, transit 53 m; marina bölme 2 (yeşil),
  iskeleye 0,14 m, merkez çizgisinden ±0,07 m.
- **Azure Task 1:** 428 s (eski 360 s sınırla yine kesilirdi; 900 s ile bitti), transit 87 m, iki
  "yanlış" geçiş: `green_b` 12,0 m ve 15,7 m uzaktan sancakta. Oynatma (`passage_replay`):
  `fleet_s4`'tekiyle aynı desen. ENTRY'den sonra green_c'nin yanına bakmak istedi (doğru yön),
  o nokta 159 s'de ~9 m'den "bakıldı" sayıldı; sonraki nokta kuzeybatıda seçildi (tekne kırmızı
  b'nin batısından geçtiği için orası önde ve yakın), tekne alanın kuzeyinden dolaşıp green_b'nin
  kuzeyinden doğuya geçti (yeşil sancakta: iki uzak "yanlış"), EXIT'i kuzeyden buldu. 263–311 s
  arası EXIT'in yanında ~50 s (Gazebo'da ~15 s) dur-dön-git (pivot) yaptı, hız 0,1–0,3 m/s.
  Algılama sorun değil: kayıtlardan bir beacon Gazebo'da 11–13 m'den renkli onaylanıyor (s3, s4,
  s5); fleet_s4'te EXIT hiç onaylanmamıştı çünkü tekne ona 13 m'den hiç yaklaşmadı.
- **Azure marina: kırmızı bölmeye (bölme 1) yanaştı.** Azure'un haritasında marina ~3,4 m kaymıştı
  (yeşil gösterge haritada (−206,3, 882,3), gerçekte (−203,5, 884,2); sıra boyunca 2,8 m, bölme
  aralığı 2,03 m). Haritadaki görünüm doğruydu (bölme 2 yeşil, bölme 3 tekneli), ama göstergeleri
  kameraya göre yerleştiren `Placer` ve son metrelerde bölmeyi ölçen `_measure` kutuları yalnız
  türe göre eşliyor (`indicator`), renge bakmıyor: haritadaki yeşile en yakın gösterge kutusu
  bölme 1'in kırmızısıydı, tekne onu "seçilen bölme" diye izledi. RoboCommand'a giden rapor da
  bölme 2 der (yanlış). Kayma yarım bölmeyi (1 m) aşınca bu her zaman olabilir.
- Hayalet kırmızı yine Marine'in başlangıcının ~10 m kuzeyinde ((−231,7, 813,6); s2, s4'te de
  aynı yer, az görülme). Simülasyondan; etkisi görülmedi.

**Yapılacaklar (Barış "düzeltmelere devam" deyince; öncelik sırasıyla):**
1. ~~**Marina, renkle eşleme**~~ (7 Aralık yapıldı, aşağıda; en önemli: yanlış bölme puan kaybı ve yanlış rapor). `_measure`
   yalnız seçilen bölmenin rengindeki gösterge kutusunu alsın (`indicator_green`); `Placer`
   marinada göstergeleri renkleriyle eşlesin. Bölmeye girmeden (birkaç metre önce) kameradaki
   göstergenin rengi kontrol edilsin: kırmızıysa dur, sırayı kameradaki yeşile göre yeniden
   kur. Test: haritası sıra boyunca 1,5–3 m kaymış marina (test_marina_task'ta `drift` ile).
2. ~~**Task 1 EXIT arama**~~ (7 Aralık incelendi, aşağıda; kod değişmedi): Primer 600 gürültüyle
   Gazebo'daki sorunu gösteriyor; denenen iki çare rastgele alanları bozdu. Çözüm el kitabını
   (alan düzeni, EXIT'in yeri) bekliyor; o zamana kadar açık.
3. ~~**Uzak "yanlış" geçişler**~~ (7 Aralık: tutarsızlık değil): hakem de planlayıcı da RobotX
   kuralını uyguluyor (yanından geçerken o taraftaki en yakın şamandıra, uzaklık ne olursa olsun).
   Hangi mesafeye kadar sayıldığı el kitabından (§9 sorusu, `baris-yapacaklar.md`).
4. ~~**EXIT yanında dur-dön-git**~~ (8 Aralık: yol tutma yazıldı, aşağıda Parça 8b; Primer'da
   yanlış geçişli koşu −%31, yerinde dönüş −%35; `fleet_s6`'da Gazebo'da görülecek).
5. ~~Gazebo saati (`use_sim_time`)~~ (8 Aralık yazıldı, aşağıda): `time_scale` kalktı.
6. Hayalet kırmızı (simülasyon): nereden geldiği (`fake_perception`) düşük öncelik.

**Parça 7 düzeltmesi (7 Aralık): marina renkle eşleme** (yapılacaklar 1).
- `Placer(colored=('indicator',))`: marinada gösterge kutusu yalnız kendi rengindeki gösterge
  landmark'ına eşlenir (rengi henüz bilinmeyene her renk).
- `_measure`: seçilen bölme yalnız yeşil gösterge kutusundan ölçülür; harita 2,6 m'ye kadar kaymış
  olsa da kameradaki yeşil alınır ("marina: bay 2 is ... m off where the map has it: going by the
  green indicator", `result['rechosen']`); bölmenin yerinde kırmızı kutu varsa ölçüm alınmaz;
  pencereler (her binada aynı) yalnız yakında hiç gösterge kutusu yokken.
- Test: haritanın tamamı sıra boyunca −3,5 … +3,5 m (0,25 m adım) ve dışarı 0 / −1,9 m kaymış,
  dört başlangıç, 232 koşu: eski kod 32'sinde komşu bölmeye yanaştı (fleet_s5'in aynısı), yenisi
  hiçbirinde; ortak kalan tek hata 3,6 m'lik uçta marinayı bulamayıp atlamak. Dört örnek
  `test_marina_task`'a girdi (eski kodda dördü de kırmızıya yanaşıyor).

**Yapılacaklar 2–4 incelendi (7 Aralık), kod değişmedi** (yalnız `passage_sim.py primer`).
- **Benzetimde yakalandı:** rastgele alanlar her biri bir kez koştuğu için göstermiyordu. Primer
  düzeni (2027 parkurundaki, döndürülmüş) 600 ayrı gürültüyle: 82 koşuda sayılan yanlış geçiş
  (128 geçiş), transit p90 89 s, en çok 134 s (Core alanlarında 3/600). Gazebo'daki yol aynı:
  ENTRY → green_c'ye bakış → red_b'nin batısı → kuzeybatı; benzetim de bazen alanın ucunu geçiyor.
- **Mekanizma:** ucun ötesinden EXIT'e dönerken tekne green_b'nin hemen yanında; planlayıcı için
  iki yol neredeyse eşit: yerinde dönüp kısa yol (10 m + 20 m `SWEEP_COST_M`) ya da red_a çevresinde
  ~30 m döngü. Tekne ilerledikçe ucuz olan değişiyor, yol atlıyor, her atlamada dur-dön (fleet_s5
  263–311 s'nin aynısı). Madde 3 düzeltme: uzak "yanlış" geçiş tutarsızlık değil; hakem de
  planlayıcı da RobotX kuralını uyguluyor (o taraftaki en yakın şamandıra, uzaklık ne olursa olsun).
- **Denenen iki çare, 2400'er koşu (Primer 600 + Core/Advanced/Disruptive 600'er):**

  | | Primer yanlışlı koşu | Core | Advanced | Disruptive | temas (toplam) |
  |---|---|---|---|---|---|
  | şimdiki | 82 | 3 | 29 | 38 | 8 |
  | bilinen son şamandıranın 7 m ötesine bakma | 3 | 7 | 15 | 49 | 18 |
  | 8 m | 16 | 2 | 24 | 42 | 16 |
  | 9 m | 44 | 5 | 33 | 40 | 12 |
  | yerinde dönüşten sonra 8 s yeni dönüş yok | 85 | 3 | 28 | 50 | 13 |

  7 m Primer'ı düzeltiyor ama rastgele alanlarda temas iki katına çıkıyor; sınır değiştikçe
  sonuç düzensiz (Primer geometrisine ayar). Bekleme Disruptive'i bozuyor (renk değişince hemen
  yeniden plan gerekiyor). İkisi de geri alındı, 2 Aralık'taki gibi.
- **Sonuç:** sorun gerçek ve ölçülebilir (`passage_sim.py 600 0.5 primer`), ama çözüm alanın nasıl
  kurulduğunu bilmeye bağlı: EXIT alanın ucunda mı, alan ne kadar geniş, Advanced/Disruptive'te
  ne değişiyor. El kitabıyla yazılacak; her deneme Primer + üç seviyeyle birlikte ölçülecek.
  Eşit maliyetli iki yol arasında gidip gelme (dur-dön-git) ayrıca çözülmeli: aday, yolun
  "hangi taraftan dolaştığını" planlar arasında korumak (şimdiki `STRAY_COST` yetmiyor).
- **Barış'ın host denemesi (7 Aralık):** `passage_sim.py 60 0.5 primer` → 9/60 koşuda sayılan
  yanlış geçiş (600'deki 82'yle aynı oran, %14–15), temas 0, 0,5 m'den yakın 3, transit ortalama
  54 s, en çok 135 s (seed 21), toplam en çok 196 s. Yanlış geçişler 4,8–9,9 m'den, hepsi
  83–154 s arasında, yani alanın ucundan EXIT'e dönüşte. Benzetim tekrarlanabilir: aynı seed aynı
  sonucu veriyor, sonraki denemeler bu 60'la hızlıca karşılaştırılabilir.

**Parça 8 (8 Aralık): Gazebo saati (`use_sim_time`)** (yapılacaklar 5).
- `sim.launch.py`: Gazebo'nun `/clock`'u bir kez köprüleniyor (`clock_bridge`, ad alanı yok);
  tekne tarafındaki bütün düğümler `use_sim_time: true`: `sim_bridge`, `fake_perception`,
  `heading_source`, `mapper`, `navigator`, `survey_drive`, RViz. Bag kaydı `--use-sim-time`
  (kayıt zamanı = Gazebo zamanı, başlıklardaki zamanla aynı). `time_scale` ve `TIMED` kalktı.
- `sim_bridge` (komut zaman aşımı 0,5 s, GPS gecikmesi ve kayması) ve `fake_perception` (kare
  hızı, ışıkların yanıp sönmesi ve zamanlı değişimleri) `time.monotonic()` yerine düğüm saati.
  Gazebo sıfırlanınca saat geri gider: adım süresi 0'ın altına inmez.
- Bilerek duvar saatinde kalanlar: `telemetry_bridge` ve `fake_radio.py` (telsiz bağlantısı;
  Gazebo duraklatılmışken de GCS komutu, acil durdurma gider). Diğer tekneden gelen bilgi
  navigator'da kendi (Gazebo) saatiyle "duyuldu" diye damgalanıyor, tutarlı.
- Sonuçları: süreler, beklemeler ve hızlar artık Gazebo saniyesi. İki tekneyle (RTF ~%34)
  kamera saniyede 30 kare Gazebo saniyesi başına (önce duvar saatiyle 30, yani Gazebo saniyesi
  başına ~90), navigator döngüsü de öyle: gerçekteki gibi. GPS kayması da yapılandırmadaki hızda
  (önce RTF'ye bölünmüş, daha hızlıydı). Gazebo duraklatılınca teknelerin zamanı da durur. Eski
  koşularla süre karşılaştırması bu yüzden birebir değil; `fleet_s6` yeni başlangıç noktası.

**Parça 8b (8 Aralık): yol tutma, dur-dön-git için** (yapılacaklar 4).
- `SideDrive(hold_m=)` (`_hold`): yeni plan izlenen yoldan başka türlü gidiyorsa (bir
  şamandırayı öbür taraftan dolaşıyor: `side_path.same_way`, sardığı açı yarım turdan fazla
  farklı; ya da izlenen yolun gerekmediği yerde yerinde dönüş istiyor) ve izlenen yol şimdi
  bilinenle hâlâ geçerliyse (kural ve uzaklık, `Search.cost_of`), yeni plan ancak `HOLD_M` 6 m
  daha ucuzsa alınır. Hedef 3 m'ye kadar kaymışsa (bakılacak nokta) eski yolun sonundan düz
  devam ederek ölçülür. Tekne yoldan 2 m'den uzaksa ya da yerinde dönüyorsa tutulmaz.
- Yalnız Task 1'de açık (`SafePassage`). Marina'nın arama hareketinde yerinde dönüş kamerayı
  çevirmek için: orada açınca iki marina testi bulamadan 200 s dolaştı.
- `side_path`: maliyet hesabı `_step_cost` / `_spot` olarak ayrıldı, `cost_of`, `winding`,
  `same_way` eklendi; aramanın kendisi aynı. Ders: adım uzunluğunu `STEP_M` yerine
  `math.dist` ile toplamak (1,0000000000000002) A*'ın eşit maliyetli seçimlerini değiştirdi ve
  Primer 82 → 64, Advanced 29 → 15 oldu: bu ölçümlerde ±%20 tek başına gürültü olabilir.
- Ölçüm (`passage_sim`, iki bağımsız örnek, 0–599 ve 600–1199; toplam 4800'er koşu):

  | | Primer yanlışlı | Core | Advanced | Disruptive | temas | 0,5 m'den yakın | Primer yerinde dönüş / koşu | Primer transit en çok |
  |---|---|---|---|---|---|---|---|---|
  | eski | 82 + 75 | 3 + 3 | 29 + 19 | 38 + 38 | 8 + 15 | 274 + 287 | 1,38 / 1,54 | 134 / 141 s |
  | `HOLD_M` 6 | 48 + 61 | 5 + 3 | 25 + 27 | 41 + 33 | 19 + 12 | 233 + 238 | 0,93 / 0,98 | 114 / 131 s |

  İlk örnekte `HOLD_M` 3: Primer 59, temas 14; 10: Primer 44, temas 19. Temas farkı iki
  örnekte ters yönde (8 → 19, 15 → 12): gürültü sınırında. Bakılan temaslar (Disruptive) yol
  tutulduktan saniyeler sonra, renk değişimi ve dar seviyedeki (keep 1,2 m) yerinde dönüşte;
  eski kodda da aynı türden. Core'da tek gerileme seed 1162 (136 → 207 s); seed 309'u eski kod
  360 s'de bitiremiyor, yenisi 324 s'de bitiriyor.
- Rastgele alanlarda yanlış geçiş değişmedi: EXIT aramasının kendisi (madde 2) el kitabını
  bekliyor.

**Parça 8 ölçümü (`fleet_s6`, 8 Aralık; Gazebo saati, yol tutma, marina renk birlikte):**
Barış `follow:=task1`; Marine EXIT turuna başlayınca durdurdu. `/clock` 84 Hz, adım 4 ms: RTF
0,34 (`ros2 topic hz /clock` × 0,004 artık gerçek zaman oranı ölçeri). Süreler Gazebo saniyesi.
- Azure: task1 120 s (`fleet_s5`: 428 s duvar ≈ 145 s Gazebo), yanlış geçiş 0, temas yok;
  marina 64 s, **yeşil bölmeye** yanaştı (renk eşleme Gazebo'da doğrulandı). Gerçek dur-dön: 2.
  Kayıp ~20 s: 50 s'de green_c'nin ışığı sönük fazdaydı ("unknown"), bakılacak nokta tekneyi
  red_b'nin kuzeyinden doğuya götürdü; 58 s'de green_c yeşil görülünce o yol green_c'yi sancağa
  alacaktı, plan red_b'nin çevresinde saat yönünde tam bir tur attırdı (red_b üç kez sancakta,
  48,8 / 58,1 / 66,1 s), sonra red_a'nın batısından kuzeye, green_b iskelede, EXIT.
- Marine: 141 s'de durduruldu (EXIT turu başlamıştı); 6 yanlış geçiş, hepsi green_b sancakta:
  - 60 s: green_b yeşil görüldü (Marine red_a'nın batısından kuzeye çıkmış, green_b'nin güneyinde,
    yüzü doğuda, EXIT 16 m doğuda ama haritada yok). Bakılacak nokta green_b'nin ~10 m
    **kuzeyinde** (alanın dışı): oraya green_b'yi iskelede bırakarak gitmek için plan red_a'nın
    çevresinde tur attırdı (red_a dört kez sancakta, 58–72 s), batıdan kuzeye çıktı.
  - 86–116 s: alanın 8–12 m kuzeyinde (y 844–848), bakılacak nokta her birkaç saniyede kayıyor;
    gerçek dur-dön 6 kez (88, 97, 101, 107, 109, 122 s). Doğuya/batıya giderken green_b güneyde
    sancakta: 11–12 m'den "o taraftaki en yakın" diye sayıldı (85,9 / 112,8 / 116,2 s).
  - 116 s: EXIT nihayet görüldü; kuzeyden güneye inip EXIT'in 4 m'lik halkasına batısından girdi;
    halka yolu (`Circle`, kural bakmıyor) green_b'yi 6–7 m'den sancakta geçirdi (132–137 s).
- Oynatma (`passage_replay`, açık döngü) ve bag'deki gerçek hız/rota aynı resmi veriyor.

**Yapılacaklar (`fleet_s6`'dan; Barış "devam edelim" deyince seçecek):**
1. **EXIT araması alanın ötesine taşıyor** (madde 2, üçüncü kez: s4, s5, s6): bakılacak nokta en
   uzak bilinen şamandıranın ötesinde. Aday (el kitabından bağımsız ölçülebilir olanlar): bakılacak
   nokta seçilince sabit kalsın (varınca ya da görülünce değişsin); alanın ötesine gitmeden önce
   bulunduğu yerde kamerayı çevirip baksın (yerinde tarama). Ölçüt Primer + üç seviye 2400 koşu.
2. **EXIT halkası kurala bakmıyor:** halkaya giriş tarafı ve tur, yakındaki şamandırayı yanlış
   taraftan geçirebiliyor (s6: green_b 6–7 m). Halkaya girişi kurala uyan taraftan planlamak.
   Not: `passage_sim` yanlış geçişi yalnız transit'te sayıyor, EXIT turundakini saymıyor: önce
   ölçüme eklenmeli.
3. **Renk bilinmeden keşif, sonra geri dönüş turu** (Azure red_b, Marine red_a): yanıp sönen ışık
   sönük fazdayken "unknown"; yol ona göre kuruluyor, renk gelince tur. Aday: yolun yakınındaki
   (ör. 12 m) rengi bilinmeyen şamandıranın rengini beklemek (`WAIT_M`/`WAIT_S` şimdi yalnız
   tam öndeki için).
4. **Alan dışında dur-dön-git** (Marine 6 kez): yol tutma, hedef 3 m'den fazla kayınca ya da
   yerinde dönüşteyken devreye girmiyor; bakılacak noktanın kayması asıl sebep (madde 1 ile
   birlikte çözülür).
5. Küçük: `safe_passage_report` başlığı "by the wall clock" diyor, artık Gazebo saati.

**`fleet_s6` yapılacakları denendi (9 Aralık), kod değişmedi** (yalnız raporların "wall clock"
etiketi):
- Madde 2 (EXIT halkası) düzeltme: Primer'ın EXIT'i çevresinde saat yönünün tersine 4 m'lik tur,
  batı kenarında güneye inerken green_b'yi her zaman 6–7 m'den sancakta bırakıyor (Azure'un turu
  da; rapor yalnız turlar arasını saydığı için görünmedi). Marine'in sayılan üçü turu bitirmeden
  durdurulduğu için raporun penceresine girdi. Asıl hata kuzeyden gelmesi (madde 1). Turdaki
  geçişin sayılıp sayılmadığı el kitabı sorusu: kod yazılmadı.
- Madde 1, aday: ileri puanı (`AHEAD_GAIN`) bilinen en uzak şamandıranın 2 m ötesinde sabit
  (hücre yasaklamadan). Madde 3, aday: yolun ilk 12 m'sinin 5 m yakınındaki rengi bilinmeyen
  şamandıra için de `WAIT_S` beklemek. Örnek 0–599, `HOLD_M` 6 üstüne:

  | | Primer yanlışlı | Core | Advanced | Disruptive | temas | Primer yerinde dönüş | Primer transit p90 |
  |---|---|---|---|---|---|---|---|
  | şimdiki | 48 | 5 | 25 | 41 | 19 | 0,93 | 81 s |
  | ileri puanı sınırı | 160 | 2 | 20 | 49 | 15 | 2,54 | 97 s |
  | yol yanında bekleme | 52 | 4 | 22 | 46 | 20 | 0,96 | 85 s |
  | ikisi | 153 | 8 | 32 | 46 | 18 | 2,64 | 101 s |

  İleri puanı sınırı Primer'ı bozuyor: uçta yan hücrelere gidince tekne şamandıraların arasında
  yana sürükleniyor; benzetimde alanın ötesine bakmak Primer'da daha iyi. Bekleme etkisiz. İkisi
  de geri alındı. Benzetim Marine'in Gazebo'daki kuzey dolaşmasını birebir üretmiyor (Gazebo'da
  harita 12 m, EXIT 16 m doğuda görülmedi). Sonuç 4 Aralık ve 7 Aralık'takiyle aynı: EXIT
  araması alanın nasıl kurulduğunu bilmeyi istiyor (el kitabı); o zamana kadar Task 1 böyle.

**`fleet_s7` (9 Aralık): rastgele alan, `layout:=2 level:=core seed:=2`; GPU 115 W açık.**
- Task 1: Azure 84 s, Marine 86 s; ikisinde de yanlış geçiş 0, temas yok (en yakın 1,0 / 0,7 m).
  İkisi de EXIT'in çevresinde saat yönünün tersine tur attı (Azure'unki gerçek konuma göre
  ~350°: haritasındaki EXIT 1,8 m kayık, rapor "NO" diyor).
- Marina: ikisi de bölme 2'ye (yeşil), merkez çizgisinden ±6 cm; iskeleye en yakın 6–8 cm.
- `fleet_report` alanı her zaman Primer düzeniyle okuyordu: bu koşuda orada olmayan Primer
  şamandıralarına "TOUCH" dedi (Azure green_b ve red_c, Marine green_b). `--layout/--level`
  eklendi; doğru alanla temas yok.
- GPU: `nvidia-powerd` (Dynamic Boost) açıkken `/clock` 80 Hz (önce 84), Gazebo sağ altta yine
  ~%30. Beklendiği gibi fark yok: darboğaz Gazebo sunucusunun tek işlemci çekirdeği.

**Açık kalanlar:**
- Simülasyon ZED'i uzak şamandırayı bazen çok yakın ölçüyor (`fleet_s2` hayalet kırmızı).
- D8'in sınırı: GPS, tanıdık hiçbir şey görünmezken kayarsa o arada ilk görülenler haritada
  kayık yerleşir. Görevler kameraya göre sürdüğü için şimdilik sonucu temas değil; haritanın
  kendisini düzeltmek (genç landmark'ları yaşlılara göre yeniden yerleştirmek) sonra.
- İkinci yanaşmanın kırmızı bölmeye gitmesi: yeni kuralla bu yola girilmiyor, ama yanaşma
  tekrarında (retry) da aynı olabilir mi bakılacak.
- Gerçekte YOLO diğer tekneyi görebilir; simülasyonda kameralar diğer tekneyi görmüyor.
- Task 5 Advanced (rozet paylaştırma) RoboCommand protokolü ve rozet seviyeleri çıkınca.

### Adım 12. Task 2: Emergency Response Sprint, Core (Gazebo)
- Yeşil numaralı RoboBuoy'dan başla, doğru renkteki Polyform şamandıranın etrafında tur, çıkış
  şamandırasına süratle git. "Doğru renk" nereden geliyor belli değil (el kitabı): şimdilik
  parametre.
- Hızlı sürüş ayarları (sürat puanı olası). Pinger seviyeleri hidrofon kararından sonra.

**Parça 1 yazıldı (9 Aralık): `usv_core/sprint_task.py` (`SprintTask`), Core.**
Kararlar (Barış, 9 Aralık): hedef renk parametre, varsayılan lacivert (Primer çiziminde oklar
onun çevresinden dönüyor); çıkış START'ın yanından geri (çizimde oklar aşağı iniyor).
- `find`: START = yanında rakam (`digit_*`, 1 m içinde) olan yeşil gösterge; marinanın yeşil
  göstergelerinde rakam yok. İpucu (`roboboat.sprint.hint`, koşunun başından "ileri,sol";
  parkurda `19,-45`) varsa oraya, yoksa bakılmamış yere.
- `start`: START'ın 3 m yanına, hedefin (ya da görülen Task 2 şamandıralarının) tarafına;
  sürat saati orada başlar.
- `target`: hedef renkteki Polyform (`buoy_<renk>`) haritadaysa 2,5 m'lik halkasına, değilse
  START'tan alana doğru bakılmamış yere. Sürat (`sprint_share` 1,6 × cruise PWM) yalnız hedef
  haritadayken: ararken süratle dönmek geniş oluyor.
- `circle`: `Circle`, saat yönünün tersine, 1,08 tur.
- `out`: START'ın 3 m öbür yanına (alanın dışı), süratle; rapor `emergency_sprint` (renk, süre).
- Yollar `side_path` ile, her şamandıra iki yandan geçilebilen engel; START ve hedef `wide`
  (+0,8 m pay). `Move.cruise_offset`: hareket başına ileri PWM (yoksa eskisi gibi).
- Test (`test/test_sprint_task.py`, Primer düzeni, marina sonrası konumdan): 7 test. 80 koşu
  (40 ipuçlu, 40 ipuçsuz): hepsi tamam, ortalama 107 / 104 s, sürat 63 / 67 s, en yakın 0,53 m.
  Önce sürat aramada da açıkken 12 koşu 0,5 m'den yakın geçti (sarı, siyah); START ve hedef
  `wide` olmadan çıkışta START'a ve hedefe 0,17 m.
- Bağlantı: navigator `written['task2']`, `navigator.yaml roboboat.sprint.*`, launch
  `hint_error_m` `sprint.hint`'i de kaydırır. Plan zaten `[task1, marina, task2]`.
- Açık (el kitabı): hedef rengin nereden geldiği, tur yönü, çıkışın neresi olduğu, sürenin nasıl
  puanlandığı. Sıradaki: Gazebo'da tek tekne tam plan, sonra iki tekne.

**Parça 1 ölçümü (`t2_s1`, 9 Aralık; tek tekne, tam plan task1 → marina → task2):** task1 98,5 s,
marina 62,9 s, task2 103,3 s, temas yok. Lacivertin çevresinde 393° (5 m içinde), START'ın yanından
4 m'den girdi. Kusur: çıkış noktası START'ın tam arkasındaydı (hedefin karşısı); tekne oraya
varmak için START'ın çevresinden dolaştı (83–91 s bocalama, START'a anten 1,6 m).
**Düzeltme (9 Aralık):** çıkış START'ın yanında: hedef–START çizgisinin teknenin bulunduğu
tarafında START 3 m yanda, 2 m ötesi (`_way_out`, çıkışın başında bir kez hesaplanır). Süratteyken
her engel `wide` (yol izleyici hızda köşeyi daha çok kesiyor: önce 80 koşunun 18'i çıkışta sarıya
0,5 m'den yakın). 80 koşu: hepsi tamam, ortalama 96 / 90 s, sürat 52 s (önce 63–67), en yakın
0,60 m. Test: çıkışta START'a hep 2 m'den uzak.

**`fleet_s8` (9 Aralık; iki tekne, tam plan):** Azure task1 92,5 s, marina 66,9 s, task2 74,5 s; Marine
task1 100,4 s, marinada. **Azure marinanın yeşil bölmesini START sandı.** (Düzeltme, 10 Aralık:
burada önce "marinanın bölmelerinde rakam levhası var" yazmıştım, **yanlış**: 2027 marinasında
(`usv_sim/marina.py`) levha yok, levhalar 2026 iskelesinde (`course.py dock()`), 2027 parkuru onu
kurmuyor. Marinanın yanındaki `digit_*` kayıtları kamera taklidinin %2 yanlış sınıfı: Azure
bölmede uzun durunca birikmiş, onaysız; START kuralı onaysız rakamları da sayıyordu.) Task 2'yi marinanın ağzında başlattı, lacivertin çevresinden döndü, marinaya geri
"çıktı", HOME'da bölmenin ağzında yerinde dönüp durdu (239–270 s, 1300/1700 PWM). Marine aynı
yeşil bölmeye girdi, 269,8 s'de gövde merkezleri 1,3 m (temas yok). Marine, Azure 3 m önündeyken
ileri itmeye devam etti (~1560 PWM): `_mind_peers` (CLOSE_M 4 m, 8 s sonra büyük numara geri)
burada işlememiş görünüyor; bag'de `peers` yoktu, nedeni bilinmiyor. **Kayda `peers` eklendi**
(`RECORD_TOPICS`); bir sonraki koşuda bakılacak.
**Düzeltme:** START = yanında rakam olan yeşil gösterge, **yalnız** (1,2–5 m içinde başka gösterge
yok: marinanınkiler 2 m arayla üç tane; onaysızlar da sayılır, yeşil kırmızılardan önce onaylanıyor)
ve yanaşılan yerden (`memory marina_xy`, marina yazar) 10 m'den uzak. Seçilen START sonradan yalnız
olmazsa bırakılır. START'ın yanındaki giriş noktası 8 m kala sabitlenir (alan göründükçe kayıyordu,
25 s START çevresinde). Test: marina tuzağı (üç gösterge + levha), yanaşılmış / yanaşılmamış.
160 koşu: marina + ipucu 40/40 (eski kuralla 40'ın 40'ında marina START sanılıyordu), ipuçlu /
ipuçsuz düz 40/40; marina + ipucu yok 13/40 (yönsüz arama güneye gidiyor, süre doluyor; marina hiç
START sanılmadı; yarışmada ipucu var).

**`fleet_s9` (9 Aralık; iki tekne, tam plan, START düzeltmesiyle):** Azure task1 93 s, marina 63,3 s,
task2'de bitmedi; Marine task1 122,9 s, marina 61,5 s, sonra `WAIT:task2`'de bekledi (Azure task2'de
olduğu için). Temas yok, en yakın 5,0 m.
- **Azure START'ı bulamadı:** START'ı marinaya giderken 120 s'de görmüş, haritada onaylı (yeşil
  gösterge 55 görüş + `digit_3` 67 görüş, gerçeğe 0,3 m). 200 s civarı yeniden geçerken haritada
  aynı şamandıranın **2,3 m kuzeyinde ikinci bir kopyası** oluştu (yeşil + `digit_3`, 104 görüş).
  "Yalnız olmalı" kuralı (1,2–5 m içinde başka gösterge yok) iki kopyayı birbirinin komşusu saydı,
  ikisini de reddetti; Azure 'find'de dolaşıp durdu.
- **Marine Task 2'ye hiç başlamadı:** `exclusive` (`task1, marina, task2, task4`) yüzünden.
- `peers` kayıtta: iki teknede de 0,1 s'de bir, 3 s'den uzun boşluk yok. fleet_s8'de Marine'in yol
  vermemesi telsizden değil; nedeni hâlâ bilinmiyor.

**Yapılacak düzeltmeler (Barış, 9 Aralık; "devam edelim" deyince):**
1. **START kuralı:** aynı renk ve aynı rakamlı yakın gösterge = aynı şamandıranın kopyası (komşu
   değil); marinadakiler farklı rakam (1, 2, 3) ve renkte. Asıl çözüm 4: sınıf adıyla ayırmak.
2. **Haritada kopya (2,3 m):** iki geçiş arası (80 s) GPS kayması, `copy_merge_radius_m` içinde
   birleşmedi. `world_map`'te aynı sınıfın yakın kopyalarını birleştirme bakılacak (Task 1'i de
   etkileyebilir).
3. **Görev bekleme kuralı (Barış'ın kararı):** yalnız task1 başlarken bekle (`exclusive: [task1]`).
   Öteki görevlerde diğer tekne görevdeyse yine başla; diğer teknenin konumu biliniyor, ondan
   **5 m uzak** dur (`peer_marks` halkası 5 m). Marina: diğer tekne bir bölmedeyse o bölmeye girme
   (başka uygun bölme ya da bölme boşalana kadar dışarıda bekle).
4. **Sınıflar veri setiyle aynı olsun:** Barış'ın veri setinde Task 2'nin numaralı RoboBuoy'u
   (piramit + üstte renk göstergesi) **tek etiket**; marinanın yalnız gösterge silindiri henüz veri
   setinde yok, **ayrı etiket** olacak. Simde ikisi de `indicator_<renk>` + `digit_N`. Öneri:
   RoboBuoy'u göstergesiyle `robobuoy_<renk>` (adı Barış'ın etiketine göre), marinanınki
   `indicator_<renk>`; `classes.py`, `course.py`, fake_perception, `sprint_task.py` (START =
   `robobuoy_green`, rakam / yalnızlık kuralına gerek kalmaz). Etiket adları Barış'tan.
5. **fleet_s8'de Marine'in yol vermemesi:** fleet_s8 konumlarıyla `_mind_peers` birim testte yeniden
   üretilecek (marina görevindeyken komut başka yoldan mı gidiyor?).

**Düzeltmeler yapıldı (10 Aralık; Barış'ın kararlarıyla):**
- **Sınıflar (4):** Barış'ın etiketleri: Task 2'nin numaralı RoboBuoy'u göstergesiyle tek kutu,
  `indicator_green` / `indicator_red`; yüzlerindeki rakamlar etiketlenmiyor. Marinanın yalnız
  gösterge silindiri yeni sınıf **`just_green` / `just_red`** (veri setine eklenecek), haritada ayrı
  tür `just`. Sim: marina `just_*` raporlar, numaralı RoboBuoy'lar rakam raporlamaz.
  Marina görevi `just` ve `indicator`'ı birlikte kabul eder (YOLO marinanınkini `indicator_*`
  sanabilir; aynı göstergenin iki kaydı tek bölme sayılır: `marina_model._bay_points`).
  Test: kutuların %20'si / hepsi `indicator_*` iken de yeşil bölmeye yanaşıyor.
- **START (1), Barış'ın kurgusu:** START = onaylı `indicator_green`; marinanın şeylerine (`just`,
  pencereler) **3 m**'den ya da yanaşılan yerden (`marina_xy`) 5 m'den yakın olan marinanın, onaylı
  bir Task 1 RoboBuoy'una (`beacon`) 3 m'den yakın olan Task 1'in sayılır, bakılmaz. Kalanlardan
  ipucuna en yakını alınır; sonradan böyle bir bölgede kalırsa (hedefin çevresinden dönmeden önce)
  bırakılır, sıradaki aranır. Rakam ve "yalnız" kuralları kalktı; kopyalar artık sorun değil (biri
  seçilir). 40'ar koşu, kural açık / kapalı: Task 1 RoboBuoy'u `indicator_green` okunursa 40/40 / 0/40,
  marinanın yeşili hep `indicator_green` okunursa 40/40 / 0/40, `just` okunursa 40/40 / 40/40;
  düz ipuçlu / ipuçsuz 40/40.
- **Haritada kopya (2):** değişiklik yok. Göstergeler marina yüzünden (2 m arayla) birleştirilmiyor
  (`NOT_FOLDED`); fleet_s9'daki kopya 2,3 m, birleştirme yarıçapı 2 m'yi zaten aşıyor. START seçimi
  kopyadan etkilenmiyor artık. Task 1'deki etkisi el kitabından sonra bakılacak işlerle birlikte.
- **Bekleme (3):** `exclusive: [task1]`. Öbür tekne yolda **5 m** halka (`side_path.BOAT_EXTRA_M` 3,4;
  önce 3,2 m). Marina: öbür tekne bölmelerin ortasına 6 m'den yakınsa ortaya 10 m kalınca durup
  bekler (uzaktaysa o noktaya gider; marina henüz haritada yoksa ipucu kullanılır), gidince
  yanaşır. Task 2: öbür tekne hedefin halkasına 5 m'den yakınsa halkaya 8 m kalınca bekler.
  `_mind_peers` (4 m önde, ileri itme yok) yedek olarak duruyor. Testler: marinada ve Task 2'de
  öbür tekne dururken 5 m'den yaklaşmıyor, gidince görev bitiyor.
- **Yol verme (5):** `_mind_peers` fleet_s8 konumlarıyla tek başına doğru (Marine'e 1400, geri).
  fleet_s9 `peers`: iki teknede 0,1 s'de bir, konum gerçeğe 1–2 m; Marine'in pusulası fleet_s8'de
  gerçeğe ±4°. Neden işlemediği hâlâ bilinmiyor; bir sonraki yakınlaşmada `peers` kayıtta.
- Testler (host): usv_core 580, usv_sim 100, navigator_io 19 geçti. Ayrıca `test_course` iki eski
  eksik: parkura `sprint.hint` eklenmişti (9 Aralık) ama testte ve `roboboat_2027_far`'da yoktu.

**`fleet_s10` (10 Aralık; iki tekne, tam plan):** Azure task1 142 s, marina 65,5 s, task2 bitmedi;
Marine task1 110 s, marina 70 s, task2 87 s, eve döndü. Temas yok, en yakın 8,2 m. Marine,
Azure task2'deyken beklemeden başladı (bekleme kuralı çalıştı).
- **Azure START'ı bıraktı:** START'ı marinaya giderken 156 s'de onaylamıştı (49 görüş, 0,1 m);
  task2'de doğrudan oraya gitti (240 s'de 3,3 m). Yanından geçerken kamera taklidi START'ın 0,9 m
  yanında **bir kerelik yanlış `window` kutusu** verdi; bölge kuralı onaysız kayıtları da saydığı için
  START'ı "marinanın" sayıp bıraktı, kopyası da aynı sebeple reddedildi, bulamadan dolaştı.
  **Düzeltme (commitli):** bölgeler yalnız onaylı `just` / `window` / `beacon` kayıtlarından.
- **Marine START'ı** ilk kez 349 s'de, task2'ye başladıktan sonra ipucu noktasına giderken onayladı
  (marinaya giderken uzaktan geçti); doğrudan gitmesinin sebebi parkurdaki ipucu.

**Bulunan görev yerini öbür tekneye bildirme (14 Aralık, Barış'ın önerisi):** bir görevi orada
başlatan tekne yerini öbürüne bildirir, öbürü oraya önce bakar.
- **Ne:** yalnız yer (renkler değişebilir), ipucu olarak; alan tekne kendi kamerasıyla doğrular
  (START bölge kuralları aynen). task1: girişin çevresinden dönünce ENTRY'nin yeri; marina:
  yanaşınca bölmelerin `before_m` (4 m) önü (parkur ipucunun yeri); task2: START'ın yanından
  geçince (sürat saati başlarken) START; START sonradan bırakılırsa geri çekilir.
- **Nasıl:** görev `memory['found'][görev] = xy` (`roboboat_drive.found_here`); navigator enlem-
  boylama çevirip `NavStatus.found` ('task@lat,lon'); telemetry_bridge pakette `kf`; öbür teknede
  `Peers.take` -> `Peer.found` -> navigator -> `ctx.peers[...]['found']` (kendi haritasında);
  görevler `peer_found(ctx, görev)` varsa ipucu yerine onu kullanır (logda "the other boat found
  ...").
- **Test:** paket gidip geliyor; ipucusuz ve uzaktan başlayan tekne yalnızken marinayı da START'ı da
  bulamıyor (süre doluyor), paylaşımla marina 64 s'de, task2 ~95 s'de bitiyor.
- `usv_interfaces` (NavStatus, Peer) değişti: derleme şart.

**`fleet_s11` (14 Aralık; iki tekne, tam plan, paylaşımla):** Azure task1 90 s, marina 64 s,
**task2 90,4 s, tamam**: lacivertin çevresinde 398° (5 m içinde), START'ın yanından çıktı (son
konum START'a 3,2 m), temas yok; START'a 27. saniyede 5 m. Marine task1 93 s, marina 63 s,
task2'ye 250 s'de başladı (Barış 285 s'de durdurdu). Marine Azure'un START'ını 186 s'de duydu
(paylaşılan yer gerçeğe 0,85 m; task1 ve marina yerleri de geldi); START'a 28. saniyede 5 m (Azure
27 s). Parkur ipucu zaten iyi olduğu için paylaşımın kazancı burada görünmüyor (beklenen); ipuçsuz
bir koşuda ölçülebilir. En yakın geçişler (anten): START 1,5 m, kırmızı Polyform 2,2 m; temas yok.

**`no_hints:=marine` (14 Aralık):** launch'ta listelenen teknelere parkur dosyasının ipuçları
(`entry_hint`, `marina.hint`, `sprint.hint`, `roboboat.hint.*`) boş verilir; görevleri kendisi ya da
öbür teknenin paylaştığı yerden bulur. Paylaşımı ölçmek için: Azure ipuçlu (önden gider, yerleri
bulup paylaşır), Marine ipuçsuz. Sıradaki koşu `fleet_s12`: layout 3, core, seed 3, GCS açık.

**`fleet_s12` (14 Aralık; layout 3, core, seed 3, Marine ipuçsuz, GCS açık):** Azure task1 95 s,
marina 58 s, task2 92 s, eve; Marine task1 82 s, marina 72 s, task2'ye 253 s'de başladı (Barış
durdurdu). **Paylaşım çalıştı:** Marine yerleri görevlerinden önce duydu: task1 ENTRY 39 s'de
(gerçeğe 1,2 m), marina 147 s'de, START 185 s'de (gerçeğe 0,5 m). Kendi ipucu olmadan: marinanın
önüne başladıktan 45 s sonra (ipuçlu Azure 36 s), START'a 28 s sonra 5 m (Azure 29 s); task1'i
Azure'dan kısa sürede bitirdi. Kusurlar:
- Azure task1'de (23,5 s) `task1_06_red`'e 4,2 s temas ve bir yeşili yanlış yandan geçiş (Barış
  gördü). Task 1 düzen 3'te; el kitabıyla birlikte bakılacak Task 1 işlerine eklendi.
- 194 s'de iki tekne (Azure task2'de laciverte giderken, Marine marinaya giderken) gövde merkezleri
  4,6 m: ikisi de hareket halinde, yolun 5 m halkası öbürünün telsizle bildirdiği (0,1 s eski,
  GPS'i 1–2 m) yerine göre; `_mind_peers` (4 m) devreye girmedi. Temas yok; küçük.

**Nesne tespiti nasıl çalışıyor (9 Aralık, Barış'a anlatıldı):** teknede YOLO modeli (Barış'ın veri
setiyle eğitilmiş) kutu + sınıf adı verir, ZED derinliği ve GPS/pusula ile konum olur
(`usv_core.detection`), `mapper` bunları haritada birleştirir (`world_map`: görüş sayısı, onay),
görevler haritadaki sınıf adlarına bakar. Simde veri seti / YOLO yok: `fake_perception` parkur
dosyasındaki nesnelerin gerçek yerinden kamera görüş alanını, kaçırmayı, kutu titremesini, ara sıra
yanlış sınıfı ve derinlik hatasını modelleyip **aynı sınıf adlarıyla** kutu üretir; sonrası teknenin
kendi kodu. Bu yüzden sim sınıf listesi (`usv_core/classes.py ROBOBOAT`) veri setinin etiketleriyle
aynı olmalı.

### Adım 11c. Task 5 iki teknede: rally, rozetler, kesişme, kademeli başlangıç (Gazebo)

Numara Task 5'e ait (11, 11b'nin devamı); zamanca Adım 12'den (Task 2) sonra yapıldı, 14–21
Aralık. Parça 1 rally'yi iki teknede GCS'den, Parça 2 rozetler; sonra koşu koşu bulgular ve
düzeltmeler.

**Adım 11c, Parça 1 (14 Aralık, Barış: Task 5'e devam, önce Core iki teknede GCS'den):** son
değişikliklerden (yalnız task1 sırayla, 5 m, marina / Task 2 beklemesi, yer paylaşımı) sonra
rally'yi iki teknede uçtan uca, GCS arayüzünden denemek. GCS'ye eklendi: haritada sağ tık
**"Judges' rally here (the GCS picks the boat)"** (tekneyi `allocation` seçer) ve **"Judges' rally
here, both boats"** (aynı nokta iki tekneye: yol verme kuralı); seçilen nokta haritada kırmızı
halka. Bakılacaklar: doğru tekne seçiliyor mu, görev bırakılıp noktaya gidiliyor mu, `arrived`
raporu, kaldığı görevden devam, öbür tekneyle mesafe. Parça 2 (rozet iskeleti, Advanced /
Disruptive) sonra.

**`rally_s2` (14 Aralık):** Azure task1 100 s, marina 96,6 s (bitmedi), Marine task1 91 s, marinada
durduruldu; rally denenemedi. **Azure marinadan kıyıya gitti:** bölme 2'ye girerken (152 s) çizgiden
2,04 m kaydı, geri çıktı (retry); yeniden yaklaşırken kamera bölmeyi görmedi ve yaklaşma hedefi
tekneyle birlikte kaydı (her an teknenin ~5 m güneydoğusu), Azure onu 30 m kıyıya kadar kovaladı;
Barış'ın rally'si gelince durdu. Sebep `marina_task`: ölçülen bölme (`self.back`) teknenin o anki
konumuna göre fark olarak saklanıp her adım teknenin yeni konumuna ekleniyordu; kamera gördükçe
tazelendiği için yanaşırken görünmüyordu. **Düzeltme:** haritada sabit nokta olarak saklanıyor.
Kayıt görev koduna yeniden oynatıldı (açık döngü): hedef sabit kaldı, yaklaşma → hizalanma →
yanaşma. Test: ölçümden sonra tekne kayınca hedef yerinde (düzeltmeden önce kalıyordu). Haritada
ayrıca marina göstergelerinin bir kopyası (1,7 m, dört onaylı) ve iki komşunun renk değiştirmesi
vardı (bölme haritada 2,5 m kayık; görev kameradaki yeşile göre düzeltti); ayrıca bakılacak.
GCS: rally menüsü "Judges' rally here..." altında: GCS seçsin / USV 1 / USV 2 / ikisi; sağ tıkta
"For USV 2..." (USV 1'inki gibi; ne için kullanılacağını Barış sonra söyleyecek), USV 2'nin hiç
tanımlanmamış nokta etiketleri (`MISSION_TAGS_2`) eklendi.

**`rally_s3` (14 Aralık), iki tekne, tam plan + 5 rally (GCS haritasından):**
- **Rally (Task 5 Core) çalıştı.** Azure: 220 s (USV 1 seçildi; Task 2'deyken), 358 s ve 404 s
  (iki tekneye; Azure HOME'dayken). Marine: 358 s ve 404 s (Task 2'deyken). Varış 11–15 s
  (10–14 m'den), Azure'un ilki 24 s (27 m). Hepsi 16 s bekledi, noktaya en çok 2,0 m. Sonra kenara
  konan göreve döndü (task2 ya da HOME). İki tekneye aynı nokta: biri noktada, öbürü 5,4–6,3 m
  ötede bekledi (yol verme çalıştı). En yakın 4,7 m (434 s, ikisi aynı anda ayrılırken; 5 m
  hedefin biraz altında, 4 m sınırının üstünde). `arrived` raporu bag'de yok, GCS'de görülmeli.
- **Task 1:** Azure 99 s, yanlış 0, en yakın 0,81 m. **Marine 133 s, bir yanlış:** green_b'yi
  sancağına alıp kuzeyinden geçti, sonra döndü ve doğru geçti. Sebep (kayıt yeniden oynatıldı):
  Marine EXIT'i henüz görmemişti; geçiş, "bakılmamış suya bak" noktasını green_b'nin ötesine
  (kuzeyine) koydu ve yol red_a'nın batısından dolaşıp green_b'nin yanlış tarafından gitti
  (green_b'nin rengi 175 s'de biliniyordu; yol tek şamandıranın tarafına bakmıyor, kapı çiftine
  bakıyor). Azure EXIT'i 74 s'de görmüştü. fleet_s12'deki Azure'un yeşilin solundan geçmesi de
  aynı sebep olabilir (bakılacak).
- **Marina:** ikisi de bölme 2, tek denemede; sapma ±0,07 m; Azure güverteye 0,23 m, Marine
  0,55 m; temas yok. (rally_s2 düzeltmesinden sonra.)
- **Task 2:** Azure ilk denemede hedefin etrafında 322° dönmüştü, rally kesti; dönünce Task 2
  baştan (START'tan) başladı (karar: kenara konan görev baştan), 397° (1,1 tur) dönüp çıktı, HOME
  349 s. Marine START'ın 4 m yanında Azure hedefteyken bekledi (bekleme kuralı çalıştı), sonra iki
  rally kesti, bitmedi (koşu durduruldu). **Haritada Task 2 ~3 m kayık** (Azure: START ve mavi
  hedef ~3 m kuzeyde; tekne konumu o anda gerçeğe 1,2 m): tur doğru çizildi ama gerçek mavi
  şamandıraya gövde merkezinden 0,8 m kadar yaklaştı (temas yok). D8 sınırı (GPS kayarken
  haritaya giren yer kayık kalır).

**Düzeltmeler (14 Aralık, Barış: "1 ve 2'yi yapıp deneyelim"):**
- **Task 1, EXIT uzakta görülünce:** yeniden oynatınca planlanan yollarda yanlış geçiş yoktu;
  asıl sebep Marine'in EXIT'i 151 s'de 17,5 m'den, 175 s'de yine ~17 m'den görmesi (65 kutu),
  ama haritanın yalnız 12 m içini alması: EXIT 189 s'ye kadar haritada yoktu ve tekne arama
  noktasına (green_b'nin ötesi) gitti, dönerken green_b'yi yanlış yanda abeam geçti. Şimdi:
  12 m'den (FAR_M 11) uzakta ENTRY olmayan bir mavi ışık 3 karede görülünce EXIT orada aranır
  (yol kuralla planlanır; yaklaşınca harita alır). Yoksa öbür teknenin EXIT'i: EXIT turuna
  başlayan tekne yerini `found['task1_exit']` ile paylaşır. Varıp EXIT yoksa o nokta bırakılır.
  Kayıt yeniden oynatıldı: Marine 151,2 s'de EXIT'e yöneldi. Testler: uzak kameralı dünya
  (Primer + iki rastgele alan), ENTRY / yakın kutu / varınca bırakma / öbür teknenin EXIT'i.
- **Task 2, harita kayıkken:** kamera START'ın ve hedefin kutularını haritadaki yerlerinin
  CAMERA_M (6 m) içinde gördükçe alanın kayması (`shift`) ölçülür; START, hedef, tur ve
  alanın şamandıraları ona göre. Test: harita (-1, +3) m kayık; eski kod maviye çarpıyordu
  (-0,18 m), yenisi gerçek hedefin etrafında, temas yok. Sırada `rally_s4`.

**`rally_s4` (14 Aralık), iki tekne, tam plan, sonunda bir rally:** iki tekne de bütün planı
bitirdi, temas yok.
- **Task 1:** Marine 86 s, yanlış 0, transit 36 s (rally_s3'te 78 s); Azure'un EXIT'ini 100 s'de
  duymuştu (`task1_exit`). Azure 118,5 s, yanlış 0, ama **yeni bir hata:** ENTRY'yi bulurken
  uzaktan gördüğü mavi ışığı (ENTRY'nin kendisi) uzak EXIT sandı; turdan sonra hedef ENTRY'nin
  üstü oldu, 28 s yol bulamadı, sonra DriveTo ile ENTRY'ye doğru (en yakın 1,67 m). Düzeltildi:
  uzak ışık yalnız transit'te toplanır, ENTRY'ye ENTRY_M yakın olan hiç alınmaz. Kayıt yeniden
  oynatıldı (hedef normal arama noktası); test (ENTRY 19 m'den görülerek başlanır; eski kod
  `no_way`).
- **Marina:** ikisi de bölme 2, tek denemede; sapma ±0,10 m; güverteye 0,10 / 0,11 m.
- **Task 2:** ikisi de bitirdi: gerçek mavinin etrafında 380° / 373°; sprint 57,5 s / 60,1 s;
  Marine START'ta Azure'u beklemedi (Azure 266 s'de çıkmıştı). Kamera kayması 1,2 / 1,7 m
  ölçüldü (bu koşuda harita az kayıktı; 3 m'lik durum testte).
- **Rally:** sonda iki tekneye; Azure 20 m'den 18 s'de, Marine 15 m'den 10 s'de vardı; en yakın
  5,4 m; koşu beklerken bitti.

**`rally_s5` (15 Aralık), iki tekne, tam plan, `seed:=7` (yalnız sensör gürültüsü; yerleşim
aynı):** iki tekne de bütün planı bitirdi, temas yok, en yakın 8,6 m.
- **Task 1:** Azure 84,5 s, Marine 86,9 s, yanlış 0, en yakın 0,83 m. ENTRY'yi EXIT sanma
  düzeltmesi tuttu: Azure turdan sonra takılmadı (transit 34 → 65 s). Yeniden oynatma: Azure
  EXIT'i 51,8 s'de uzaktan gördü; Marine ENTRY'yi Azure'un bildirdiği yerde aradı, transit'e
  Azure'un EXIT'iyle başladı, 141 s'de uzaktan kendisi de gördü.
- **Marina:** ikisi de bölme 2, tek denemede; sapma ±0,08 m; temas yok.
- **Task 2:** Azure sprint 58,6 s, Marine 88,5 s'lik görev; Marine START'ı Azure'un bildirdiği
  yerde aradı. **Kamera kayması:** Azure 1,2 m, Marine 2,9 m (rally_s3'teki 3 m'ye yakın).
  Tur aşamasında gerçek mavinin etrafında 417° / 411°; Marine'in turu kayma o sırada
  oturduğu için yumurta biçimli (gerçek maviye 1,4–4,4 m, anten). Düzeltme sahada çalıştı.
- Rally bu koşuda atılmadı. Sırada Parça 2 (rozet iskeleti).

**Adım 11c, Parça 2: rozet iskeleti (15 Aralık).** Kararlar (Barış): rozetin görevleri **önce**,
planın geri kalanı sonra; iki mod GCS'den seçilir: **speed** (öncelikli; her görev bir tekneye,
ikisi aynı anda) ve **thorough** (her görev iki tekneye; "iki tekne birlikte" her teknenin
yapması demekse diye). Disruptive'in yorumu bana bırakıldı: istek tekneler başka görevlerdeyken
gelir, aynı mekanizma.
- `allocation.py`: `BADGES` (üç rozet; her biri task1 + marina; Task 5 isteğe cevabın kendisi,
  paylaştırılmaz; seviyeler boş, yayımlanınca), `share_badge(badge, boats, mode)`. Speed: o
  görevi şu an yapan tekne onu tutar, kalanlar `allocate` ile. `WAIT_PEER` boşta sayılır.
- `mission.py`: hakemin (`robocommand`) isteği bekleyen tekneyi başlatır (Advanced: Marine Azure'un
  Task 1'ini beklemeden marinaya); şu an yapılan görev istenirse "yapılıyor" sayılır, ikinci kez
  yapılmaz; istenen görev plandan da çıkar (iki kez yapılmaz).
- GCS: "Judges' task (test)" listesinde üç rozet; "Badge mode" (speed / thorough). Görevler acil
  değil (`urgent 0`, `src robocommand`).
- Testler: allocation (Advanced, Disruptive, thorough, reddedilenler), mission (önce rozet, plandan
  çıkma, yapılanın sayılması, bekleyenin başlaması). Sırada Gazebo: `badge_s1` (Advanced),
  `badge_s2` (Disruptive).
- Açık (el kitabı): iki tekne farklı görevleri yapınca rozet sayılıyor mu; rozet için daha önce
  aynı koşuda yapılmış görev sayılıyor mu (şimdilik yeniden yapılıyor).

**`badge_s1` (15 Aralık), Advanced, speed, `badge:assessment` koşu başında:** paylaştırma doğru:
Task 1 Azure'da kaldı, Marine beklemeyi bırakıp 21,9 s'de marinaya gitti (bölme, 77 s), sonra
Task 1 ve Task 2. Azure Task 1'den sonra kendi planındaki marinayı da yaptı ("rozet önce, plan
sonra": benim "Azure marinayı atlar" beklentim yanlıştı). Üç sorun, üçü de düzeltildi:
- **Marine Task 2'nin START'ına dokundu (56 s, 1,1 s):** marina görevi `indicator` landmark'larını
  (marina göstergesi yanlış okunursa diye) marinanın işareti sayıp yoldan çıkarıyordu; START da
  bir `indicator_green`. Şimdi `indicator` yalnız marinanın `just` / pencerelerinin 3 m
  yakınındaysa marinanın (`OWN_M`); başka yerde engel. Test (eski kod kalıyor).
- **Marine Task 1'e marinadan başlayınca 29 s kıpırdamadı:** ENTRY 80 m uzakta, tek arama
  bitmedi (`no_way`), sonra DriveTo. Task 1 de uzak hedefleri 20 m'lik ayaklarla planlıyor
  (`LEG_M`, Task 2 ve marina gibi). Yeniden oynatma: yol 3–4 s'de bulundu.
- **İki tekne 2,1 m (142 s):** o DriveTo, marinanın boşalmasını bekleyen Azure'un yanından geçti
  (DriveTo öbür tekneden ~2 m duruyordu). DriveTo önce 5 m (`PEER_WIDE_M`, yolların 5 m'si),
  yer yoksa eskisi gibi.
Task 5 Advanced mı: mekanizma bizim yorumumuzla Advanced (koşu başında rozet isteği, iki tekne
bölüşerek); ama istek RoboCommand'dan değil GCS test düğmesinden geldi (protokol yok), rozet
seviyeleri ve bölüşmenin sayılıp sayılmadığı belli değil.

**`badge_s2` (15 Aralık), Advanced tekrar:** üç düzeltme tuttu: Marine 6,9 s'de marinaya, START'a
dokunmadan; Task 1'e marinadan hemen yola çıktı (ENTRY'ye 84 s); en yakın 7,6 m; temas yok.
Azure: Task 1 (yanlış 0), marina (bölme 2), Task 2, HOME. Marine Azure'un Task 1'ini 19 s bekledi
(Task 1 sırayla). Koşu Marine Task 2'deyken durduruldu.
- **Task 1'de farklı yollar:** Azure güneyden başladı, EXIT'i bilmiyordu, alanın batısından
  aradı, 69,9 s'de uzaktan gördü (yeşil_a, kırmızı_b, kırmızı_a, yeşil_b). Marine marinadan
  (kuzeydoğudan) gelirken EXIT'i görüp haritaya almıştı (35 görüş); ENTRY turundan sonra
  doğrudan EXIT'e en kısa kurala uygun yoldan gitti (kırmızı_c, yeşil_c). Sorun değil.
- **Marine'in EXIT turu gerçekte tam değil:** tekne kendi hesabıyla 392° döndü, ama gerçek
  EXIT'in etrafında 343°; turun merkezi gerçek EXIT'ten 2,2 m kayık, gerçek EXIT'e 2,8–7,4 m.
  Rapor bu yüzden turu "NO" saydı ve tur sırasında green_b / green_c'nin abeam geçişlerini
  yanlış saydı (transit değil, turun içinde). Haritada EXIT'in iki kopyası vardı (biri 2,8 m
  doğuda); GPS o sırada gerçeğe 0,7–1,8 m. Barış'a soruldu: EXIT turunu biraz uzatmak (ucuz)
  ya da turun merkezini kameraya göre tutmayı incelemek. **Karar (Barış, 15 Aralık): şimdilik
  sorun değil, düzeltilmeyecek.**
- **GCS ekrana sığmıyordu:** ekran 2560×1600, ölçek %200 (Xft.dpi 192): Qt'ye göre 2048 px
  genişlik; GCS'nin en az genişliği 2101 px'ti (rozet adları açılır listeyi 310 px yaptı).
  Liste kısa adlarla ve 16 karakterle sınırlandı (başlık ipucunda), sistem günlüğü en az 240 px:
  1889 px.

**`badge_s3` (15 Aralık), Disruptive, speed, rozet ~182–229 s arası (Azure Task 2'de, Marine
marinada):** paylaştırma kurala uygun: marina onu yapan Marine'de kaldı, Task 1 Azure'a gitti
(işi az olan). Azure Task 2'den sonra Task 1'i yeniden yaptı (40,5 s), sonra HOME; Marine marina →
Task 2 → HOME. Temas yok. Bulgular (Barış: şimdilik düzeltme yok, sonra):
- **En ciddi: 221,7 s'de iki tekne 1,4 m (gövde merkezleri).** Azure Task 2'nin çıkışında sprint
  hızıyla doğu-güneydoğuya, Marine marinaya kuzey-kuzeydoğuya; yolları (-212,5, 859,5)'te kesişti.
  İki tekne birbirini 12 Hz'de duyuyordu (bağlantı sorunu değil). Sebep: yollar öbür tekneyi o anki
  yerinde duran bir engel sayıyor (5 m), hareketini öngörmüyor; kesişen yollarda kimin yol
  vereceği kuralı yok; sprint hızında 4 m'lik son çare (`_mind_peers`) geç kalıyor. Düşünülecek:
  öbür teknenin birkaç saniye sonraki yeri (yön + hız), kesişmede yol verme (COLREG: öbürünü
  sancağında gören verir), öbür tekne ~10 m içindeyken sprint yok.
- **Rozet için yeniden yapılan Task 1 eksik:** hafızada `entry_circled` olduğu için Azure ENTRY
  turunu atlayıp doğrudan transit + EXIT yaptı (kenara konan görev kuralı). Rozet için Task 1
  baştan (ENTRY dahil) yapılmalı mı: el kitabı.
- `fleet_report`'un "the message" satırı Task 1 iki kez yapılınca sonuncusunu alıyor (rapor kusuru).

**Kesişme düzeltmesi (16 Aralık, Barış: "devam edelim"):** üç katman:
- **Öngörü:** navigator öbür teknenin hızını art arda konumlarından hesaplıyor (`hear_peer`:
  0,5 s aralıklı, yumuşatılmış; 3 s duyulmazsa sıfırdan). Yollar ve DriveTo öbür tekneyi şimdiki
  yerinde ve hareket ediyorsa (≥0,3 m/s) 1,5 s ile 3 s sonraki yerlerinde de 5 m'lik engel sayıyor
  (`peer_points`).
- **Yol verme (COLREG 15):** iki tekne 6 s içinde 4 m'den yakına gelecekse (15 m içinde), öbürünü
  sancağında (pruvadan 0–112,5°) gören tekne ileri itişi keser; öbürü devam eder (`_give_way`,
  olay `give_way`).
- **Sprint:** öbür tekne 10 m içindeyken Task 2'de sprint yok (`PEER_SLOW_M`).
badge_s3 kaydıyla yeniden hesaplandı: Azure (Marine sancağında) 213 s'de, aralarında 15 m varken
yol vermeye başlayacaktı; Marine devam edecekti. Testler: yol verme (sancak / iskele / önden
geçen / uzaklaşan / uzak), hız tahmini, ileri engeller.

**badge_s4 (16 Aralık, Disruptive tekrar):** temas yok, en yakın 7,1 m (kesişme yaşanmadı).
- Marine Task 1'den sonra marinanın başında 15 s durdu: marinaya ilk 20 m'lik ara noktası Task 2'nin
  START'ında bekleyen Azure'un 5 m'lik alanına düştü, yol bulunamadı; Azure ayrılınca yola çıktı.
  Düzeltme: ara noktanın ucu öbür teknenin alanının 0,5 m dışına kaydırılır (`leg_clear`). Kayıtla
  yeniden oynatıldı: yol 183,1 s'de hemen bulunuyor.
- Azure rozet için Task 1'i yine yalnız EXIT turuyla yaptı (hafızada ENTRY turu atıldı). Karar
  (Barış): hakemin istediği, bu koşuda zaten yapılmış görev **sıfırdan** yapılır (`task_from_scratch`;
  Task 1 `forget`: ENTRY'nin yeri yalnız ilk bakılacak yer olarak kalır). Kenara konup geri dönülen
  görevde "yapılanı atla" aynen kalıyor.
- Disruptive'de anında geçiş (Barış: "görevin isteri neyse o"; Task 5: beklenmedik isteğe
  **anında** cevap): GCS rozet görevlerini acil gönderir (`urgent 1`, `p: {badge}`). Tekne o anki
  görevi kenara koyar, rozetin görevlerini gönderildiği sırayla yapar, sonra kenara konanı
  (baştan, hafızayla) ve planın kalanını. Rozetteki bir görevi zaten yapıyorsa o devam eder,
  sayılır (`merged_badge`); rozetin sonraki görevi onun arkasına girer (`_badge_on`,
  `_queue_urgent`). Rally (Core) eskisi gibi.

**badge_s5 (16 Aralık, Disruptive, anında geçiş):** rozet istenildiği gibi çalıştı: Azure Task 2'yi
222,4 s'de hemen bıraktı, Task 1'i ENTRY turu, geçiş ve EXIT turuyla sıfırdan yaptı (117 s), Task 2'ye
dönüp bitirdi, eve döndü; Marine marinayı bölmeden bitirdi (sayıldı), Task 2, ev. Marine Task 1'den
marinaya beklemeden geçti (`leg_clear` çalıştı). Sorunlar:
- **Başlangıçta yol verme (hata):** öbür teknenin ilk konumu boş (0, 0) geldi, hızı milyonlarca m/s
  hesaplandı ve yavaş söndü (11 s'de hâlâ 15 m/s). Azure, yanında 3,3 m'de duran Marine'e 0,7–14 s
  "yol verdi", yerinde döndü (~12 s kayıp); ileri engel noktaları da onlarca metre öteye düştü.
- **Evde yol verme (hata):** Azure eve gelirken evde duran Marine (hız gürültüsü 0,1–0,3 m/s, pruvanın
  8–60° sağı) için 440–459 s'de defalarca dur-kalk; en yakın 4,2 m. Duran tekne yol verme kuralına
  girmemeli (kesişme hareket halindeki iki tekne için).
- **Task 2'de temas (Azure, 400,4 s, 0,9 s, sarı):** dönüşte sprint hızında; sarı Azure'un haritasında
  gerçek yerinden 1,2 m kayık, yol haritadakinden ~1,6–1,8 m geçti, gerçeğine 0,5 m. Kayma ölçümü
  (`shift`) kenara konup yeniden başlayan Task 2'de uygulanmış mı, bakılacak.

**badge_s5 düzeltmeleri (16 Aralık, Barış: "devam edelim"):**
- Öbür teknenin konumu: (0, 0) / NaN konum alınmıyor (son bilinen kalır; hiç yoksa `xy` None),
  5 m/s'den hızlı sıçrama hız sayılmıyor (`_real_fix`, `PEER_MAX_MPS`).
- Yol verme yalnız öbür tekne ≥0,7 m/s ile gidiyorsa (`GIVE_WAY_MOVING_MPS`; duranın gürültüsü
  0,5 m/s'ye kadar). Kayıtla: badge_s5'te başta ve evde yol verme kalmadı; badge_s3'teki gerçek
  kesişme yine 213 s'de yakalanıyor.
- Task 2 teması: `shift` uygulanmıştı (sarı haritada 1,2 m kayık kaldı). Kamera sarıyı gerçek yerinde
  gördü (görülen nesne işaretleri), ama yeni yolun araması bitmedi (397,2 s'de başladı; seviye 0 ve 1
  tükendi, seviye 2'de 80 bin genişlemede, ~200 döngü). Tekne sprintte eski yolla gidip köşeyi sarıya
  doğru 1,4 m kesti. Düzeltme: yeni yol 1 s'den uzun aranıyorsa sprint yok (`SEARCH_SLOW_S`,
  `SideDrive.searching_s`). Kayıtla: yalnız bu dönüşte (359–364, 398–405 s) devreye giriyor; diğer
  altı Task 2 koşusunda hiç.

**badge_s6 (16 Aralık):** temas yok; başta yol verme yok (Azure 10,4 s'de ayrıldı, önce 21,7 s); rozet
badge_s5'teki gibi doğru. Azure'un yeniden başlayan Task 2'sinde uzun arama kuralı yine aynı yerlerde
devreye girdi (357–369, 394–400 s), bu sefer sarıya temas yok. Marine eve dönerken Task 2'ye sprintle
giden Azure'a (sancağında, 1,45 m/s) 342 s'de yol verdi: kural doğru yerde.
- **Evde 1,9 m (hull merkezleri):** Azure eve dönerken evinde duran Marine'in yanından geçti. Evler
  6 m aralıklı, Azure'un evi Marine'e 5,2 m. Sebep yol planlayıcısında: her çemberin etrafına 8
  düğüm konuyor, büyük (5 m) çemberde ardışık düğümler arası çizgi çemberin 0,4 m içinden geçiyor;
  5 m'lik dolaşma hiç bulunamıyor, DriveTo 2,6 m'ye düşüyordu (yol ~2,7 m). Düzeltme
  (`roboboat_avoid`): düğümler çizgi de dışarıda kalacak kadar dışarıda (`CHORD_EXTRA_M`; ~3 m'den
  küçük engellerde değişiklik yok). Kayıtla: planlanan yolun Marine'e ortancası 3,0 → 5,0 m.

**badge_s7 (16 Aralık; Barış: bugün kod değişikliği yok, yalnız inceleme):** temas yok; başta ve
evde yol verme yok; eve dönüşte en yakın 4,7 m (önce 1,9; büyük çember düzeltmesi çalıştı: Azure
Marine'in batısından 5 m'yi koruyarak geçti). Rozet doğru (198,7 s'de geldi; Azure Task 2'yi bıraktı,
Task 1'i sıfırdan 122,7 s, Task 2'ye döndü). Bulgu (sonra düzeltilecek):
- **Azure yeniden başlayan Task 2'nin başında 16 s durdu (324–340 s).** Yol araması 6,7 s sürdü
  (80 bin genişleme, ~200 döngü): tekne, az önce turunu attığı EXIT ışığının 1,3 m yanında
  başlıyordu; 1,6 m'lik seviye 0 ve 1'de başlangıç engelin içinde, ikisi de tükenene kadar arandı,
  seviye 2 (1,2 m) buldu. Ayrıca hedef (START'ın yanı) Marine'in 5 m'lik alanındaydı (Marine Task 2
  dönüşünde START'taydı); Marine 340 s'de uzaklaşınca Azure yola çıktı. badge_s5/s6'daki uzun
  aramalar da büyük olasılıkla aynı aileden. Öneri: başlangıç bir seviyenin engelinin içindeyse o
  seviye beklenmeden geçilsin, ya da engelden uzaklaşan adımlara izin verilsin.

**Uzun aramaların düzeltmesi (17 Aralık, Barış: "devam edelim"):** sebep başlangıç değil (engelden
uzaklaşan adımlara zaten izin var), **hedef**: badge_s5–s7'deki altı uzun aramanın altısında hedef
bir engelin alanına 1 m'den (`GOAL_M`, varış) derin gömülüydü, o seviyede varılamıyordu ve 40 bin
genişlemeye kadar arandı (hedefin haritadaki ikinci kopyası, START'ın kopyaları, öbür teknenin 5 m'i).
`side_path.Search`: hedef bir alana 0,5 m'den derinse alanın kenarına çekilir (`_reachable`,
`GOAL_DEEP_M`); hedefin 1 m çevresinde hiç boş yer yoksa o seviye hemen bırakılır (`_room_at`,
`unreachable`). Kayıtla: badge_s5/s6/s7'nin yeniden başlayan Task 2'lerinde 5 döngüden uzun arama
kalmadı, sprint hiç kesilmiyor (önce 116–474 döngü). Testler: derin hedef seviye 0'da ~4 bin
genişlemede (önce seviye 2, 57 923), yer olmayan hedef hemen bırakılıyor.

**badge_s8 (17 Aralık):** temas yok. Uzun arama düzeltmesi çalıştı: üç Task 2'de de (Azure ilk,
Azure yeniden, Marine) uzun arama ve sprint kesintisi yok; Azure'un yeniden başlayan Task 2'si 60,5 s
(s7: 91,5, s5: 75). Task 1 ve marina süreleri öncekiler gibi (Azure 94,5 / 57,2; Marine 85,4 / 57,5;
rozet Task 1'i 126,9 s). Başta ve evde yanlış yol verme yok. Gözlemler (düzeltme yok, konuşulacak):
- **Evde 3,3 m (hull merkezleri):** Azure'un planı Marine'den 5 m'yi korudu (anten-anten, GPS
  çerçevesinde 4,7–5,2 m); gerçek 3,3 m: iki teknenin GPS hatası (~1 m) ve antenle gövde merkezi
  farkı. Marine evinin 2,8 m kuzeyinde, Azure'un geliş yoluna yakın durdu (tutma bandı 2 m / 4 m).
- **Rozet Task 2'nin son bacağında geldi (235 s, `out` 219 s'de başlamıştı):** anında geçiş
  kuralıyla Task 2 bitmesine ~15 s kala bırakıldı ve sonra baştan yapıldı (60,5 s). Seçenek: son
  bacaktaki görev bitirilsin (el kitabının "anında" yorumuna bağlı).
- Marine başta (29,7–32 s) beklerken (WAIT_PEER, hız 0) Azure'a "yol verdi": zararsız (zaten ileri
  itiş yok), yalnız log gürültüsü.

**thorough_s1 (17 Aralık, ilk thorough denemesi, Disruptive sahne):** temas yok; ama rozet eksik:
- **Azure'un rozet marinası yapılmadı:** Task 1'den (sıfırdan, 149,7 s) sonra marina başladı ve aynı
  adımda bitti: hafızadaki `marina_docked` ("yanaştıktan sonra kenara konan marina bir daha
  yapılmaz", fleet_s1 kuralı). Sıfırdan yapma (`forget`) yalnız Task 1'de yazılmıştı.
- **Marine'in marinası 4,8 s sonra bölündü:** GCS rozetin görevlerini rozetteki sırayla gönderiyor
  (Task 1, marina); Marine'e önce Task 1 gitti ve marinayı kenara koydurdu; marina sonra gelince
  "yapılıyor" sayılamadı. Speed'de sorun yoktu (her tekneye çoğunlukla bir görev).
- **Marine 151 s Task 1'i bekledi (`WAIT:task1`) ve bunu EXIT'in 6 m yanında yaptı:** kenara konan
  marinaya henüz çıkmıştı; beklerken olduğu yerde duruyor. Azure'un EXIT turu ona 3,0 m'ye kadar
  yaklaştı (322 s); Azure'un uzun Task 1'i büyük olasılıkla bundan (kesinleştirilmedi).
- Toplam: Marine 581 s'de evde (speed'de ~320–340 s).
Öneriler: marinaya da `forget` (hakem isteyince sıfırdan; yeri ipucu kalır); GCS her tekneye önce o an
yaptığı görevi göndersin; ayrıcalıklı görev beklenirken o görevin bilinen yerlerinden (ENTRY/EXIT)
uzakta beklensin.

**Kademeli başlangıç ve thorough düzeltmeleri (17 Aralık, Barış):** "Task 1 bekleme olayı Task 1
bitene kadar olmasın, en baştaki bekleme dahil; Azure başladıktan 1 dakika sonra Marine de
başlasın; ayarlanabilir; tüm görevler için; ikisi de yapabiliyorsa yapsın, kaçınma zaten var."
- `roboboat.stagger_s` (navigator.yaml 60 s; 0 = eskisi gibi bitene kadar): `exclusive` görevlerde
  (artık task1, marina, task2) öbür tekne göreve başlayalı `stagger_s` olunca başlanır; aynı anda
  gelinirse küçük numara önce (claim aynı). `start_after` da öyle: Marine, Azure Task 1'e başlayalı
  60 s olunca çıkar (`MissionManager.heard`). Navigator öbür teknenin göreve ne zamandır başladığını
  tutar (`task_since`, ctx.peers `task_s`).
- Marina `forget`: hakem isteyince sıfırdan (`marina_docked` silinir, yanaştığı yer ilk bakılacak
  yer).
- `share_badge`: her tekneye önce o an yaptığı rozet görevi (`_on_it_first`), o görev bölünmez ve
  sayılır.
- Bekleme yeri düzeltmesi yazılmadı: bekleme artık en çok 60 s.

**thorough_s2 (17 Aralık):** rozet gelmedi (görev sıraları planla aynı), yani kademeli başlangıcın
ilk koşusu. Temas yok, en yakın 5,5 m (evde). Marine 62,1 s'de çıktı (Azure Task 1'e 2,0 s'de
başladı: 60 s kuralı); 63,6–90,5 s iki tekne birlikte Task 1'de, en yakın 18,6 m. Azure marinadan
148,5 s'de çıktı, Marine 151,5 s'de geldi (yalnız 1,5 s claim). 212–239 s ikisi birlikte Task 2'de,
en yakın 5,8 m (235 s, Azure dönüşte, Marine başta). Görevlerde yol verme yok; evde Marine 1 s yol
verdi (344 s). Azure 239 s, Marine 304 s'de evde (önce Marine ~96–103 s bekliyordu). `fleet_report`'un
"the message" satırı eski kurala göre (Marine, Azure bitirdikten sonra): artık anlamsız (-28,4 s).
Rozetli thorough sahnesi hâlâ denenmedi.

**thorough_s3 (20 Aralık, rozetli thorough):** temas yok, en yakın 4,9 m (174 s, Azure Task 2'ye
giderken Marine marinada). Rozet 213,7 s'de: Azure Task 2'nin `circle`'ında, Marine marinanın
sonunda. Çalışanlar: sıra düzeltmesi (Marine'in marinası bölünmedi, rozete sayıldı, 214,5 s'de
bitti); Azure Task 1'i sıfırdan (134,8 s); kademeli kural (Marine Task 1'i Azure başlayalı 60 s
olunca, 275 s; 275–350 s ikisi birlikte Task 1'de); marina `forget` (marina `find`'dan başladı).
Marine 491,5 s'de evde (thorough_s1: 581). Sorunlar (düzeltme "devam edelim"i bekliyor):
- **Azure'un rozet marinası yine yapılmadı, sebep başka:** marina baştan başladı ama "no free bay":
  Azure'un haritasında bölme 3 (tek yeşil) dolu görünüyordu. Doldurduğu şey bir `circle`
  (VESSEL_SHAPES) işareti: Azure ilk marinasında (134 s) Marine'in şekil levhasını bölmenin önünde
  görmüş, işaret Marine gittikten sonra da haritada kaldı. Öneri: bölmedeki tekne işareti ancak
  yakın zamanda görüldüyse ya da bilinen öbür teknemiz oradaysa "dolu" saysın; eskiyse gidip baksın.
- **Azure'un ikinci Task 2'si dönüşte START çevresinde 43 s dolandı (423–466 s):** dönüşün bitiş
  noktası (`out_xy`) dönüş başlarken (405 s) START'a göre bir kez sabitleniyor; sonra kamera kayması
  (`shift`) START'ı 3,9 m doğuya taşıdı (diğer Task 2'lerde 1,7–1,9 m) ve START sabit bitiş
  noktasının üstüne geldi; hedef START'ın alanının içinde kaldı, tekne onun etrafında dolandı.
  Öneri: bitiş noktası START ile birlikte kaysın (tarafı sabit kalsın); kaymaya bir sınır.
- Azure ve Marine Task 1'i birlikte yaparken (75 s) ikisinin Task 1'i de tek başına yaptıklarından
  uzun (134,8 / 148,7 s); ayrıca bakılmadı.

**thorough_s3 düzeltmeleri (20 Aralık, Barış: "devam edelim", baştaki bekleme 40 s):**
- Marina: haritanın son görülme zamanına göre `VESSEL_FRESH_S` (15 s) görülmemiş tekne işareti bölmeyi
  doldurmaz (`_landmarks`); bölmeye giderken (approach/align) bölmede tekne görülürse yeniden seçilir
  (`_taken`). Kayıtla: Azure 351 s'de bölme 3'ü seçip yanaşmaya başlıyor (önce "no free bay").
  **Yanlıştı, thorough_s4'te geri alındı:** bölme 3'teki daire orada bağlı duran teknenin; asıl
  sebep renklerin GPS kaymasıyla komşu bölmeye geçmesi (aşağıda).
- Task 2: dönüşün bitiş noktası START'a göre tutulur ve START'la kayar (`out_rel`; tarafı dönüş
  başında sabit). Kayıtla: dönüş 428,5 s'de bitiyor (önce 466).
- `roboboat.start_stagger_s` 40 s: Marine, Azure Task 1'e başlayalı 40 s olunca çıkar ve ilk görevinin
  kapısı da 40 s'yi kullanır; görevler arası `stagger_s` 60 s kalır.

**thorough_s4 (20 Aralık; rozet ~221 s, Azure Task 2 dönüşünde, Marine marinayı yeni bitirmiş):**
- Çalışanlar: Marine 42,1 s'de çıktı, kapıda beklemedi; rozet görevleri sırayla, 60 s arayla; Azure'un
  rozet marinası 2. (yeşil) bölmede; Task 2 dönüşü START'la kayarak düz bitti (kayma 5 m'ye kadar);
  temas yok, en yakın 4,5 m.
- Sorun: Marine'in rozet marinası "no free bay" (434 s): haritasında üç bölme kırmızı. Neden: Gazebo'nun
  GPS hatası gezinir (±2,5 m, dakikada 2 m'ye kadar); Marine marinasından sonra 60 s bölmelerin 4 m
  önünde bekledi, hatası 2,1 m (bir bölme aralığı) değişti; tespitler komşu bölmenin işaretine
  katıldı (`merge_radius_m` 1,5) ve renk (son 15 görüş) komşuya geçti. thorough_s3'te de aynısı
  (Azure'un haritasında 160 s'de yeşil 3. bölmede). **thorough_s3 teşhisi yanlıştı:** teknelerde şekil
  yok, daire 3. bölmede bağlı sarı teknenin; `VESSEL_FRESH_S` o tekneyi 15 s sonra yok sayıp dolu
  bölmeyi boş gösteriyordu (s3 tekrar oynatmasında Azure dolu 3. bölmeyi seçmişti). Parkurda bölmeler:
  1 kırmızı, 2 yeşil, 3 kırmızı ve içinde bağlı sarı tekne (daire).
- Düzeltmeler (Barış: "düzeltmelerin hepsini yapalım"): `VESSEL_FRESH_S` geri alındı (`_taken` kaldı,
  kırmızı görülen bölmede de yeniden seçer); bölme renkleri üç bölmeyi birlikte gösteren karelerden,
  sıraya göre okunur (`_frame_row`, son 15 okuma; bir karede GPS hatası hepsinde aynı); renkler
  okunmadan bölme seçilmez (en çok `SCAN_S` bakar, sonra haritanınki); yanaşmadan sonra `clear`:
  bölme hattında 12 m dışarı, bekleyecek tekne orada bekler. Kayıtla: kareler hiç yanlış okumadı;
  Marine 220–290 s haritası "kırmızı, kırmızı, kırmızı" iken kareler "kırmızı, yeşil, kırmızı".
- Rozetten sonraki Task 1 ikisinde de 146 s (ilk turda 117–118 s): thorough_s5'te bakıldı, yavaşlama
  değil (aşağıda).

**thorough_s5 (21 Aralık; rozet ~229 s, Azure Task 2'nin `circle`'ında, Marine marinayı 3 s önce
bitirmiş):** temas yok, iki tekne en yakın 7,5 m (443 s); Azure 493 s, Marine 579 s'de evde. Kayıtta
log olmadığı için görevler yeniden oynatıldı (`ws/tools/dev/task_replay.py`; kod koşudakiyle aynı,
dört marinanın bitişi saniyesi saniyesine aynı).
- **Marina (dördü):** renkler karelerden okundu (Azure 144,4 / 388,6 s, Marine 197,5 / 476,5 s), hepsi
  bölme 2, 5 s bekleme, sapma −0,12 / +0,16 / −0,01 / −0,02 m. Üçünde harita bölmeyi 2,1–2,5 m kayık
  gösteriyordu, tekne kameradaki yeşile göre girdi. `clear` çalıştı: Marine marinasından sonra
  bölmede durduğu yerin 7,6–8,5 m dışında 62 s bekledi (thorough_s4: 4 m önünde); hedef 12 m, 2 m
  kala bitiyor.
- **Başlangıç:** Marine 42,1 s'de çıktı (40 s + mesaj), kapıda beklemedi. Rozetten sonra sıra task1 →
  marina → task2, Marine Azure'un 60 s arkasından (Task 1'de 60,1 s). Marine'in ilk marinadaki 28,6 s
  beklemesi kademe kuralı (Azure 100,5 s'de başladı).
- **Task 2:** Azure'un ikincisi (marinadan START'a 19,4 s) ve Marine'inki düz bitti, sprint 53,0 /
  52,0 s. Azure'un ilki rozetle kesildi, sonra baştan.
- **Rozetten sonraki Task 1'in uzunluğu** (120,5 / 137,9 s; ilk turda 97 / 88 s): içinde Task 2'den
  ya da marinadan Task 1'in başına gidiş var; Azure başa 52,7 s'de vardı (asıl Task 1 ~68 s).
  thorough_s4'te de aynı (56 s yol).
- **Eve dönüş:** Azure başladığı yere 2,8 m; Marine kayıt bitince (615 s) 0,6 m'de hâlâ geliyordu.
- Düzeltme gerekmedi. Barış: AGX Thor kurulumuna geçiliyor (Faz 7).

### Adım 13. Tam koşu
- Plan `task1 → marina → task2` (Task 5 hakemin istediği an gelir, plan adımı değil; 2 Aralık
  kararı), sonra eve dönüş; tek tekne, sonra iki tekne. Koşu raporu: görev başına süre, temas,
  raporlar.
- Fiilen Adım 11c'nin iki tekneli tam koşularıyla yapıldı (`rally_s3`–`s5`, `badge_s*`,
  `thorough_s*`; raporlar `fleet_report` + görev raporları). Gerçek teknede (Faz 7) yeniden.

### Sıra (Barış'la, 11 ve 14 Kasım)
(21 Aralık: Adım 9, 10, 11, 11b, 11c, 12 simülasyonda bitti; sıradaki Faz 7, AGX Thor kurulumu.
1 Aralık: Adım 9 Core ölçüldü, Advanced/Disruptive yazıldı ve ölçüldü; açıkları yukarıda.)
Adım 9 (Task 1) → Adım 10 (marina Core) → Adım 11 (Task 5 Core) → Adım 12 (Task 2 Core) →
Adım 13 (tam koşu). Üç rozet de Task 1, 3 ve 5'i istiyor; bu sırada hiçbiri su ya da top
gerektirmiyor. Faz 7 (gerçek tekne) Barış'ın sınavlarından sonra, video tarihine göre araya
girer. Adım 7 (atış sistemi) ve Adım 8 (iki ZED) donanım hazır oldukça; su/top isteyen
seviyeler onlardan sonra; Task 2'nin pinger seviyeleri hidrofon kararından sonra. El kitabı
çıkınca bu plan §9'daki sorularla yeniden gözden geçirilir.

### Suya inmeden düzeltilenler (22 Aralık incelemesi)
1. GPS ya da pruva kesilince tekne eski değerle sürmeye devam ediyordu; artık duruyor, gelince
   sürüyor (`SensorWatch`).
2. `mapper` koşu ortasında yeniden başlarsa ev ve bulunan yerler kayıyordu; artık ilk orijin
   korunuyor (`MapFrame`).
3. Bozuk ilk GPS konumu (NaN) haritanın orijini olabiliyordu; artık alınmıyor.
4. Bozuk radyo paketi `telemetry_bridge`'i düşürüyordu; artık atlanıyor ve logda yazıyor.
5. GCS'de acil durdurma cevapsız komutun arkasında 5 s bekliyordu; artık hemen gidiyor. GCS
   yeniden açılınca ilk komut kaybolmuyor.
`safety_s1` (22 Aralık gecesi): pruva düğümü ve `mapper` koşuda öldürüldü; tekne durdu, devam
etti, harita aynı yerde kaldı.

**Task 2'de şamandıraya temas (23 Aralık).** `azure_overcast_l4` maviye değmişti. Kayıtlardan
ölçüldü: kamera düz giderken 0,25 m doğru; dönerken pusula filtresi 0,35 s geride, şamandıra
10–15° yana kayıyor (7–10 m'de 1,3–2,1 m); GPS saniyede 2 kez geldiğinden tekne kendini 0,9 m'ye
kadar geride sanıyor; GPS kayması da üstüne biniyor. `usv_core/field_places.py` üçünü de düzeltir:
kutular gecikme kadar geri çevrilir, tekne iki GPS arası hız ve pruvayla ilerletilir, kayma
görünen bütün şamandıralardan birlikte bulunur (küçük Kalman filtresi).
- 12 kayıtta yakın şamandıraların yer hatası: ortanca 0,7 → 0,45 m, en kötüsü 1,4–3,7 → 1,0–1,7 m.
- 96 benzetim koşusu (gerçekçi GPS ve pruva): temas 5 → 0, en yakın 0,42 m, süre 89 → 84 s.
- İpucu yoksa START artık görevin başladığı yerin çevresinde aranıyor (24 koşunun 5'i → 21'i
  buluyor; önce tekne alan dışına sürükleniyordu).
- Yalnız Task 2'de; Task 1 ve marina kendi yer düzeltmelerini kullanıyor.
- Gazebo'da `t2_field1` (`azure_overcast_l4` ile aynı düzen ve hava): temas yok, maviye en yakın
  1,24 m (önceki koşuda değmişti), sprint 51 s. Aynı koşuda GPS 7,5 s kesildi: tekne 2,1 s sonra
  durdu, GPS gelince Task 1'e devam etti, yanlış geçiş yok.

**İki simülasyon aynı anda açılmaz (23 Aralık):** saati ve `/tmp` dosyalarını paylaşıyorlar
(`azure_cloudy_l2` bu yüzden geçersiz). İkinci launch hata verip kapanır.

### Readiness = yalnız iki kapı (23 Aralık, Barış fark etti)
Primer s. 11'in çizimi tek yönlü: iki kapıdan geçiş, dönüş yok. Ölçüler: kapı 6–10 ft, kapılar arası
25–100 ft, başlangıç > 6 ft. Bizim kapılar 8,7 m'ydi ve kod 3 m'den dar kapıyı kapı saymıyor, 20 m
ötedeki ikinci kapıyı bulamıyordu.
- Kod Primer'ın bütün aralığını geçiyor: gerçekçi GPS ve pruvayla 2,5 ve 3 m'lik kapılarda 160/160,
  en dar 1,83 m'de 78/80. İkinci kapı uzaksa düz gidip direkleri görünce onlara yönelir; 36 m'de
  yoksa durur.
- Parkurda yalnız iki kapı kaldı (2,5 m, 10 m ara). 2026'nın kanalı, enkaz alanı ve
  `roboboat_2027_far` silindi (git `19cac26`); **2027'nin Task 2'si aynen duruyor**. 2026 Task 2 kodu
  ve testleri de duruyor.
- Dönüş isteğe bağlı: `roboboat.gates_back`.
- **`ready_s2` (23 Aralık) temiz:** 18,5 s, iki kapıdan ortadan 1 ve 6 cm sapmayla, direğe en yakın
  0,56 m, temas 0; ikinci kapıdan 5,9 m sonra durdu. GPS o sırada gerçekten 2–3 m kaymıştı.
  Gazebo hızı değişmedi (gerçek zaman oranı 0,61 → ~0,63): yük şamandıralarda değilmiş.

### thorough_s6: düzeltmelerden sonra iki tekneli koşu (23 Aralık)
Güvenlik, Task 2 (`field_places.py`) ve readiness değişikliklerinden sonra aynı koşu; rozet bu kez
daha erken geldi: 132–176 s arasında (kayıtta istek yok, görev sırasından çıkarıldı), Azure
marinadayken, Marine marinayı beklerken ya da oradayken.
- **Sonuç:** nesnelere temas yok. Azure 373 s'de, Marine 461 s'de eve yöneldi (dönüş ~40 s).
  Rozet geldiğinde sürmekte olan marina rozetin marinası sayıldı, Task 1 baştan yapıldı, sonra Task 2.
- **Güvenlik katmanı:** başlangıçtaki ilk 0,5 s dışında arıza uyarısı yok; konularda boşluk yok
  (fix en çok 0,50 s, pruva 0,02 s). Beklemeler dışında duran tekne yok.
- **Task 1 (dördü):** turlar tam (386–555°), geçişlerde yanlış taraf 0. Marine'in ikincisi 161 s:
  ENTRY'ye 77 s'de vardı (Azure 59 s), büyük olasılıkla yolda EXIT'te tur atan Azure'un çevresinden
  dolaştığı için.
- **Task 2:** sprint 50,3 / 48,5 s, tur 389°, hiçbir şamandıraya 1 m'den yakın geçiş yok
  (thorough_s5'te 0,87 m).
- **Marina:** ikisi de bölme 2, eksenden en çok 0,07 m, 5 s bekleme. Pruva iskeleye Azure 0,43 m, Marine
  0,09 m.
- **İki tekne:** görevlerde en yakın 6,0 m; evde gövde merkezleri 3,8 m (Azure başladığı yere 1,7 m,
  Marine 0,7 m; ikisinin GPS hatası).
- **Hız:** 501 s'lik koşu 1769 s sürdü, gerçek zaman oranı 0,28 (thorough_s5 ile aynı).

**Marinadaki dar payın nedeni (thorough_s5 ve s6'nın altı yanaşması):** tekne bölmeye 0,6 m/s ile
giriyor, `stop_m` (0,4 m) + 0,05 m kala iticileri kesiyor ve her seferinde **0,32–0,35 m süzülüyor**. Kod
süzülmeyi hesaba katmıyor: ölçüm kusursuz olsa bile 0,45 − 0,34 = 0,11 m kalır. Kesme anı ölçüm
hatasıyla 0,43–0,77 m arasında oynadığı için duruş 0,09–0,43 m; 0,34 m'den geç kesilirse değer.

**Düzeltmeler:**
1. Marinadaki duruş: **yapılmıyor. Karar (Barış, 23 Aralık): teknenin marinaya değmesi sorun değil.**
   Gerekirse yol belli: süzülme payını kat, son metrede yavaşla.
2. `safe_passage_report.py` (yapıldı): iki Task 1'i tek koşu sanıp aradaki turları "WRONG" sayıyordu.
   Artık her Task 1 ayrı okunur (kesilip sürdürülen, ör. rally, tek sayılır); EXIT turunun derecesi
   yazılır, 358°'nin altında "NOT WHOLE". `--svg` iki Task 1'de `_1`, `_2` diye iki dosya yazar.
   Eski ve yeni sürüm 14 kayıtta (24 tekne koşusu) karşılaştırıldı: thorough_s4, s5 ve s6'daki bütün "WRONG"lar sahteymiş
   (25 → 0); tek Task 1'li kayıtlarda yalnız derece eklendi. s5'te Azure'un ilk EXIT turu 356°.
3. `fleet_report.py` (yapıldı): "the message" bölümü kalktı.

### Faz 7: AGX Thor (23 Aralık'ta başladı)
**Thor'da olan:** L4T 38.4 (JetPack 7.1), Ubuntu 24.04.3, CUDA 13.0, TensorRT 10.13.3.9, Docker
29.4.1, ana makinede ZED SDK 5.2.3, 837 GB boş. Kullanıcı `arge`, VS Code SSH ile. ZED, Orange Cube
ve GPS 23 Aralık'ta bağlandı.

**Kararlar:**
- **JetPack 7.1'de kalınıyor:** ZED SDK 5.6 destekliyor, çalışan sistem yarışma öncesi bozulmuyor.
  `sudo apt upgrade` yok.
- Kod `/home/arge/usv_ros2` (GitHub'dan `git pull`); eski `PycharmProjects` yedek ve kaynak, dokunulmaz.
- Tekne imajı `docker/Dockerfile.boat`: `stereolabs/zed:5.6.1-py-devel-l4t-r38.4` (CUDA, TensorRT,
  ZED SDK, pyzed) + ROS 2 Jazzy + OpenCV + pymavlink. Gazebo yok. YOLO TensorRT'yle doğrudan
  çalışacak, PyTorch kurulmayacak. Container root'la çalışır (kamera, seri port, GPU).
- `compose.boat.yaml`; Thor'da bir kez `cp docker/boat.env .env`: `docker compose` orada hep bunu kullanır.
- **`ROS_DOMAIN_ID=17` ve yalnız kendi bilgisayarı (`LOCALHOST`):** simülasyonun konu adları aynı; aynı
  ağda koşan bir simülasyon gerçek teknenin iticilerine komut verebilirdi.

**Sıra:** 1 imaj ve GPU · 2 kodumuzun derlenmesi ve testleri · 2b Gazebo bilgisayarda, teknenin
düğümleri Thor'da (hocanın önerisi; Orange Cube bağlı değilken; iki container geçici olarak aynı ayrı
domain'de, `LOCALHOST` kapalı) · 3 YOLO'nun `.engine`'e çevrilmesi, hız
· 4 ZED, Orange Cube, GPS tek tek · 5 `fc_bridge`, `perception`, `recorder`, `boat.launch.py` · 6
karada, iskelede test · 7 readiness videosu (Ocak).

**Durum (23 Aralık):** 1 ve 2 bitti: imaj kuruldu, `boat_check.py` temiz (GPU, TensorRT 10.13.3.9, ZED SDK
5.6.1), usv_core 972 test 156 s (dizüstünde 163 s), usv_nodes 22. 2b yazıldı: teknenin düğüm listesi
`usv_nodes/boat_nodes.py`'de, simülasyon ve `boat.launch.py` aynı listeyi kullanır;
`sim.launch.py boat_nodes:=false` (`daily-startup.md` §16.2). İlk koşu `thor_s1` (readiness, düğümler
Thor'da) `ready_s2` ile aynı: 18,5 s, kapı ortasından -7/-4 cm, temas 0, en uzun komut arası 0,04 s,
sensör kesintisi yok, RTF 0,57. Tam 2027 koşusu `thor_s2` de temiz: Task 1 88 s (0 yanlış geçiş, EXIT 403°),
marina bölme 2 (güverteye 0,15 m), Task 2 sprint 51,1 s (tur 389°), temas 0, en uzun komut arası
0,05 s. Thor'da işlemci ~%6 (972 MHz'te), RAM 6,3 GB; 14 çekirdekten 2'si kapalı (güç modu, YOLO hızı
ölçülmeden bakılacak). **2b bitti.** Sırada 3: ZED HD720 olduğu için dikdörtgen giriş (1280 modeli
736x1280, 1056 modeli 608x1056), ONNX bilgisayarda, `.engine` Thor'da `trtexec --fp16`. **3 bitti (90 W modu, Barış'ın
kararı: teknede 4S batarya, TEKNOFEST'te de böyleydi; 12 çekirdek açık):** 1280 modeli 7,7 ms (138/s),
1056 modeli 5,5 ms (193/s), yalnız model, ZED kapalıyken; ikisi de 30 fps'e yeter, hız seçimi belirlemez,
su testindeki doğruluk belirler. Çıktı ham (1x28x19320 / 13167: 4 kutu + 24 sınıf), NMS `perception`'da.
**4, ZED bitti:** ZED 2i (38590495) USB 3'te, NEURAL_LIGHT ile 28,7 fps (ilk açılışta derinlik modeli 3,5 dk
hazırlandı), pusula ve ivme geliyor. **5, `perception` yazıldı** (`usv_core/yolo.py`, `zed_axes.py`,
`usv_nodes/trt_model.py`, `perception.py`, `config/perception.yaml`): kutulardan sonrası simülasyondaki kodun
aynısı; kutu çözme Ultralytics'inkiyle karşılaştırıldı (300 yapay kare, 5310 kutu, 3 karede %70 sınırında
yuvarlama farkı); **gerçek donanımda ilk deneme (23 Aralık) çalıştı:** 28-30 fps; kare başına ms: derinlik ve bekleme 18, okuma 1,8,
hazırlık 3,9, YOLO 8,9, kutular 0,5; laptop ekranındaki `pole_red` tanındı; eğim yerçekimiyle uyuşuyor.
**ZED'in USB bağlantısı bir kez 3 s koptu** (kendiliğinden geldi), sebebi bilinmiyor (kablo/hareket?);
suda tekneyi 3 s durdurur. 26 Aralık'ta bir saatlik koşuda kopmadı (`uzun_1`); titreşimde denenmedi.
**`fc_bridge` yazıldı** (`usv_core/fc.py`, `fc_bridge.py/.yaml`; sahte uçuş kontrolcüsüyle denendi, gerçek Orange
Cube bekliyor): yalnız YENİ GPS_RAW_INT yayınlanır, 0,5 s komutsuz 1500, röle RELAY_STATUS'tan. Varsayılan
**yalnız dinler** (`outputs: false`), arm etmez. `boat.launch.py only:=fc`, `only:=sensors` (kamera + Cube +
harita). Bilinen tehlike (eski kodda da vardı): Cube son PWM'i tutar, Thor ya da kablo sürüş sırasında giderse
tekneyi yalnız kumandanın rölesi durdurur; suya inmeden çözüm seçilecek.
**23 Aralık gecesi teknede denendi:** Cube Orange+ (ArduRover 4.6.2) okunuyor, kopma yok; ZED + Cube
birlikte 28-30 fps; röle Thor'dan ve kumandadan çalışıyor; dört motor tek tek döndü (`motor_test.py`).
Bulunanlar: sağ ön / sağ arka kanalı tersti (düzeltildi: 3 / 2), motorlar röleden sonra 10 s bekler
(`relay_settle_s`), teknenin ZED'inin pusulası `NOT_GOOD`, Cube'un yönü kuzeye göre değil (tek GPS), röle
kendiliğinden açılabiliyor (karar: şimdilik böyle). Hepsi ve kalanlar `tekne-bilgisayari-kurulumu.md` §3-4.
Güvenlik betiği (Thor giderse Cube motorları durdursun) ertelendi (Barış); suya inmeden hatırlatılacak.
**24 Aralık: bütün tekne ve kayıt yazıldı ve Thor'da denendi** (içeride, bataryasız; `daily-startup.md` §16.1). `boat.launch.py`
yalın hâliyle altı düğümü ve kaydı açar; MANUAL başlar, `outputs:=true` denmedikçe motora komut gitmez,
simülasyonun ipuçları kullanılmaz. Ayrı bir `recorder` düğümü yok: kayıt = rosbag (`usv_core/recording.py`
konu listesi) + ZED'in `.svo2` filmi (`perception`), mp4 / resim `ws/tools/svo_export.py`. 2026'nın CSV ve
costmap çıktıları TEKNOFEST teslimiydi, yapılmadı. ArduPilot kodundan bulundu: `DO_SET_SERVO`'dan sonra
çubuk oynayana kadar Thor'un değeri kalır; `fc_bridge` MANUAL'de de 1500 yazdığı için kumandayla
sürülemezdi. Artık MANUAL'de 1 s 1500, sonra yazmıyor (`transmitter_in_manual`).
Modelin sınıf listesi 24, `classes.py` 27: liste `perception.yaml`'de.
Sapma ayarı (`magnetic_declination_deg`, İstanbul +6, Sarasota -6) sahada değiştirilir. Simülasyon yavaş aktığı için ağ
gecikmesi gerçekte olacağından küçük görünür; gerçek teknede bu ağ zaten yok.

**24 Aralık gecesi: radyolar (Barış, Windows'ta).** Üç RFD900x V2 multipoint 3.00MP yazılımıyla tek ağda:
2 = GCS (ana), 7 = Azure, 6 = Marine; hava 125, seri 115200, 922–928 MHz, 20 dBm. Yakında, 30 ve 40 m'de
ikisi de ağda kaldı; alım hatası kabaca %4–9, tekneler kapalıyken de gürültü yüksek (büyük olasılıkla
baz istasyonları). Tablo ve kurallar `tekne-bilgisayari-kurulumu.md` §4.1.

**25 Aralık: depo baştan sona gözden geçirildi.** Bulunan ve düzeltilen:
1. Teknede radyonun USB'si bir kez çıkarsa `telemetry_bridge` onu bir daha açmıyordu; artık saniyede bir
   deniyor (GCS'de de). Ubiquiti yokken bu, teknenin acil durdurmayı da duymaması demekti.
2. GCS Windows'ta hiç açılmıyordu (`termios`); düzeltildi, gerçek Windows'ta denenmedi.
3. GCS'nin CSV kutusu hiçbir şey yazmıyordu (2026'da da yalnız başlık yazıyordu); artık gelen her paket,
   hattı ve saatiyle `gcs/logs/`'a yazılıyor.
4. Simülasyon kayıtlarında hakem istekleri ve günlük yoktu; eklendi, `bag_log.py` okuyor.
5. `radio_test.py`: üç radyo tek bilgisayarda, gerçek mesajlarla kayıp ve gecikme (taklit radyolarla
   denendi, gerçekleriyle daha değil). Radyonun havadaki paketi en çok 380 bayt; telemetrimiz ~290,
   koşunun sonunda ~410 olabiliyor ve o zaman ikiye bölünüyor. Kısaltmak gerekip gerekmediğini bu ölçüm
   söyleyecek.
6. `gcs.py`'den kullanılmayan 12 fonksiyon çıkarıldı; `open-items.md` `baris-yapacaklar.md`'de birleşti.

**GPS kayması ve harita (26-27 Aralık, simülasyon, `lidar_s1` ve `shift_s1`, `seed:=1`).**
- `lidar_s1`: Marine Task 1'in EXIT'ine burnuyla dayandı. Harita bir GPS hatasıyla kuruldu, tur başkasıyla atıldı;
  gereken düzeltme 4,3-5,5 m, `safe_passage_task.SHIFT_MAX_M` 3 m'de kesiyordu. 6 m yapıldı (`8df3337`): `passage_sim`
  (45 s beklemeli, GPS 1,5 m) 700 koşuda temas 54 → 39, bitmeyen 4 → 7.
- `shift_s1` (aynı koşu, 6 m): iki teknede temas yok; Marine EXIT'i 2,65 m açıktan döndü, düzeltme 4,7 m'ye çıktı.
- **Yeni ve daha ciddi: Marine marinaya hiç girmeden "yanaştım" dedi** (`marina_report`: never in a bay, en yakın
  iskele 2,7 m). Haritası marinayı teknenin GPS'ine göre ~6 m yanlış yerde tutuyordu; kamera eşleştirmesi ilk
  bakışta en çok 2,5 m (`MATCH_M`), yeşil gösterge 2,6 m (`RECHOOSE_M`) öteye bakıyor: hiç eşleşmedi, boş suya
  haritadan yanaştı. Sınır değişikliğiyle ilgisi yok (3 m ile de düzeltme 0). Task 2 de aynı kayık haritayla uzadı.
- Sebep: harita GPS kaymasını kendi içinde çıkarıyor (D8), ama ne kadar çıkardığını görevlere **söylemiyor**. 18 tekne
  koşusunda marinanın yeri (ortanca hata): yalnız haritayla 0,8-6,0 m; haritanın kendi kayması eklenince 0,3-1,3 m.
- **Düzeltildi (27 Aralık):**
  1. `LandmarkArray`'e `drift_east_m`, `drift_north_m`: harita GPS'ten ne kadar çıkardığını söylüyor
     (`ctx.map_drift`). Task 1 ve marina kamera bir şey tanımadıkça (2 s) ona göre, Task 2 onunla başlıyor; yolda
     kaçınılan nesneler de öyle. Task 2'nin START'ı öbür tekneye artık GPS'teki yeriyle gidiyor (haritadakiyle
     gidiyordu). Sınır (6 m) bundan sonra yalnız kameranın haritaya eklediği fark için.
  2. Yanaşma: tekne parmakların ağzına gelmeden kamera bölmeyi en az 15 karede ölçmüş olmalı (`BAY_FRAMES`; 18 gerçek
     yanaşmada 149-316, sahte olanda 0). Yoksa geri çıkıp marinayı yeniden arıyor, üçüncüde rapor vermeden bırakıyor.
  3. Task 1: belirsiz mavi ışığın yanında en çok 10 s bekleyip başka yere bakıyor.
- Ölçülen: `passage_sim` (GPS 1,5 m, 45 s beklemeli, 270 koşu) temas 19 → 7, bitmeyen 6 → 0, eksik tur 21 → 0. Kayıtlar
  açık döngü oynatılınca `shift_s1` Marine'de marinayı tanıyan kareler %0 → %96, `fleet_s12` Marine'de %58 → %81; öbür
  sekizi aynı. İki Gazebo koşusu aşağıda.
- **`drift_s1` (27 Aralık, Gazebo, `seed:=1`): temiz.** İki teknede temas yok, yanlış taraf yok, ikisi de gerçekten 2.
  bölmede (`marina_report`), turlar tam. Marine'de marinanın yeri yalnız haritayla ortanca 2,7 m (en çok 3,3), haritanın
  kaymasıyla 0,7 m; Azure'da 1,2 → 0,5 m. Marine'in Task 2 sprint'i 125,5 → 51,7 s. Kayma bu koşuda `shift_s1`'deki
  6 m kadar büyümedi: o hal yalnız kaydın oynatılmasıyla ve testlerle denendi. En yakın geçiş 0,63 m (Azure, sarı).
- **`drift_s2` (27 Aralık, `seed:=2`): o da temiz.** Temas 0, yanlış taraf 0, ikisi de 2. bölmede. Marinanın yeri Azure'da
  1,6 → 0,4 m, Marine'de 0,7 → 0,6 m. Tekneler 4,4 m'ye yaklaştı (`shift_s1` 4,9, `drift_s1` 5,5): yol verme çalıştı,
  iki GPS'e göre 5,1 m vardı, aradaki fark iki teknenin GPS hatalarının ayrı olması. Konu kapandı.

**Radyo mesajları (25 Aralık, `radio_test.py`; üç gerçek radyo bir bilgisayarda, kapalı alan, 60 s).**

| Yön | Normal, 294 bayt | `--long`, 398 bayt |
|---|---|---|
| GCS → tekneler | 61'de 1 kayıp, 0 bozuk | 60'ta 0 kayıp, 0 bozuk |
| Azure → Marine / Marine → Azure | %0 / %0,4 | %0 / %2,2 |
| Azure → GCS / Marine → GCS | %4,3 / %4,3, 2 bozuk | %6,1 / %6,5, 3 bozuk |

Telemetri gecikmesi ortanca 0,11–0,15 s, en kötü 0,38 s; komut tekneye 0,06–0,08 s'de, en kötü 0,16 s.
120 komutun hepsi onaylandı, onay en kötü 0,99 s.

**Sebep (ham kayıtla bulundu, 25 Aralık akşamı):** ikinci ölçümde (`radio_test.py`, iki teknenin gönderim
anı kayarak ve hep aynı anda) GCS yine %4–8 kaybetti, ama gelen bayt sayısı gönderilenle **birebir aynıydı**
(136 982 / 136 982 ve 136 683 / 136 683; uzun mesajla 184 822'nin 192'si eksik). Hava kaybı yok: radyonun
sırası satırın ortasında bitiyor, öbür teknenin parçası araya giriyor, eski okuyucu birleştiremiyordu.

**Düzeltme (`gcs_link.py`, `encode` ve `LineReader`):**
- Her baytın boş duran üst biti satırın hangi tekneye ait olduğunu söyler (Azure 0, Marine 1; komutta
  hedef tekne). Alıcı iki akışı tahminsiz ayırır, satır kaç yerinden kesilirse kesilsin. Fazladan bayt yok.
- Satırın sonunda dört haneli sağlama toplamı (`*1a2b`, 5 bayt): bozuk satır kabul edilmez.
- Aynı gerçek karışma düzeni yeni biçimle okununca GCS 460'ın 460'ını, 459'un 459'unu okudu (eskisi 31 ve
  20 kayıp). Teknenin kendi komutları kendi şeridinde yalnız; öbür teknenin telemetrisinden %1–2 kaybolabilir
  (o teknenin komutuyla aynı şerit), 0,3 s sonra yenisi gelir.
- Gönderim anını oynatmak gereksiz kaldı, yapılmadı.
- **Teknedeki ve GCS'deki kod birlikte güncellenmeli:** eskisiyle yenisi birbirini duymaz; ikisi de günlüğe
  "older software" yazar.
- **Gerçek radyolarla tekrar (25 Aralık, `--together`):** GCS'de kayıp %0 (459'da 0), uzun mesajla %1
  (460'ta 5; orada havada gerçekten 279 bayt eksik). Bozuk mesaj 0. 119 komutun hepsi onaylı, onay en
  kötü 0,30 s (uzun mesajla 0,60 s; düzeltmeden önce 0,75 s). Tekneler arası %1,3 / %4.
- **Radyo Thor'da (25 Aralık, `radyo_1`, içeride, kuru deneme, ağ yok):** 7 numara Type-C çoğaltıcıyla Thor'da,
  2 numara bilgisayarda. `boat.launch.py` radyoyu kendisi buldu; telemetri geldi, `set_manual` 0,12–0,24 s'de
  onaylandı. Radyonun USB'si çekilip 10 s sonra takıldı: `rfd LOST`, `rfd is back`, sonraki komut yine
  onaylandı. Kamera 28–30 fps.
- **GCS penceresiyle (25 Aralık, `radyo_2`):** 85 s'de 288 paketin 288'i geldi (CSV'den), en uzun ara 0,41 s;
  AUTO, MANUAL ve EMERGENCY STOP çalıştı. Bekleyen: dışarıda uzaklık.
- **`tmux` içinde, ethernet kablosu çekilerek (26 Aralık, `radyo_4`):** program sürdü, GCS 84 s'de 283 paketin
  283'ünü aldı, komutlar uygulandı; Ctrl+C ile düzgün kapandı, kayıt sağlam.
- **GCS açık kaldıkça harita kasıyordu (Barış fark etti, 25 Aralık):** teknenin izi saniyede 30 nokta uzuyordu
  (15 dakikada ~20 000), fare her oynadığında hepsi yeniden çiziliyordu: 0,4 → 20 ms. Artık 20 cm'de bir nokta:
  30 dakikada ~1 900 nokta, 2,5 ms.

### AGX Orin: Marine'in bilgisayarı (28-29 Aralık)
Kurulum ve ölçümler `tekne-bilgisayari-kurulumu.md` §5'te. Gazebo bilgisayarda, teknenin düğümleri Orin'de (`daily-startup.md`
§16.2; USB-C ağı, `boat:=marine`, `seed:=1`, 50 W):

| | `orin_s1` / `thor_s1` (readiness) | `orin_s3` / `thor_s2` (tam 2027 koşusu) |
|---|---|---|
| Süre | 18,6 / 18,5 s | eve dönüş 235 / 228 s'de başladı |
| Kapılar, ortadan | 15 ve 2 cm / 7 ve 4 cm | - |
| Task 1 | - | 94 / 88 s, yanlış taraf 0 / 0, EXIT turu 394 / 403° |
| Marina | - | bölme 2, eksenden en çok 0,07 / 0,11 m, iskeleye 0,29 / 0,15 m |
| Task 2 | - | sprint 48,3 / 51,1 s, tur 389 / 389° |
| Temas | 0 / 0 | 0 / 0 |
| En uzun komut arası | 0,08 / 0,04 s | 0,07 / 0,05 s |

`orin_s2` yanlışlıkla kapatıldı, yok. Bilgisayarda Azure, Orin'de Marine ya da iki tekne iki Jetson'da **hiç denenmedi**:
`sim.launch.py boat_nodes:=false` tek tekne için yazıldı, birden çoğunu kabul etmiyor.

**29 Aralık incelemesi (son gözden geçirmeden, 25 Aralık'tan beri değişen tekne ve GCS kodu, belgeler). Bulunan, düzeltilmedi:**
1. **Pusula filtresi kare başına çalışıyor** (`usv_core/heading.py`, eski koddan), gecikmesi kare hızıyla büyüyor: 30 fps 0,32 s,
   25 fps 0,38, 21 fps 0,44, 15 fps 0,63. Görevler ve harita 30 fps'e göre ayarlı (`HEADING_LAG_S` 0,35, `heading_lag_s` 0,25).
   Marine 21 fps'te 20 °/s dönerken yönü 2,5° daha geride sanır: 10 m'deki şamandıra 0,4 m yana kayar. Simülasyon bunu göstermedi:
   orada kamera ~28-30 fps. Çözüm hazır ve hesapla denendi: `process_variance` geçen süreye göre ölçeklenirse gecikme
   21 fps'te 0,31 s kalıyor, dururken gürültü aynı (±0,2°). Eski filtrenin gövdesi (altın testler) değişmez, çağıran verir.
2. **Motor kanalları iki tekne için tek** (`fc_bridge.yaml`, Azure'da ölçülen). Marine'de farklı çıkarsa tekne profiline
   taşınacak; `motor_test.py --boat marine` söyleyecek. Kameranın antene göre yeri de tek (`perception.yaml`).

### Deneme: Azure'da Ouster OS1-32-U (26 Aralık, simülasyon, `lidar_s1`)
Gazebo'da veri sayfasındaki değerlerle (32 ışın, ±22,5°, 1024 x 10 Hz, sudan 0,8 m); tekne onunla **sürmüyor**,
yalnız kaydediliyor (`lidar:=azure`, `usv_sim/lidar_objects.py`, rapor `ws/tools/lidar_report.py`). İki tekneli
tam koşu, 349 s, hız öncekilerle aynı (gerçek zaman oranı ~0,30).
- **Görme payı, LiDAR / ZED:** RoboBuoy 6-10 m %98 / %74, 10-15 m %74 / %55, 15-20 m %46 / %15; 37 cm Polyform 6-10 m
  %68 / %54, 10-15 m %48 / %33; öbür tekne 15 m'ye kadar %98-100 (ZED'de tekne sınıfı yok).
- **Yer hatası (ortanca):** LiDAR ~0,1 m, ZED 0,3 m (5 m'den yakın), 0,5 m (5-10 m), 0,8 m (10-15 m). Tekne kusursuz
  konumlanmış sayılarak: GPS kayması ikisinin de üstüne biner.
- 27 şamandıradan LiDAR 23'ünü, ZED 16'sını gördü; ikisinin de gördüklerini LiDAR ortanca 29 s önce (34 m / 16 m).
- **Yanlış nesne:** turda ortalama 7 dalga (tepesi 12-22 cm, çoğu 10 m'den uzakta). "Uzaklık arttıkça yükseklik eşiği de
  artsın" (0,12 + 0,006 x uzaklık) 0,05'e indiriyor; bedeli küçük şamandıralar (6-10 m'de üçte biri gider),
  RoboBuoy 10 m'ye kadar etkilenmez. Gerçek su ışını Gazebo'daki kadar geri vermez: eşik gerçek cihazla ayarlanır.
- Ölçülmeyen: yanaşma (marina tek büyük yığın görünüyor), ıslak ve koyu yüzeyler, güneş, titreşim.
- **Marine Task 1'de EXIT'e değdi** (129,6 s; LiDAR ondan bağımsız, Marine'de yok): çıkış turuna girerken burnu
  şamandıraya dayandı, ~3,5 s. Haritasında EXIT 3,6 m yanlış yerdeydi (GPS kayması). Sebebi yeniden oynatılmadı.

### LiDAR: RoboSense Fairy 48, simülasyonda (30 Aralık, dal `lidar-deneme`)
Ouster bozuk çıktı, Fairy 48 sipariş edildi. Denemedeki cihaz artık o (kılavuz 1.0): 48 ışın, ±15,84° (0,67° ara), 0,25° adım, 10 Hz.
Tekne hâlâ onunla **sürmüyor**, yalnız kaydediliyor. `lidar:=azure`, isteğe bağlı `lidar_height:=0.8 lidar_tilt:=5`.

**Yeri: sudan 0,80 m, 5° burun aşağı.** Işınlar gerçek ölçülerle (RoboBuoy, 37 cm Polyform) hesaplandı; tekne 2° sallanıyor, düz ve burnu
4° kalkık. 1,5-4 m arasındaki RoboBuoy ve Polyform'un görülme payı (turların yüzdesi):

| Yükseklik, eğim | Önde | Yanda | Arkada |
|---|---|---|---|
| 0,60 m, 3° | 100 | 100 | 98 (GPS anteni hesaba katılmadan) |
| 0,80 m, 0° | 74 | 86 | 92 |
| **0,80 m, 5°** | **93** | **86** | **72** |
| 0,80 m, 8° | 98 | 86 | 52 |
| 1,00 m, 5° | 70 | 61 | 45 |

- **Uzak menzil ne yükseklikten ne eğimden etkileniyor:** ışınların arası sabit. RoboBuoy 16 m'ye kadar %100, 20 m'de ~%90; Polyform
  12 m'ye kadar %100, 16 m'de ~%80; öbür tekne 30 m'de de %100.
- Alçak olması yakını iyileştiriyor, ama GPS anteninin tepesi 0,68 m: 0,80 m'de en alttaki ışın antenin üstünden 0,74 m'de geçiyor. Anten
  yükseltilirse LiDAR 0,65-0,70 m'ye inebilir. 8°'den fazla eğim teknenin arkasını köreltiyor (bölmeden geri çıkış, öbür tekne).
- İskelenin güvertesi (0,35 m) burun 0,49 m kalana kadar görünüyor (düz takılsa 0,90 m); bina hep görünür.
- Teknenin gerçek burun kalkması ve sallanması ölçülmedi: braket 0-10° ayarlanabilir olsun.
- Saniyede bir, turun 30°'lik parçası boş geliyor (kılavuz 2.3): web sayfasından arkaya alınacak.
- **Gazebo'da ölçüldü (`fairy_s1`, 30 Aralık; yalnız Azure, `seed:=1`, 0,80 m, 5°):** tam koşu 229 s, temas yok. Turların yüzde
  kaçında görüldüğü (önü kapalı anlar "görmedi" sayılır):

  | | 0-3 m | 3-6 | 6-10 | 10-15 | 15-20 | 20-30 |
  |---|---|---|---|---|---|---|
  | RoboBuoy, Fairy / ZED | 100 / 98 | 100 / 80 | 100 / 77 | 99 / 58 | 91 / 15 | 67 / 1 |
  | Polyform, Fairy / ZED | 71 / 61 | 100 / 93 | 96 / 59 | 84 / 33 | 64 / 19 | 39 / 0 |

  Önde 0-3 m'de Polyform %100: hesap tuttu, eksik olan yanlar (%64). Uzaklık hatası (ortanca) en çok 0,09 m, ZED'de 15 m'den sonra 0,2-0,5 m.
  Yarışma alanındaki 23 şamandıradan LiDAR 21'ini, ZED 17'sini gördü; ikisinin de gördüğünü LiDAR ortanca 20 s önce.
- **Dalgadan yanlış nesne:** turda ortalama 4,9 (12 m içinde 0,7), çoğu burun oynarken. Yükseklik eşiği uzaklıkla artarsa (0,12 + 0,004 x uzaklık)
  0,08'e iniyor; RoboBuoy 15 m'ye kadar etkilenmiyor, ama Polyform 10-15 m'de %84 → %63. **Uygulanmadı:** art arda birkaç turda aynı
  yerde görülme şartı denenecek, küçük şamandırayı kaybetmeden ayıklayabilir.
- Denenmeyen: düz hâli (`lidar_tilt:=0`), yanaşma, gerçek suyun yansıması.


### Bekleyenler
- Gazebo'da taret; ikinci kameranın haritaya katılması (taret açısı + tekne yönü).
- Teknenin kamerasının öbür tekneyi görmesi (iki tekne birbirini engel olarak görmeli).
- 3D LiDAR (Azure), hidrofon.
- 2027 el kitabı ve RoboCommand 2027.
- 2027 veri setinin devamı: suda çekilecek görüntüler (Barış ve takım).

### Mission Readiness (takım işi, kod dışı)
- 6 sayfalık TDR, site, "Engineering in Action", poster, mülakat, sistem değerlendirmesi.
- `ARCHITECTURE.md`, `sistem-raporu.md` ve test/simülasyon sonuçlarımız TDR'nin "kanıta dayalı"
  kısmı için hazır malzeme.

---

## 9. El kitabı çıkınca bakılacak sorular

1. Task 1: ENTRY ve EXIT şamandıraları nasıl tanınıyor (mavi ışık mı)? Siyah = sönük ışık mı?
   Raporlanacak bilgiler neler?
   Her kırmızı ve yeşilin yanından geçmek şart mı, yoksa geçilenlerin doğru tarafta olması
   yeter mi? Task 5 isteğiyle kesilen geçiş kaldığı yerden mi, ENTRY'den mi sürmeli? "En yakın, tam yan hizada" kuralı 2027'de de geçerli mi?
2. Task 2: "doğru renkteki" polyform şamandıra nereden öğreniliyor? Sürat nasıl puanlanıyor?
   Pinger frekansı ve yayın biçimi?
3. Task 3: bölme ölçüleri; "yanaşmış" sayılmanın şartı; su hedefi ne kadar su istiyor;
   raketbol nasıl teslim ediliyor?
4. Task 4: su teslimatı tam olarak ne (püskürtme mi, bırakma mı)? Şekil teknenin neresinde?
5. RoboCommand 2027: hakemden tekneye mesajlar nasıl geliyor (kıyı bilgisayarı üzerinden mi)?
   Otonomken kıyıdan bilgi alma yasağı nasıl değişiyor?
6. Mission Badge seviyeleri ve puanları; görev puanları.
7. Proof of Readiness: iki kapı seti belli (Primer s. 11, 23 Aralık); video süresi ve son teslim
   tarihi.
8. İki tekne kuralları: giriş, süre, IVC 2027'de nasıl puanlanıyor?
9. Parkurda GPS düzeltmesi: 2026'da internet/LTE düzeltmesi yasaktı, ama "operasyon
   çadırındaki ekipman" serbestti. **Çadırda kendi RTK baz istasyonumuz** serbest mi?
   (Serbestse GPS kayması sorununu büyük ölçüde çözer.)

---

## 10. Ayrıntılı yorumlar (Barış'ın soruları, 6 Kasım)

Hepsi el kitabı çıkmadan önceki **yorum ve tahmin**. Dayanaklar: 2027 Primer'ın metni ve
çizimleri, 2026 el kitabındaki benzer görevler (2026 Task 3 hız parkuru, Task 4 ikmal, Task 5
marina, Task 6 ses), RobotX belgeleri ve RobotX'in geçmiş yıllardaki görevleri.

### Task 3: alttaki 1, 2, 3 numaralı kutular ne? Su ve top nerede atılıyor?

- Çizimde iki şey var:
  - **Sağdaki dikey iskele:** marinanın üstten görünüşü; üç bölme, her birinde renk
    göstergesi (yeşil/kırmızı nokta) ve beyaz bir çubuk. Çubuk büyük olasılıkla bölmedeki
    "bina", yani Docking Bay Structure.
  - **Alttaki yatay sıra:** 1, 2, 3 numaralı, her birinde **iki kare (iki pencere)** ve altında
    renkli nokta olan üç yapı.
- RobotX yanaşma yapısı tam olarak bu: **iki pencereli bir bina** (pencereler LED panel),
  tabanında bölmeye bakan bir **renk göstergesi**, önünde **su hedefi** (21×28 cm ağızlı bidon,
  akış sensörüyle). Alttaki kutular bu binaların **önden görünüşü** gibi duruyor.
- Ama renkler tutmuyor: sağda yukarıdan aşağı yeşil-kırmızı-kırmızı, altta 1-2-3 sırasıyla
  kırmızı-yeşil-kırmızı. Hiçbir bakış yönü bunu eşlemiyor. İki okuma var:
  1. Çizim yalnız örnek, renkler özensiz; alttaki sıra aynı üç binanın önden görünüşü.
  2. Alttaki sıra **başka bir iskelede** üç numaralı hedef. Görev metnindeki (c) "kaynakları
     başka bir yere teslim et" kısmı bunlar olabilir.
- **En olası yerleşim:**
  - "Yangını söndürme" (Advanced) **yanaştığın bölmenin içinde**: bölmedeki binanın
    penceresi kırmızı yanıyor ve tekne, burnu binaya dönük, yakından (1–2 m) önündeki su
    hedefine püskürtüyor. Metin de "yanaştıktan sonra yangını söndür" diyor.
  - Disruptive'deki su ya da top teslimatı ise **başka bir yerde**: "distractor" bir teknede.
    Hangi tekne olduğunu pencerenin ikinci rengi söylüyor. Bu tekneler alttaki numaralı yapılar
    ya da marinadaki numaralı tekneler olabilir.
- **Donanım sonucu:** su topu tekneden **ileriye** nişan almalı. Hedef 1–2 m'de ve teknenin
  yüksekliğine yakın (bidonun ağzı). 2026'da şartı "hedefe en az 3 saniye kesintisiz ve görünür
  su" idi. Top da büyük olasılıkla ya bir deliğe ya da teknenin içine atılıyor (2026: topu
  teknenin içine bırakmak da kabuldü).

### Task 1: renkler değişirse ne yapmalıyız? Başlangıcı nasıl buluruz? Yolu nasıl çizeriz?

**Kural büyük olasılıkla geçtiğin anda geçerli.** Bir şamandıranın hangi tarafından geçtiğine,
yanından geçtiğin anda yanan rengine göre bakılır.
- Önünde ve solunda kalacak bir yeşil, sen geçmeden **kırmızıya dönerse** artık onu **sağında**
  bırakman gerekir. Geri dönmek gerekmez: **o şamandıranın öbür tarafından dolanacak şekilde
  yolu yeniden çizersin**.
- Zaten geçtiğin bir şamandıranın rengi değişirse büyük olasılıkla önemi yoktur. (El kitabında
  bakılacak.)
- Yani istenen davranış "**renkleri canlı izleyip yolu sürekli yeniden planlamak**". Bizim
  planlayıcı her 0,25 s'de yeniden planlıyor; eksik olan, renk değişince haritadaki rengin de
  hemen değişmesi. Şimdiki harita rengi son 15 görülmenin çoğunluğuyla belirliyor; bu, ışığın
  değiştiği yerde yavaş kalır.

**Advanced'de "EXIT değişir":** büyük olasılıkla çıkış olarak işaretli şamandıra (çizimde mavi)
başka bir şamandıraya geçiyor. Tekne yeni çıkışı görüp hedefini değiştirmeli.

**Başlangıç (ENTRY) nasıl bulunur?**
- "Doğru ENTRY ve EXIT noktalarını bul ve raporla" deniyor; yani adaylar arasında
  seçmek gerekiyor.
- Çizimde giriş ve çıkış şamandıralarının ışığı **mavi**. Büyük olasılıkla mavi =
  giriş/çıkış. Belki yanıp sönme deseni de bir şey söylüyordur.
- **Strateji:** alana girmeden önce kenarından bakıp bütün ışıklı şamandıraları renkleriyle
  haritaya almak (bizim kalıcı harita bunu zaten yapıyor; ihtiyaç olursa Search ile çevresini
  taramak). Sonra:
  - **ENTRY** = bize yakın taraftaki mavi,
  - **EXIT** = alanın öbür ucundaki mavi.

**Yol nasıl çizilir?**
- Kapı yok, her şamandıra tek başına bir yan kısıtı koyuyor: **yeşil soldan, kırmızı sağdan**
  kalacak.
- Bizim A* planlayıcı bunu **sanal duvarlarla** yapabilir. Kanal kapılarında kullandığımız
  duvarların aynısı:
  - Her yeşilden gidiş yönünün **soluna**, her kırmızıdan **sağına** doğru birkaç metrelik bir
    duvar çizilir. Böylece A* yeşili ancak sağından, kırmızıyı ancak solundan geçebilir.
  - Siyahlar (sönük) sıradan engel.
  - "Gidiş yönü" ENTRY'den EXIT'e doğru.
- Ortaya çıkan yol, kırmızı-yeşil çiftlerini doğal olarak "kapı" gibi kullanır. Renk değişince
  duvar öbür tarafa geçer, yol da kendiliğinden yeniden çizilir.

### Task 2: akustik pinger nedir, nerede olur? Görev tam olarak ne?

- **Pinger:** su altına asılan, belli aralıklarla kısa ses darbeleri (genelde 25–40 kHz,
  insan kulağının üstünde) yayan küçük bir cihaz. Ses suyun içinde yayılır, havadan duyulmaz.
- **Nerede:** büyük olasılıkla **numaralı RoboBuoy'ların (1, 2, 3) altında**, bir iple asılı.
  Lacivert yuvarlak şamandıra değil. Gerekçe: Advanced'de çıkış "pingeri çalışan şamandıranın
  yanından", Disruptive'de başlangıç ve bitiş "yalnız pingerle bulunur"; aday başlangıç/bitiş
  şamandıraları da çizimdeki 1, 2, 3. Yalnız biri ya da ikisi açık olur.
- **Çizimdeki görev akışı:** tekne 3 numaralının (tepesi yeşil) yanından başlıyor; oklar
  yukarı çıkıp **lacivert şamandıranın etrafından** dolanıyor ve aşağı iniyor. Yani lacivert
  bu örnekte "doğru renkteki hedef". Kırmızı, sarı, siyah, yeşil, beyaz diğer renk
  seçenekleri ya da engeller.
- **Seviyeler:**
  - Core: yeşil başlangıç → doğru renkteki hedefin etrafında tur → alandan çık.
  - Advanced: aynısı, ama çıkış pingeri çalışan numaralı şamandıranın yanından.
  - Disruptive: başlangıç da bitiş de yalnız pingerle bulunuyor; şamandıralar gözle ayırt
    edilemiyor.
- **"Doğru renk" nereden öğreniliyor?** Yazılmamış. Disruptive'de "atanan hedef" deniyor;
  büyük olasılıkla RoboCommand söylüyor. 2026'da tur yönünü yanındaki renk göstergesi
  söylüyordu.
- **Teknede ne gerekir?** Su altında en az 2, tercihen 3–4 **hidrofon** (su altı mikrofonu),
  hızlı bir örnekleyici (≥200 kHz) ve sinyal işleme. Sesin hidrofonlara varış zamanı farkından
  (TDOA) **yön** bulunur. Tekne hareket ettikçe birkaç yön kesiştirilerek **konum** bulunur.
  Ciddi bir donanım ve yazılım işi; RobotX takımları bunu yapıyor.

### Task 5: kırmızı daire toplanma alanı mı? Çizimde tekne ondan kaçıyor gibi.

- Haklısın, çizimde tekne kırmızı kesikli dairenin **etrafından dolanıp uzaklaşıyor**.
  Kırmızı ok da dairenin merkezinden dışarı çıkıyor.
- Metin ise Core için "isteneni bırakıp **istenen GPS noktasında toplan**" diyor. Çizim
  metinle tam uyuşmuyor. İki okuma var:
  1. Çizim genel bir "beklenmedik görev değişikliği" resmi: tekne yolunu bırakıp başka yöne
     gidiyor. Daire yalnızca bir bölge örneği.
  2. Kırmızı daire **yeni ilan edilmiş, kaçınılacak bir tehlike bölgesi**, ok da bölgenin
     **hareket yönü** (örneğin sürüklenen bir tehlike). Tekne de o anki görevini bu bölgeden
     kaçınarak sürdürüyor. Bu, ileri seviyelerdeki bir senaryo olabilir.
- Bizim için ikisi de ucuz: GPS noktasına gitmek DriveTo, bir bölgeden kaçınmak da A*'a bir
  daire engel eklemek. Asıl iş **RoboCommand'dan mesaj almak** ve **görevi kesip yenisine
  geçmek**.

### Task 4: teslimat teknelerinin yerleri verilecek mi, yoksa kendimiz mi bulacağız?

- Metin: RoboCommand "bir ya da birkaç tekneye su götür" mesajı gönderiyor; tekneler
  yelkenlerindeki **şekilden** (artı, daire, kare, üçgen) tanınıyor. Konum verileceği
  yazılmıyor.
- 2026'da ikmal tekneleri "parkurun her yerine demirlenmişti" ve takımlar onları **kendileri
  bulup yerlerini raporluyordu**. 2027'de de büyük olasılıkla mesaj "**üçgen tekneye su**"
  diyecek, yeri söylemeyecek.
- **En iyi strateji:** tekneler koşu boyunca zaten etrafta. Kalıcı haritamız, diğer görevleri
  yaparken gördüğü her coroplast tekneyi **şekliyle birlikte** haritaya almalı. Mesaj
  geldiğinde tekne "üçgen nerede?" diye haritaya bakar ve doğrudan gider. Haritada yoksa
  arar. Bu, açılıştan itibaren kalıcı harita kararımızın tam karşılığı.
- **Teslimatın kendisi** (2026'ya göre): teknenin yanındaki şekle **en az 3 saniye
  kesintisiz, görünür su** püskürtmek. Su topu yana ya da ileri nişan alabilmeli; tekne de
  hedefin yanında **yerinde durabilmeli** (station keeping, Primer'ın listesinde var).

### Mission Badge (rozet) nedir? Neden üçünde de aynı üç görev var? Task 5 ile ilişkisi ne?

- **Görevler** tek tek seviyelerine göre puanlanıyor. **Rozet** ise **tek bir koşuda** belli
  bir görev bileşimini belli seviyelerde tamamlayınca verilen ek bir başarı. Sıralamaya katkı
  yapıyor.
- Üç rozetin üçü de aynı üç görevi istiyor: **Safe Passage (Task 1) + Navigate the Marina
  (Task 3) + Dynamic Response (Task 5)**. Ama her biri için "**önceden belirlenmiş seviye**"
  diyor ve seviyeleri henüz vermedi. Büyük olasılıkla fark seviyelerde. Örnek (tahmin):
  - **Assessment and Discovery** (keşif: görme, kaçınma): Task 1 yüksek seviyede, marina ve
    Task 5 temel seviyede.
  - **Automated Logistics Support** (lojistik: yanaşma, teslimat): marina yüksek seviyede
    (yangın, teslimat).
  - **Dynamic Tasking** (dinamik görev: RoboCommand'a cevap): Task 5 yüksek seviyede.
- **Task 5 ile bağlantı:** Task 5 Advanced'de RoboCommand koşunun başında "**şu rozeti yap**"
  diyor. İki tekne o rozetin görev bileşimini **birlikte** tamamlamak zorunda; örneğin biri
  Safe Passage'ı, öbürü marinayı yapar. Disruptive'de bu istek tekneler başka işlere
  başladıktan sonra geliyor: planı koşu ortasında değiştirmek gerekiyor.
- Yani rozetler hem bir puan kalemi hem de Task 5'in ileri seviyelerinde **hakemin verdiği
  görevin kendisi**. Görev yöneticimiz "rozet X = şu görevler, şu seviyelerde" bilgisini
  tutmalı ve iki tekne arasında paylaştırabilmeli.

### Task 1 şamandıraları: hepsi aynı mı, ışık mı renk göstergesi mi? (çizimler büyütülerek)

- **Gövde hepsinde aynı:** beyaz RoboBuoy piramidi, yüzünde siyah sembol (parkur yerleşiminde
  elmas; Task 1 çiziminde daire çizilmiş, büyük olasılıkla özensizlik). Yani "farklı tip
  şamandıra" yok; **fark tepedeki ışıkta**.
- **Tepede yeşil, kırmızı ve mavi olanların etrafında ışın çizgileri var (yanıyor); "siyah"
  olanlarda yok (sönük).** Metin de "RED, GREEN, and BLACK (OFF)" diyor: siyah = **ışığı
  kapalı**.
- **Light Beacon (ışıklı işaretçi) oldukları neredeyse kesin:**
  1. **Mavi** var; Color Indicator mekanik kanatlı, yalnız kırmızı/yeşil gösterebiliyor.
  2. **"Sönük" (OFF)** durumu var; renk göstergesinin sönük hali yok, ışığın var.
  3. RobotX'te Light Beacon'lar Task 1 RoboBuoy'larında kullanılıyor; Color Indicator ise
     başka görevlerde ve yanaşma yapısının tabanında.
  4. Renkler **koşu sırasında değişiyor** (Advanced/Disruptive): LED işaretçi Wi-Fi'den anında
     değiştirilebiliyor; mekanik göstergede servo dönüyor, daha yavaş.
- **İki mavi farklı çizilmiş:** girişteki (ENTRY) mavinin ışınları var, çıkıştakinin (EXIT)
  yok. İki çizimde de böyle. Okumalar: çizim özensizliği; ya da ikisi farklı davranıyor
  (biri yanıp sönüyor, biri sabit; ya da çıkış henüz "açılmamış"). Advanced'de "çıkış
  değişiyor" dendiği için çıkışın sonradan yanan/değişen mavi olması akla yatkın. **El kitabında
  bakılacak.**
- **Algılama için sonuçları:**
  - YOLO'ya **tek sınıf "RoboBuoy"** (sembol türüyle: elmas/daire/harf) öğretip, **ışık
    durumunu ayrı** bulmak daha sağlam: kutunun üst kısmındaki işaretçi bölgesinin rengi ve
    parlaklığı → kırmızı / yeşil / mavi / sönük. Renk değişince model yeniden eğitilmez.
  - Işık **yanıp sönebilir** (işaretçinin yazılımı yanıp sönme hızını ayarlayabiliyor). Tek
    karede "sönük" görünen bir yeşil aslında yanıp sönüyor olabilir. Karar birkaç karelik
    (≈1–2 s) pencerede verilmeli: "bu sürede hiç yandı mı, hangi renkte?"
  - Gün ışığında LED rengi soluk görünür; işaretçinin üstündeki siyah şapka bunun için.
    Kamera pozlaması ve renk eşikleri gerçek ışıkla (ya da RobotX'in yayımladığı malzemeyle
    yapılmış bir örnekle) denenmeli.
