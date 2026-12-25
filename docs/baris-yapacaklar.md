# Barış'ın yapacakları (benden beklenenler)

Kodda ya da simülasyonda varsaydığımız, ama gerçeğini Barış'ın vermesi, ölçmesi ya da yapması
gereken her şey burada. Barış "benden beklenen ne var?" diye sorunca Claude bu listeyi özetler.
Bir madde bitince silinir (geçmişi git'te); Claude her adımda yeni maddeleri ekler.

Son güncelleme: 25 Aralık 2026. (31 Ekim'den kalan `open-items.md` kaldırıldı; hâlâ geçerli maddeleri
buraya taşındı, tamamı `git show 83cbabb:docs/open-items.md`.)

## 1. Sıradaki işler

- [ ] **Dışarıda (Azure), kayıt açık:**
  - Radyoyla uzaklık: GCS'de CSV işaretli, tekneden uzaklaş; `gcs/logs/`'taki dosyayı Claude okur.
  - GPS uydu sayısı ve doğruluğu; Cube'un yanında GPS beslemesi.
  - **ZED pusulası:** tekneyi 4 yöne çevir, telefonla karşılaştır. Şamandıralar pusulayla
    konumlanıyor: 10 m'de 8° hata 1,4 m yana kayma demek.
  - **GPS kayması:** tekne hiç kıpırdamadan 10 dakika. Simülasyon ±2,5 m varsayıyor; tur yarıçapları,
    iki teknenin evde 5 m'si ve RoboCommand'a giden konumlar buna bağlı.
  - Harita (`only:=sensors`): gördüğü nesneler doğru yerde mi?
- [ ] **Dümen servoları takılınca:** `motor_test.py --only steer`; gerçek açı aralığını ölç (simülasyon
      1100 = 45° sol, 1900 = 45° sağ varsayıyor).
- [ ] **AUTO'dan önce:** Mission Planner'da `RC2_DZ` 0 → 30 (yoksa kumandanın en küçük oynaması dümeni
      geri alır).
- [ ] **AGX Orin:** `tekne-bilgisayari-kurulumu.md` §5.1'deki komutların çıktısı (en önemlisi
      `cat /etc/nv_tegra_release`). Hocaya sor: hangi JetPack, sistem dahili diskte mi NVMe'de mi, hangi
      adresten bağlanıyor, silinmemesi gereken bir şey var mı?

## 2. Readiness videosundan önce çözülecekler

- [ ] **Acil durdurma 2026 kuralına uymuyor (el kitabı 5.2.3):** uzaktan acil durdurmanın vericisi
      kapanınca ya da pili çıkınca itici gücü 2 s içinde kesilmeli; hakem pili çıkarıp dener. Bizde röle
      kapalıyken kumanda kapanırsa röle **açılıyor** (alıcı kanal 7 = 2011 gönderiyor; teknede denendi).
      Aynı bölüm: uzaktan acil durdurma **kendi frekansında, ayrı bir bağlantı** olmalı; güç, düğme sıfırlanmadan
      geri gelmemeli; motorlara dur komutu vermek yetmez, güç kesilmeli. Ayrıca kumanda kapanınca itiş %0 olmalı,
      yani otonom koşuda da kumanda açık kalacak (2026 alışkanlığımız kapatmaktı).
      2027 Primer readiness için "Kill Switch System" ve "Remote Control System Compliance" foto/videosu istiyor,
      ayrıntısı yok. Sorular: **teknede kırmızı düğme ve kumandadan ayrı bir uzaktan acil durdurma var mı**
      (yoksa alınacak, kargo süresi var), 2026'da kontrol nasıl geçildi? Sonra: alıcının failsafe ayarında
      kanal 7 = röle kapalı. (Barış, 25 Aralık: ayar işi sonraya.)
  - O zamana kadar kural: röle kapalıyken kumandayı kapatma; tekneye dokunmadan önce itici bataryasını
    çıkar. Programı Ctrl+C ile kapatmak röleyi kapatmaz (karar: yeterli).
- [ ] Thor ya da USB kablosu sürüş sırasında giderse Cube son PWM'i tutar: Cube'da küçük güvenlik betiği
      ertelendi, suya inmeden yeniden konuşulacak.
- [ ] Pervaneler takılı, tekne bağlıyken suda düşük güçte itme yönü; sonra iskele testi.
- [ ] **Çekim:** gerçek tekne suda iki kapıdan otonom geçer. Kod hazır (`mission:=readiness`). Primer
      s. 11: kırmızı direk solda, yeşil sağda; kapı 1,8–3 m (3 m kurun), kapılar arası 7,6–30 m (8–10 m
      kurun), tekne ilk kapıdan en az 1,8 m önde. RobotX 2026'nın çekim kuralı (bizimki yayımlanmadı):
      tek çekim, kesintisiz, en çok 5 dk, İngilizce ya da altyazılı, başta okul ve takım adı.
- [ ] Ayrıca foto/video: acil durdurma, kumanda, çeki koşumu, pervane korumaları.
- [ ] Karar: haritadaki GPS kayması düzeltmesi (D8) readiness'ta da açılsın mı? (Şimdilik yalnız 2027
      görevinde; kayıtlarda readiness haritasını da iyileştirdi.)

## 3. Takvim ve takım işleri

- [ ] **Bütün başvuru teslimleri: 13 Ocak 2027, 23:59 ABD Doğu (14 Ocak 07:59 Türkiye).** TDR, site, poster
      (Technical Design Display), Engineering in Action, araç formu, batarya belgeleri, demografi, tişört.
      Tanıtım videosu 2027 listesinde yok. Proof of Readiness ayrı bir teslim, portalda yeri henüz yok:
      RoboNation'a sorulacak (yer, tarih, iki tekne için de gerekli mi).
- [ ] Araç formu için: gövdeler 2026'dakiyle aynı mı, yeni mi?
- [ ] Takım kodu (`team_id`) RoboCommand'da ne olacak? GCS'de şimdilik "TEAM"; tekne kodları Azure S1,
      Marine S2.
- [ ] 2027 el kitabı ya da RoboCommand 2027 yayımlanınca haber ver
      (`git -C ~/Downloads/robocommand pull`). Bakılacak sorular: §7 ve `roboboat-2027.md` §9.

## 4. Donanım

- [ ] **Radyo frekansı ve şifre:** şimdiki 922–928 MHz yalnız Türkiye'de kısa deneme için. Yarıştan önce
      ABD kuralına göre frekans, kanal sayısı ve güç; sonra şifre. Şifre depoya yazılmaz (depo açık).
- [ ] Ubiquiti: teknelerin ve GCS'nin IP adresleri, ağ adı. Şimdilik GCS 192.168.1.10, Azure .11,
      Marine .12; portlar 15600/15601/15602 (`usv_nodes/config/boats/*.yaml`, `telemetry_bridge.yaml`).
- [ ] GCS bilgisayarı: önerilen **Ubuntu** (radyo ve GCS orada denendi). Windows yedek: suya çıkmadan bir kez
      orada da aç (gerçek Windows'ta denenmedi).
- [ ] Marine'de `motor_test.py` (Azure'da sağ ön ve sağ arka kanalları 2026 ayarına göre tersti).
- [ ] Teknenin kendi ZED'inin (S/N 39364399) pusula kalibrasyonu, Windows'ta ZED Sensor Viewer; sonra
      teknede `GOOD` mu? Azure'da şimdilik S/N 38590495 takılı.
- [ ] **ZED'in sudan yüksekliği (şerit metre, iki teknede de):** su yüzeyinden sol merceğin ortasına;
      simülasyonda 0,25 m varsayıldı. GPS anteninin yüksekliğini de aynı anda ölç (modelde 0,68 m).
- [ ] Gövde merkezleri arası: çizim 0,52 m, STL 0,60 m; modelde 0,52. ZED ve GPS anteni teknenin orta
      çizgisinde mi? (Öyle kabul edildi.)
- [ ] **Adım 8:** Marine'de iki ZED2i aynı AGX Orin'de: FPS ve GPU yükü. Kaldırmazsa taret kamerasında
      derinliksiz ya da Logitech Brio.
- [ ] **Adım 7 için iki soru:** taretin sıfırlama için limit anahtarı var mı? `atis_sistem.py`'de
      `cleanup()` servoları 0'a çekince kalan toplar düşüyor mu?
- [ ] Hidrofon (Task 2 ileri seviyeler, pinger): alınacak mı? Azure'a 3D LiDAR gelecek mi? (İkisi de
      şimdilik yokmuş gibi.)
- [ ] İsteğe bağlı: eski sistemin bir koşusundan telemetri CSV'si (uzun düz gidişli). Simülasyonun ileri
      direnci 14 Ekim videosundan ayarlandı (1680 PWM'de 1,28 m/s); doğrulanır.

## 5. Veri seti ve etiketleme

Veri işi durdu (Aralık); devamı suda çekilecek görüntüyle. Teknenin filmi yeter:
`svo_export.py --every 1.0`.

- [ ] **Sınıf adları `ws/src/usv_core/usv_core/classes.py`'dekiyle aynı olmalı** (alfabetik). Yeni model
      gelince `perception.yaml`'daki `class_names` da değişir. Başka ad kullanırsan haber ver.
- [ ] `just_green`, `just_red`: marinanın yalnız gösterge silindiri. `indicator_*`: Task 2'nin göstergeli
      numaralı şamandırası, ikisi tek kutu.
- [ ] Işıklar: kırmızı/yeşil 1 s yanık 1 s sönük; sönük kare `beacon_off`.
- [ ] **RoboBuoy kutusu beyaz panelin bittiği yerde biter** (karar 21 Aralık): alttaki renkli taban
      girmez. Bütün karelerde aynı kural.
- [ ] Task 1 RoboBuoy'larında elmasın içinde numara olabilir (2026 yarışmasında vardı): veri setinde ikisi
      de olsun, gövde + ışık yine `beacon_*`.
- [ ] Marina penceresi: YOLO tek başına mı, YOLO (bina) + OpenCV renk okuması mı? Önerim ikincisi. LED
      panel kamerada patlayıp beyaz görünüyor mu, dene.
- [ ] RoboBuoy'a ZED derinliği: kutunun ortası şamandıranın neresine denk geliyor (şimdi 0,24 m
      varsayıldı, `OBJECT_RADIUS_M`)? Gerçek şamandırayla ölçülecek.

## 6. Kararını beklediklerim

- [ ] GCS sağ tık "For USV 2..." ne için kullanılacak?
- [ ] Rozette öbür tekneye giden görev bu teknenin planından da çıksın mı? (Koşu kısalır; el kitabı
      çıkınca. Kodda küçük bir değişiklik: Barış, 15 Aralık.)

## 7. El kitabında bakılacaklar

- [ ] Task 1: bir şamandırayı yanlış taraftan "geçmek" hangi mesafeye kadar sayılıyor? EXIT nasıl yer
      değiştiriyor (Advanced/Disruptive)? Arama buna göre yazılacak.
- [ ] Task 2: hedef renk nereden öğreniliyor, tur yönü, "alandan çık" neresi, süre nasıl puanlanıyor?
      (Şimdilik lacivert, saat yönünün tersi, START'ın yanından çıkış.)
- [ ] Task 5: RoboCommand rally'yi iki tekneye aynı noktaya mı gönderiyor? İstek bir görevin son
      bacağında gelirse görev bitirilebilir mi?
- [ ] Rozet: iki tekne farklı görevlerini yapınca sayılıyor mu? İstekten önce yapılmış görev sayılıyor
      mu? (Şimdi: hakemin istediği görev sıfırdan yapılıyor.)
- [ ] Çadırda kendi RTK baz istasyonumuz serbest mi?

## 8. Simülasyonda varsaydıklarımız (el kitabı ya da sen düzeltirsen değişir)

- 2027 parkuru Primer görselinden, ölçek 0,08 m/piksel tahmin; Task 1 rastgele alanı 30×22 m.
- RoboBuoy panel tepe genişliği, elmas eni, köşe işaretçileri; Task 4 levhası 60 cm, şekil 40 cm;
  Task 4 teknelerinin şekilleri; marina iskelesinin sudan yüksekliği.
