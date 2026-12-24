# Barış'ın yapacakları (benden beklenenler)

Kodda ya da simülasyonda varsaydığımız, ama gerçeğini Barış'ın vermesi, ölçmesi ya da yapması
gereken her şey burada. Barış "benden beklenen ne var?" diye sorunca Claude bu listeyi özetler.
Bir madde bitince işaretlenir ya da silinir; Claude her adımda yeni maddeleri ekler.

Son güncelleme: 24 Aralık 2026.

## Veri seti ve etiketleme
- [ ] **Sınıf adları simülasyondakiyle aynı olmalı** (`ws/src/usv_core/usv_core/classes.py`,
      liste alfabetik). Veri setinde başka ad kullanırsan haber ver, ikisini eşitleriz.
  - 2026'dan: `buoy_black|green|red|yellow`, `digit_1..3`, `indicator_green|red`, `plus`,
    `pole_green|red`, `triangle`.
  - 2027 eklenenler: `beacon_red|green|blue|off` (RoboBuoy gövdesi + ışık tek sınıf; sönük de
    etiketlenmeli), `buoy_blue`, `buoy_white` (Task 2 Polyform), `circle`, `square` (Task 4
    şekilleri; artı = `plus`, üçgen = `triangle`).
  - `window_red|green|blue|off` (marina pencereleri): simülasyonun çıktı adı. YOLO + OpenCV
    yolunu seçersek veri setine pencere değil **bina** sınıfı girer (ör. `dock_building`);
    karar senin.
- [ ] Yanıp sönen ışıklar: kırmızı/yeşil 1 s yanık 1 s sönük; sönük karelerdeki RoboBuoy'lar
      `beacon_off` diye etiketlenirse model gerçeği öğrenir.

- [ ] **RoboBuoy kutusu beyaz panelin bittiği yerde biter** (karar 21 Aralık): şapkadan beyaz
      panelin altına kadar; alttaki renkli taban kutuya girmez (2027'de rengi ve şekli belli
      değil). Bütün karelerde aynı kural; eski etiketler tabanı katıyorsa düzelt.
- [ ] **Task 1 RoboBuoy'larının üstündeki numaralar:** RobotX 2026 şartnamesinde panel düz siyah
      elmas; yarışmada elmasların içinde beyaz numara vardı (0–9, dört yüzde aynı). RoboBoat 2027'de
      hangisi olacağı belli değil: veri setinde ikisi de olsun, gövde + ışık yine `beacon_*`. 2026'nın
      `digit_1..3` sınıfı bu numaralara takılıyor mu, modelde bak.

## Algılama kararları ve ölçümler
- [ ] Marina penceresi ve bölme göstergesi için yöntem: YOLO tek başına mı, YOLO (bina) +
      OpenCV renk okuması mı (`~/Downloads/drone_color.py` deneyimi)? Önerim ikincisi.
- [ ] LED panelin kamerada nasıl göründüğünü dene (patlayıp beyaz görünüyor mu, pozlama).
- [ ] RoboBuoy'a ZED derinliği: kutunun ortası şamandıranın neresine denk geliyor (şu an
      0,24 m varsayıldı, `OBJECT_RADIUS_M`)? Gerçek bir şamandırayla ölçülecek.
- [ ] **ZED'in sudan yüksekliği (şerit metre, iki teknede de):** tekne sudayken su yüzeyinden sol
      merceğin ortasına. 0,18 m yazılıydı, yarışma gölünün fotoğrafları 0,19–0,28 m gösteriyor;
      simülasyonda 0,25 m varsayıldı (`fake_perception.yaml`, `camera_mount_m`). GPS anteninin yüksekliğini de
      aynı anda ölç (ZED'in 0,50 m üstü demiştin, modelde sudan 0,68 m).
- [ ] **GPS kayması (önemli; open-items 4f):** tekne iskelede dururken 10 dakikalık konum kaydı.
      Simülasyonun varsayımı (σ 1 m, ~60 s) Gazebo kayıtlarında ±2,5 m'ye, dakikada 2 m'ye kadar
      gezinme demek (thorough_s4/s5); pay, tur yarıçapı, iki teknenin evde 5 m'si, marina
      renklerinin haritada kayması ve RoboCommand'a giden konumlar buna bağlı.
- [ ] Karar: haritadaki GPS kayması düzeltmesi (D8) readiness'ta da açılsın mı? (Şimdilik yalnız
      2027 görevinde; kayıtlarda readiness haritasını da iyileştirdi.)

## Donanım
- **Bilinen, şimdilik böyle kalıyor (Barış, 23 Aralık): röle kendiliğinden açılabilir.** Röle
      anahtardan kapatılıp sonra kumanda kapanırsa (ya da bağlantı koparsa) alıcı kayıtlı değerlerini
      gönderir, kanal 7 = 2011, ve Cube röleyi açar (teknede denendi). Kural: röle kapalıyken kumandayı
      kapatma, tekneye dokunmadan önce itici bataryasını çıkar. Testte sorun çıkarsa çözüm: otonom
      sürerken röle kapanınca otonom sürüş de dursun, GCS'ten yeniden başlatılsın.
- [ ] **Bu düzen 2026 acil durdurma kuralına uymuyor (24 Aralık bulundu; el kitabı 5.2.3):** uzaktan acil
      durdurmanın vericisi kapanınca ya da pili çıkınca itici gücü 2 s içinde kesilmeli; hakem pili çıkarıp
      dener. Ayrı bir uzaktan acil durdurma yoksa readiness çekiminden önce çözülecek. İlk denenecek:
      alıcının failsafe ayarında kanal 7 = röle kapalı. Sorular: kırmızı düğme ve ayrı uzaktan acil durdurma
      var mı, 2026'da kontrol nasıl geçildi?
- Programı Ctrl+C ile kapatmak PWM'leri 1500 yapar, **röleyi kapatmaz** (karar: yeterli).
- [ ] Dümen servolarını takınca `motor_test.py --only steer`; AUTO'dan önce Mission Planner'da `RC2_DZ`
      0 → 30 (yoksa kumandanın en küçük oynaması dümeni geri alır).
- [x] Thor'da `boat.launch.py`'nin tamamı ve kayıt (24 Aralık, içeride, bataryasız).
- [ ] Kumandanın sol çubuğu bırakılınca 1528'de kalıyor (1500 olmalı): yayı ya da trim ayarı?
- [ ] **Dışarıda (Azure):** GPS, pusula, harita, 10 dakikalık duran GPS kaydı.
- [ ] **AGX Orin:** `tekne-bilgisayari-kurulumu.md` §5.1'deki komutların çıktısı (en önemlisi
      `cat /etc/nv_tegra_release`). Hocaya sor: hangi JetPack ile flash etti, sistem dahili diskte mi
      NVMe'de mi, hangi adresten bağlanıyor, içinde silinmemesi gereken bir şey var mı?
- [ ] Marine'de `motor_test.py` (Azure'da sağ ön ve sağ arka kanalları 2026 ayarına göre tersti).
- [ ] Teknenin kendi ZED'inin (S/N 39364399) pusula kalibrasyonu, Windows'ta ZED Sensor Viewer;
      sonra teknede `GOOD` mu diye bakılacak. Azure'da şimdilik S/N 38590495 takılı.
- [ ] **Adım 8:** Marine'de iki ZED2i aynı AGX Orin'de: FPS ve GPU yükü ölçümü. Kaldırmazsa
      taret kamerasında derinliksiz ya da Logitech Brio.
- [ ] **Adım 7 için iki soru:** taretin sıfırlama için limit anahtarı var mı? `atis_sistem.py`'de
      `cleanup()` servoları 0'a çekince kalan toplar düşüyor mu?
- [ ] Hidrofon (Task 2 ileri seviyeler, pinger): alınacak mı? Karar verilmedikçe pinger
      simüle edilmiyor.
- [ ] Azure'a 3D LiDAR gelecek mi? (Şimdilik yokmuş gibi gidiyoruz.)
- [ ] Ubiquiti: teknelerin ve GCS'nin IP adresleri, ağ adı. Şimdilik GCS 192.168.1.10, Azure
      .11, Marine .12; portlar 15600/15601/15602 (`usv_nodes/config/boats/*.yaml`,
      `telemetry_bridge.yaml`).
- [ ] GCS bilgisayarı: Windows mu Ubuntu mu? (GCS ikisinde de çalışır; Windows'ta RFD
      pyserial ile.) Ana makinede bir kerelik `~/gcs-venv` kurulumu (`gcs/README.md`).
- [ ] GCS bilgisayarında seri port izni (gerçek RFD takılınca, bir kerelik): `sudo usermod -aG dialout $USER`, sonra oturumu kapatıp aç. Yoksa GCS "RFD açılamadı: Permission denied" der.
- [ ] RFD doluluğu: iki tekne + drone aynı kanalda 0,3 s telemetriyle ölçülecek (gerçek
      telsizlerle).

## RoboCommand
- [ ] Takım kodu (`team_id`, el kitabında verilir; GCS'de şimdilik "TEAM") ve tekne kodları
      (şimdilik Azure S1, Marine S2).
- [ ] RoboBoat 2027 protokolü yayımlanınca: `git -C ~/Downloads/robocommand pull` ve haber ver.

## Takvim ve takım işleri
- [ ] **Bütün başvuru teslimleri: 13 Ocak 2027, 23:59 ABD Doğu (14 Ocak 07:59 Türkiye).** TDR, site, poster
      (Technical Design Display), Engineering in Action, araç formu, batarya belgeleri, demografi, tişört.
      Tanıtım videosu 2027 listesinde yok. Proof of Readiness ayrı bir teslim, portalda yeri henüz yok:
      RoboNation'a sorulacak (yer, tarih, iki tekne için de gerekli mi).
- [ ] Readiness çekimi, RobotX 2026 kuralları (RoboBoat 2027'ninki çıkmadı; parkur çizimi aynı): tek çekim,
      kesintisiz, en çok 5 dk, İngilizce ya da altyazılı, başta okul ve takım adı.
- [ ] **Proof of Readiness videosu** (Ocak 2027): gerçek teknenin suda iki kapı setinden otonom
      geçişi. Gerçek tekne işi (Faz 7) buna göre öne alınmalı.
      Kod hazır (`mission:=readiness`, `ready_s2` temiz). Primer s. 11: kırmızı direk solda, yeşil
      sağda; kapı 1,8–3 m geniş (3 m kurun), kapılar arası 7,6–30 m (8–10 m kurun), tekne ilk
      kapıdan en az 1,8 m önde. Ayrıca foto/video: acil durdurma, kumanda, çeki koşumu, pervane
      korumaları.
- [ ] Mission Readiness belgeleri (TDR, site, poster, "Engineering in Action").
- [x] **Faz 7, AGX Thor kurulumu** (23 Aralık'ta yapıldı: `tekne-bilgisayari-kurulumu.md`).
- [ ] El kitabı sorusu: iki tekne rozetin farklı görevlerini yapınca rozet sayılıyor mu? Aynı
      koşuda rozet isteğinden önce yapılmış görev sayılıyor mu? (Şimdi: hakemin istediği görev,
      yapılmış olsa da sıfırdan yapılıyor.)
- [ ] El kitabı sorusu: Task 5 isteği ("anında cevap") bir görevin son bacağında gelirse görev
      bitirilebilir mi? (badge_s8: Task 2 bitmesine ~15 s kala bırakıldı, sonra baştan yapıldı.)
- [ ] El kitabı açıklanınca: rozette öbür tekneye giden görev bu teknenin planından da çıksın mı?
      (badge_s1/s2: Azure Task 1'den sonra kendi planındaki marinayı da yaptı; çıkarsa rozet ve
      koşu daha hızlı biter. Kodda küçük bir değişiklik: Barış, 15 Aralık.)
- [ ] GCS sağ tık "For USV 2..." ne için kullanılacak? (Barış söyleyecek)
- [ ] Veri setine marinanın yalnız gösterge silindiri: etiketler `just_green`, `just_red`
      (koddaki adlar bunlar; başka ad verirsen söyle, `usv_core/classes.py` değişir).
- [ ] 2027 el kitabı (1 Aralık'ta hâlâ yoktu) çıkınca `docs/roboboat-2027.md` §9'daki sorulara bakmak (ör. çadırda kendi
      RTK baz istasyonumuz serbest mi?).

## El kitabında bakılacaklar (Adım 11b'den)
- [ ] Task 1: bir şamandırayı yanlış taraftan "geçmek" hangi mesafeye kadar sayılıyor? (fleet_s5:
      12–16 m uzaktan geçiş hakemimizde yanlış sayıldı.)
- [ ] Task 1: EXIT nasıl yer değiştiriyor (Advanced/Disruptive)? Arama buna göre yazılacak.
- [ ] Task 5: RoboCommand rally'yi iki tekneye aynı noktaya mı gönderiyor?
- [ ] Task 2: hedef renk nereden öğreniliyor, tur yönü, "alandan çık" neresi, süre nasıl
      puanlanıyor? (Şimdilik lacivert, saat yönünün tersi, START'ın yanından çıkış.)

## Simülasyonda varsaydıklarımız (el kitabı ya da sen düzeltirsen değişir)
- 2027 parkuru Primer görselinden, ölçek 0,08 m/piksel tahmin; Task 1 rastgele alanı 30×22 m.
- RoboBuoy panel tepe genişliği, elmas eni, köşe işaretçileri; Task 4 levhası 60 cm, şekil
  40 cm; Task 4 teknelerinin şekilleri; marina iskelesinin sudan yüksekliği.

## Her adımda
- [ ] Verdiğim test komutlarını çalıştırıp çıktıyı göndermek, sonra commit ve push.
