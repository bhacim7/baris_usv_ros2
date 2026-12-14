# Claude için notlar (usv_ros2)

Barış'ın insansız deniz aracı (İDA) yazılımı: eski kod ROS 2 Jazzy'ye taşınıyor. Simülasyon
Docker içinde (Gazebo Harmonic + VRX), gerçek tekneler Jetson. Hedef: RoboBoat 2027
(18 Şubat 2027), iki tekne: **Azure** (AGX Thor) ve **Marine** (AGX Orin, atış sistemi).

## Önce oku
- `docs/roboboat-2027.md`: güncel iş; §6 tekneler ve haberleşme, §8 yol haritası (Adım 1–8)
- `docs/daily-startup.md`: günlük komutlar (ana makine / container), test ve kayıt
- `docs/ARCHITECTURE.md`: mimari, konular, servisler, kararlar
- `docs/open-items.md`: bekleyenler
- `docs/sistem-raporu.md`: kodun haritası, veri akışı

## Durum (1 Aralık 2026)
- 2026 görev çalışması durdu (Task 1–2 simülasyonda çalışıyor, Proof of Readiness videosu
  için duruyor). TEKNOFEST kodu donmuş; altın testler koruyor, dokunma.
- Adım 1 (isim alanları) bitti: commit `bb16137`. Düğümler `/azure/...` altında; Gazebo koşusu
  temiz (FINISHED 245 s, temas yok).
- Adım 2 (tekne profilleri) bitti: commit `4cf5496`. `ws/src/usv_nodes/config/boats/`,
  `usv_core/boat.py`.
- Adım 3 bitti: commit `bce266c`. Parkur `roboboat_2027` (2026 Task 1–2),
  `start:=readiness|competition`, `mission:=readiness`.
- Adım 4a bitti: commit `8bffdca` (RoboBuoy, ışıklar, rastgele Task 1 alanı).
- Adım 4b bitti: commit `338b325` (marina, pencere ışıkları, Primer yerleşimi).
- Adım 4e bitti: commit `a7575b1` (Task 4 şekilli tekneler). Pinger simüle edilmedi.
- Adım 5a bitti: commit `2195062` (iki hatlı GCS bağlantısı, `telemetry_bridge`).
- Adım 5b bitti: GCS depoda (`gcs/gcs.py`, ROS'suz, PySide6; iki tekne paneli, Ubiquiti +
  RFD). GCS'yi Claude çalıştıramaz (PySide6 yalnız Barış'ın `~/gcs-venv`'inde).
- Konum düzeltmesi (11 Kasım): VRX park modeli gerçek parka göre 76 m kuzeyde, 35 m batıdaydı
  (Barış GCS haritasında yarımadanın GB köşesinden ölçtü). Parkur dosyalarındaki `origin`
  27.366566, -82.450768 oldu. Tek noktadan ölçüldü; commit `9868469`. Eski kayıtlar eski origin'le (27.367256, -82.451120).
- Adım 5c bitti: commit `f3de9fe` (`usv_interfaces/TaskRequest`, GCS komutu `task`).
- Adım 5d bitti (`5382a12`): `gcs/robocommand/` (RoboBoat 2026 resmi protobuf, TCP, heartbeat/hız
  köprüsü, kural denetleyen sahte sunucu, GCS kutusu). MQTT taşıması 2027 el kitabı isterse. Veri yolu: tekne → GCS → Ethernet →
  RoboCommand.
- Adım 6a bitti: `usv_core/mission.py` (görev yöneticisi). Readiness eski `RoboBoatRun`'da
  donduruldu (yalnız video).
- Adım 6b bitti (`a385769`): navigatör `mission:=roboboat_2027` ile görev yöneticisini
  kullanır, `task_request`'i dinler, sıradakiler GCS'de.
- Adım 6c bitti (`d63c1d4`): `rally`, `hold`, HOME (yerinde durma bandı 2/4 m, Gazebo'da iyi).
- Adım 6d bitti (`9d6531f`): rapor yolu tekne → GCS → RoboCommand.
- Adım 6e (1/2) bitti: Gazebo'da iki tekne (`boats:=azure,marine`; `usv_azure`, `usv_marine`
  siyah). RTF tek tekne %68, iki tekne %34. Eski launch'lar açık kalırsa Gazebo titrer
  (daily-startup §14).
- Adım 6e (2/2) bitti (`95fe6b5`): paylaştırma (`usv_core/allocation.py`). Adım 6 tamam.
- GCS günlük düzeni bitti (`6370cf6`). GCS ekranı (`b17488d`) ve iç anahtarları, yorumları
  (`54719b6`) İngilizce.
- Yol haritası gözden geçirildi (14 Kasım): sıradaki Adım 9 Task 1 (Gazebo), sonra 10 marina
  Core, 11 Task 5 Core, 12 Task 2 Core, 13 tam koşu. Gerçek tekne (Faz 7) Barış'ın sınavlarından
  sonra; yetişmezse video eski kodla.
- Adım 9 (Task 1) başladı (1 Aralık): kararlar ve parçalar docs/roboboat-2027.md Adım 9. 9a
  bitti (beacon ışığı, `usv_core/safe_passage.py`, yeni `competition` başlangıcı). 9b
  bitti (`usv_core/side_path.py`). 9c bitti (`0dec9ec`, `usv_core/safe_passage_task.py`; varsayılan
  competition/roboboat_2027). 9d: `ws/tools/safe_passage_report.py`; ilk koşudan düzeltmeler
  (Placer, 4 m çember; `5c2d27d`). sp2_* koşuları: ikisi temiz, l7 dışarıdan dolandı → haritada kayma
  düzeltmesi (D8, R3.5; yalnız 2027 görevinde; `5b00236`); sp3_* üçü temiz, Core tamam. 9e
  (Advanced/Disruptive; `419af65`) ölçüldü: dört koşu bitti, temas 0, yalnız `sa_l9`'da bir
  şamandıra yanlış tarafta. Task 1'in açıkları: docs/roboboat-2027.md Adım 9 sonu.
- 2 Aralık: EXIT aramada bir deneme ölçülüp geri alındı (fark yok; el kitabını bekler). Kalıcı
  araçlar: `ws/tools/dev/passage_replay.py`, `ws/tools/dev/passage_sim.py` (A/B için kodu ayrı
  bir klasöre kopyala: araçlar `ws/src`'yi kendi yerlerinden bulur).
- Adım 10 (marina Core) başladı (2 Aralık): kararlar docs/roboboat-2027.md Adım 10. 10a
  (`usv_core/marina_model.py`, `start:=marina`; `61ba454`). 10b+10c yazıldı
  (`usv_core/marina_task.py`; `a3b7bb3`); mr_s1/mr_s2'den düzeltmeler (`2a6f4f2`). 10d:
  `ws/tools/marina_report.py`; mr2_s1/mr2_s2 temiz (sapma 0,02/0,12 m, temas yok). Marina Core
  tamam (`full_s2`: Task 1 + marina art arda temiz). Adım 11 (Task 5 Core) başladı: kararlar
  docs/roboboat-2027.md Adım 11; 11a yazıldı (rally 15 s, task5 plandan çıktı, bölmede kesilme
  ertelenir, `ws/tools/rally_report.py`); `rally_s1` temiz: Task 5 Core çalışıyor. Adım 11b
  (iki tekne, tekneler arası haberleşme; Task 5'in iki tekneli tarafı): parça 1 telemetride
  `kd` + `peers` topic (`0d88391`, Gazebo'da Marine Azure'u duydu), parça 2 navigator
  `roboboat.start_after` / launch `follow:=task1` (WAIT_PEER) + `ws/tools/fleet_report.py`
  (`096646b`); parça 3: `fleet_s1` (mesaj 0,2 s; Marine'in rally'si kayık harita yüzünden
  şamandıraya çarptı) ve düzeltmeleri (DriveTo `see`, aynı rally noktası, marina yanaşıldıysa
  biter, WAIT_PEER yerinde durur, raporlar, GCS DONE; `52d8033`); parça 4: `fleet_s2`
  marinada çarpıştılar → `roboboat.exclusive` (bir görevde bir tekne, `WAIT:<görev>`), her
  planlayıcı diğer tekneyi engel sayar, rally yol vermesi geri alınır; parça 5: `fleet_s3`
  rally sonrası çarpışma → çok yakın kuralı (4 m ileride: ileri gaz yok), tekneye 3,2 m pay,
  aynı görev yığında tek; parça 6: `fleet_s4` (çarpışma önlendi; Azure Task 1'de süre doldu,
  Marine rally'de kırmızıya sürttü) → DriveTo see yakın kutuya 1,5 m'den güvenir, launch
  `time_scale` (iki tekne 2,5; 8 Aralık'ta yerine `use_sim_time`); EXIT arama incelendi, kod değişmedi (Azure'u süre
  kesti, arama değil); `fleet_s5` (tam koşu) incelendi: Azure marinada kırmızı bölmeye
  yanaştı (göstergeler renksiz eşleniyor), Task 1'de EXIT aramada kuzeyden dolaştı. Yapılacaklar
  listesi docs/roboboat-2027.md Adım 11b sonunda. 7 Aralık: 1. madde (marina renkle eşleme)
  yazıldı (`1a57b80`); 2–4 incelendi, kod değişmedi (Primer 600 gürültüyle Gazebo'daki sorunu
  gösteriyor: `ws/tools/dev/passage_sim.py 600 0.5 primer`; denenen çareler rastgele alanları
  bozdu; Barış host'ta 60 koşuyla doğruladı: 9/60). 8 Aralık: 5 `use_sim_time` yazıldı
  (Parça 8; `time_scale` kalktı); dur-dön-git için yol tutma (`SideDrive.hold_m`, Parça 8b;
  Primer yanlışlı koşu −%31);
  `fleet_s6` incelendi: Azure task1 temiz (120 s), marina yeşil bölme; Marine EXIT'i alanın
  kuzeyinde aradı, 6 yanlış geçiş (green_b). Yapılacaklar Adım 11b "Parça 8 ölçümü" altında;
  9 Aralık denendi (ileri puanı sınırı, yol yanında bekleme): tutmadı, kod yok. `fleet_s7` (rastgele alan 2):
  iki tekne temiz, marina yeşil; GPU 115 W fark etmedi. 9 Aralık: Adım 12 Parça 1
  (`sprint_task.py`, Task 2 Core) yazıldı; t2_s1, fleet_s8, fleet_s9 koşuldu; 10 Aralık
  düzeltmeleri (just_* sınıfı, START bölgeleri, yalnız task1 sırayla + 5 m) yapıldı; 14 Aralık: bulunan görev yerinin
  öbür tekneye bildirilmesi; fleet_s11 iki tekne task2 tamam; fleet_s12
  (layout 3, Marine ipuçsuz) paylaşım çalıştı.
  Sonra Adım 12.
- Ana makinede ROS'suz bakılacaklar: `ws/tools/safe_passage_report.py`, `ws/tools/dev/replay.py`
  (2027 görevini oynatmıyor). "Bitti" görünen koşuya da kayıttan bak.
- Ana makinede (Claude) çekirdek testleri: `~/gcs-venv/bin/python` (numpy, pytest var; cv2
  yok, gerekirse sahte modülle).
- GCS'yi Claude ana makinede `QT_QPA_PLATFORM=offscreen ~/gcs-venv/bin/python` ile pencere
  açmadan deneyebilir; GCS testleri `~/gcs-venv/bin/python -m pytest gcs/test`.
- Sıra (Barış'la, 11 ve 14 Kasım): Task 1 davranışı → marina Core → Task 5 → Task 2 Core →
  tam koşu; Adım 7-8 donanım hazır oldukça; Task 4 atıştan,
  Task 2 pinger seviyeleri hidrofondan sonra (docs/roboboat-2027.md §8 "Sıra").
- Bilinen: raporda "yeşil 330°" uyarısı GPS/harita kaymasından (R3.5 ertelendi).

## Çalışma şekli (değişmez kurallar)
- Barış'tan beklenenler `docs/baris-yapacaklar.md`'de: veri seti adları, ölçümler, donanım
  soruları, takvim. Yeni bir varsayım ya da Barış'a düşen iş çıkınca oraya ekle. Barış
  "benden beklenen ne var?" diye sorunca o listeyi özetle.
- Türkçe konuş. Kod, yorumlar, commit mesajları ve ROS adları İngilizce.
- **Container'da hiçbir komutu sen çalıştırma.** Barış öğrenmek için kendisi çalıştırır:
  komutları tek tek, kopyalanabilir, nerede çalışacağı (ana makine / container) ve
  "Beklenen:" çıktısıyla ver. Kurulum da yapma.
- `~/usv_ros2` içindeki dosyaları okuyup düzenleyebilirsin. Ana makinede yalnız okuma ve
  saf Python kontrolleri (derleme, `ws/tools/dev/replay.py`) serbest.
- Commit ve push'u Barış yapar; iş bitince `git add` / `git commit` / `git push`
  komutlarını ver. Commit mesajı İngilizce, sonunda `Co-Authored-By` satırı.
- Önce analiz, sonra kod. Tahmin etme, ölç (kayıt + rapor + yeniden oynatma). Kapsamı Barış
  belirler: yol haritasında sıradaki adıma o "geçelim" deyince geç.
- Bir adım bitince ilgili `docs/` dosyasını ve buradaki "Durum" bölümünü güncelle.

## Kısa teknik notlar
- Kod `ws/src`: `usv_core` (saf mantık, ROS'suz, testli), `usv_nodes` (düğümler),
  `usv_sim` (Gazebo, sahte algılama, parkurlar), `usv_interfaces` (mesajlar).
- Konu adları göreli; isim alanı teknenin adı (`sim.launch.py boat:=azure|marine`).
  Parametre dosyalarının anahtarı `/**`.
- Test (container): `cd /ws/src/<paket> && python3 -m pytest test/` (flake8 ve pep257
  dahil; satır en çok 99 karakter).
- Kayıtlar `ws/bags/`; rapor `ws/tools/roboboat_report.py`, yeniden oynatma
  `ws/tools/dev/replay.py` (ROS gerekmez).
