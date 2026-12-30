# Claude için notlar (usv_ros2)

Barış'ın insansız deniz aracı (İDA) yazılımı: eski kod ROS 2 Jazzy'ye taşınıyor. Simülasyon
Docker içinde (Gazebo Harmonic + VRX), gerçek tekneler Jetson. Hedef: RoboBoat 2027
(18–23 Şubat 2027, Nathan Benderson Park), iki tekne: **Azure** (numara 1, AGX Thor) ve
**Marine** (numara 2, AGX Orin, atış sistemi). GitHub: `bhacim7/baris_usv_ros2`.

## Önce oku
- Bu dosyanın "Durum" ve "Çalışma şekli" bölümleri.
- `docs/roboboat-2027.md`: güncel iş. §8 başındaki **"Güncel durum"** özeti, sonra
  adım adım kararlar, koşular ve bulgular (Adım 1–13); §9 el kitabı soruları.
- `docs/baris-yapacaklar.md`: Barış'tan beklenenlerin tek listesi (sıradaki işler, readiness öncesi,
  takvim, donanım, veri seti, el kitabı soruları).
- `docs/tekne-bilgisayari-kurulumu.md`: Thor'un kurulumu baştan sona, teknede bulunanlar, radyolar,
  AGX Orin'de (Marine) izlenecek yol.
- `docs/disari-cikis.md`: karada dışarı çıkış listesi (GPS, pusula, harita, radyo uzaklığı) ve `field_report.py`.
- `docs/daily-startup.md`: günlük komutlar (ana makine / container), iki tekneli koşu, raporlar.
- `docs/ARCHITECTURE.md` (İngilizce): mimari, konular, servisler, kararlar.
- `docs/sistem-raporu.md`: kodun haritası ve veri akışı (§9 gerçek tekne, §10 RoboBoat 2027).

## Durum (30 Aralık 2026)
- **Şu anki iş: Faz 7, gerçek tekne** (`docs/roboboat-2027.md` "Faz 7: AGX Thor"; hedefler §8 "Karar
  (Barış, 14 Kasım)" ve ARCHITECTURE §15). Azure'da (Thor) container, YOLO (28–30 fps), ZED, Orange Cube,
  röle, dört motor (pervanesiz) ve bütün tekne + kayıt (`boat.launch.py`, `daily-startup.md` §16.1)
  karada çalıştı (23–24 Aralık).
- **Radyolar (24 Aralık):** üç RFD900x multipoint ağda; 2 = GCS (ana radyo), 7 = Azure, 6 = Marine
  (`tekne-bilgisayari-kurulumu.md` §4.1). Kendi mesajlarımızla ölçüldü (`radio_test.py`, 25 Aralık):
  her bayt geliyor; GCS'nin %4–8 kaybı bizim okuyucudandı, düzeltildi: satırda sağlama toplamı, baytın üst
  biti = tekne (`gcs_link.LineReader`; `roboboat-2027.md` "Radyo mesajları"). Teknedeki ve GCS'deki kod aynı
  sürüm olmalı. Gerçek radyolarla GCS'de kayıp %0–1; radyo Thor'da ve GCS penceresiyle
  çalıştı (`radyo_1`, `radyo_2`: 288/288 paket). Bekleyen: dışarıda uzaklık.
- **AGX Orin (Marine, 28-29 Aralık):** flash gerekmedi (L4T 39.2.2), imaj `docker/boat-orin.env` ile, 50 W; testler, YOLO
  (1280 modeli 19,5 ms) ve iki ZED birlikte (seyir kamerası 21 fps) tamam; Gazebo bilgisayarda, tekne Orin'de `orin_s1`,
  `orin_s3` temiz. Taretin ZED'i 33281053 (polarize değil): `config/boats/marine.yaml`. 30 Aralık'ta Azure'un
  teknesinde Orange Cube, radyo 6 ve dört motor çalıştı. Kalan: Marine'in kendi Cube'u ve motorları, statik IP (`tekne-bilgisayari-kurulumu.md` §5).
- **Hangi bilgisayarda hangi commit var:** `docs/tekne-bilgisayari-kurulumu.md` §0. Barış'ın attığı çıktıda `Code:` satırını
  görünce tabloyu güncelle.
- **30 Aralık incelemesi:** altı düzeltme (`docs/roboboat-2027.md` "30 Aralık incelemesi"); Thor'da kuru denemede radyo ve acil durdurma çalıştı (`thor_radyo_6`).
- **Görev listesi (31 Aralık):** GCS'de TASK düğmesi; `task_list.py`, `gcs/task_dialog.py` (`docs/roboboat-2027.md` "Görev listesi").
- Pusula filtresinin gecikmesi artık kare hızından bağımsız, ~0,3 s (30 Aralık; 21 fps'te 0,44 s'ydi).
- **Sıradaki (Barış):** dışarıda GPS / pusula / harita, dümen servoları, acil durdurma kuralı. Başvurular 13 Ocak 2027; Proof of Readiness videosu Ocak'ta (günü ve yeri daha belli değil).
  Liste `docs/baris-yapacaklar.md`.
- Simülasyonda 2027 görevlerinin Core seviyeleri iki teknede çalışıyor (son koşular `drift_s1`,
  `drift_s2`, 27 Aralık: temas yok, iki tekne de bölmede; marinaya değmek sorun değil, Barış'ın kararı).
  `fleet_report` yanaşmanın gerçek olup olmadığını göstermez: `marina_report --boat ...` da çalıştırılır.
- 3D LiDAR yok: ikinci el Ouster bozuk çıktı, Fairy 48 yaklaşık 6 Ocak'ta. Sürücüsü tekne imajında (`only:=lidar`,
  `lidar_check.py`; 30 Aralık), haritaya bağlı değil. Simülasyon denemesi ayrı dalda (`lidar-deneme`), birleştirilmedi.
- TEKNOFEST kodu donmuş (`teknofest_*`); altın testler koruyor, dokunma. Readiness koşusu
  (`mission:=readiness`) yalnız Primer s. 11'deki iki kapı: gir, geç, dur (23 Aralık).
- Adımlar ve commit'ler (kısaca): 1 isim alanları `bb16137`; 2 tekne profilleri `4cf5496`;
  3 parkur `roboboat_2027` `bce266c`; 4a/4b/4e 2027 unsurları `8bffdca` `338b325` `a7575b1`;
  5a–5d GCS bağlantısı, GCS, `TaskRequest`, RoboCommand `2195062` `f3de9fe` `5382a12`;
  6a–6e görev yöneticisi, rally/HOME, raporlar, iki tekne, paylaştırma `a385769` `d63c1d4`
  `9d6531f` `95fe6b5`; 9 Task 1 (`419af65`); 10 marina Core (`a3b7bb3`, `2a6f4f2`, `1a57b80`);
  11 Task 5 Core (rally); 11b iki tekne haberleşmesi (`0d88391`, `096646b`, `52d8033`);
  12 Task 2 Core (`sprint_task.py`); 11c iki teknede rozetler, kesişme kuralları, kademeli
  başlangıç, marina renkleri (14–21 Aralık; son commit `32cf387`).
- Konum düzeltmesi (11 Kasım): parkur `origin` 27.366566, -82.450768 (`9868469`); daha eski
  kayıtlar eski origin'le (27.367256, -82.451120).
- Bilinen sınırlar (hepsi `docs/roboboat-2027.md` §8 özetinde): Task 1 EXIT araması el kitabını
  bekliyor; GPS kayması (Gazebo ±2,5 m) haritayı kaydırıyor, görevler kameraya göre düzeltiyor;
  evde iki tekne 3,3 m'ye kadar yaklaşabiliyor; rozet bir görevin son bacağında gelirse görev
  baştan yapılıyor (el kitabı sorusu).

## Çalışma şekli (değişmez kurallar)
- Türkçe konuş. Kod, yorumlar, commit mesajları ve ROS adları İngilizce.
- **Hiçbir kurulumu, hiçbir container komutunu Claude çalıştırmaz.** Barış öğrenmek için kendisi
  çalıştırır: komutları **tek tek**, kopyalanabilir, nerede çalışacağı (ana makine / container)
  ve **"Beklenen:"** çıktısıyla ver. Kurulum da yapma. GCS'yi (GUI) açma.
- Commit ve push'u Barış yapar; iş bitince `git add -A && git commit -m "..." -m
  "Co-Authored-By: ..."` ve `git push` komutlarını ver. Commit mesajı İngilizce.
- Komut sırası (container): önce `colcon build` (usv_nodes testleri kurulu `usv_core`'u
  kullanır), sonra `usv_core`, sonra `usv_nodes` testleri.
- Barış "kodlarda düzenleme yapma / sadece incele" derse yalnız analiz; "devam edelim" deyince
  düzeltme. Önce analiz, sonra kod. Tahmin etme, ölç (kayıt + rapor + yeniden oynatma). Kapsamı
  Barış belirler.
- Barış'a düşen her yeni iş ya da varsayım `docs/baris-yapacaklar.md`'ye. "Benden beklenen ne
  var?" diye sorunca o listeyi özetle.
- Bir adım ya da koşu incelemesi bitince `docs/roboboat-2027.md`'ye (ilgili adımın altına) ve
  gerekirse buradaki "Durum"a yaz.
- Kullanıcının e-postası gizli; çıktıyı dosyaya yönlendiren (`>`) komut verme. Depo **herkese açık**:
  takım üyelerinin adları, e-postalar, radyo şifresi yazılmaz.

## Ana makinede Claude'un yapabildikleri
- `~/usv_ros2` içindeki dosyaları okuyup düzenlemek; salt okuma komutları.
- Saf Python testleri `~/gcs-venv/bin/python` ile (numpy, pytest var; flake8, cv2 ve ROS
  yok: stil kontrolünü elle yap, asıl kontrol container'daki `test_flake8`). `usv_core` `cv2` ve `yaml` içe aktarır: geçici bir klasörde boş bir `cv2.py` ve
  `/usr/lib/python3/dist-packages/yaml`'a bir bağ (`ln -s`) aç, `PYTHONPATH` ile ver:
  `cd ws/src/usv_core && PYTHONPATH=<klasör> ~/gcs-venv/bin/python -m pytest test -q
  --ignore=test/test_golden_compare.py --ignore=test/test_golden_legacy.py
  --ignore=test/test_planner.py --ignore=test/test_flake8.py --ignore=test/test_pep257.py
  --ignore=test/test_copyright.py` (altın testler ve stil container'da). Stil: satır ≤ 99,
  docstring ilk satırı noktayla biter ve ardından boş satır (D205/D400), tek tırnak; içinde
  kesme işareti olan metin çift tırnakla (Q003), girintili devam yorumu yok (E114/E116).
- Kayıt analizi (`ws/bags`, ROS'suz): `ws/tools/*_report.py` (`fleet_report`,
  `safe_passage_report`, `marina_report`, `rally_report`), `ws/tools/dev/replay.py`,
  `passage_replay.py` (Task 1), **`task_replay.py`** (marina, Task 2, marina kare renkleri;
  kullanım dosyanın başında), `bag_read.py` (konuları elle okumak), `ws/tools/bag_log.py` (düğümlerin
  günlüğü: tekne kayıtlarında ve 25 Aralık'tan sonraki simülasyon kayıtlarında var; eskilerde
  görevin ne düşündüğü yeniden oynatmayla görülür).
- GCS testleri `~/gcs-venv/bin/python -m pytest gcs/test`; GCS'yi pencere açmadan
  `QT_QPA_PLATFORM=offscreen` ile denemek mümkün, ama GUI'yi Barış kullanır.

## Kısa teknik notlar
- Kod `ws/src`: `usv_core` (saf mantık, ROS'suz, testli), `usv_nodes` (`navigator`,
  `heading_source`, `mapper`, `telemetry_bridge`; yalnız teknede `perception`, `fc_bridge`), `usv_sim` (Gazebo, sahte algılama, parkurlar,
  `sim.launch.py`), `usv_interfaces` (mesajlar), `usv_gz_plugins` (gövde kaldırma kuvveti).
  GCS `gcs/` (ROS'suz, PySide6), RoboCommand `gcs/robocommand/`.
- Konu adları göreli; isim alanı teknenin adı (`/azure/...`, `/marine/...`). Parametre
  dosyalarının anahtarı `/**`. 2027 ayarları `ws/src/usv_nodes/config/navigator.yaml`
  `roboboat.*`; tekne profilleri `config/boats/*.yaml`.
- Navigator `competition` parametresi: `teknofest` ya da `roboboat`; simülasyon parkur
  dosyasının `classes`'ından seçer (`golcuk_2026_10_14` TEKNOFEST, `roboboat_2027` RoboBoat).
  navigator.yaml'da eski TEKNOFEST / 2026 ayarları (task_order, debris, hint.*) bilerek duruyor.
- Simülasyonda bütün düğümler Gazebo saatiyle (`use_sim_time`); kayıtlardaki zaman Gazebo
  saniyesi. İki tekneyle Gazebo ~%34 hızda.
- Test (container): `cd /ws/src/<paket> && python3 -m pytest test -q` (flake8 ve pep257
  dahil).
- Kayıtlar `ws/bags/<ad>` (git'e girmez). İki tekneli koşu ve rapor komutları
  `docs/daily-startup.md` §6.6.
