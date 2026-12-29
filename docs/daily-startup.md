# Günlük Çalışma Rehberi

Bilgisayarı açtıktan sonra ortama girmek, simülasyonu açmak, ölçüm almak ve günü kapatmak için
gereken her şey. Komutları yukarıdan aşağı sırayla çalıştır. Terminale yapıştırma kısayolu:
`Ctrl + Shift + V`. Son güncelleme: 25 Aralık 2026.

Hızlı yol:
- Her gün: **1 → 2** (açılış, container).
- Kod değiştiyse: **3** (derleme ve testler).
- Tekne (Thor): **16**, bütün tekne tek komutla **16.1**. Radyolar bu bilgisayarda: **6.8**.
- Simülasyon: **6.6** iki tekneli RoboBoat 2027 koşusu (GCS ve rapor),
  **6.1a** tek tekne Task 1, **6.1b** readiness (video), **5** Gölcük (TEKNOFEST,
  donmuş), **7** kayıt ve analiz.

---

## 0. Önce bil: hangi komut nerede çalışır

| Satır başı | Neredesin | Burada ne yapılır |
|---|---|---|
| `baris@...` | Ana makine (Ubuntu) | `docker ...`, `git ...`, dosya düzenleme |
| `ubuntu@...:/ws$` | Container'ın içi | `ros2 ...`, `colcon build`, `pytest`, Gazebo, RViz, rapor araçları |

- `ros2: command not found` görürsen ana makinedesin; container'a gir (2. bölüm).
- `docker: command not found` görürsen container'dasın; ana makine terminaline geç.

| Yer | Ne var |
|---|---|
| `~/usv_ros2` | ROS 2 projesi (git deposu, GitHub: `bhacim7/baris_usv_ros2`) |
| `~/usv_ros2/ws` | Container'da `/ws`. Aynı klasör, iki adres |
| `~/usv_ros2/ws/src` | Paketler (container'da `/ws/src`) |
| `~/usv_ros2/ws/tools` | Rapor araçları (7. bölüm): `fleet_report.py` (iki tekne), `safe_passage_report.py`, `marina_report.py`, `rally_report.py`, `roboboat_report.py`, `map_report.py`, `run_report.py`; `bag_log.py` (kayıttaki günlük), `radio_test.py` (6.8); teknede kullanılanlar 16'da; `dev/` yeniden oynatma |
| `~/usv_ros2/ws/bags` | Kayıtlar, rapor resimleri, harita dosyaları. Git'e girmez |
| `~/usv_ros2/docs/roboboat-2027.md` | Güncel iş: 2027 görevleri, yol haritası, her koşunun bulguları (§8 başı: güncel durum) |
| `~/usv_ros2/docs/baris-yapacaklar.md` | Senden beklenenler |
| `~/usv_ros2/docs/sistem-raporu.md` | Bütün sistemin açıklaması: kod, veri akışı, PWM, haritalar, ölçümler, komutlar |
| `~/usv_ros2/docs/ARCHITECTURE.md` | Onaylanmış mimari, kararlar, yol haritası (İngilizce) |
| `~/usv_ros2/docs/tekne-bilgisayari-kurulumu.md` | Thor'un kurulumu, teknede bulunanlar, Orin'de izlenecek yol |
| `~/usv_ros2/gcs` | Yer istasyonu (GCS, ana makinede çalışır; `gcs/README.md`) |
| `~/usv_legacy` | Eski multiprocess kod. Yalnızca başvuru için; içinde değişiklik yapma |

| Paket (`ws/src/`) | Ne |
|---|---|
| `usv_interfaces` | Özel mesajlar ve servisler (`ThrusterPwm`, `NavStatus`, `DetectionArray`, `LandmarkArray`, `SetTask`...) |
| `usv_core` | ROS'suz algoritma kütüphanesi: taşınan eski kod (navigator beyni, tespit, pusula filtresi) + RoboBoat parçaları (`classes`, `world_map`). Altın testler burada |
| `usv_nodes` | Teknenin node'ları: `navigator`, `heading_source`, `mapper`, `telemetry_bridge` (simülasyonda da aynıları), yalnız teknede `perception` (ZED + YOLO) ve `fc_bridge` (Orange Cube); `boat.launch.py` |
| `usv_sim` | Simülasyon: `sim_bridge` (Cube tarafı), `fake_perception` (ZED tarafı), `survey_drive`, parkurlar (`courses/*.yaml`), tekne modeli, `sim.launch.py` |
| `usv_gz_plugins` | Gazebo eklentisi (C++): gövdeden kaldırma kuvveti (`HullBuoyancy`) |
| `usv_learn` | Öğrenme paketi; sistemin parçası değil |

| Parkur (`usv_sim/courses/`) | Ne | Durum |
|---|---|---|
| `golcuk_2026_10_14` | 14 Ekim TEKNOFEST koşusu, videodan kurulmuş | Donmuş: yeni iş yok, yalnızca karşılaştırma |
| `roboboat_2027` | RoboBoat parkuru, Nathan Benderson Park: 2027 parkuru (Primer'a göre; Task 1, marina, Task 2, Task 4 tekneleri) ve Proof of Readiness videosunun iki kapısı (`mission:=readiness`) | Şu anki iş |

---

## 1. Açılış

GRUB menüsünde ok tuşlarıyla **Ubuntu**'yu seç ve Enter'a bas. Varsayılan Windows olduğu için
seçmezsen Windows açılır.

---

## 2. Container'ı başlat ve içine gir

Ana makinede bir terminal aç (`Ctrl + Alt + T`):

```bash
cd ~/usv_ros2
```

```bash
xhost +local:docker
```
Beklenen: `non-network local connections being added to access control list`.
Gazebo, RViz ve `rqt_graph` pencerelerinin açılabilmesi için gerekli; her oturum açılışında
bir kez.

```bash
docker compose up -d
```
Beklenen: `Container usv  Started` ya da `Running`.

```bash
docker compose exec usv bash
```
Beklenen: satır başı `ubuntu@...:/ws$` olur. Artık container'ın içindesin.

Paketlerin yerinde olduğunu doğrula:

```bash
ros2 pkg list | grep usv
```
Beklenen altı satır: `usv_core`, `usv_gz_plugins`, `usv_interfaces`, `usv_learn`,
`usv_nodes`, `usv_sim`. Biri eksikse 3. bölümdeki derlemeyi yap.

### Ek terminal gerektiğinde

Ana makinede yeni sekme aç (`Ctrl + Shift + T`):

```bash
cd ~/usv_ros2 && docker compose exec usv bash
```

Yeni container terminallerinde ROS 2, VRX ve kendi paketlerin kendiliğinden yüklenir;
`source` yazmana gerek yoktur. Tek istisna: başka bir terminalde yeni derleme yaptıysan, açık
kalan terminallerde `source /ws/install/setup.bash` çalıştır.

---

## 3. Derleme ve testler (container içinde)

### Derleme

```bash
cd /ws && colcon build --symlink-install && source install/setup.bash
```
Beklenen: `Summary: 6 packages finished` (uyarı olabilir, `failed` olmamalı). Yalnız iki paket
değiştiyse daha hızlısı: `colcon build --symlink-install --packages-select usv_core usv_nodes`.

Ne zaman gerekir:
- yeni dosya eklendiğinde (node, launch, config, parkur);
- `setup.py`, `package.xml`, `CMakeLists.txt` değiştiğinde;
- mesaj (`.msg`) ya da servis (`.srv`) değiştiğinde.

Ne zaman gerekmez: yalnızca mevcut bir Python ya da YAML dosyasının içi değiştiğinde
(`--symlink-install` sayesinde). Emin değilsen derle; zararı yok.

### Testler

Kodda bir şey değiştiyse commit'ten **önce** üçünü de çalıştır. Kırmızı `FAILED` varsa commit
etme. Paketlerin `test/` klasöründe stil kontrolleri (flake8, pep257) de var; onlar da geçmeli.
**Önce derle:** `usv_nodes` testleri kurulu (`install/`) `usv_core`'u kullanır; derlemeden
çalıştırınca yeni ayarlar "yok" diye düşer.

```bash
cd /ws/src/usv_core && python3 -m pytest test/
```
Beklenen: sonda `... passed, 1 skipped`, `failed` yok (21 Aralık: 940'tan fazla, ~3 dakika).
Altın testler (`test_golden_compare`: eski navigator ile döngü döngü eşitlik) bunun bir kısmı.

```bash
cd /ws/src/usv_nodes && python3 -m pytest test/
```
Beklenen: `failed` yok.

```bash
cd /ws/src/usv_sim && python3 -m pytest test/
```
Beklenen: `failed` yok (1 skipped: telif başlığı kontrolü, baştan kapalı).

Yalnızca bir dosyayı denemek için: `python3 -m pytest test/test_survey.py -v`.

---

## 4. Simülasyon: tek komut, ne açılır

> **İsim alanı (6 Kasım):** düğümler teknenin adıyla çalışır: varsayılan `boat:=azure`, yani
> bütün konular ve servisler `/azure/...` (`/azure/fix`, `/azure/set_manual`). Marine için
> `boat:=marine` → `/marine/...`. Bu değişiklikten (6 Kasım) önceki kayıtlarda konular
> `/usv/...`; rapor ve yeniden oynatma araçları ikisini de okur, ama `ros2 bag play ...
> --topics` ile eski bir kaydı oynatırken `/usv/...` yazmak gerekir.

Her şey tek bir launch ile açılır; `Ctrl + C` hepsini kapatır:

```bash
ros2 launch usv_sim sim.launch.py course:=<parkur> <seçenekler>
```

Sırayla ne olur:
1. `make_course_world.py`, parkur dosyasından dünyayı `/tmp/usv_sim_<parkur>.sdf` olarak üretir.
   Dünya bu yüzden hiçbir zaman parkurdan eski olamaz.
2. Gazebo, `ros_gz_bridge`, `sim_bridge` (Cube: itici, dümen, röle, GPS, hız, FC pruvası),
   `fake_perception` (ZED: pruva, yalpa, tespitler), `heading_source` (`/azure/heading`) ve
   `mapper` (dünya haritası, her zaman açık) açılır.
3. Seçeneğe göre: `navigator`, RViz, `survey_drive`, `ros2 bag record`.

Bir node çökerse 2 saniye sonra kendiliğinden yeniden başlar (teknedeki gibi).

| Seçenek | Varsayılan | Ne yapar |
|---|---|---|
| `course:=` | `golcuk_2026_10_14` | Parkur: `golcuk_2026_10_14` ya da `roboboat_2027` |
| `start:=` | parkurun varsayılanı | `roboboat_2027`: teknenin başladığı yer. `competition` (varsayılan) ya da `readiness` (video kapılarının önü). `marina`: 2. bölmenin 10 m önü (yalnız marina görevi). `competition`: (2027 parkurunun başı: ENTRY'nin 11 m önü, Gazebo (-228,59; 799,82)) |
| `mission:=` | parkurun varsayılanı | `roboboat_2027`: navigatörün koştuğu görev. `roboboat_2027` (2027 görevleri, varsayılan) ya da `readiness` (yalnız iki kapı, video). Yalnız biri verilirse öbürü eşinden gelir: `mission:=readiness` yazmak yeter |
| `boats:=azure,marine` | boş (yalnız `boat:=`) | İki tekne birden Gazebo'da (modeller `usv_azure`, `usv_marine`; ikincisi 6 m sağda), her birinin bütün düğümleriyle |
| `layout:=` | `primer` | `roboboat_2027` Task 1: `primer` (Primer görselindeki gibi) ya da bir sayı (rastgele alan, her sayı başka düzen) |
| `level:=` | `core` | `roboboat_2027` Task 1, rastgele alanda: `core`, `advanced` (EXIT yer değiştirir), `disruptive` (renkler de değişir) |
| `link:=true` | `false` | Teknelerin `telemetry_bridge`'i açılır: GCS'ye UDP (bu bilgisayar) ve sahte RFD (`fake_radio.py`); iki tekne birbirini bu yoldan duyar (6.5, 6.6) |
| `follow:=task1` | boş | `boats:=` ile: ikinci tekne, birincinin bu göreve başlamasını bekler (`WAIT_PEER`; başladıktan `start_stagger_s` 40 s sonra çıkar). `link:=true` ister |
| `no_hints:=marine` | boş | Listelenen teknelere parkurun ipuçları verilmez; görevleri kendisi ya da öbür teknenin paylaştığı yerden bulur |
| `video:=true` | `false` | Her teknenin ZED'inin gördüğü, etiketsiz mp4 (6.7); `video_fps:=15` daha az kare |
| `sun:=morning` | boş | Güneş: `morning`, `noon`, `evening` (6.7) |
| `sky:=cloudy` | boş | Hava: `clear`, `cloudy`, `overcast`, `storm`; `sun:=` ve `sky:=` ikisi de boşsa VRX'in kendi ışığı (6.7) |
| `buoy_base:=mixed` | `turquoise` | RoboBuoy tabanının rengi: `turquoise`, `purple`, `blue`, `pink`, `yellow`, `mixed` (yalnız görüntü) |
| `gui:=false` | `true` | Gazebo penceresi açılmaz (daha hızlı) |
| `paused:=true` | `false` | Duraklatılmış başlar; sol alttaki ▶'e bas |
| `map_drift:=` | yalnız 2027 görevinde açık | Haritada GPS kayması düzeltmesi (D8): `true` / `false` |
| `rviz:=true` | `false` | RViz dünya haritasıyla açılır |
| `navigator:=false` | `true` | Navigator açılmaz; elle sürmek için (6.3) |
| `auto:=true` | `false` | Navigator OTOMATİK modda başlar (Gölcük) |
| `start_task:=...` | parkurun kendi görevi | Navigator başlangıç görevi, ör. `TASK1_STATE_ENTER` |
| `survey:=true` | `false` | Navigator yok; `survey_drive` parkurun ölçüm rotasını sürer (RoboBoat) |
| `seed:=N` | yok (her koşu farklı) | Algılayıcı gürültüsü her koşuda aynı (iki koşuyu karşılaştırmak için) |
| `true_distance:=false` | YAML (`true`) | RoboBoat tespitleri: derinlik mesafe sayılır (eski hal, D2 kapalı) |
| `from_camera:=false` | YAML (`true`) | RoboBoat tespitleri: antenden konumlanır (eski hal, D1 kapalı) |
| `add_radius:=false` | YAML (`true`) | RoboBoat tespitleri: nesnenin ön yüzü, yarıçap eklenmez (D6 kapalı) |
| `lookahead_m:=4.0` | YAML (4,0) | RoboBoat yol izleyicisinin bakış mesafesi (m); kısa = salınım |
| `channel_lookahead_m:=2.5` | YAML (2,5) | Görev 2 kanalında bakış mesafesi (m) |
| `hint_error_m:=3` | yok (kusursuz) | Parkur dosyasındaki ipuçlarını rastgele yönde bu kadar kaydır (kıyıdan göz kararı taklidi; aynı seed aynı yön) |
| `record:=<ad>` | kayıt yok | `/ws/bags/<ad>` klasörüne kayıt. Ad daha önce kullanılmamış olmalı |
| `compass_offset_deg:=8.0` | YAML | ZED pusulası 8° fazla okur (deney) |
| `detect_prob:=0.5` | YAML | YOLO bir nesneyi karelerin yarısında bulur (deney) |
| `max_range_m:=10.0` | YAML | 10 m'den uzağı görmez (deney) |
| `course_east:= course_north:= course_heading:=` | parkur dosyasındaki | Parkuru Gazebo dünyasında başka yere koy (üçü birlikte) |

Marinada pencere, tekne yeşil bölmede 3 s durunca kırmızı yanar. Su isabeti (taret gelene
kadar) elle verilir: `ros2 topic pub --once /azure/sim/event std_msgs/msg/String "{data: fire_out}"`.

Gazebo'da tekneyi bulmak: sol üstteki **Entity Tree**'de `usv_azure`a sağ tık (Marine: `usv_marine`) → **Follow**.
Uzaktaki bir nesneye gitmek: Entity Tree'de sağ tık → **Move to**.

---

## 5. Gölcük parkuru (TEKNOFEST, donmuş)

14 Ekim koşusunun videodan kurulan parkuru. Faz 5'te navigator burada eski kodla
karşılaştırıldı. TEKNOFEST için yeni iş yapmıyoruz; bu bölüm karşılaştırma ve tekrar koşmak için.

### 5.1 Manuelde başlat, sonra otomatiğe al (teknedeki gibi)

```bash
ros2 launch usv_sim sim.launch.py
```
Beklenen: Gazebo açılır, tekne Görev 2 girişinin önünde durur. Navigator **MANUEL** modda,
parkurun görevi `TASK2_START` ile başlar ve saniyede 25 kez 1500 yayınlar (tekne durur).

Ayrı bir container terminalinde otomatiğe al (yer istasyonunun "otonom" komutunun karşılığı):

```bash
ros2 service call /azure/set_manual std_srvs/srv/SetBool "{data: false}"
```
Beklenen: `success=True`; tekne kalkış kontrolünden (GPS ve pruva var mı) geçince sürmeye başlar.

Görev durumu:

```bash
ros2 topic echo /azure/nav_status --once
```

### 5.2 Doğrudan otomatik başlat

```bash
ros2 launch usv_sim sim.launch.py auto:=true
```
Navigator OTOMATİK modda açılır, servis çağrısı gerekmez. Görev 1'den başlatmak için:

```bash
ros2 launch usv_sim sim.launch.py auto:=true start_task:=TASK1_STATE_ENTER
```
Beklenen: Görev 1 kapıları → Görev 2 koridoru → Görev 3 → `FINISHED`.

### 5.3 Yer istasyonu komutlarının karşılıkları

Manuele dön:

```bash
ros2 service call /azure/set_manual std_srvs/srv/SetBool "{data: true}"
```

Görev seç:

```bash
ros2 service call /azure/set_task usv_interfaces/srv/SetTask "{task: TASK2_START}"
```

Acil durum (navigator kilitlenir, aynı döngüde nötr):

```bash
ros2 service call /azure/navigator/emergency_stop std_srvs/srv/Trigger
```

Gerçek acil durumda Cube tarafı da çağrılır (iticiler 1500, röle kapalı):

```bash
ros2 service call /azure/emergency_stop std_srvs/srv/Trigger
```

Acil durumdan çıkış (ARCHITECTURE §9): önce röleyi aç, sonra görevi yeniden seç. Mod korunur.

```bash
ros2 service call /azure/set_relay std_srvs/srv/SetBool "{data: true}"
```

```bash
ros2 service call /azure/set_task usv_interfaces/srv/SetTask "{task: TASK2_START}"
```

### 5.4 Deney koşusu ve rapor

Bir seçenekle koşup kaydet, sonra rapor al (Faz 5.6'daki deneyler böyle yapıldı):

```bash
ros2 launch usv_sim sim.launch.py auto:=true record:=exp_compass8 compass_offset_deg:=8.0
```
`FINISHED` görünce `Ctrl + C`. Sonra:

```bash
python3 /ws/tools/run_report.py /ws/bags/exp_compass8 --reference /ws/tools/golcuk_2026_10_14_reference.yaml --plot /ws/bags/exp_compass8.png
```
Beklenen: görev zaman çizelgesi, her şamandıraya en yakın geçiş (gerçek gövdeden; `+` = boşluk,
`-` = temas), hızlar, video ile karşılaştırma. Resim: `~/usv_ros2/ws/bags/exp_compass8.png`.

---

## 6. RoboBoat parkuru (simülasyon)

Nathan Benderson Park'taki parkur (`roboboat_2027`): 2027 parkuru ve video kapıları aynı
haritada. Varsayılan `start:=competition` + `mission:=roboboat_2027` (2027 görevleri, görev
yöneticisi: plan `task1, marina, task2`, sonra eve dönüş). `mission:=readiness` (ya da
`start:=readiness`) video koşusunu açar: tekne (-189,17; 947,45)'ten batıya bakarak
başlar.

Gölcük'ten farkları:
- Navigator burada RoboBoat beyniyle açılır (`competition: roboboat`, parkur dosyasından).
  Readiness koşusu: `WAIT_START → T1_ENTRY → FINISHED`.
  Elle sürmek ya da ölçüm rotası için navigator kapalı olmalı (`navigator:=false`
  ya da `survey:=true`): açıkken manuel modda sürekli 1500 yayınlar.
- `fake_perception` burada `/azure/buoys` değil `/azure/detections` yayınlar (her kutu
  ölçülmüş haliyle). `mapper` bunlardan kalıcı haritayı (`/azure/map`) kurar.
- Harita sistem açıldığı anda başlar, manuel sürüşte de çalışır.

### 6.1 Parkuru ve haritayı görmek

```bash
ros2 launch usv_sim sim.launch.py course:=roboboat_2027 start:=readiness navigator:=false rviz:=true
```
Beklenen:
- terminalde `boat start x -189.17 y 947.45 heading 270.0 deg` ve
  `fake_perception ready: course roboboat_2027 (roboboat, ... camera targets)`;
- Gazebo'da park, iki kapının direkleri teknenin önünde;
- RViz'de yukarıdan bakış.

RViz'de neyi okuyacağın:
- silindirler harita izleri; soluk olan onaylanmamış (3'ten az görülmüş);
- yazılar tür ve görülme sayısı (`buoy_red x42` gibi);
- mavi ok tekne, mavi çizgi GPS izi (gerçek yol değil).

`Ctrl + C` ile kapatınca harita `/ws/bags/map_roboboat_2027.json` dosyasına yazılır
(`map saved: ... (N landmarks)`). Bu dosya **her koşuda üzerine yazılır**; saklamak istersen
kapattıktan sonra kopyala:

```bash
cp /ws/bags/map_roboboat_2027.json /ws/bags/map_roboboat_2027_<ad>.json
```

### 6.1a RoboBoat 2027 koşusu: Task 1 Safe Passage (Adım 9c)

```bash
ros2 launch usv_sim sim.launch.py course:=roboboat_2027 auto:=true seed:=1 record:=sp_<ad>
```
Beklenen sıra (terminalde): `task1: find` → `approach` → `entry` (saat yönünde tur) →
`entry_circled` → `transit` → `exit` (tersine tur) → `exit_circled` → `task1: done`. Sonra
marina ve Task 2, en sonda tekne eve (HOME) döner. Başka düzen: `layout:=<n>`; seviye
(yalnız rastgele düzende): `level:=advanced`.

Koşudan sonra rapor (tur, yan kuralı, temas; Gazebo'nun gerçek konumundan):

```bash
python3 /ws/tools/safe_passage_report.py sp_<ad> --svg /ws/bags/sp_<ad>.svg
```
Rastgele düzende koştuysan aynı `--layout <n>` (ve `--level`) rapora da verilir.

### 6.1b Readiness koşusu (Proof of Readiness videosu)

2027 Primer s. 11: tekne iki kapıdan otonom geçer, bir şeye çarpmaz. Kapı 1,8–3 m geniş, kapılar
arası 7,6–30 m, tekne ilk kapıdan en az 1,8 m önde başlar. Simülasyonda 2,5 m, 10 m ve 8 m. Geri
dönüş yok: tekne ikinci kapıdan 5 m sonra durur, koşu biter.

```bash
ros2 launch usv_sim sim.launch.py course:=roboboat_2027 mission:=readiness auto:=true record:=ready_<ad>
```
Kayıtta `Phase T1_ENTRY`, `T1_ENTRY: done`, `Run FINISHED`. Sonra Ctrl+C ve Gazebo'nun gerçek
konumundan rapor:

```bash
python3 /ws/tools/roboboat_report.py /ws/bags/ready_<ad>
```
Rapor: aşamalar ve süreleri; her kapı için geçişler (yön, ortadan sapma, gövdenin tamamı direklerin
arasından mı); giriş ve çıkış doğru sırada mı; şamandıralara en yakın geçişler ve temas sayısı;
dümen tablosu (salınım ölçüleri). `--plot /ws/bags/ready_<ad>.png` ile resim: halkalar gerçek
nesneler (hakemin gözü, parkur dosyasından), dolu noktalar teknenin koşu sonundaki **kendi
haritası** (gördükleri; soluk = onaylanmamış). Tekne parkur dosyasını hiç okumaz; tek bildiği
`mission` bölümündeki görev sırası ve ipuçları.

Geri dönüş istenirse parkur dosyasında `roboboat.gates_back: true`. Suda kapıları 3 m geniş, 8–10 m
arayla kurmak en çok payı bırakır. 2026'nın kanalı ve enkaz alanı 23 Aralık'ta parkurdan çıktı
(git `19cac26`); o günden eski kayıtların raporuna o commit'teki parkur dosyasını `--course-file`
ile ver.

**Bir koşuda tekne ne düşündü? (yeniden oynatma, `ws/tools/dev/replay.py`)** Kayıttaki GPS,
pusula, harita ve kamera verisi navigatöre aynı sırayla yeniden verilir; tekne her an hangi
hareketteydi, hangi yolu çizdi görülür. ROS gerekmez, host'ta da çalışır (`cd ~/usv_ros2`):

```bash
python3 ws/tools/dev/replay.py t3d_s1
```
Navigatörün kaydı (aşamalar, `task2: done ...` özeti). Diğer kullanımlar:
`... t3d_s1 moves` (her hareket, ne zaman, sonucu), `... t3d_s1 trace 60 90 --path` (60–90 s
arası her saniye: hareket, konum, komut, yakındaki şamandıralar, çizilen yol),
`... t3d_s1 channel 70 150` (parkur modelinin o anlardaki kanal kapıları),
`... <kayıt> map --map copy_merge_radius_m=3.0` (harita kayıttaki
kamera karelerinden, istenen ayarla yeniden kurulup gerçek parkurla karşılaştırılır).
Açık döngüdür: tekne kayıtta nereye gittiyse oraya gider; kod değiştiyse "yeni kod aynı yerde
ne karar verirdi"yi gösterir, teknenin sonra nereye gideceğini değil.

### 6.1c Parkur modeli: tekne haritadan parkuru tanıyor mu? (R2.2)

Kayıttaki haritada parkur modelini çalıştırıp gerçek parkurla öğe öğe karşılaştırır:

```bash
python3 /ws/tools/course_report.py /ws/bags/survey1_d6
```
`--gps-true` ile aynı tespitler GPS kusursuzmuş gibi yeniden haritalanır (ölçüm zinciri).
Mapper'ın kapanışta yazdığı JSON da verilebilir: `/ws/bags/map_roboboat_2027.json`.
Navigator çalışırken bulduklarını kayda yazar: `Course map: Task 1 gates: 2, ...`.

### 6.2 Ölçüm koşusu: sabit rota + harita kalitesi raporu (R1.6)

Haritanın ne kadar doğru olduğunu ölçmenin yolu bu. `survey_drive`, parkur dosyasındaki
`survey` rotasını Gazebo'nun **gerçek** konumuyla sürer. Rota 23 Aralık'tan beri kısa: iki readiness
kapısı, yerinde 360° dönüş ve kapıların doğusundan başa dönüş, 6 adım. (Önce 2026'nın kanalı,
enkaz alanı, daha önce marinası da vardı, 130–155 m; eski ölçümlerle sayılar karşılaştırılamaz.)
GPS ve pusula yönü etkilemediği için her koşu aynı yoldan gider. `seed:=1` ile gürültü de aynı
olur; böylece bir düzeltmenin öncesi ve sonrası karşılaştırılabilir.

```bash
ros2 launch usv_sim sim.launch.py course:=roboboat_2027 survey:=true seed:=1 record:=survey_<ad> rviz:=true
```
Beklenen:
- `survey_drive: 6 steps on roboboat_2027, starting 8 s after the first true pose`;
- `survey started`, ardından adım adım `step N/6 reached (... m off)`; 3. adımda `turned +36x deg`;
- sonunda `survey done in ... s; holding neutral`.

Bu mesajı görünce `Ctrl + C`. Bir adımda `timed out` yazarsa tekne bir yere takılmıştır; not al.

Rapor (aynı ya da yeni bir container terminalinde):

```bash
python3 /ws/tools/map_report.py /ws/bags/survey_<ad> --plot /ws/bags/survey_<ad>.png
```
Beklenen: birkaç saniye ile bir dakika arası sürer, üç bölüm yazar.

| Bölüm | Ne söyler |
|---|---|
| `1. sightings` | Her tespitin gerçek nesnesine göre hatası. Girdiler (GPS, pusula, mesafe, anten/kamera) tek tek gerçeğe çekilir: `only X fixed` = X düzeltilirse ne kazanılır, `only X wrong` = X tek başına ne kadar hata getirir. `all true` satırı ~0,06 m çıkmalı (aracın kendi kontrolü) |
| `2. inputs` | GPS hatası (alıcı kayması + yaş), pusula hatası dönüş hızına göre, mesafe hatası (ZED gürültüsü + geometri) uzaklığa ve ekran açısına göre |
| `3. map` | Her nesne: bulundu mu, onaylandı mı, hatası, kopyaları; hayalet izler; `TARGET` satırı |

Resimde: solda harita (halkalar gerçek nesneler, noktalar harita, çizgiler hata), sağ üstte
hatanın uzaklığa göre dağılımı, sağ altta her girdinin tek başına getirdiği hata.

Düzeltmeler (R1.7) `fake_perception.yaml`'da açık; eski hali (karşılaştırma için) launch'a
`true_distance:=false from_camera:=false` eklenerek koşulur. Raporun sonunda iki harita var:
`3a` teknenin kendi haritası (mutlak hata, hedef yok: GPS belirliyor) ve `3b` aynı tespitlerin
GPS kusursuzmuş gibi yeniden haritalanması (ölçüm zinciri, `TARGET` satırı burada).
R1.7'den önce alınan kayıtlar (ör. `survey_base`) yeni raporla okunamaz: mesajlara alan eklendi.

Harita ayarlarını yeni koşu yapmadan denemek: rapor `3b` ve `3c` haritalarını kayıttaki
tespitlerden, kurulu `mapper.yaml` ayarlarıyla yeniden kurar; `--map AYAR=DEĞER` ile değiştirilir
(birden çok kez verilebilir). Örnek, D4 ve D5 kapalı:

```bash
python3 /ws/tools/map_report.py /ws/bags/survey_d1d2 --map heading_lag_s=0 --map new_landmark_max_turn_dps=0 --map confusion_ratio=0
```

İlk ölçüm (`survey_base`, 31 Ekim): tespit başına ortalama 2,75 m. Paylar: mesafe 1,74 m
(derinliği mesafe sanmak), GPS 1,01 m (çoğu alıcı kayması), anten/kamera farkı 0,94 m, pusula
0,34 m (dönüşlerde 9°'ye kadar). Ayrıntı ve düzeltme sırası: `ARCHITECTURE.md` §16,
"Map quality".

Bütün düzeltmelerle (`survey1_d6`, 1 Kasım): tespit başına 1,29 m (neredeyse tamamı GPS),
ölçüm zinciri haritası ort. 0,14 m / en fazla 0,30 m (hedef geçti), mutlak harita 1,17 m.

Bilgisayar çok yavaşlarsa: `gui:=false` ile Gazebo penceresiz açılır, RViz'i de açma; ölçüm ve
rapor aynı çıkar.

### 6.3 Elle sürmek

Navigator'sız aç (`navigator:=false`), sonra ayrı bir terminalde komut gönder. `Ctrl + C` ile
bırakınca tekne 0,5 saniye sonra durur (Cube zaman aşımı).

İleri (1680 = navigator'ın seyir PWM'i, ≈1,3 m/s):

```bash
ros2 topic pub -r 20 /azure/thrusters/pwm usv_interfaces/msg/ThrusterPwm "{rear_left: 1680, rear_right: 1680, front_left: 1680, front_right: 1680, steer: 1500}"
```

İleri giderken sağa dön (dümen 1700, sol iticiler biraz fazla):

```bash
ros2 topic pub -r 20 /azure/thrusters/pwm usv_interfaces/msg/ThrusterPwm "{rear_left: 1780, rear_right: 1580, front_left: 1730, front_right: 1630, steer: 1700}"
```

Yerinde sağa dön (sol ileri, sağ geri):

```bash
ros2 topic pub -r 20 /azure/thrusters/pwm usv_interfaces/msg/ThrusterPwm "{rear_left: 1700, rear_right: 1300, front_left: 1700, front_right: 1300, steer: 1700}"
```

### 6.4 Parkuru başka bir yere koymak

Parkur dosyasındaki yeri değiştirmeden denemek için teknenin başlangıç noktasını ve yönünü ver:

```bash
ros2 launch usv_sim sim.launch.py course:=roboboat_2027 start:=readiness navigator:=false course_east:=-189.17 course_north:=947.45 course_heading:=270
```
Launch yerleştirilmiş kopyayı `/tmp/usv_sim_roboboat_2027_placed.yaml` olarak yazar. O koşunun
raporunu alırken `map_report.py`'ye `--course-file /tmp/usv_sim_roboboat_2027_placed.yaml` ekle.
Yer kalıcı olacaksa parkur dosyasındaki `placement` satırı değiştirilir.

Yer seçerken: Gazebo'nun su düzlemi karanın altından da devam eder ve kara alttan görünmez.
Konumları hep **yukarıdan** bakarak (View Angle → üstten) seç. Konum okumak için: Entity
Tree'de modele tıkla → sağdaki **Component Inspector** → Pose.

---

## 6.5 Yer istasyonu bağlantısı (iki hat: Ubiquiti + RFD)

Tekne komutları ve telemetriyi iki hattan birden alır ve yollar (Adım 5a). Simülasyonda
Ubiquiti yerine bu bilgisayardaki UDP, RFD yerine sahte bir telsiz (`fake_radio.py`) var.

```bash
ros2 launch usv_sim sim.launch.py course:=roboboat_2027 gui:=false link:=true
```

Başka bir terminalde (container içinde) metin GCS ile izle ya da komut gönder:

```bash
python3 /ws/tools/gcs_cli.py --udp --rfd /tmp/usv_rfd_gcs watch
python3 /ws/tools/gcs_cli.py --udp --rfd /tmp/usv_rfd_gcs send azure set_manual false
python3 /ws/tools/gcs_cli.py --rfd /tmp/usv_rfd_gcs send azure set_manual true
```

Grafik GCS (`gcs/gcs.py`) ana makinede çalışır; kurulum ve kullanım `gcs/README.md`'de.
`gcs_cli.py` ile GCS aynı anda çalışmaz (ikisi de 15600 portunu dinler).

`watch` ile `send` aynı anda çalışmaz (ikisi de 15600 portunu dinler). Yalnız `--udp` ya da
yalnız `--rfd` vererek her hattı tek başına denersin.

## 6.6 İki tekneli RoboBoat 2027 koşusu (GCS, rozet, rapor)

Adım 11c'nin bütün koşuları (`rally_s*`, `badge_s*`, `thorough_s*`) böyle yapıldı. Container'da:

```bash
ros2 launch usv_sim sim.launch.py course:=roboboat_2027 boats:=azure,marine link:=true follow:=task1 auto:=true record:=<ad>
```
Beklenen: Gazebo'da iki tekne yan yana (Marine siyah, 6 m sağda). Azure hemen Task 1'e başlar;
Marine `WAIT_PEER` bekler, Azure Task 1'e başlayalı 40 s olunca çıkar. Sonra ikisi de marina, Task
2, ev; aynı göreve ikinci tekne birinciden 60 s sonra başlar.

Ana makinede GCS (bir kerelik kurulum `gcs/README.md`):

```bash
~/gcs-venv/bin/python ~/usv_ros2/gcs/gcs.py
```
GCS'de: Ubiquiti işaretli, **Simulation (127.0.0.1)**, RFD işaretsiz, **CONNECT**. Solda Azure,
sağda Marine paneli; haritada iki tekne.
- **Rally (Task 5 Core):** haritada sağ tık → "Judges' rally here..." → GCS seçsin / USV 1 /
  USV 2 / ikisi.
- **Rozet (Task 5 Advanced/Disruptive yorumumuz):** alt çubuktaki RoboCommand kutusunda listeden
  rozeti seç (ör. `badge:assessment`), "Badge mode"da **speed** ya da **thorough**, sonra
  **Judges' task (test)** düğmesi. Tekneler o anki görevi bırakıp rozetin görevlerini yapar.

İki tekne de evde durunca `Ctrl + C` (kayıt kapanır). Rapor:

```bash
python3 /ws/tools/fleet_report.py /ws/bags/<ad>
```
Beklenen: her teknenin görev sırası ve süreleri, iki tekne arası en yakın mesafe (ne zaman, hangi
görevlerde), iki teknenin parkur nesnelerine temasları (`none` olmalı). Rastgele Task 1 alanıyla koştuysan `--layout <n> --level <seviye>` ekle.

Görev görev ayrıntı (rozetle iki kez yapılan Task 1 ayrı ayrı yazılır; iki tekneli kayıtta hangi tekne olduğunu `--boat azure` ya da
`--boat marine` ile söyle):

```bash
python3 /ws/tools/safe_passage_report.py /ws/bags/<ad> --boat azure
```
```bash
python3 /ws/tools/marina_report.py /ws/bags/<ad> --boat marine
```
```bash
python3 /ws/tools/rally_report.py /ws/bags/<ad> --boat azure
```
Tekne bir anda ne düşündü? 25 Aralık'tan sonraki kayıtlarda düğümlerin günlüğü de var (ana makinede
ya da container'da):

```bash
python3 ~/usv_ros2/ws/tools/bag_log.py <ad> --node azure.navigator
```
Daha eskilerde ve ayrıntı için yeniden oynatma (Claude yapar: `ws/tools/dev/task_replay.py`,
`passage_replay.py`).

## 6.7 ZED'in gözünden video ve ışık (`video:=true`, `sun:=`)

Herhangi bir koşu komutunun sonuna eklenir, ör. `video:=true sun:=morning`. `Ctrl + C`'den sonra
video ana makinede `~/usv_ros2/ws/videos/<kayıt adı>_<tekne>.mp4` olur (`record:=` yoksa parkurun
adı; aynı ad varsa `_2`, `_3`). 1280x720, sol mercek, kutusuz; Gazebo yavaş çalışsa da video
teknenin gerçek hızında oynar. Git'e girmez.

- Videoyu açmak (bu bilgisayarda oynatıcı kurulu değil): `firefox <dosya>`.
- Kamera sudan 0,25 m yukarıda (`fake_perception.yaml`, `camera_mount_m`); teknede ölçülünce
  düzeltilecek. Tekne kendi kamerasından gizlidir (gerçek görüntülerde de görünmüyor); öbür
  tekne görünür.
- `sun:=` verilince su, yarışma gölünün fotoğraflarına göre çizilir (uzakta koyu mavi gri, yakında
  siyaha yakın, çırpıntılı); verilmezse VRX'in mavisi.
- Yalnız görüntü: tekne bu görüntüyü kullanmaz, YOLO'yu eğitmek ya da ölçmek için değildir.
- Güneş, parkurun enleminde 20 Şubat'taki yerindedir; suyun görünüşünü (2026'nın dört ZED karesine göre) VRX'in su
  gölgelendiricisinin bir kopyasına biz ekliyoruz (`usv_sim/sun.py`).
- Gökyüzünü de biz çiziyoruz (`usv_sim/sky.py`), su aynı gökyüzünü yansıtır. Hava yalnız
  görüntüdür: rüzgâr, dalga ve tekne aynı kalır.
- `lidar:=azure` (deneme): Azure'da bir RoboSense Fairy 48, sudan 0,8 m, 5° burun aşağı (`lidar_height:=`, `lidar_tilt:=`). Tekne
  onunla sürmez, ne göreceği kaydedilir; rapor: `python3 ws/tools/lidar_report.py <ad>`, yalnız önü: `--where ahead`. `rviz:=true` ile noktaları haritada görünür.
- Olmayanlar: yağmur ve sis, şamandıranın sudaki yansıması, ışıkların yanıp sönmesi (başladığı
  renkte durur), gerçek kameranın pozlaması.

## 6.8 Radyolar bu bilgisayarda, gerçek mesajlarla (`radio_test.py`)

Thor ve ROS gerekmez. Üç RFD'yi bu bilgisayara tak: her birinde **iki anten takılı**, aralarında bir iki
metre, mümkünse ayrı USB girişlerine (üçünü birden zayıf bir çoğaltıcıya takma). 4 ile 6 aynı anda
takılmaz (ikisi de Marine). Tekneler ve GCS kapalı.

Program radyolara ayarlarını sorar (hiçbirini değiştirmez), hangisi GCS, Azure, Marine anlar; sonra üçü
adına konuşur: teknelerin 0,3 s'lik telemetrisi, GCS'nin komutları, onaylar.

```bash
~/gcs-venv/bin/python ~/usv_ros2/ws/tools/radio_test.py --ask
```
Beklenen: üç satır, `GCS: node 1`, `Azure: node 2`, `Marine: node 3`, hepsi `3.00MP`, `air 125`, `20 dBm`.
`no permission` derse: `sudo usermod -aG dialout $USER`, sonra oturumu kapatıp aç (bir kez); hemen denemek
için yalnız o terminalde `newgrp dialout`.

```bash
~/gcs-venv/bin/python ~/usv_ros2/ws/tools/radio_test.py
```
Beklenen: bir dakika sonra her yön için gönderilen, gelen, kayıp, gecikme; komutların onay süresi.

| Neye bak | Ne demek |
|---|---|
| `lost` | `-> GCS` ve `GCS ->` satırlarında 0'a yakın; tekneler arasında birkaç yüzde olabilir (0,3 s sonra yenisi gelir). `longest silence` 2 s'yi geçmesin (`GCS ->` komutları zaten 2 s'de bir) |
| `altered` | Okunan ama değişmiş mesaj: 0 olmalı |
| `commands ... given up on` | 0 olmalı; `at worst` acil durdurmanın en kötü gecikmesini gösterir |

Ölçülenler: `roboboat-2027.md` "Radyo mesajları". Gelen giden her bayt `ws/bags/radio_<tarih>_<saat>.jsonl`.

`--together`: iki tekne hep aynı anda gönderir (en kötüsü). `--long`: koşunun sonundaki en uzun telemetriyle (radyonun bir paketine sığmaz). `--seconds 300`: uzun.

## 7. Kayıt ve analiz

Kayıt için launch'ta `record:=<ad>` yeterli. Hangi konuların kaydedildiği `sim.launch.py`
içindeki `RECORD_TOPICS` listesinde: navigator durumu ve PWM, Gazebo'nun gerçek konumu ve IMU'su
(`/azure/sim/navsat`, `/azure/sim/imu`), GPS, pruva, hız, tespitler, harita; 25 Aralık'tan beri hakem istekleri, raporlar, röle ve düğümlerin günlüğü.

| Araç | Ne için | Örnek |
|---|---|---|
| `run_report.py` | Gölcük koşusu: görevler, temaslar, hızlar, video karşılaştırması | 5.4 |
| `map_report.py` | RoboBoat haritası: hatanın kaynakları, harita kalitesi | 6.2 |
| `roboboat_report.py` | Readiness koşusu (iki kapı) | 6.1b |
| `course_report.py` | Parkur modeli (2026) | 6.1c |
| `fleet_report.py` | İki tekne: görev sırası, en yakın mesafe, temaslar | 6.6 |
| `safe_passage_report.py` | 2027 Task 1: turlar, yan kuralı, temas | 6.1a, 6.6 |
| `marina_report.py` | Marina: hangi bölme, sapma, iskeleye mesafe | 6.6 |
| `field_report.py` | Gerçek teknenin kaydı: sensörlerde kesinti, GPS kayması, pusula, harita, radyo uzaklığı | `disari-cikis.md` |
| `bag_log.py` | Kayıttaki günlük: `--node navigator`, `--bad` (uyarı ve hatalar), `--find <sözcük>` | 6.6, 16.1 |
| `rally_report.py` | Rally: varış süresi, beklerken noktaya mesafe | 6.6 |

Koşuyu RViz'de tekrar izlemek (teknenin haritası koşu sırasında nasıl büyüdü). Üç ayrı container
terminalinde, bu sırayla; kayıt 1 Kasım akşamından sonra alınmış olmalı (`/azure/map/markers`
ondan beri kaydediliyor):

```bash
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id usv_map
```

```bash
rviz2 -d /ws/install/usv_nodes/share/usv_nodes/config/map.rviz
```

```bash
ros2 bag play /ws/bags/t1_<ad> --topics /azure/map/markers
```

Kayıtları elle incelemek:

```bash
ros2 bag info /ws/bags/survey_base
```

```bash
ros2 bag play /ws/bags/survey_base --topics /azure/map /azure/fix
```

- Aynı adla ikinci kez kayıt alınamaz (`already exists`); her seferinde yeni ad ver.
- Kayıtlar ana makinede `~/usv_ros2/ws/bags` altında durur ve git'e girmez.
- Launch dışında elle kayıt: `ros2 bag record -o <ad> /azure/fix /azure/heading`.

---

## 8. İnceleme araçları

| Komut | Ne gösterir |
|---|---|
| `ros2 node list` | Çalışan node'lar |
| `ros2 topic list` | Var olan topic'ler |
| `ros2 topic echo /azure/fix --once` | Bir topic'ten tek mesaj |
| `ros2 topic hz /azure/detections` | Topic'in gerçek yayın hızı (kamera ≈30 Hz) |
| `ros2 topic info /azure/thrusters/pwm` | Mesaj tipi, kaç yayıncı var (birden fazlaysa çakışma) |
| `ros2 param list /mapper` | Bir node'un parametreleri |
| `ros2 param get /mapper merge_radius_m` | Tek parametrenin değeri |
| `ros2 service list` | Var olan servisler |
| `rqt_graph` | Node ve topic'lerin canlı şeması |

---

## 9. Tekne modelini tek başına denemek (isteğe bağlı)

Model ya da fizik değiştiğinde, ROS olmadan yalnızca Gazebo ile:

```bash
export GZ_SIM_RESOURCE_PATH=/ws/src/usv_sim/models:$GZ_SIM_RESOURCE_PATH
```

```bash
gz sim -v 3 /ws/src/usv_sim/worlds/nbpark.sdf
```
Dünya duraklatılmış açılır: ▶'e bas. İkinci terminalde Gazebo'nun kendi komutları:

Teknenin konumu (5 kez, 1 saniye arayla):

```bash
for i in 1 2 3 4 5; do gz model -m usv_boat -p 2>/dev/null | grep -A1 "Pose" | tail -n 1; sleep 1; done
```

Dört iticiye 10 N:

```bash
for t in front_left front_right rear_left rear_right; do gz topic -t /usv_boat/thrusters/$t/thrust -m gz.msgs.Double -p 'data: 10.0'; done
```

Ön iticilerin açısı (rad; + = tekne sola döner; sınır ±0,785):

```bash
for t in front_left front_right; do gz topic -t /usv_boat/thrusters/$t/pos -m gz.msgs.Double -p 'data: 0.5'; done
```

Hepsini durdur:

```bash
for t in front_left front_right rear_left rear_right; do gz topic -t /usv_boat/thrusters/$t/thrust -m gz.msgs.Double -p 'data: 0.0'; done
```

VRX'in hazır simülasyonu (kıyas için): `ros2 launch vrx_gz competition.launch.py world:=sydney_regatta`.
İlk açılışta modeller indiği için pencere birkaç dakika boş kalabilir.

---

## 10. Değişiklikleri kaydet (ana makinede)

Testler (3. bölüm) geçtikten sonra:

```bash
cd ~/usv_ros2 && git status
```

```bash
git add <dosyalar ya da klasörler>
```
`git add .` her şeyi ekler; ne eklediğini bil. Claude bir adım bitince hangi yolların
ekleneceğini ve commit mesajını verir.

```bash
git commit -m "Short English description of the change"
```

```bash
git push
```
Beklenen: `To github.com:bhacim7/baris_usv_ros2.git` ile biten satırlar.

---

## 11. İmajı yeniden derlemek gerektiğinde

`docker/Dockerfile` ya da `compose.yaml` değiştiğinde, ana makinede:

```bash
cd ~/usv_ros2 && docker compose build
```

```bash
docker compose up -d
```
Beklenen: `Container usv  Recreated` ve `Started`.

Container içinde `apt install` ile kurulan paketler kalıcı **değildir**; container yeniden
oluşturulunca gider. Kalıcı olması gereken her paket Dockerfile'a eklenir.

### İmaj kayıt noktası

Çalışan imaja tarihli ikinci bir ad ver (ek disk kaplamaz):

```bash
docker tag usv-ros2:dev usv-ros2:YYYY-MM-DD-aciklama
```

Yeni bir derleme ortamı bozarsa eskisine dön:

```bash
cd ~/usv_ros2 && docker tag usv-ros2:YYYY-MM-DD-aciklama usv-ros2:dev && docker compose up -d
```

| Etiket | Ne var |
|---|---|
| `usv-ros2:2026-10-22-phase3` | ROS 2 Jazzy, Gazebo Harmonic, VRX. Faz 3 sonu |

Kodun kayıt noktası imaj değil, git commit'idir (10. bölüm).

---

## 12. Kodu okumak ve düzenlemek (VS Code)

```bash
code ~/usv_ros2
```

- Dosyaları VS Code'da düzenle, `Ctrl + S` ile kaydet. Container aynı dosyaları `/ws` altında
  anında görür.
- Komutları yine container terminalinde çalıştır. VS Code'un kendi terminali (`Ctrl + J`) ana
  makinede açılır; oradan `docker compose exec usv bash` ile container'a girilir.
- VS Code `rclpy` gibi container'daki kütüphaneleri tanımadığı için bazı satırları sarı
  çizebilir; kod yine çalışır.
- VS Code'da yapıştırma `Ctrl + V`'dir (terminaldeki `Ctrl + Shift + V` değil).

---

## 13. Günün sonunda

1. Çalışan simülasyonu `Ctrl + C` ile durdur (harita dosyası bu sırada yazılır).
2. Container terminallerinde `exit` yaz.
3. Ana makinede:

```bash
cd ~/usv_ros2 && docker compose down
```
Beklenen: `Container usv  Removed`. Kod, derleme çıktıları, kayıtlar ve indirilen modeller
silinmez.

Bunu yapmadan bilgisayarı kapatsan da bir şey bozulmaz; bir sonraki açılışta 2. bölüm her şeyi
yeniden başlatır.

---

## 14. Sorun giderme

| Belirti | Sebep | Çözüm |
|---|---|---|
| `service "usv" is not running` | Container kapalı | `docker compose up -d` |
| `ros2: command not found` | Ana makinedesin | `docker compose exec usv bash` |
| `permission denied ... docker.sock` | Oturum `docker` grubunu tanımıyor | Bilgisayarı yeniden başlat; acilse o terminalde `newgrp docker` |
| Gazebo, RViz ya da `rqt_graph` penceresi açılmıyor | Ekran izni verilmemiş | Ana makinede `xhost +local:docker` |
| `Package 'usv_...' not found` | Terminal yeni derlemeyi tanımıyor | `source /ws/install/setup.bash` |
| Gazebo'da su titriyor, sağ alttaki RTF %500 / -%200 gibi zıplıyor, komutlar tutarsız | Eski launch'lar kapanmamış: aynı anda birden çok Gazebo ve aynı isim alanında birden çok düğüm (terminal sekmesi launch Ctrl+C ile kapatılmadan kapatılınca olur; 12 Kasım'da dört Gazebo açık kalmıştı) | Kontrol: ana makinede `ps aux \| grep -E "gz sim\|navigator" \| grep -v grep` boş olmalı. Değilse ana makinede `docker compose restart`, sonra container'da `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`. Launch'ı hep Ctrl+C ile kapat |
| `RTPS_TRANSPORT_SHM Error ... open_and_lock_file failed` | Paylaşılan bellekte eski kilit dosyaları (zararsız, iletişim ağdan sürer) | Hiçbir ROS süreci çalışmıyorken container'da `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*` |
| Yeni node ya da launch seçeneği bulunamıyor | Yeni dosya eklendi ama derlenmedi | `cd /ws && colcon build --symlink-install` |
| Kayıt başlamıyor: `already exists` | Aynı `record:=` adı daha önce kullanıldı | Yeni ad ver |
| Elle `topic pub` ile tekne kıpırdamıyor | Navigator da açık, manuel modda 1500 yayınlıyor | `navigator:=false` ile aç (`ros2 topic info /azure/thrusters/pwm` iki yayıncı gösterir) |
| Tekne durdu, logda `SENSOR LOST: gps` ya da `heading` (GCS'de SENSORS satırı) | GPS 2 s ya da pruva 1 s gelmedi; tekne bilerek duruyor | `ros2 topic hz /azure/fix` ve `/azure/heading/zed`; sensör gelince kendiliğinden devam eder |
| `another simulation is running` | Başka bir terminalde simülasyon açık | Onu Ctrl+C ile kapat. İki tekne için tek launch: `boats:=azure,marine` |
| GPS kesilmesini denemek istiyorum | | Koşu sırasında `ros2 param set /azure/sim_bridge gps_silent_s 7.0` (7 s GPS yok; tekne ~5 s durur) |
| Marine hiç kalkmıyor (`WAIT_PEER`) | `follow:=task1` ama `link:=true` yok (tekneler birbirini duymuyor) | İkisini birlikte ver; acil durumda GCS'den Marine'e görev seç |
| Harita dosyası önceki koşununki gibi değil | `map_<parkur>.json` her koşuda üzerine yazılır | Saklamak için kopyala (6.1) |
| Parkur suda değil, karanın altında ya da hiç görünmüyor | Yer alttan bakarak seçilmiş (kara alttan görünmez) | Konumu yukarıdan bakarak seç (6.4) |
| `test_flake8` / `test_pep257` kırmızı | Stil hatası (import sırası, docstring biçimi) | Çıktıyı Claude'a gönder |
| `Driver/library version mismatch` | Sürücü güncellendi, yeniden başlatılmadı | Bilgisayarı yeniden başlat |
| Gazebo'da hiçbir şey hareket etmiyor, sağ altta `0.00 %` | Dünya duraklatılmış (`paused:=true` ya da 9. bölüm) | Sol alttaki ▶ |
| Gazebo `usv_boat` modelini bulamıyor (9. bölüm) | Model klasörü tanıtılmamış | `export GZ_SIM_RESOURCE_PATH=...` satırı |
| Suyun üstünde yeşil tel çerçeveli bir kare | Güneşin (ışık kaynağının) işareti | Zararsız |
| Uzun blok yapıştırınca ekran karışık görünüyor | Terminalin çizim hatası | Dosyayı `cat` ile doğrula |

### Simülasyon videosundan etiketli veri seti
Elle etiketlemek yok: `tools/label_video.py` kutuları parkurdan ve teknenin kayıttaki gerçek
konumundan hesaplar (kurallar: `baris-yapacaklar.md`). Container'da:
`cd /ws && python3 tools/label_video.py marine_clear_l3 azure_cloudy_l2`
- Ad, koşudaki `record:=` adıdır; koşu `video:=true` ile, **tek tekneyle** yapılmış olmalı.
  Sondaki `_l3` düzeni söyler; ad öyle değilse `--layout 3`.
- Çıktı `ws/datasets/sim/` (YOLO biçimi): `images/train`, `labels/train`, `data.yaml`.
  Klasör olduğu gibi Roboflow'a yüklenir. `ws/datasets/sim_preview/`: bakmak için, her 10. karenin
  kutuları çizilmiş hali. Kendi sınıf sıran için `--names data.yaml`.
- Seçilemeyecek kadar küçük ya da örtülü nesne etiketlenmez, resimden silinir. Işıklar resimde
  nasılsa öyle etiketlenir (hep yanık; pencereler hep `window_off`).
- Yalnız eğitim için: doğrulama ve test gerçek karelerle yapılır.

### `Exception sending a multicast message: Network is unreachable`
Koşu sırasında Wi-Fi koptu ya da ağ değişti: Gazebo'nun parçaları birbirini ağ üzerinden
arıyordu. 21 Aralık'tan beri `sim.launch.py` `GZ_IP=127.0.0.1` verir, Wi-Fi'a bağlı değildir. Bu
yüzden başka terminalden `gz topic` / `gz service` kullanırken başına aynısını yaz:
`GZ_IP=127.0.0.1 gz topic -l`.

### Ekran donarsa

1. **Caps Lock**'a bas. Işık yanıyorsa sistem çalışıyor, yalnızca görüntü donmuş.
2. Güç tuşuna **bir kez kısaca** bas ve **90 saniye dokunma**. Kendiliğinden kapanırsa sistem canlıydı.
3. Kapanmazsa güç tuşunu basılı tut.
4. Açılınca şu çıktıyı Claude'a gönder:

```bash
journalctl -b -1 -n 60 --no-pager
```

13 Ekim 2026'da Intel ekran kartının PSR özelliği kapatıldı (`i915.enable_psr=0`). Hâlâ kapalı
olduğunu doğrulamak için:

```bash
sudo sh -c 'cat /sys/kernel/debug/dri/*/i915_edp_psr_status 2>/dev/null' | grep "PSR mode"
```
Beklenen: `PSR mode: disabled`

---

## 15. Ara sıra kontrol

Pil şarj sınırı (%80):

```bash
cat /sys/class/power_supply/BAT0/charge_control_end_threshold
```
Beklenen: `80`

Disk durumu:

```bash
df -h /
```

Kayıtların kapladığı yer (eski deney kayıtları silinebilir):

```bash
du -sh ~/usv_ros2/ws/bags/*
```

Docker'ın kapladığı yer:

```bash
docker system df
```

---

## 16. Tekne: AGX Thor ve AGX Orin (Faz 7)

Kurulumun tamamı ve AGX Orin için liste: `tekne-bilgisayari-kurulumu.md`.

Aşağıdaki komutlar Azure (Thor) içindir. **Marine'de (Orin)** her `boat.launch.py` komutuna `boat:=marine`, `motor_test.py`'ye
`--boat marine` eklenir, servis adları `/marine/...` olur; bağlantı USB-C ile `ssh dho@192.168.55.1`.

Thor'da VS Code (SSH) terminali, klasör `~/usv_ros2`. Bir kez: `cp docker/boat.env .env` (Orin'de `docker/boat-orin.env`).

| İş | Nerede | Komut |
|---|---|---|
| Kodu güncelle | Thor | `git pull` |
| İmajı kur (Dockerfile.boat değişince) | Thor | `docker compose build` |
| Container'ı aç, içine gir | Thor | `docker compose up -d`, `docker compose exec usv bash` |
| Derle (Gazebo paketleri yok) | container | `colcon build --symlink-install --packages-select usv_interfaces usv_core usv_nodes` |
| Her şey yerinde mi | container | `python3 /ws/tools/boat_check.py` |

Kod bu bilgisayarda değişir ve push edilir; Thor yalnız çeker.

ZED tek başına (container içinde): `python3 /ws/tools/zed_check.py` hız, derinlik, pusula yazar, son
kareyi `/ws/bags/zed_check.png` yapar. İlk çalışmada derinlik modelini hazırlar (dakikalar, bir kez).
İki ZED takılıysa hangisi olduğu yazılır: `zed_check.py --serial <seri no>`, `boat.launch.py zed:=<seri no>`; yazılmazsa
açmaz, numaraları gösterir. Marine'in taret kamerası (33281053) `marine.yaml`'da: öbürü numara yazmadan gövdenin sayılır.

ZED + YOLO tek başına, itici komutu yok (container içinde):
```bash
ros2 launch usv_nodes boat.launch.py only:=perception
```
5 saniyede bir hızı ve sürenin nereye gittiğini yazar; saniyede bir kutulu kareyi
`/ws/bags/perception.jpg` yapar (VS Code'da açık dursun). `look:=0` resmi kapatır, `model:=<dosya.engine>`
başka model, `declination:=-6.0` Sarasota.

Orange Cube tek başına, yalnız dinler (motor, röle açma, arm yok): `only:=fc`. İkisi birden ve harita:
`only:=sensors`; harita Ctrl+C'de `/ws/bags/map_azure.json`.

Motor denemesi, karada, **PERVANELER SÖKÜLÜ**: bir terminalde `boat.launch.py only:=fc outputs:=true`,
ötekinde `python3 /ws/tools/motor_test.py --no-motors` (röle kapalı, yalnız kanallar), sonra seçeneksiz
(röle açılır, motorlar tek tek 1560/1440). `q`, Ctrl+C ya da kumandadan röle kapatmak durdurur.

Orange Cube parametreleri, Mission Planner olmadan (container içinde, `boat.launch.py` kapalıyken):
`python3 /ws/tools/fc_params.py info | save | compare | load DOSYA.param`. `load` önce farkı gösterir, sorar ve
eskiyi `/ws/bags`'e yedekler; öbür Cube'un sensör kalibrasyonunu kopyalamaz. "Nothing to change" diyene kadar
yükle, USB'yi çıkarıp tak, yine yükle.

Yeni model: `.pt` bilgisayarda ONNX'e (`yolo export ... format=onnx imgsz=736,1280`), `scp` ile Thor'da
`~/usv_models`, container'da `/usr/src/tensorrt/bin/trtexec --onnx=... --saveEngine=... --fp16`. Sınıflar
değiştiyse `perception.yaml` `class_names` de değişir.

### 16.1 Bütün tekne, tek komut

Kamera, Orange Cube, harita, navigator, GCS bağlantısı ve kayıt birlikte. Container içinde:
```bash
ros2 launch usv_nodes boat.launch.py mission:=readiness record:=<ad>
```
Bu **kuru deneme**: `fc_bridge` yalnız dinler, navigator'ın komutları motora gitmez, kaydedilir. Motorlar da
sürülsün denince sonuna `outputs:=true`. Her zaman **MANUAL** başlar; AUTO yalnız GCS'ten (ya da
`ros2 service call /azure/set_manual std_srvs/srv/SetBool "{data: false}"`).

- `outputs:=true` ile MANUAL'de tekneyi **kumanda** sürer: Thor 1 s 1500 yazar, sonra elini çeker (log:
  `the transmitter drives`). AUTO'da navigator (`the navigator drives`). Navigator susarsa yine kumanda.
  Röle kapalıyken ve açıldıktan 10 s sonrasına kadar motorlar 1500'de.
- `mission:=` boş = 2027 koşusu. Parkur dosyasındaki ipuçları simülasyonundur, teknede **kullanılmaz**;
  kıyıdan bakılıp verilir: `hint_task1:='11,0' hint_marina:='34,-75' hint_task2:='19,-45'` (teknenin
  başladığı yerden ileri, sola metre).
- `gcs:=<adres>`: GCS bilgisayarı (boş = 192.168.1.10). Radyo kendiliğinden bulunur (Cube olmayan tek seri
  bağdaştırıcı); iki tane varsa `rfd:=/dev/serial/by-id/...`; radyosuz `rfd:=no`. Program açıkken radyonun
  USB'si çıkarsa takınca kendiliğinden devam eder (log: `rfd LOST`, `rfd is back`); açılışta takılı
  değilse sonradan aranmaz.
- `look:=`, `declination:=`, `model:=` yukarıdaki gibi.

**Kayıt** bütün teknede her zaman açık (`record:=no` kapatır, ad verilmezse `azure_<tarih>_<saat>`);
`only:=...` ile yalnız `record:=<ad>` denirse:
- `/ws/bags/<ad>`: bütün konular ve düğümlerin log'u. Bakmak: `ros2 bag info /ws/bags/<ad>`,
  günlük: `python3 /ws/tools/bag_log.py <ad>`
- `/ws/videos/<ad>.svo2`: ZED'in filmi (iki mercek + sensörler; içeride, duran sahnede saatte 5 GB, suda daha çok olabilir). Derinlik ve YOLO
  sonradan yeniden koşturulabilir. `video:=false` filmsiz.
- mp4: `python3 /ws/tools/svo_export.py /ws/videos/<ad>.svo2`; veri seti için saniyede bir resim: `--every 1.0`

Ctrl+C ile kapat, dosyalar düzgün kapansın. Bu bilgisayara almak (ana makine):
```bash
scp -r arge@192.168.137.228:usv_ros2/ws/bags/<ad> ~/usv_ros2/ws/bags/
```

GCS penceresi teknelere profildeki adresten (192.168.1.11) yazar; Thor kabloyla 192.168.137.228'deyken komut
denemek için (ana makine, `~/usv_ros2`; teknede `gcs:=192.168.137.1`):
`python3 ws/tools/gcs_cli.py --udp --host 192.168.137.228 watch`, `... send azure set_manual false`.

Radyoyla denemek (2 numara bu bilgisayarda, 7 numara Thor'da): `--udp --host ...` yerine
`--rfd /dev/ttyUSB0`; GCS penceresinde RFD işaretli, port `/dev/ttyUSB0`, 115200.

**Kablo çekilince de çalışsın (`tmux`).** SSH'den açılan program, kablo çekilip bağlantı kopunca kapanabilir.
`tmux` terminali Thor'un içinde açık tutar; tekneyi suya koyarken hep böyle başlat (Thor, `~/usv_ros2`):
```bash
tmux new -s tekne
```
Altta yeşil çubuk çıkar. Onun içinde her zamanki gibi `docker compose exec usv bash` ve `ros2 launch ...`; sonra
kablo çekilebilir, tekne GCS'den radyoyla izlenir. Kablo geri takılınca aynı ekran:
```bash
tmux attach -t tekne
```
Kapatırken: önce kabloyu tak, `tmux attach`, launch'ta Ctrl+C, **sonra** Thor'un gücünü kes; yoksa kayıt ve film
yarım kalır. `duplicate session: tekne` derse zaten açıktır, `attach` ile gir.
- Tekerlekle yukarı kaydırmak: `~/.tmux.conf`'a `set -g mouse on` (bir kez). En alta dönmek ve Ctrl+C'den önce: `q`.
- Uzun çıktıyı kopyalamak: `tmux` dışında bir terminalde `tmux capture-pane -p -S - -t tekne`; ya da `bag_log.py`.

### 16.2 Gazebo bilgisayarda, teknenin düğümleri Thor'da

Simülasyon bu bilgisayarda; `heading_source`, `mapper`, `navigator` Thor'da. **Orange Cube Thor'a
bağlıyken yapma:** konu adları gerçek tekneninkiyle aynı. İki container normalde birbirini duymaz (domain
7 ve 17); bu deneme için ikisine de 27 verilir, yalnız o terminalde geçerlidir.

Bu bilgisayarda (`~/usv_ros2`), sonra container içinde:
```bash
docker compose exec -e ROS_DOMAIN_ID=27 usv bash
```
```bash
ros2 launch usv_sim sim.launch.py course:=roboboat_2027 mission:=readiness boat_nodes:=false record:=<ad>
```
Thor'da (`~/usv_ros2`), sonra container içinde:
```bash
docker compose exec -e ROS_DOMAIN_ID=27 -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET usv bash
```
```bash
ros2 launch usv_nodes boat.launch.py sim:=true mission:=readiness auto:=true
```
Orin ile aynısı: iki komuta da `boat:=marine` eklenir (`orin_s1`, `orin_s3`; USB-C ağı yeter). Tek tekne içindir.
`mission:=` iki tarafta aynı olmalı (boş = 2027 koşusu). Her koşuda iki tarafı da yeniden başlat.
Rapor bu bilgisayarda, her zamanki gibi. `auto:=`, `link:=` tekne tarafına aittir.
