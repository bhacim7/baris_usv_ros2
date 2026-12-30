# Tekne bilgisayarı kurulumu: Thor'da ne yaptık, Orin'de ne yapacağız

Bu belge iki iş görür: Azure'un bilgisayarını (AGX Thor) sıfırdan nasıl kurduğumuzu anlatır,
Marine'in bilgisayarında (AGX Orin) aynısını yaparken izlenecek listedir. Günlük komutlar
`daily-startup.md` §16'da, kararların gerekçesi `roboboat-2027.md` "Faz 7"de.

Son güncelleme: 30 Aralık 2026 (Orin, Azure'un teknesinde Orange Cube, radyo 6 ve dört motorla denendi; LiDAR sürücüsü hazırlandı).

---

## 0. Hangi bilgisayarda hangi kod var

| Bilgisayar | Son bilinen commit | Ne zaman | Eksiği |
|---|---|---|---|
| Thor (Azure) | `094c340`, derlendi, imaj yeni (LiDAR sürücüsü var) | 30 Aralık gecesi, `thor_radyo_5` | - (önceki: `6e41dd6`, 27 Aralık) |
| Orin (Marine) | `a17b479` (pusula filtresi; pull çıktısı görülmedi, büyük olasılıkla) | 30 Aralık, motor testi | LiDAR sürücüsü (gerekmiyor), 30 Aralık düzeltmeleri |
| Barış'ın bilgisayarı | `main`'in ucu | - | - |

Artık tahmin gerekmiyor: `boat.launch.py` ilk satırda `Code: <commit> (<dal>)` yazar, her kayıtta da vardır
(`telemetry_bridge`'in `code:` satırı), GCS teknenin panelinde `CODE <commit>` der ve kendininkiyle aynı değilse söyler.
`git pull` yapılıp derlenmemişse launch `PULLED AFTER THE LAST BUILD` yazar. Claude çıktıda gördükçe bu tabloyu günceller.

---

## 1. Thor'un son hali

| Ne | Değer |
|---|---|
| Tekne | Azure (numara 1) |
| Sistem | Ubuntu 24.04.3, L4T 38.4 = JetPack 7.1, CUDA 13.0, TensorRT 10.13.3.9 |
| Kullanıcı, adres | `arge`, `192.168.137.228` (bilgisayara doğrudan ethernet, bilgisayar `192.168.137.1`) |
| Güç modu | 90 W (`nvpmodel` mod 2), 12 çekirdek açık: teknede 4S bataryayla besleniyor |
| Kod | `/home/arge/usv_ros2` (GitHub'dan yalnız `git pull`; kod Barış'ın bilgisayarında değişir) |
| Program | Docker container'ı `usv`, imaj `usv-boat:dev` (ZED SDK 5.6.1 + ROS 2 Jazzy) |
| Modeller | `~/usv_models` (container'da `/models`) |
| ROS ağı | `ROS_DOMAIN_ID=17`, yalnız kendi bilgisayarı (`LOCALHOST`) |
| Kamera | ZED 2i, S/N 38590495 (teknenin kendi ZED'i 39364399 kalibrasyon bekliyor) |
| Uçuş kontrolcüsü | Cube Orange+, ArduRover 4.6.2, USB; GPS: bir Here Pro (DroneCAN) |

**`sudo apt upgrade` yapma:** L4T sürümü değişirse imaj ona uymaz (ZED'in kuralı: imajın L4T
sürümü bilgisayarınkiyle aynı olmalı).

---

## 2. Thor'da adım adım ne yaptık

Aşağıdakileri Barış kendisi çalıştırdı. Komutların yanındaki "nerede" önemli: **PC**, **Thor**
(container dışı) ya da **container**.

### 2.1 Bilgisayar daha önce hazırlanmıştı (23 Aralık'tan önce)
- Flash: başka bir Ubuntu bilgisayarda NVIDIA'nın pencereli programıyla (SDK Manager).
- Statik IP: Thor'a monitör takılıp ethernet ayarından verildi.
- Docker ve NVIDIA container araçları kuruluydu; ana sistemde ZED SDK 5.2.3 de var (kullanmıyoruz,
  bizim SDK imajın içinde).

### 2.2 Önce yalnız baktık (Thor)
| Komut | Ne gördük |
|---|---|
| `cat /etc/nv_tegra_release` | `R38 ... REVISION: 4.0` → L4T 38.4. **İmajı bu belirler** |
| `lsb_release -ds` | Ubuntu 24.04.3 |
| `nvidia-smi` | NVIDIA Thor, CUDA 13.0 |
| `df -h /` | 837 GB boş |
| `docker --version` | 29.4.1 |
| `cat /etc/docker/daemon.json` | içinde `nvidia` runtime'ı |
| `sudo nvpmodel -q` | 90W, 2 |

### 2.3 Kurulum (Thor)
1. `sudo usermod -aG docker $USER`, sonra `newgrp docker` (ya da çıkıp yeniden bağlan). Yoksa
   `docker ps` "permission denied" der.
2. `cd ~ && git clone https://github.com/bhacim7/baris_usv_ros2.git usv_ros2`
3. `cd ~/usv_ros2 && cp docker/boat.env .env` (bir kez): `docker compose` bundan sonra hep tekne
   dosyasını (`compose.boat.yaml`) kullanır.
4. `mkdir -p ~/usv_models`
5. `docker compose build` (uzun sürer, bir kez), sonra `docker compose up -d`.

### 2.4 Kodun derlenmesi (container: `docker compose exec usv bash`)
1. `cd /ws && colcon build --symlink-install --packages-select usv_interfaces usv_core usv_nodes`
   → `3 packages finished`. Simülasyon paketleri (Gazebo) teknede yok.
2. `source install/setup.bash`
3. `python3 /ws/tools/boat_check.py` → hepsi `OK`. "Argus", "lsmod", "zed_x_daemon" satırları
   önemsiz (ZED X kamerası içindir).
4. Testler: `cd /ws/src/usv_core && PYTHONPATH=/ws/src/usv_sim:$PYTHONPATH python3 -m pytest test -q`
   → 972 geçti; `usv_nodes` 22 geçti.

### 2.5 Simülasyon PC'de, teknenin programı Thor'da
Gazebo PC'de koştu, navigator Thor'da: `thor_s1` (readiness) ve `thor_s2` (bütün 2027 koşusu)
temassız. Yalnız bu deneme için iki tarafta domain 27; **Orange Cube takılıyken yapılmaz**
(`daily-startup.md` §16.2).

### 2.6 YOLO modeli
1. PC: `.pt` → ONNX (`yolo export ... format=onnx imgsz=736,1280`).
2. PC: `scp <dosya>.onnx arge@192.168.137.228:~/usv_models/`
3. Container: `/usr/src/tensorrt/bin/trtexec --onnx=... --saveEngine=... --fp16`

`.engine` **yalnız yapıldığı bilgisayarda çalışır.** Thor'da 1280 modeli 7,7 ms.

### 2.7 ZED
1. Thor: `lsusb -t` → `Class=Video` satırı `5000M` olmalı (`480M` = yavaş kablo ya da giriş).
2. Container: `python3 /ws/tools/zed_check.py`. İlk açılışta derinlik modelini hazırlar (3,5 dk,
   bir kez; donmuş sanma).
3. Container: `ros2 launch usv_nodes boat.launch.py only:=perception` → 28–30 fps ve
   `compass ... deg GOOD`.

### 2.8 Orange Cube
1. Container: `ls /dev/serial/by-id/` → adında CubeOrange geçen iki satır.
2. Container: `ros2 launch usv_nodes boat.launch.py only:=fc` → yalnız dinler: mod, GPS, röle,
   kumanda, çıkışlar.
3. Container: `python3 /ws/tools/fc_params.py save /ws/bags/tekne_cube.param` → ayarların yedeği.
4. Container: `only:=sensors` → kamera + Cube + harita birlikte.

### 2.9 Motorlar (PERVANELER SÖKÜLÜ, kumanda AÇIK)
1. Birinci terminal: `ros2 launch usv_nodes boat.launch.py only:=fc outputs:=true`
2. İkinci terminal, itici bataryası **takılı değilken**: `python3 /ws/tools/motor_test.py --no-motors`
   → 5 satır `OK`.
3. Batarya takılıp: `python3 /ws/tools/motor_test.py` → motorlar tek tek döner, hangisinin döndüğüne
   **gözle** bakılır.

---

## 3. Bulduklarımız (Orin'de aynı şeylere bak)

| Ne oldu | Neden | Ne yaptık / kural |
|---|---|---|
| Sağ ön ve sağ arka motor ters çıktı | 2026 ayarındaki kanal numaraları kablolara uymuyor. Parametre dosyasından **görülemez**: ikisi de aynı kumanda kanalına bağlı | Azure: sol arka 6, sağ arka **2**, sol ön 5, sağ ön **3**, dümen 7. Marine'de mutlaka `motor_test.py` |
| Motorlar röleden hemen sonra komut almamalı | Sürücülerin açılması 5–10 s | `fc_bridge` röle kapalıyken ve açıldıktan 10 s sonrasına kadar motorları 1500'de tutar |
| Teknenin ZED'inin pusulası `NOT_GOOD` | Büyük olasılıkla kalibrasyon: aynı yerde öbür ZED `GOOD` | Pusula sözüne bak; ZED Sensor Viewer ile kalibre et, sonra **teknede** kontrol et |
| ZED bir kez 3 s koptu | Bilinmiyor (başka kabloyla, kamera oynatılırken); sonra 10 dk sorunsuz | Orijinal kablo, vidası sıkı |
| Cube'un verdiği yön kuzeye göre değil | Ayarı iki GPS bekliyor (`EK3_SRC1_YAW` 2), teknede bir tane var; dururken ~10°/dk kayıyor | Yön yalnız ZED'den; Cube'unki log'da `EKF heading` |
| Cube hep `ARMED` | `ARMING_REQUIRE` 0 | Motor gücünü yalnız röle keser |
| Kumanda kapanınca Cube fark etmiyor | Alıcı kayıtlı değerleri gönderiyor: çubuklar ortada, kanal 7 = 2011 | `receiver OK` (30 Aralık'a kadar `transmitter OK`) kumandanın açık olduğunu **göstermez**: çubuğu oynat, `RC` sayısı değişmeli |
| **Röle kendiliğinden açılabiliyor** | Röle anahtardan kapalıyken kumanda kapanırsa 988 → 2011 "anahtar açıldı" sayılır | Şimdilik böyle (Barış). Röle kapalıyken kumandayı kapatma; tekneye dokunmadan önce itici bataryasını çıkar |
| Thor ya da USB giderse motorlar son komutta kalır | Cube son PWM'i tutar | Röleyi kumandadan kapat. Çözüm önerisi (Cube'da küçük betik) ertelendi |
| Program açıkken kumandayla sürülemezdi (denenmeden, koddan bulundu) | Cube, Thor'un her yazışından sonra çubuk **oynayana** kadar Thor'un değerini tutar; Thor MANUAL'de de yarım saniyede bir 1500 yazıyordu | Bütün teknede `fc_bridge` MANUAL'de 1 s 1500 yazıp elini çeker |
| Ctrl+C röleyi kapatmaz | Yalnız PWM'ler 1500 olur | Böyle kalıyor (Barış) |

---

## 4. Thor'da kalanlar

- [ ] Dümen servoları takılınca `motor_test.py --only steer`.
- [ ] `RC2_DZ` 0 → 30 (Mission Planner), **AUTO'dan önce**: 0 iken kumandanın dümen kanalındaki 1 µs'lik
      oynama bile dümeni Thor'dan kumandaya geri alır (ArduPilot kodu, 24 Aralık).
- [ ] Dışarıda: GPS uydu ve hız, ZED pusulasının dört yönde telefonla karşılaştırılması, `only:=sensors`
      haritası, 10 dakika duran teknede GPS kaydı.
- [x] Bütün tekneyi açan `boat.launch.py` ve teknede kayıt (`daily-startup.md` §16.1): **24 Aralık'ta Thor'da
      denendi** (`deneme_1`, `deneme_3`; içeride, itici bataryası yok). Film yazılırken 29-30 fps; MANUAL'de
      14 ve 31 s sabit tutulan çubuk düşmedi; kabloyla (UDP) GCS'ten AUTO, MANUAL ve acil durdurma çalıştı.
- Kumandanın sol çubuğu kendiliğinden ortaya gelmez, bırakılan yerde kalır (Barış): röleyi açmadan önce
      1500'e getir (`fc_bridge` satırında `RC 1 2 3 7`'nin üçüncüsü).
- [x] Radyo Thor'da (25 Aralık, `radyo_1`): `boat.launch.py` kendisi buldu, komut 0,12–0,24 s'de onaylandı, USB'si
      çekilip takılınca kendiliğinden döndü.
- Thor'un iki USB-A'sı ZED ve Orange Cube'un, öyle kalsın: ZED çok veri taşır, Cube'un kablosu sürüş sırasında
      çıkarsa motorlar son komutta kalır; radyo ise çıkınca kendiliğinden döner. **Radyo Type-C'ye takılan çoğaltıcıda** (dıştaki iki Type-C'den
      boş olanı; HDMI'nin yanındaki flash için de kullanılır, kapağın arkasındaki yalnız hata ayıklama). Suya
      inerken fişler sabitlenecek.
- [x] **Bir saatlik dayanıklılık koşusu (26 Aralık, `uzun_1`, içeride, film açık):** kamera 29,5 fps, en uzun
      kesinti 0,10 s (**ZED kopmadı**), hiçbir düğüm yeniden başlamadı, bir saat boyunca hız değişmedi. Thor 47 °C,
      27–43 W. Film 5,2 GB, kayıt 93 MB. Radyo: 11 707 paketin %2,6'sı kayıp, ama eşit değil: ilk 40 dakika ~%1, son
      15 dakika %8–9; en uzun sessizlik 1,0 s. Sebebi bilinmiyor (dış parazit olabilir), dışarıda bakılacak.
- `GPS no GPS` ve `EKF3 waiting for GPS config data`: Cube GPS'i hiç görmüyor: **GPS'in
      bataryası takılı değil** (`deneme_1`, `radyo_4`; Cube USB'den açık olsa da GPS kapalıdır). İçeride beslenen GPS `no fix, 0 satellites` der. Dışarı
      çıkmadan önce `no GPS` yazmadığına bak.
- Kumanda hiç açılmadan Cube `HOLD`'da başlar, RC ve çıkışlar 0 görünür (`deneme_1`, `radyo_1`): kumandayı açınca
      `MANUAL`.
- [ ] Pervaneler takılı, tekne bağlıyken suda itme yönü; sonra iskele testi; readiness videosu (Ocak).

### 4.1 Radyolar (24 Aralık'ta Windows'ta kuruldu)

| Numara | Kimin | NODEID | |
|---|---|---|---|
| 2 | GCS | 1 | **Ana radyo:** sırayı o dağıtır; kapalıysa öbürleri susar |
| 7 | Azure | 2 | |
| 6 | Marine | 3 | |
| 4 | yedek, zayıf | 3 | 6 ile **aynı anda açılmaz** |
| 1, 3, 5 | dokunulmadı | - | Eski yazılım: bunlarla konuşamaz |

- RFD900x V2, yazılım multipoint 3.00MP; seri hız 115200, hava 125, 922–928 MHz, 20 dBm, hedef 255
  (herkese), şifre yok. Ayar değişirse hepsinde birlikte değişir.
- **Anten takılı olmadan güç verilmez.** `AT&F` (fabrika ayarı) gücü 30 dBm yapar: hemen `ATS4=20`.
- NODEID radyonun kendi numarası; kodumuzdaki tekne numarası (Azure 1, Marine 2) değişmedi.
- Ölçülen: yakında, 30 ve 40 m'de iki tekne radyosu da ağda kaldı; alım hatası kabaca %4–9. Tekneler
  kapalıyken de gürültü yüksek, büyük olasılıkla 925 MHz üstündeki baz istasyonları.
- **Kendi mesajlarımızla (25 Aralık, `radio_test.py`, üçü bir bilgisayarda, 60 s):** 120 komutun hepsi
  onaylandı (en kötü 1 s); tekneler birbirini duyuyor. GCS'nin alışında %4–8 kayıp vardı: radyodan değil,
  bizim okuyucudan; düzeltildi (`roboboat-2027.md` "Radyo mesajları").
- `rxe` sayacı mesaj kaybı değil: iki test arasında ~1400 arttı, eksik mesaj 30 kadardı.
- Denenmeyen: kendi mesajlarımızla uzak mesafe, su üstü, tekne beslemesi (5 V, en az 1 A).
- Bütün ayar ve ölçümler: Barış'ın bilgisayarında `~/Downloads/RFD900x_Windows_sonuclari.pdf` (depoda
  değil).

- **Thor'un Type-C girişi açılışta takılı çoğaltıcıyı görmeyebiliyor** (Barış, 30 Aralık: `lsusb`'de ne Lenovo ne FTDI vardı). Fişi çıkarıp
  öbür girişe takınca, sonra geri alınca ikisi de geldi; **aynı girişte çıkarıp takmak yetmiyor.** `sudo shutdown now`'dan sonra radyonun ışığı
  yanmaya devam ediyor, ancak güç kablosu çekilince sönüyor: kapatmak girişin gücünü kesmiyor. Arıza çoğaltıcıda değil: NVIDIA
  forumunda aynı kitte çok kişide var (38.4'te de). NVIDIA'nın 39.2.1 notlarında bilinen sorun 5251623, geçici çözümüyle (bizde **daha
  denenmedi**, her açılışta yinelenir): `echo none | sudo tee /sys/class/usb_role/usb2-0-role-switch/role`, fişi tak, sonra aynısı `echo host` ile.
  **Her açılıştan sonra** `lsusb`'de `FT232` var mı bak. Program artık radyoyu sonradan da buluyor (`thor_radyo_5`'te denendi): launch
  `NOT PLUGGED IN` der, görünce `rfd is back` yazar, yeniden başlatmak gerekmez.

### 4.2 3D LiDAR (Azure): RoboSense Fairy 48, sürücüsü hazır, kendisi yolda
**30 Aralık:** Thor'da imaj kuruldu, sürücü açıldı, LiDAR yokken beklenen `ERRCODE_MSOPTIMEOUT` geldi. Ctrl+C'de `terminate called` /
`exit code -6` RoboSense'in kendi kapanış hatası, zararsız.

**Gelmeden (Thor):** `git pull`, `docker compose build` (yalnız son katmanlar), `docker compose up -d`, container'da derle. Sonra:
1. `ros2 pkg prefix rslidar_sdk` → `/opt/rslidar/install/rslidar_sdk`
2. `ros2 launch usv_nodes boat.launch.py only:=lidar` → `RSLidar_SDK Version: v1.5.20`, sonra saniyede bir
   `ERRCODE_MSOPTIMEOUT`: paket gelmiyor demek, LiDAR yokken doğrusu bu.

**Gelince:** LiDAR 192.168.1.200'dür ve 192.168.1.102'ye yollar; Thor'un LiDAR'ın ağında o adresi olmalı.
1. Launch açıkken ikinci terminalde `python3 /ws/tools/lidar_check.py`: saniyede 10 tur, 48 ışın, -15,8 ile +15,8°.
2. Karşısına geç: "nearest" listesinde **ahead** sen olmalısın; değilse LiDAR'ın önü orası değil.
3. **48'den çok ışın görünürse:** kılavuz (1.0) model baytında 0x02 = 48 diyor, sürücü 0x01 = 48, 0x02 = 96 sayıyor
   (`decoder_RSFAIRY.hpp`, `getLidarModel`). O zaman noktalar yanlıştır; düzeltme `docker/Dockerfile.boat`'ta.
4. Kayıt: `record:=<ad>` (dakikada en çok ~1 GB).

Ayarlar `usv_nodes/config/fairy48.yaml`; nokta bulutu `/azure/lidar/points`. Haritaya ve görevlere daha **bağlı değil**.

---

## 5. AGX Orin (Marine): izlenecek yol

**Durum (30 Aralık):** flash gerekmedi, ZED (2.7) ve Gazebo koşusu (2.5; `orin_s1`, `orin_s3`) tamam. Orin, Thor'un yerine **Azure'un
teknesine** takıldı: Orange Cube (2.8), radyo 6 ve dört motor (2.9) çalıştı. Sırada Marine'in kendi Cube'u ve motorları, statik IP (5.4).

**Azure'un teknesinde (30 Aralık, içeride):**
- `orin_radyo_1` (bütün program, film açık, tek ZED): 21,6–22,7 fps; GCS'nin AUTO ve MANUAL komutları radyodan geldi.
- `motor_test.py --boat marine`: beş kanal ve dört motor doğru (dümen servosu yoktu). Kanallar Azure'unki: Marine'in kablolarını **göstermez**.
- Röleyi program açtıysa kumandadaki anahtar kapalı durumdadır: kesmek için **aç-kapa**. Motor testinde röle açılınca
  anahtarı da aç, o zaman tek hareketle kesilir.
- **Orin'in saati program çalışırken ~145 s ileri atladı** (log'dan; büyük olasılıkla açılışta geriydi, internetten düzeldi).
  Düğümler artık saatten bağımsız (`node_time.py`); yine de kayıtların tarihi doğru olsun diye `timedatectl`'e bak.

| Ne | Orin'de bulunan |
|---|---|
| Bağlantı | USB-C (40 pinli girişin yanındaki), `ssh dho@192.168.55.1`; kablo çıkarsa kopar |
| Sistem | Ubuntu 24.04.5, L4T 39.2.2 (JetPack 7.2), CUDA 13.2; NVMe'de 486 GB boş |
| Docker | 29.1.3 (Ubuntu'nun paketi) ve nvidia desteği vardı; `docker compose` yoktu: `sudo apt-get install docker-compose-v2` |
| İmaj | `cp docker/boat-orin.env .env`, `docker compose build` (taban 11,5 GB); `boat_check.py` temiz, TensorRT 10.16.2.10 |
| Testler | usv_core 1011 geçti (6,1 dk, 30 W'ta), usv_nodes 29 |
| Güç modu | 30 W'tı, **50 W** yapıldı (`sudo nvpmodel -m 3`, yeniden başlatır, kalıcı). MAXN değil: üst sınırı yok, ısınınca yavaşlar (Barış) |

**YOLO (`trtexec`, FP16, yalnız model, ZED kapalı):**

| Model | Thor 90 W | Orin 50 W | Orin 30 W |
|---|---|---|---|
| 1280 (736x1280) | 7,7 ms | **19,5 ms** (53/s) | 37,4 ms (27/s) |
| 1056 (608x1056) | 5,5 ms | **14,8 ms** (70/s) | ölçülmedi |

`.engine` üretimi Orin'de model başına 10 dakika (30 W'ta 15).

**Bir ve iki ZED, 50 W (28 Aralık):** seyir kamerası derinlik + YOLO (`only:=perception`), taret kamerası YOLO'suz
(`zed_check.py`). Taret kamerası her durumda 29,7–29,9 fps, 900 karede en çok 9 kayıp. Seyir kamerasının hızı:

| Model | Tek kamera | + taret, yalnız görüntü | + taret, derinlikle |
|---|---|---|---|
| 1280 | 24,4 fps | 23,1 fps | **21,4 fps** |
| 1056 | 28,2 fps | 27,9 fps | **24,9 fps** |

Yani ikinci ZED derinliğiyle birlikte taşınıyor, USB kameraya gerek yok. Şimdilik 1280 (iki teknede aynı model; uzaktaki küçük
şamandıra); son karar yeni modelin iki boydaki doğruluğuyla. Ölçülmeyen: taret görüntüsünde de YOLO, film, bütün düğümler,
bir saatlik ısı. Hız gerekirse: hazırlık (6 ms) ve okuma YOLO'yla aynı anda yapılabilir, şimdi sırayla.
- Başka programın kullandığı ZED listede numara yerine `0` görünür.
- 21 fps'te pusula filtresi 0,12 s daha geride kalıyordu: düzeltildi, 30 Aralık (`roboboat-2027.md` "AGX Orin", madde 1).

**Bilgisayar ortak kullanılıyor:** içinde başka projeler, bir durmuş container ve imajlar var. `docker system prune`
ve `sudo apt upgrade` yok. Wi-Fi ağı 192.168.1.x olabiliyor, teknelerin Ubiquiti adresleriyle aynı aralık: suda Wi-Fi kapalı.

### 5.1 Önce yalnız bak, hiçbir şey kurma
Orin'e SSH ile bağlan ve sırayla:

| Komut | Neye bakıyoruz |
|---|---|
| `cat /etc/nv_tegra_release` | **En önemlisi.** `R39 ... 2.x` = JetPack 7.2; `R36` = JetPack 6; `R35` = JetPack 5 |
| `dpkg-query --show nvidia-l4t-core` | Üstteki dosya yoksa aynı bilgi buradan |
| `lsb_release -ds` | 24.04 mü, 22.04 mü |
| `df -h /` | En az ~60 GB boş |
| `docker --version` | Docker var mı |
| `sudo docker info` | "Runtimes" satırında `nvidia` geçiyor mu |
| `ip -4 addr` | Şu anki adresleri (hoca hangi adresten bağlanıyor) |
| `sudo nvpmodel -q` | Güç modu |

### 5.2 Yeniden flash gerekiyor mu?
**Nasıl flash edildiği (pencereli program ya da komut satırı) önemli değil; sürüm önemli.** Komut
satırıyla flash NVIDIA'nın anlattığı normal bir yoldur. Yalnız şu farkı var: o yol çoğu zaman sadece
işletim sistemini kurar; CUDA, Docker desteği gibi parçalar (JetPack bileşenleri) sonradan kurulur.
"Tegra yok" denen şey bu ya da `/etc/nv_tegra_release` dosyası olabilir; 5.1 gösterir.

| 5.1'de çıkan | Ne yapılır |
|---|---|
| L4T 39.2 (JetPack 7.2, Ubuntu 24.04) | **Flash gerekmez.** Eksikse Docker ve `nvidia-container` kurulur, 5.4'e geç |
| L4T 36 ya da 35 (Ubuntu 22.04 / 20.04) | **JetPack 7.2.x ile yeniden flash.** Kodumuz Ubuntu 24.04 + ROS 2 Jazzy ister; 22.04'te Jazzy hazır paket olarak yok |
| Hiçbir komut sürüm vermiyor | Çıktıyı Claude'a at, karar sonra |

**Flash'tan önce:** Orin'in içini siler. Hocaya sor (içinde lazım bir şey var mı, sistem dahili diskte
mi NVMe'de mi), gerekenleri kopyala, kullanıcı adını ve parolayı belirle.

### 5.3 Flash yolları
- **SDK Manager** (Thor'da kullanılan yol): x86 Ubuntu 20.04 / 22.04 bilgisayar; hedef Jetson AGX Orin,
  JetPack 7.2.x. Kablo Orin'de **40 pinli girişin yanındaki USB-C**'ye; Force Recovery düğmesi basılıyken
  güç verilir.
- **USB bellekten (Jetson ISO):** NVIDIA'nın önerdiği yol, başka Ubuntu istemez; Orin'de en az L4T 35.5
  olmalı. Forumda bazıları açılış döngüsüne takılmış, SDK Manager ile çözmüş.
- Monitörsüz ilk açılış: aynı USB-C'den, PC'de `sudo screen /dev/ttyACM0 115200`.

### 5.4 Monitörsüz statik IP
Ethernet ayarını ethernet'ten bağlıyken değiştirirsen bağlantın kopar. Onun için USB'den gir:
1. PC ile Orin'in 40 pinli girişinin yanındaki USB-C'yi bağla. PC: `ssh <kullanıcı>@192.168.55.1`
   (Orin'in USB'deki sabit adresi).
2. Orin: `nmcli -f NAME,DEVICE con show` → ethernet bağlantısının adı (ör. `Wired connection 1`).
3. Orin: `sudo nmcli con mod "Wired connection 1" ipv4.method manual ipv4.addresses 192.168.137.229/24 connection.autoconnect yes connection.permissions ""`
4. Orin: `sudo nmcli con up "Wired connection 1"`
5. PC'de USB'yi çıkarmadan yeni terminal: `ssh <kullanıcı>@192.168.137.229`. Olursa USB'yi çıkar.

`.229` öneri: Thor `.228` olduğu için karışmaz. `connection.permissions ""` ekrana giriş yapılmadan da
bağlantının açılması içindir. Suda Ubiquiti adresleri ayrı: Azure `192.168.1.11`, Marine `192.168.1.12`
(varsayım, `config/boats/*.yaml`).

### 5.5 Thor'dakinin aynısı, farkları şunlar
| Konu | Thor (Azure) | Orin (Marine) |
|---|---|---|
| Taban imaj | `stereolabs/zed:5.6.1-py-devel-l4t-r38.4` | `stereolabs/zed:5.6.1-py-devel-l4t-r39.2` (Docker Hub'da var, 24 Aralık'ta bakıldı). `-trt11` ekli olanı **değil**: Thor'daki gibi TensorRT 10 |
| `.env` (2.3, 3. adım) | `cp docker/boat.env .env` | `cp docker/boat-orin.env .env` (taban imajı r39.2 seçer, 28 Aralık) |
| `.engine` | Thor'da yapıldı | **Orin'de yeniden yapılır** (2.6, 3. adım) |
| Hız | 1280 modeli 7,7 ms | 1280: 19,5 ms, 1056: 14,8 ms (50 W) |
| Kameralar | 1 ZED | 2 ZED (seyir + taret): ölçüldü, yukarıda. Taretinki (33281053) `marine.yaml`'da, öbürü kendiliğinden gövdenin |
| Güç modu | 90 W (mod 2) | 50 W (mod 3) |
| Launch | `boat:=azure` (varsayılan) | her `boat.launch.py` komutuna `boat:=marine`, `motor_test.py --boat marine` |
| Motor kanalları | 6, 2, 5, 3, 7 | bilinmiyor: önce `motor_test.py`. Farklıysa kanallar tekne profiline taşınır |
| Orange Cube | ayarları yedekli | `fc_params.py save`, sonra Azure'un dosyasıyla `compare` (yükleme yok) |
| Atış sistemi | yok | 40 pinli giriş (`Jetson.GPIO`); JetPack 7.2'de container içinden denenecek |

Sıra yine aynı: 2.2 bak → 2.3 kur → 2.4 derle → 2.6 model → 2.7 ZED → 2.8 Cube → 2.9 motorlar.
**2.9'da kural değişmez: pervaneler sökülü, kumanda açık, önce bataryasız.**

---

## 6. Kaynaklar (24 Aralık 2026'da bakıldı)
- NVIDIA, AGX Orin hızlı başlangıç: https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/latest/quick_start.html
- NVIDIA, flash yolları: https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/latest/setup_bsp.html
- NVIDIA, Type-C'nin bilinen sorunu 5251623: https://docs.nvidia.com/jetson/archives/r39.2.1/ReleaseNotes/Jetson_Linux_Release_Notes_r39.2.1.pdf
- NVIDIA forumu, Thor'un Type-C girişleri: https://forums.developer.nvidia.com/t/issues-with-the-usb-c-port-5b-on-the-jetson-thor-developer-kit/372586
- NVIDIA, JetPack bileşenleri: https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/latest/setup_jetpack.html
- NVIDIA, Docker: https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/latest/setup_docker.html
- NVIDIA, USB-C girişleri, 192.168.55.1: https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/howto.html
- Stereolabs, sürümler: https://www.stereolabs.com/developers/release
- Stereolabs, imaj ve ROS 2 eşleşmesi: https://docs.stereolabs.com/docs/integrations/docker/create-a-ros-2-docker-image
- Forum, JetPack 7.2 AGX Orin'de: https://forums.developer.nvidia.com/t/jetpack-7-2-jetson-linux-r39-2-on-jetson-agx-orin-developer-kit-getting-started-and-feedback-thread/372156
- Forum, monitörsüz kullanım (kullanıcı rehberi): https://forums.developer.nvidia.com/t/headless-mode-on-nvidia-jetson-agx-orin-64gb-with-jetpack-7-2/374718
