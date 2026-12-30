# GCS (yer istasyonu)

2026'nın `GCSv1000.py`'si, RoboBoat 2027 için iki tekneye göre düzenlendi (Adım 5b):

- Ekrandaki her şey İngilizce (hakemler bu ekranı görüyor; 12 Kasım). Kodun içindeki bazı
  yorumlar 2026'dan kalma Türkçe.
- Solda **USV 1 · AZURE**, sağda **USV 2 · MARINE** paneli; harita ortada. Her panelin kendi
  telemetrisi, görev tablosu, kontrolleri, röle ve hat durumu var; komutlar o teknenin
  numarasıyla gider.
- **Ubiquiti (UDP) ve RFD aynı anda**: her komut iki hattan gider (tekne bir kez uygular),
  telemetri iki hattan gelir, her teknenin en yeni paketi gösterilir. Üst çubukta her hattın
  son duyulma süresi (`UBNT 0.1s  RFD 0.3s`). Bağlantı kodu teknedekiyle aynı:
  `ws/src/usv_core/usv_core/gcs_link.py`.
- Teknelerin Ubiquiti adresleri ve portları tekne profillerinden okunur
  (`ws/src/usv_nodes/config/boats/*.yaml`); "Simülasyon" seçilirse 127.0.0.1.
- Günlükler: alt çubukta **SYSTEM LOG** (bağlantılar, RoboCommand, hakem görevlerinin
  hangi tekneye gittiği); her teknenin panelinde yalnız o teknenin satırları (ona giden
  komutlar, aldığı görevler, gönderdiği raporlar). Her satırın başında saat. Açılamayan bir
  hat bir kez yazılır, her saniye değil.
- **Görev listesi** (teknenin panelinde **📝 TASK**, 31 Aralık): her satır bir görev. İki tik: önce yakınındaki bir noktaya git (teknenin
  AUTO'ya basıldığı yerinden ve baktığı yönden kaç metre ileride, sağda), görevi yap. Sıra ☰'dan tutup sürüklenerek değişir. **SEND** listeyi
  yollar, tekne aldığını söyleyince pencere yeşil yazar; **AUTO** listeyi yapar, bitince başladığı yere döner. Yalnız MANUAL'de
  gönderilir; koşudan sonra yeni liste yeni koşudur. Son liste `logs/task_list_<numara>.json`'da kalır. `mission:=readiness` liste almaz.
- İHA kutusu gizli (silinmedi; başka yarışmalarda gerekebilir).
- Görseller `resources/` altında.

ROS gerekmez. Gerekenler: Python 3, PySide6, pyserial; RoboCommand için protobuf.

## Çalıştırma (ana makinede, ROS'suz)

Bir kerelik kurulum (Ubuntu'da sistem Python'una pip ile kurulmaz, sanal ortam). Sanal
ortam aracı ve Qt'nin pencere açmak için istediği kütüphane (Qt 6.5'ten beri) ayrı paketler:

```bash
sudo apt install python3.12-venv libxcb-cursor0
```

```bash
python3 -m venv ~/gcs-venv
```

```bash
~/gcs-venv/bin/pip install PySide6 pyserial protobuf
```

Her seferinde:

```bash
~/gcs-venv/bin/python ~/usv_ros2/gcs/gcs.py
```

## Gerçek teknelerle

Ubiquiti işaretli, **Field (profiles)** (adresler tekne profillerinden); RFD işaretli, port `/dev/ttyUSB0`
(Windows'ta `COM..`), hız **115200**; **CONNECT**. GCS'ye takılan radyo 2 numara: ana radyo o, kapalıysa
tekneler radyodan birbirini de duyamaz. Ubuntu'da bir kez: `sudo usermod -aG dialout $USER`, sonra
oturumu kapatıp aç. Radyonun kablosu çıkarsa takınca kendiliğinden devam eder.

**CSV** işaretliyse gelen her paket `gcs/logs/gcs_<tarih>_<saat>.csv` dosyasına yazılır: saat, hangi hattan
geldiği, paket numarası (`q`), konum, görev, röle ve paketin tamamı. İki hattan gelen paketin iki satırı
olur; bir hattın kaybı `q`'daki atlamalardan okunur. Git'e girmez.

Windows'ta aynı üç paket (`pip install PySide6 pyserial protobuf`) ve depo yeter; ROS ve Docker
gerekmez. (25 Aralık'a kadar Windows'ta hiç açılmıyordu; düzeltildi ama gerçek Windows'ta denenmedi.)

## Simülasyonla

Container'da `sim.launch.py ... link:=true` çalışırken GCS'de: Ubiquiti işaretli, **Simulation
(127.0.0.1)**, RFD işaretsiz (sahte telsizin portu container'ın içinde; RFD yolunu
`ws/tools/gcs_cli.py` ile container'dan dene), **CONNECT**. Azure sol, Marine sağ panelde
(`boats:=azure,marine` ya da `boat:=marine`). İki tekneli koşu, rally ve rozet:
`docs/daily-startup.md` §6.6.

Hakem görevi denemeleri (2026 protokolünde hakemden görev mesajı yok; simülasyon için):
- Haritada sağ tık **"Judges' rally here..."**: GCS seçsin / USV 1 / USV 2 / iki tekne (Task 5
  Core). Sağ tıkta "For USV 2..." menüsü de var (ne için kullanılacağını Barış söyleyecek).
- RoboCommand kutusunda liste (task4, rally, task1, `badge:*`), **Badge mode** (speed / thorough)
  ve **Judges' task (test)** düğmesi: GCS tekneyi `usv_core/allocation.py` ile kendisi seçer;
  rozet görevleri acil gider.

## Gazebo ile GCS haritası

VRX'in park modeli, kendi coğrafi başlangıcıyla gerçek parka göre 76 m kuzeyde ve 35 m
batıda duruyordu (11 Kasım'da yarımadanın güneybatı köşesinden ölçüldü). Parkur
dosyalarındaki `origin` düzeltildi; simülasyonun GPS'i artık GCS haritasıyla örtüşmeli.
Bilinen farklar: Gazebo'nun kamerasında yukarı kuzey olmayabilir (GCS'de hep kuzey), park
modeli sadeleştirilmiş (küçük ada yok), simülasyonun şamandıraları uydu görüntüsünde yok.

## RoboCommand (hakem sistemi)

Hakeme yalnız GCS bağlanır (çadırdaki Ethernet kablosu, sahada 10.10.10.1:50000). Teknelerin
verisi GCS'ye iki hattan gelir, GCS onu RoboCommand'a aktarır. Şimdilik RoboBoat 2026
protokolü (RoboNation'ın resmi `report.proto`'su, `robocommand/msgs/`); 2027'ninki yayımlanınca
yalnız kodlayıcı eklenir (`robocommand/__init__.py`).

- GCS'nin alt çubuğunda "RoboCommand" kutusu: adres, port, takım kodu, Connect. Her tekne için
  saniyede bir heartbeat (konum, hız, yön, mod, görev), en fazla 5 mesaj/s. "Test raporu"
  ("Test report") USV 1'in konumuyla bir giriş kapısı raporu yollar.
- Sahte sunucu kuralları denetler (geç heartbeat, 5 mesaj/s'yi aşmak, sıra numarası, saat):

```bash
~/gcs-venv/bin/python ~/usv_ros2/gcs/robocommand/fake_server.py
```

GCS'de adres 127.0.0.1, Connect.

Testler (GCS bilgisayarında): `~/gcs-venv/bin/python -m pytest ~/usv_ros2/gcs/test -v`
