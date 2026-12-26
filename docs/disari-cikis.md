# Dışarı çıkış: karada, tek seferde (Azure)

Tekne karada, motorlara komut gitmez, **itici bataryası takılmaz**. İki kayıt yeter: `dis_1` (GPS kayması +
radyo uzaklığı, ~12 dakika) ve `dis_2` (pusula + harita, ~8 dakika). Sayıları dönünce `field_report.py` çıkarır.

## 1. Yanına al
- [ ] Thor'un bataryası, **GPS'in bataryası** (dolu)
- [ ] Bilgisayar (dolu), ethernet kablosu, 2 numaralı radyo + iki anteni + USB kablosu
- [ ] Teknede: 7 numaralı radyo + iki anteni, çoğaltıcı (fişleri bantlı), ZED
- [ ] Şerit metre, telefon, kâğıt kalem
- [ ] 2–3 şamandıra (kırmızı, yeşil, siyah, sarı, mavi, beyaz; hangileri varsa)
- [ ] Telefon pusulasında **gerçek kuzey** açık (iPhone: Ayarlar → Pusula → Gerçek Kuzeyi Kullan)

**Yer:** gökyüzü açık; bina, araba, demir korkuluk ve betonarmeden uzak. Çimen en iyisi. Uzaklık için 200 m
düz görüş.

## 2. Evden çıkmadan
- [ ] Thor'da `git pull`
- [ ] `GPS no GPS` yazmıyor (içeride `no fix` normaldir)
- [ ] GCS radyodan veri alıyor

## 3. Kurulum
Kabloyla Thor'a bağlan (`daily-startup.md` §16.1):
```bash
cd ~/usv_ros2 && docker compose up -d && tmux new -s tekne
```
```bash
docker compose exec usv bash
```

## 4. `dis_1`: tekne hiç kıpırdamaz, sen GCS ile uzaklaşırsın
1. Container:
   ```bash
   ros2 launch usv_nodes boat.launch.py mission:=readiness gcs:=no record:=dis_1
   ```
2. Bekle: `GPS 3D`, en az 10 uydu. Bu satırı not al (uydu sayısı, `+-` metre). 5 dakikada gelmezse yer değiştir.
3. Bilgisayarda GCS: **RFD** ve **CSV** işaretli, **CONNECT**. Haritada tekne doğru yerde mi?
4. Ethernet kablosunu çek. Bundan sonra **tekneye 10 dakika dokunma.**
5. Bilgisayarla yürü. Her noktada **1 dakika dur**, durduğun saati yaz (bilgisayarın saati, saniyesiyle) ve
   **MANUAL**'e bir kez bas, onay geldi mi bak. Bilgisayarı bel hizasında, radyonun antenlerini dik tut.

   | Uzaklık | Saat | MANUAL onaylandı mı | GCS'deki LINK yazısı |
   |---|---|---|---|
   | 0 m | | | |
   | 50 m | | | |
   | 100 m | | | |
   | 150 m | | | |
   | 200 m | | | |

   Uzaklığı telefonun haritasından ölç. Bağlantı koparsa orada dur, uzaklığı yaz, geri gel.
6. 10 dakika dolunca kabloyu tak, `tmux attach -t tekne`, Ctrl+C.

## 5. `dis_2`: pusula ve harita
1. Teknenin önünde 5–10 m'ye şamandıraları koy. **ZED'den** her birine şeritle ölç, yaz.
2. Aynı komut, `record:=dis_2`. GCS şart değil.
3. Tekneyi sırayla dört yöne çevir, her yönde **30 saniye** kıpırdatma. Gerçek yönü telefondan oku: teknenin 3 m
   arkasında, orta çizgisiyle aynı doğrultuda dur (tekneye yakın telefon da şaşar).

   | | 1. yön | 2. yön | 3. yön | 4. yön |
   |---|---|---|---|---|
   | Telefon | | | | |

4. Sonunda tekneyi şamandıralara döndür, 30 saniye bekle. Ctrl+C.

## 6. Dönünce
Kayıtları bu bilgisayara al (film Thor'da kalabilir):
```bash
scp -r arge@192.168.137.228:usv_ros2/ws/bags/dis_1 arge@192.168.137.228:usv_ros2/ws/bags/dis_2 ~/usv_ros2/ws/bags/
```
```bash
python3 ~/usv_ros2/ws/tools/field_report.py dis_1 --csv ~/usv_ros2/gcs/logs/<dosya>.csv --marks 0=15:04:10,50=15:06:00
```
```bash
python3 ~/usv_ros2/ws/tools/field_report.py dis_2 --true 0,90,180,270
```
`--marks` ve `--true` yerine kendi yazdıkların. Ya da tabloları Claude'a at, o çalıştırır.

| Bölüm | Neye bakıyoruz |
|---|---|
| GPS | Dururken kaç metre geziniyor? Simülasyon ±2,5 m, dakikada en çok 2 m varsayıyor. Fazlaysa tur yarıçapları ve iki teknenin arası büyütülür |
| Compass | Her yönde aynı hata varsa `declination:=` düzeltir; yöne göre değişiyorsa ZED kalibre edilir |
| Map | Şamandıraların uzaklığı şeritle ölçtüğünle aynı mı? |
| Radio | Hangi uzaklıkta kayıp artıyor? |
