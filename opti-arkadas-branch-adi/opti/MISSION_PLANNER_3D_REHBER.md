# Mission Planner SITL + 3D Drone Simülatörü Kullanım Rehberi

Bu proje, `missions/*.waypoints` altındaki 3D drone rotalarını hem **Mission Planner'ın dahili ArduCopter SITL simülatörüne canlı bağlanarak** hem de **Mission Planner kapalıyken yerleşik 3D Demo/Playback moduyla** tarayıcıda 3D olarak izlemeni sağlar.

---

## 1. 3D Simülatörü Başlatma

Proje klasöründe (`opti_project`) bir terminal aç ve şu komutu çalıştır:

```powershell
python src/sim3d_server.py
```

Ardından tarayıcıda şu adresi aç:
- **http://127.0.0.1:8765**

> **Hızlı Demo (Mission Planner açmadan):** Sol panelden senaryonu seç (`scenario1_full_tour` … `scenario4_emergency_land`) ve alttaki **▶ Oynat (Demo)** butonuna bas. Hızı `1x–10x` arasında değiştirebilir, kamera modunu **Serbest / Takip / Üstten** seçebilirsin.

---

## 2. Mission Planner SITL ile Canlı 3D Uçuş

### Adım 1 — Home Konumunu Ayarla ve SITL'i Başlat
1. **Mission Planner**'ı aç.
2. **Plan** sekmesine geç, sağdan **Load File** diyerek `missions/scenario2_with_charging.waypoints` (veya istediğin senaryoyu) aç.
   - Bu işlem haritayı doğrudan **İzmir Ekonomi Üniversitesi** (`38.388700, 27.044900`) üzerine konumlandırır.
   - İstersen haritada başlangıç noktasına sağ tıklayıp **Set Home Here** de.
3. Üst menüden **Simulation** sekmesine geç.
4. **Multirotor** ikonuna tıkla ve gelen pencerede **Stable** sürümünü seç (ilk seferde ArduCopter SITL binary'sini indirir).
5. SITL başladığında Mission Planner otomatik olarak `tcp:127.0.0.1:5760` üzerinden bağlanır ve **Data** sekmesinde drone İEÜ üzerinde görünür.

### Adım 2 — 3D Simülatörü SITL'e Bağla
1. Tarayıcıdaki **3D Drone Simülatörü** (`http://127.0.0.1:8765`) sol panelinde bağlantı adresi varsayılan olarak şudur:
   ```text
   tcp:127.0.0.1:5762
   ```
   *(ArduPilot SITL, Mission Planner'ın kullandığı `5760` portuna ek olarak `5762` ve `5763` TCP portlarını ikincil MAVLink bağlantıları için otomatik açar.)*
2. **SITL Bağlan** butonuna bas. Sağ üst/sol üst rozet yeşil **CANLI SITL** olur.
   - *Eğer `5762` portuna bağlanamazsa:* Mission Planner içinde **`Ctrl + F`** bas → **MAVLink** butonuna tıkla → **UDP Host (14550)** seçip **Connect** de, sonra 3D simülatörde bağlantı kutusuna `udp:127.0.0.1:14550` yazıp **SITL Bağlan**'a bas.

### Adım 3 — Rotayı Yükle ve Uçur
İki şekilde uçurabilirsin:
- **3D Simülatörden tek tıkla:**
  1. Sol panelden istediğin `.waypoints` senaryosunu seç.
  2. **Rotayı SITL'e Yükle** butonuna bas.
  3. **AUTO Başlat** butonuna bas (otomatik olarak `GUIDED → ARM → TAKEOFF 15m → AUTO` sırasını çalıştırır).
- **Mission Planner üzerinden:**
  1. **Plan** sekmesinde **Write** butonuna basıp rotayı SITL'e yaz.
  2. **Data** sekmesi → **Actions** altından `GUIDED` → **Arm/Disarm** → haritada sağ tık **Takeoff (20m)** → ardından modu **AUTO** yap.

Drone kalktığında Mission Planner ile eşzamanlı olarak 3D sahnede irtifası, yatış/dönüş açıları (`roll/pitch/yaw`), canlı uçuş izi ve telemetrisi anlık olarak görünür.

---

## 3. Kendi Yeni Rotanı Ekleme
- Yeni bir `.waypoints` dosyasını `missions/` klasörüne koyup sayfayı yenilemen yeterli; sol üstteki listede otomatik görünür.
- Veya `src/mission_planner_export.py` içindeki hedef koordinatlarını güncelleyip `python src/mission_planner_export.py` çalıştırarak yeni `.waypoints` dosyaları üretebilirsin.
