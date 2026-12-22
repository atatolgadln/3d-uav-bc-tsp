# QGroundControl v5 — 3D Drone Rota & Canlı Simülasyon Kılavuzu

Bu rehber, 3D BC-TSP optimizasyon modelinin (`src/uav_bc_tsp_3d.py`) ürettiği rotaları **QGroundControl v5** içinde **3D View** ile açmanı ve **Python + NumPy + MAVLink** canlı simülatörüyle gerçek zamanlı uçurmanı adım adım anlatır.

---

## 1. Hızlı Kurulum Kontrolü

Proje klasöründe (`opti_project`) gerekli Python paketlerinin kurulu olduğundan emin ol:

```powershell
pip install -r requirements.txt
```

---

## 2. QGroundControl v5'te 3D View'ı Açma

1. **QGroundControl**'ü aç.
2. Sol üstteki **Q ikonuna (Application Settings)** tıkla.
3. Sol menüden **Fly View** sekmesine gir.
4. Aşağı kaydırıp **3D View** bölümünde **Enabled** anahtarını **ON** yap.
5. *(Opsiyonel — 3D Binalar için `.osm` haritası):*
   - Aşağıdaki komutla İzmir Ekonomi Üniversitesi kampüsünün OpenStreetMap 3D bina dosyasını otomatik indirebilirsin:
     ```powershell
     python src/qgc_export.py --download-osm
     ```
   - Bu komut `missions/ieu_campus_3d.osm` dosyasını oluşturur.
   - QGC'de **Application Settings → Fly View → 3D View → Path to the OSM file** kısmından bu `.osm` dosyasını seç.
   - *Not:* `.osm` dosyası seçmeden de 3D View çalışır; sadece kampüs binaları yerine düz harita zemini üzerinde 3D uçuş yolu ve drone görünür.

---

## 3. Yöntem A — Hazır `.plan` Dosyalarını QGC'de Açma (Statik 3D Önizleme)

4 senaryonun tamamı için QGroundControl `.plan` dosyalarını yeniden üretmek istersen:

```powershell
python src/qgc_export.py
```

Üretilen dosyalar (`missions/` klasöründe):
- `missions/scenario1_full_tour.plan` — Tam tur (şarjsız, `B_max = 150`)
- `missions/scenario2_with_charging.plan` — Ara şarj istasyonlu tam tur (`B_max = 65`)
- `missions/scenario3_partial_rtl.plan` — Kısıtlı batarya ile kısmi tur + üsse dönüş (`B_max = 35`)
- `missions/scenario4_emergency_land.plan` — Kritik batarya (`B_init = 12`) ile en yakın güvenli alana acil iniş (`SL2`)

*(Opsiyonel: `--with-fence` eklersen kampüs çevresine Geofence sınırı da eklenir. Güvenli iniş alanları `SL1` ve `SL2` otomatik olarak **Rally Points** şeklinde eklenir.)*

### QGC'de Açma:
1. Sol üstteki menüden **Plan View** (rota ikonu) ekranına geç.
2. Sağ üstten **File → Open...** tıkla ve `missions/scenario2_with_charging.plan` dosyasını seç.
3. Harita otomatik olarak **İzmir Ekonomi Üniversitesi** (`38.388700, 27.044900`) üzerine gider; 3D yükseklik profilini alt grafikten görebilirsin.

---

## 4. Yöntem B — Python + NumPy ile Canlı 3D Uçuş Simülasyonu (Önerilen)

Ekstra ArduPilot SITL veya Mission Planner kurmadan, tamamen **Python + NumPy + `pymavlink`** ile çalışan 3D simülatörü başlatıp drone'u doğrudan **QGroundControl 3D View** içinde canlı uçurabilirsin.

### Adım 1: QGroundControl'ü Aç
- QGroundControl açık olsun (**Fly View** ekranında kalabilirsin). QGC varsayılan olarak **UDP 14550** portunu otomatik dinler (ek bağlantı ayarı gerekmez).

### Adım 2: Canlı 3D Simülatörü Başlat
Terminalde istediğin senaryoyu çalıştır:

```powershell
# Senaryo 2 (Ara şarj istasyonlu rota, 2x hızda)
python src/qgc_live_sim.py --scenario 2 --speed 2.0
```

Diğer örnekler:
```powershell
# Senaryo 1 (Tam tur, 3x hızda, bitince başa sarsın)
python src/qgc_live_sim.py --scenario 1 --speed 3.0 --loop

# Senaryo 4 (Acil iniş, 1x gerçek zamanlı hızda)
python src/qgc_live_sim.py --scenario 4 --speed 1.0

# Rastgele Mod (başlangıç bataryası, 3D hedefler ve şarj istasyonları her seferinde rastgele!)
python src/qgc_live_sim.py --random --speed 2.0

# Özelleştirilmiş Rastgele Mod (ör. 6 hedef, 3 şarj istasyonu, belirli seed)
python src/qgc_live_sim.py --random --targets 6 --chargers 3 --b-max 75 --seed 42 --speed 2.0
```

### Adım 3: 3D View'da İzle
1. Terminal çalıştığı anda QGroundControl otomatik olarak araca bağlanır ve 3D rotayı (waypoint'leri) haritaya çeker.
2. Sol araç çubuğundaki **3D View** ikonuna tıkla.
3. Şunları canlı olarak görebilirsin:
   - Drone'un 3D irtifa değişimleri (`40m → 75m → 90m → ...`) ve yönelimi (`roll/pitch/yaw`)
   - Üst bardaki **canlı batarya yüzdesi** (tırmanışta hızlı, alçalışta yavaş azalır)
   - Şarj istasyonuna (`CS1`/`CS2`) alçalıp beklerken bataryanın **%100'e dolması** ve ekrana düşen durum mesajları

---

## 5. Kendi Optimizasyon / NumPy Kodlarını Ekleme

- **Hedefleri veya batarya parametrelerini değiştirmek için:** `src/qgc_export.py` içindeki `get_default_scenarios()` fonksiyonundaki `targets_5`, `charging_stations`, `safe_landing_zones` veya `b_max` değerlerini güncelle. Hem `qgc_export.py` hem `qgc_live_sim.py` bu fonksiyonu ortak kullanır.
- **Gerçek ArduPilot SITL ile kullanmak istersen:** SITL'i `udp:127.0.0.1:14550` çıkışıyla başlattığında QGC doğrudan bağlanır; üretilen `.plan` dosyasını **Plan View → Upload** diyerek gerçek SITL'e yükleyip uçurabilirsin.

---

## Sorun Giderme

- **QGC bağlanmıyor:** Application Settings → **Comm Links** bölümünde **AutoConnect: UDP** işaretli olduğundan emin ol. Hâlâ bağlanmazsa yeni bir UDP linki ekle (`Port: 14550`).
- **3D View ikonu görünmüyor:** QGroundControl **v5.x** kullandığından ve **Application Settings → Fly View → 3D View → Enabled** ayarının açık olduğundan emin ol; ayarı açtıktan sonra QGC'yi kapatıp açmak gerekebilir.
- **OSM binaları görünmüyor:** `python src/qgc_export.py --download-osm` komutunu çalıştırıp oluşan `missions/ieu_campus_3d.osm` dosyasını QGC 3D View ayarlarında seç.
