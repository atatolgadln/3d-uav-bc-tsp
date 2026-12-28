# 3D UAV BC-TSP Routing & Real-World Web Drone Simulator

**3D Battery-Constrained Traveling Salesman Problem (BC-TSP)** optimizasyon modeli ile **gerçek OpenStreetMap (OSM) 3D binaları** üzerinde çalışan **otonom LiDAR engelden kaçınmalı Web Tabanlı 3D Drone Simülatörü** ve **QGroundControl v5** entegrasyonu.

---

## Özellikler

### 1. Real-World 3D Web Simülatörü (`web_sim/` + `src/sim3d_server.py`)
- **Gerçek İEÜ / Balçova 3D Şehir Haritası (`src/osm_map.py`):** `missions/ieu_campus_3d.osm` dosyasından **1.432 gerçek 3D bina** ve **206 yol** çıkarılarak Three.js üzerinde yüksek performanslı birleştirilmiş geometri (merged `BufferGeometry`) ile render edilir.
- **6-DOF Uçuş Fiziği & Otonom LiDAR Engelden Kaçınma (`web_sim/flight_engine.js`):**
  - 7 ışınlı ileri LiDAR taraması ve çatı güvenlik tabanı algılaması.
  - Drone önüne bina çıktığında yüksekliğe göre anlık **yukarı tırmanma (`CLIMB OVER`)** veya açık tarafa **yanal kavisli manevra (`DODGE LEFT / RIGHT`)** yapar; binaların içinden geçmez (**0 çarpışma**).
  - İvmelenme, yaklaşma frenlemesi, dönüşlerde yana yatış (`roll`), hızlanma/frenlemede burun eğimi (`pitch`) ve rüzgar türbülansı.
- **Akıllı Batarya Failsafe & %0 Motor Kesme:**
  - Batarya `%12` altına düştüğünde otomatik **FAILSAFE** moduna geçip en yakın şarj istasyonu (`CS`) veya acil iniş alanına (`SL`) yönlenir.
  - Batarya `%0` olduğunda yatay itki anında kesilir (`BATT_EMPTY`), drone bulunduğu güvenli zemin/çatıya inip motorları kapatır (`DISARMED`).
- **Harita-Bilinçli Rastgele 3D Senaryo Üretici:**
  - Arayüzdeki **🎲 Rastgele 3D Senaryo** butonu her tıklamada binalardan temiz açık zeminlere şarj/iniş pedleri ve binaların üstüne 3D hedefler yerleştirip MILP çözücüyle yeni bir optimal rota üretir.
- **Optimal (MILP) vs. Optimize Edilmemiş (Naive) Karşılaştırma Modu:**
  - Arayüzdeki **⚡ Optimal (MILP)** / **🐌 Optimize Edilmemiş** anahtarıyla drone'u hem MILP optimal rotasında hem de optimize edilmemiş FIFO sırasında uçurup 3D sahnede ve enerji kartında birebir kıyaslayabilirsin.
- **Kamera & Görselleştirme:**
  - `Serbest`, `Takip`, `FPV` (drone gözünden) ve `Üstten` kamera modları.
  - **Planlanan MILP Rota (mor kesikli)** vs. **Gerçek 3D Uçuş İzi (turkuaz)** ve gerçek zamanlı enerji karşılaştırması.
  - Gündüz / Gece atmosferi, canlı LiDAR lazer ışınları ve algılanan bina vurgusu.

### 2. 3D BC-TSP Optimizasyon Modeli (`src/uav_bc_tsp_3d.py`)
- PuLP (MILP) ile asimetrik 3D enerji tüketimi modellemesi:
  - Yatay uçuş: `0.05 br/m`
  - Tırmanış: `0.15 br/m`
  - Alçalış: `0.03 br/m`
- Ara şarj istasyonları (`CS1`, `CS2`), güvenli acil iniş alanları (`SL1`, `SL2`) ve kısmi tur / RTL desteği.

### 3. QGroundControl v5 3D View & Canlı MAVLink Simülasyonu
- `src/qgc_export.py` ile QGC `.plan` üretimi ve `src/qgc_live_sim.py` ile `pymavlink` üzerinden canlı 3D uçuş.
- Detaylı kullanım için [QGROUNDCONTROL_3D_REHBER.md](QGROUNDCONTROL_3D_REHBER.md) dosyasına bakabilirsin.

---

## Kurulum

Python 3.10+ ortamında bağımlılıkları yükle:

```bash
pip install -r requirements.txt
```

---

## Web Tabanlı 3D Simülatörü Çalıştırma

Proje kök dizininde sunucuyu başlat:

```bash
python src/sim3d_server.py --host 127.0.0.1 --port 8766
```

Ardından tarayıcıda aç:

```text
http://127.0.0.1:8766
```

### Arayüz Kullanımı
1. Sol panelden hazır bir `.plan` / `.waypoints` görevi seç veya **🎲 Rastgele 3D Senaryo** butonuna tıkla.
2. Alt bardan **▶ Oynat** butonuna bas; hızı (`1x` – `8x`) ve kamera modunu (`Serbest`, `Takip`, `FPV`, `Üstten`) dilediğin gibi değiştir.
3. Sol paneldeki anahtarlardan **3D Bina Kaçınma (LiDAR)**, **LiDAR Lazer Işınları**, **Rüzgar & Türbülans** ve **Gündüz Atmosferi** seçeneklerini anlık açıp kapatabilirsin.

---

## Telefon Sürümü (Sunucusuz)

`mobile_sim/` klasörü, 3D simülatörün Python sunucusu gerektirmeyen telefon sürümüdür. Dikey ve yatay ekran düzeni vardır. Herhangi bir statik sunucuyla açılır:

```bash
python -m http.server 8080 --directory mobile_sim
```

- **Random 3D Scenario** yeni problem çözmez, aynı MILP modeliyle önceden çözülmüş 32 senaryodan birini açar.
- MAVLink / SITL bağlantısı yoktur.
- `web_sim/` veya harita değişirse `python tools/mobile/generate_data.py` ve ardından `python tools/mobile/build.py` ile yeniden üretilir. `mobile_sim/` içindeki dosyaları elle düzenleme.

---

## Proje Yapısı

```text
opti_project/
├── src/
│   ├── sim3d_server.py          # FastAPI 3D Web Simülatör & MAVLink köprü sunucusu
│   ├── osm_map.py               # OSM 3D bina/yol çözümleyici ve zemin açıklık kontrolü
│   ├── uav_bc_tsp_3d.py         # 3D BC-TSP MILP optimizasyon modeli (PuLP)
│   ├── qgc_export.py            # QGroundControl .plan üretici
│   ├── qgc_live_sim.py          # QGroundControl canlı MAVLink simülatörü
│   ├── mission_planner_export.py
│   └── visualize_3d.py
├── web_sim/
│   ├── index.html               # 3D HUD & kontrol arayüzü
│   ├── style.css                # Modern HUD stilleri
│   ├── app.js                   # Three.js 3D sahne, OSM binaları, LiDAR görselleştirme
│   └── flight_engine.js         # 6-DOF uçuş fiziği, LiDAR engel kaçınma & batarya failsafe
├── mobile_sim/                  # Sunucusuz telefon sürümü (üretilmiş dosyalar)
├── tools/mobile/                # Telefon sürümünü üreten betikler
├── missions/
│   ├── ieu_campus_3d.osm        # İEÜ / Balçova OpenStreetMap 3D harita verisi
│   ├── scenario1_full_tour.plan
│   ├── scenario2_with_charging.plan
│   ├── scenario3_partial_rtl.plan
│   ├── scenario4_emergency_land.plan
│   └── *.waypoints
├── QGROUNDCONTROL_3D_REHBER.md
├── MISSION_PLANNER_3D_REHBER.md
├── requirements.txt
└── README.md
```
