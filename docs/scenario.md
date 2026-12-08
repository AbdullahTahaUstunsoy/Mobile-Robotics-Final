# Final Projesi: Senaryo ve Kararlar

> BIMU4101 Mobile Robotics Final Projesi. Grup: ara sınavdaki 3 kişilik grup.
> Bu dosya şimdiye kadar alınan tasarım kararlarını toplar. Yeni karar alındıkça güncellenir.
> Son güncelleme: 2026-12-02

## 1. Bizden istenenler (Final_Project.pdf özeti)

| Aşama | İstenen | RViz'de gösterilecek |
|---|---|---|
| **1. Haritalama** | SLAM ile 2D occupancy grid; teleop veya otonom sürüş; `.pgm` + `.yaml` repoya | Harita oluşurken ve bittikten sonra |
| **2. Konum belirleme** | SLAM kapalı, kayıtlı haritada localization; **yanlış başlangıç pozu** testi, toparlanma ve sınırlamalar | Parçacık bulutu ve robot ilerledikçe toplanması |
| **3. Navigasyon** | Sırayla **en az 3 hedef**; harita kaydedildikten sonra eklenen **yeni engelden** yerel planlayıcıyla kaçış | Global/local plan, global/local costmap |

**Teknik şartlar**
- Kendi ROS 2 paketimiz: launch dosyaları, parametre yaml'ları, kayıtlı harita, RViz ayarları.
- `mapping.launch.py`: dünya + robot + SLAM + RViz
- `navigation.launch.py`: dünya + robot + kayıtlı harita + localization + navigasyon + RViz
- Parametreler robota göre ayarlanacak (footprint, topic/frame adları, hız sınırları, costmap). Varsayılanlar yetmez, değişiklikler raporda açıklanacak.
- TF ağacı eksiksiz: `map → odom → base_link → sensör frame'leri`, rqt_tf_tree ekran görüntüsü.
- Her node'da `use_sim_time: true`.
- Dünya: duvar/oda/koridor + engeller. Boş dünya veya tek oda yetmez.
- Robotun topic adları ve mesaj tipleri belgelenecek.

**Teslim**
- Tek ortak repo. **Her üye kendi işini kendisi commit'ler.** README'de kurulum ve çalıştırma adımları olacak.
- Rapor `student1ID_student2ID_student3ID.pdf`, CANVAS'a **27 Aralık 2026 Pazar 23:59**'a kadar. İçerik: üyeler + repo linki, node/topic/TF diyagramı, değiştirilen parametreler ve nedenleri, sonuç ekran görüntüleri, sorunlar ve sınırlamalar, katkı tablosu.
- Sunum + **canlı demo**: **28 Aralık 2026 Pazartesi 14:00, K-Z06**. Herkes kendi katkısını anlatır. **Yedek demo videosu** şart.

## 2. Robot: ara sınav robotu (karar verildi)

Kendi robotumuzu navigasyona uyarlamak PDF'e göre **bonus**. TurtleBot3 sadece yedek (`turtlebot3_gazebo` makinede kurulu).

Ara sınav reposu: `../Mobile-Robotics-Projesi` (`src/description`, `src/bringup`, `src/behavior`).

| Arayüz | Topic | Mesaj tipi | Not |
|---|---|---|---|
| Lazer | `/scan` | `sensor_msgs/LaserScan` | 360°, 360 ölçüm, 0.12–8 m, frame `lidar_link`, yerden ~0.23 m |
| Odometri | `/odom` | `nav_msgs/Odometry` | Gazebo DiffDrive (4 tekerlek, kayarak dönen) |
| Hız komutu | `/cmd_vel` | `geometry_msgs/Twist` | |
| TF | `/tf` | `tf2_msgs/TFMessage` | `odom → base_footprint` Gazebo'dan, gerisi URDF'den |
| IMU | `/imu` | `sensor_msgs/Imu` | EKF için |
| Kamera | `/camera/image_raw` | `sensor_msgs/Image` | Sağa bakıyor; hasat katmanı için |
| Saat | `/clock` | `rosgraph_msgs/Clock` | |

- Gövde 0.55 × 0.35 m. Footprint **dikdörtgen poligon** olacak, yarıçap değil.
- **Bilinen sorun:** kayarak dönen yapı yüzünden dönüşlerde odometri sapıyor. Çözüm: robot_localization EKF (`/odom` + `/imu`), AMCL `alpha` ayarı, dönüş hızı sınırı.
- Kurulacak paketler (Lyrical, apt'ta mevcut): `ros-lyrical-navigation2`, `ros-lyrical-nav2-bringup`, `ros-lyrical-slam-toolbox` + `ros-lyrical-robot-localization`.

## 3. Senaryo: Sera Kompleksi Hasat ve Denetim Robotu

**Tek cümle:** Sera salonlarını dolaşıp elma hasat eden, kasası dolunca hasadı teslim noktasına götüren ve pili azalınca şarj istasyonuna kendisi dönen robot.

### Harita (yeni Gazebo dünyası)
```
┌───────────┬─────────────────────────┐
│  ŞARJ     │   SERA SALONU A         │
│  İSTASYONU│   ▓▓▓▓▓▓▓  ▓▓▓▓▓▓▓      │  4 sıra
│   [⚡]    │   ▓▓▓▓▓▓▓  ▓▓▓▓▓▓▓      │
├──kapı─────┴──kapı──────────────────┤
│        ANA KORİDOR   (← yeni engel burada)
├──kapı─────┬──────────kapı──────────┤
│  HASAT    │   SERA SALONU B         │  3 sıra + su tankı
│  TESLİM   │   ▓▓▓▓▓▓▓  ▓▓▓▓▓  (●)   │  (A'dan farkı)
│   [▣]     │   ▓▓▓▓▓▓▓  ▓▓▓▓▓        │
└───────────┴─────────────────────────┘
```
- Şarj istasyonu haritanın başlangıç noktası (0,0) ve robotun başlangıç yeri.
- **Paketleme yok:** robotun kolu yok. O oda **Hasat Teslim Noktası** oldu. Robot gidip bekler, kasa boşaltılır.
- **Sıralar LiDAR yüksekliğine kadar dolu kutu** (saksı yatağı) olacak. İnce ayaklı masalarda tarama ayakların arasından geçer, harita bozulur.
- **A ve B salonları bilerek benzer ama aynı değil** (sıra sayısı, su tankı, kapı yeri). Benzerlik konum belirleme sınırlaması olarak raporda tartışılacak, farklar da toparlanmayı mümkün kılacak.

### Üç aşamanın senaryodaki karşılığı
| Aşama | Senaryoda |
|---|---|
| Haritalama | İlk kurulum: robot şarjdan çıkıp teleop ile bütün tesisi gezer, harita kaydedilir. |
| Konum belirleme | **Kaçırılmış robot:** "çalışan robotu başka salona taşıdı". AMCL robotu A'da sanır, robot B'dedir. Global localization (parçacıkları haritanın tamamına dağıtma) + dönme ile toparlanma gösterilir. |
| Navigasyon | Görev turu (≥3 hedef) + şarja dönüş. Yeni engel: koridora bırakılmış **hasat kasası / el arabası**, demo sırasında script ile Gazebo'ya eklenir. |

### Görev akışı
```
[⚡ Şarj] ─► Salon A/B hasat noktaları ─► (kasa doldu mu?)
                ▲                              │ evet
                │ hayır, sonraki nokta         ▼
                └────────────────── [▣ Teslim]: kasayı boşalt (ağırlık ≈ 0)

             pil < %20 ise her an ──► [⚡ Şarj] ──► kaldığı yerden devam
```
Tek bir **görev durum makinesi** üç olayla karar verir ve Nav2'ye hedef gönderir (`NavigateToPose` / `FollowWaypoints`):
- **Kasa ağırlığı** → teslim noktasına git
- **Pil seviyesi** → şarja dön
- **Kamera elmayı tanıdı** → hasat et

Hedefler YAML'dan okunur. Her hedefin sonucu loglanır (süre, başarılı/başarısız).

### Şarj istasyonu
- **Sanal pil node'u:** `/odom`'dan katedilen yol ve süreye göre pil seviyesini düşürür, `/battery_state` (`sensor_msgs/BatteryState`) yayınlar.
- %20 altında tur kesilir, şarja dönülür, şarj bitince tura devam edilir. Demoda pil elle düşürülüp eve dönüş gösterilir.
- Yanaşma: **önce basit "hedefe git + sıkı tolerans"**. Zaman kalırsa Nav2 docking server (opennav_docking).

### Hasat: Yol B (karar verildi)
Gerçek robot kol (MoveIt + tutucu) **yapılmayacak**: kapsam dışı, riskli, notlandırılan konu değil.

**Simüle hasat:**
1. Robot hasat noktasına navigasyonla gider.
2. Ara sınavdaki kamera / OpenCV kodu kırmızı elmayı tanır.
3. Hasat node'u Gazebo servisiyle elmayı ağaçtan **siler** ve robotun üstündeki **kasaya yeni elma ekler**.
4. Elma fiziksel nesne, kasada durur ve ağırlık yapar.

### Ağırlık sensörü
- Kasa robota **sabit eklemle** bağlı. Gazebo **ForceTorque** sensörü eklemdeki dikey kuvveti ölçer.
- Node kuvveti kilograma çevirir ve `/crate/weight` olarak yayınlar. İvmelenme dalgalanmasına karşı filtre uygulanır.
- Elma ≈ 0.15 kg. Eşik örneğin **5 elma ≈ 0.75 kg → kasa dolu**.
- **Risk:** URDF→SDF dönüşümü sabit eklemleri birleştirir, `preserveFixedJoint` gerekir. Olmazsa **yedek:** kasadaki elma sayısından sanal ağırlık.
- Teslimde boşaltma: kasadaki elmalar silinir, ağırlık ≈ 0 olur.

## 4. Kapsam katmanları (öncelik sırası)

| Katman | İçerik | Hedef |
|---|---|---|
| **1. Zorunlu** | İskelet, sera dünyası, SLAM, AMCL, Nav2, 3 hedef, yeni engel, TF, raporun zorunlu kısımları | 27 Aralık'tan çok önce |
| **2. Bonus** | Kendi robotumuz, EKF (IMU + odometri), görev node'u, sanal pil + şarja dönüş, engeli script ile ekleme | Senaryonun omurgası |
| **3. Gösteri** | Kamera ile simüle hasat, kasa, ağırlık sensörü, teslim; opsiyonel docking server | Zaman kaldıkça |

Yeni katmana, bir önceki katman çalışmadan geçilmez. 3. katman yarım kalsa da 1+2 tek başına eksiksiz bir proje.

## 5. Plan ve iş bölümü

**Yöntem:** önce özelliksiz, **çalışan bir iskelet**. Üç kişi onun üstünde paralel çalışır.

**İlk commit'ler (iskelet): ara sınavda kamerayı yapan üye (P2) atar.**

Planlanan iskelet yapısı:
```
Mobile-Robotics-Final/
├── src/
│   ├── greenhouse_description/   # ara sınav robotu (URDF/xacro)
│   ├── greenhouse_bringup/       # sera kompleksi dünyası, sim.launch.py, bridge.yaml
│   └── greenhouse_navigation/    # final paketi
│       ├── launch/  mapping.launch.py, navigation.launch.py
│       ├── config/  slam.yaml, amcl.yaml, nav2.yaml
│       ├── maps/
│       └── rviz/    mapping.rviz, navigation.rviz
├── docs/scenario.md (bu dosya)
├── README.md, .gitignore, ruff + CI
```
**İskelet bitti sayılması için:** `colcon build` temiz; robot yeni dünyada açılıyor ve teleop ile sürülüyor; `/scan`, `/odom`, `/tf`, `/clock` geliyor; TF `odom → base_footprint → base_link → lidar_link`.

**İş bölümü önerisi (henüz kesinleşmedi; ayrıntılı İngilizce hali: `docs/task_division_proposal.pdf`):**
- **P1:** dünya + haritalama (slam_toolbox, `mapping.launch.py`, harita kaydı)
- **P2:** konum belirleme (map_server + AMCL, yanlış poz testi), EKF, sanal pil
- **P3:** navigasyon (Nav2 ayarı, costmap, footprint, `navigation.launch.py`), görev durum makinesi, yeni engel
- **Hasat + kasa + ağırlık sensörü:** kamera tecrübesi nedeniyle iskeleti kuran üyeye uygun
- **Ortak:** rapor, README, demo videosu (herkes kendi kısmını yazar)

## 6. Açık konular
- [ ] İş bölümü grupla kesinleşecek.
- [x] `robot_localization` Lyrical'da apt'ta var (`ros-lyrical-robot-localization`).
- [ ] Durak noktalarında kamera denetimi/hasat hangi noktalarda olacak, elma sayısı ve yerleri.
- [ ] ForceTorque + `preserveFixedJoint` denemesi (erken prototip, risk yüksek).
- [ ] **LiDAR kendi gövdesini görüyor:** en yakın ölçüm ~0.20 m, büyük ihtimalle kamera direği (lidar x=0.2, direk x=0). Haritada ve costmap'te robotun üstünde sahte engel bırakabilir. Çözüm seçenekleri: `laser_filters` ile açı aralığı maskeleme, SLAM/costmap'te `min_laser_range` / `obstacle_min_range`, ya da direği taşımak. P1/P3 karar verecek.

## 7. İskelet durumu (2026-12-02)
- [x] 4 paket: `greenhouse_description`, `greenhouse_bringup`, `greenhouse_navigation`, `greenhouse_behavior`; `colcon build` temiz.
- [x] Sera kompleksi dünyası `tools/generate_world.py` ile üretiliyor (`gz sdf -k` geçerli). SDF elle düzenlenmez.
- [x] Robot şarj istasyonunda doğuyor (dünya x=0.9, y=4.0, yaw=0). `/scan`, `/odom`, `/imu`, `/tf`, `/clock` geliyor. TF `odom → base_footprint → base_link → lidar_link/imu_link` tam. `/cmd_vel` ile sürüş test edildi.
- [x] `mapping.launch.py` / `navigation.launch.py` şimdilik sadece sim + RViz (TODO'lar dosyada).
- [x] `GZ_IP=127.0.0.1` launch'ta: Cloudflare WARP gibi VPN'ler gz-transport keşfini bozuyor, robot hiç doğmuyordu.
