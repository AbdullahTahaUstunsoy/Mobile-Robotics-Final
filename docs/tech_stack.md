# Teknoloji yığını önerisi (taslak)

> Grup toplantısı için öneri. Grup onaylayana kadar kesin değildir. Senaryo ve kararlar: [scenario.md](scenario.md).

Hedef dağıtım: **ROS 2 Lyrical**, Gazebo. Aşağıdaki paketlerin hepsi Lyrical için apt'ta mevcut.

## Özet

| Adım | Paket | Algoritma |
|---|---|---|
| Haritalama | `slam_toolbox` | Graph-based SLAM (scan matching + loop closure + poz grafiği optimizasyonu) |
| Konum belirleme | `nav2_amcl` | Adaptive Monte Carlo Localization (parçacık filtresi, KLD-sampling) |
| Durum kestirimi | `robot_localization` | Extended Kalman Filter (odometri + IMU) |
| Navigasyon | `navigation2` (Nav2) | A* global planlayıcı, DWB/MPPI yerel kontrolcü, katmanlı costmap, behavior tree |

## 1. Haritalama: slam_toolbox

- **Algoritma:** Graph-based SLAM. Her LiDAR taraması bir öncekiyle hizalanır (scan matching, Karto tabanlı). Robot pozları bir graf olarak tutulur. Robot daha önce geçtiği bir yere döndüğünde **loop closure** ile graf optimize edilir ve birikmiş kayma düzeltilir.
- **Mod:** `online_async`.
- **Harita kaydı:** `nav2_map_server` içindeki `map_saver_cli` ile `.pgm` + `.yaml`, `greenhouse_navigation/maps/` altına.
- **Alternatif:** Cartographer. Ayarı daha zor ve ROS 2 bakımı zayıf, bu yüzden tercih edilmedi.

## 2. Konum belirleme: AMCL (`nav2_amcl`)

- **Algoritma:** Parçacık filtresi. Her parçacık bir poz tahminidir.
  - **Hareket modeli:** Parçacıklar odometriye göre kaydırılır, gürültü eklenir.
  - **Ölçüm modeli:** Likelihood field. LiDAR taramasının haritayla uyumuna göre her parçacığa ağırlık verilir.
  - **Yeniden örnekleme:** İyi uyuşan parçacıklar çoğalır. KLD-sampling ile robot eminken parçacık sayısı azalır, emin değilken artar.
- **Yanlış başlangıç pozu testi:** Robot Salon A'dan alınıp Salon B'ye konur. Salonlar bilerek benzer yapıldığı için konum karışabilir. Kurtarma yolları:
  - `/reinitialize_global_localization` servisi parçacıkları tüm haritaya yayar.
  - `recovery_alpha_slow` / `recovery_alpha_fast` parametreleri rastgele parçacık ekler.

### Durum kestirimi: robot_localization (EKF)

- Tekerlek odometrisini (`/odom`) ve IMU'yu (`/imu`) **Extended Kalman Filter** ile birleştirir, daha düzgün bir `odom → base_footprint` dönüşümü yayınlar.
- AMCL'nin yerine geçmez, onu besler: AMCL `map → odom` dönüşümünü düzeltir, EKF `odom → base` dönüşümünü yumuşatır.
- Robotumuz skid-steer, dönüşlerde tekerlekler kayar ve odometri sapar. Raporda **sadece odometri / EKF karşılaştırması** gösterilebilir.

## 3. Navigasyon: Nav2

Nav2 birçok sunucudan oluşan bir yığındır. Her parça için algoritma ayrı seçilir:

| Parça | Görevi | Seçenekler | Öneri |
|---|---|---|---|
| Global planner | Haritada başlangıçtan hedefe tüm yolu çizer | NavFn (Dijkstra/A*), Smac 2D, Smac Hybrid-A*, Theta* | **NavFn (A*)** veya **Smac 2D** |
| Controller (yerel planlayıcı) | Yolu takip ederken hız komutunu üretir, yeni engelden kaçar | DWB (DWA türevi), MPPI, Regulated Pure Pursuit | Başlangıç **DWB**. İyi çalışırsa **MPPI** (örnekleme tabanlı model öngörülü kontrol). |
| Costmap'ler | Engel haritaları | static, obstacle, inflation katmanları | Global: static + obstacle + inflation. Local: obstacle + inflation. |
| BT Navigator | Planla, takip et, başarısız olursa kurtar akışı | Varsayılan BT XML | Varsayılan |
| Recovery behaviors | Robot sıkıştığında ne yapılacağı | spin, backup, wait | Varsayılan |
| Waypoint follower | Birden fazla hedefe sırayla gitme | `FollowWaypoints` | 3 hedefli görev için |
| Velocity smoother / collision monitor | Hız yumuşatma, acil durma | | İsteğe bağlı |

**Haritada olmayan yeni engelden kaçma** işini local costmap'in obstacle katmanı ile controller birlikte yapar.

Robota göre ayarlanacak parametreler: dikdörtgen `footprint`, hız ve ivme sınırları, `inflation_radius`, topic ve frame adları, her node'da `use_sim_time: true`.

## 4. Yardımcı paketler

| Paket | Kullanım |
|---|---|
| `laser_filters` | LiDAR'ın kamera direğini görme sorunu (~0.20 m): ilgili açı aralığını taramadan çıkarır |
| `nav2_bringup` | Hazır launch dosyaları ve örnek parametreler. Kendi parametre dosyalarımız buradan türetilir. |
| `opennav_docking` | Şarj istasyonuna hassas yanaşma (3. katman, zaman kalırsa) |

## Kurulum

```bash
sudo apt install ros-lyrical-navigation2 ros-lyrical-nav2-bringup \
  ros-lyrical-slam-toolbox ros-lyrical-robot-localization ros-lyrical-laser-filters
```
