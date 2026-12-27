# Canlı demo planı

28 Aralık 2026 Pazartesi 14:00, K-Z06. Her terminalde önce, repo kök klasöründe:
```bash
source /opt/ros/lyrical/setup.bash && source install/setup.bash
```

## Demodan önce

- [ ] `git pull`, `colcon build --symlink-install`, launch'ların bir kez denenmesi
- [ ] Yedek video diskte ve açılıyor
- [ ] Laptop şarjda, VPN kapalı
- [ ] Açık kalmış simülasyon yok: `pgrep -a gz-sim` boş dönmeli

**Her adımdan sonra** launch terminalinde Ctrl+C, sonra yine `pgrep -a gz-sim`. Çıkan süreç varsa
`kill <pid>`. İki simülasyon aynı topic'lere yazar ve robot hareket etmez.

## Adımlar

| # | Gösterilecek | Anlatan |
|---|---|---|
| 1 | Haritalama | Abdullah Taha Üstünsoy |
| 2 | Yanlış başlangıç pozu ve toparlanma | Batuhan Akın |
| 3 | Üç hedef | Meriç Şenduran |
| 4 | Haritada olmayan engel | Meriç Şenduran |
| 5 | Görev: hasat, teslim, şarja dönüş (zaman kalırsa) | Birlikte |

### 1. Haritalama

```bash
ros2 launch greenhouse_navigation mapping.launch.py
ros2 run greenhouse_behavior wasd_teleop      # ikinci terminal
```
Şarj odasından koridora çıkın; harita RViz'de büyür. Yavaş dönün. Bütün binayı gezmeye gerek yok,
kayıtlı harita repoda. Kaydetme komutu README'de.

### 2. Yanlış başlangıç pozu

Adım 2, 3 ve 4 aynı launch ile yapılır, arada kapatmayın:
```bash
ros2 launch greenhouse_navigation navigation.launch.py
```
1. RViz'de **2D Pose Estimate** ile robotu B salonuna koyun. Lidar noktaları duvarlara oturmaz.
2. Parçacıkları bütün haritaya yayın:
   `ros2 service call /reinitialize_global_localization std_srvs/srv/Empty "{}"`
3. `ros2 run greenhouse_behavior wasd_teleop` ile yavaşça koridora çıkın; parçacıklar toplanır.
   Sıralar arasında yanlış koridora oturabilir (testte 4,4 m); kapıdan çıkınca düzelir.
4. Yanlış konumda yazılan engelleri silin:
   `ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap "{}"`
5. Teleop'u kapatın. Toparlanmazsa **2D Pose Estimate** ile doğru yeri verin ve bunun bir sınırlama
   olduğunu söyleyin.

### 3. Üç hedef

```bash
ros2 action send_goal /follow_waypoints nav2_msgs/action/FollowWaypoints "{poses: [
  {header: {frame_id: map}, pose: {position: {x: 6.2, y: -8.3}, orientation: {z: -0.7071, w: 0.7071}}},
  {header: {frame_id: map}, pose: {position: {x: 1.1, y: -8.0}, orientation: {z: 1.0, w: 0.0}}},
  {header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}]}"
```
Gösterin: mavi global plan, robotla kayan yerel costmap.

### 4. Yeni engel

Robot istasyondayken:
```bash
python3 tools/spawn_obstacle.py --at 5.5 -0.3   # koridora turuncu kasa, 30 cm yanda
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 8.4, y: 0.3}, orientation: {z: 0.7071, w: 0.7071}}}}"
python3 tools/spawn_obstacle.py --remove   # tekrar denemek için
```
Gösterin: kasa haritada yok; lidar görünce costmap'te belirir ve plan çevresinden dolaşır. `--at` değerini
değiştirmeyin: kasa koridorun tam ortasındayken robot iki testin birinde takıldı, 30 cm yandayken dört
testin dördünde geçti. Kasayı kapıya da koymayın: robot geçemez ve hedefi iptal eder.

### 5. Görev

```bash
ros2 launch greenhouse_navigation mission.launch.py lanes:=hall_a0_west,hall_a0_east
ros2 service call /battery/set_low std_srvs/srv/Trigger "{}"   # şarja dönüşü göstermek için
```
Bütün tur yaklaşık 10 dakika sürer; bir kısmını gösterip videoya geçin.

## Takılırsa

- Launch 30 saniyede hazır olmazsa bir kez kapatıp açın, ikinci kez olmazsa videoya geçin.
- Yedek videolar (`Yedek_Video` klasörü, repoda değil; demo bilgisayarına kopyalayın):
  `1_Haritalama.mp4`, `2_Yanlis_Poz.mp4`, `3_Uc_Hedef.mp4`, `4_Yeni_Engel.mp4`
