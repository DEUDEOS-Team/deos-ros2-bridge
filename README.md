# DEOS ROS 2 Bridge (`deos_ros_bridge`)

C++17 tabanlı, yüksek performanslı **ROS 2 (Eclipse CycloneDDS)** ve **DEOS Gömülü Araç Kontrol Ağı (STM32 VCU)** köprü düğümü.

---

## 1. Genel Bakış ve Mimari

Bu paket, Raspberry Pi 5 (veya x86 IPC) üzerinde çalışan Autoware/DEOS otonom sürüş yığını ile araç üzerindeki merkezi mikrodenetleyici (**Main STM32 / VCU**) ve CAN-FD aktüatörleri (Traction, Steering, Brake, BMS, IMU) arasındaki çift yönlü veri akışını ve protokol çevrimini yönetir.

Köprü, DEOS ağı üzerinde **`0x03` (`DEOS_NODE_ROS_BRIDGE`)** düğüm kimliği ve **`0x20` (DEOS Protocol v2.0, 9-Bayt Universal Header)** çerçeve formatıyla çalışır.

```text
┌────────────────────────────────────────────────────────┐
│         DEOS OTONOM SÜRÜŞ YIĞINI (ROS 2 Jazzy)         │
│   Sensing, Perception, Localization, Planning, Gate    │
└───────────────────────────┬────────────────────────────┘
                            │ CycloneDDS (/deos/*, RELIABLE)
                            ▼
┌────────────────────────────────────────────────────────┐
│             AĞ KÖPRÜSÜ (deos_ros_bridge)               │
│  - Ham /cmd_vel -> DEOS_SERVICE_MOTION (0x04) CMD_VEL  │
│    (SETPOINT, 0.001 m/s & rad/s, CAN_BROADCAST 0xFE)   │
│  - STM32 IMU Kuaterniyon & ECU Twist Telemetrisi       │
│  - VCU Heartbeat -> motion_enable & autonomy_enable    │
│  - Tekrarlı E-Stop + Brake ECU Koruması (200 ms)       │
└───────────────────────────┬────────────────────────────┘
                            │ Raw UDP (eth0, Port 5001)
                            ▼
┌────────────────────────────────────────────────────────┐
│             ANA ARAÇ KONTROLCÜSÜ (STM32 VCU)           │
│           DEOS Yönlendirici, State Machine, LEDs       │
└───────────────────────────┬────────────────────────────┘
                            │ CAN-FD Omurgası
             ┌──────────────┼──────────────┐
             ▼              ▼              ▼
     [ Traction ECU ] [ Steering ECU ] [ Brake / BMS / IMU ]
```

---

## 2. Ağ ve Çerçeve (Framing) Formatı

* **Protokol:** Bağlantısız UDP soketi (`SOCK_DGRAM`, `SO_BINDTODEVICE: eth0`, çoklu paket kuyruk boşaltmalı `poll`)
* **Hedef STM32 Adresi:** `192.168.1.10:5001` (Pi statik IP: `192.168.1.20/24`)
* **Çift Yönlü Heartbeat & Otomatik IMU Aboneliği:** Köprü her `500 ms`'de bir `DEOS_CMD_SYSTEM_HEARTBEAT` yollar ve IMU aboneliği onaylanana veya bağlantı kopup geri gelene kadar `DEOS_CMD_SYSTEM_SUBSCRIBE` isteğini otomatik yeniler.
* **UDP Tel Çerçevesi:** `[1 Bayt Uzunluk] + [9 Bayt Universal Header (v2.0 / 0x20)] + [0..60 Bayt Payload]` (Little-Endian).

---

## 3. ROS 2 Arayüzü (`deos_root: "/deos"` Varsayılanı)

### Abonelikler (ROS 2 $\rightarrow$ STM32, QoS: `RELIABLE`)
| Topic | Mesaj Tipi | Açıklama |
| :--- | :--- | :--- |
| `/deos/control/cmd_vel` | `geometry_msgs/msg/Twist` | REP-103 doğrusal hız ($v$, m/s) ve açısal hız ($\omega$, rad/s; $+$ = Sol); kinematik dönüşüm yapılmadan `DEOS_CLASS_SETPOINT` + `DEOS_SERVICE_MOTION (0x04) / CMD_VEL (0x01)` ile `0.001` sabit nokta hassasiyetinde `CAN_BROADCAST (0xFE)` olarak iletilir. |
| `/deos/safety/emergency_stop` | `std_msgs/msg/Bool` | Kontrol kapısından gelen acil durdurma (`True` -> hız=0 + `%100` Brake ECU). |
| `/deos/failsafe/out/emergency_stop` | `std_msgs/msg/Bool` | Sistem sağlık denetçisinden gelen acil durdurma mandalı. |
| `/deos/hardware/set_state` | `std_msgs/msg/UInt8` | VCU durum geçiş komutu (`1: STANDBY`, `2: READY`, `3: ACTIVE`, `5: SAFE`). |
| `/deos/actuators/lights/headlight` | `std_msgs/msg/Bool` | Ön far kontrolü (durum değişim önbellekli). |
| `/deos/actuators/lights/brake` | `std_msgs/msg/Bool` | Fren lambası kontrolü. |
| `/deos/actuators/signals/left` | `std_msgs/msg/Bool` | Sol sinyal kontrolü. |
| `/deos/actuators/signals/right` | `std_msgs/msg/Bool` | Sağ sinyal kontrolü. |
| `/deos/actuators/signals/hazard` | `std_msgs/msg/Bool` | Dörtlü flaşör kontrolü. |
| `/deos/network/ping` | `std_msgs/msg/UInt32` | İsteğe bağlı STM32 hat doğrulama PING tetikleyicisi. |

### Yayıncılar (STM32 $\rightarrow$ ROS 2, QoS: `RELIABLE`)
| Topic | Mesaj Tipi | Açıklama |
| :--- | :--- | :--- |
| `/deos/hardware/motion_enable` | `std_msgs/msg/Bool` | 20 Hz; VCU `ACTIVE (3)` iken `true`, aksi halde veya timeout'ta `false`. |
| `/deos/hardware/autonomy_enable` | `std_msgs/msg/Bool` | 20 Hz; VCU `READY (2)` veya `ACTIVE (3)` iken `true`. |
| `/deos/sensors/imu/data` | `sensor_msgs/msg/Imu` | 50 Hz; ivme, jiroskop ve tümleşik Roll/Pitch/Yaw kuaterniyonu (`imu_link`). |
| `/deos/vehicle/state/speed` | `std_msgs/msg/Float32` | Güncel araç hızı ($\text{m/s}$, işaretli `int16` @ `0.001 m/s`, geri yönde negatif). |
| `/deos/vehicle/state/steering_angle` | `std_msgs/msg/Float32` | Güncel ön tekerlek açısı ($\text{rad}$, REP-103 $+$ = Sol). |
| `/deos/vehicle/twist` | `geometry_msgs/msg/TwistWithCovarianceStamped` | EKF tünel içi dead-reckoning için Traction hızı + Steering ECU ölçülen şasi yaw hızı (`base_link`). |
| `/deos/vehicle/state_machine/state` | `std_msgs/msg/UInt8` | STM32 VCU güncel durum makinesi kodu (`0..6`). |
| `/deos/vehicle/bms/voltage` | `std_msgs/msg/Float32` | Batarya paket voltajı ($\text{V}$). |
| `/deos/vehicle/bms/soc` | `std_msgs/msg/Float32` | Batarya doluluk oranı ($\%$). |
| `/deos/lighting/response` | `std_msgs/msg/UInt8MultiArray` | STM32 aydınlatma komut yanıtları. |
| `/deos/network/pong` | `std_msgs/msg/UInt32` | STM32 PONG yanıtı. |

---

## 4. Derleme ve Çalıştırma

```bash
git submodule update --init --recursive vendor/deos_protocol
colcon build --packages-select deos_ros_bridge --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch deos_ros_bridge bridge.launch.py
```

Docker Compose (CycloneDDS aktif):
```bash
docker compose --env-file /dev/null -f deploy/compose.yaml up -d --build
```

### Gelen / giden paket logları

`packet_log_mode` çalışma sırasında değiştirilebilir: `off` (varsayılan),
`control` (IMU örnekleri ve heartbeat hariç), `all` (tüm geçerli paketler).
Log kapalıyken paket geçmişi tutulmaz. Bu ayar developer/prod modundan bağımsızdır.

Pi'de komut/yanıt loglarını açın:

```bash
docker exec deos-ros-bridge bash -c 'source /opt/ros/jazzy/setup.bash; ros2 param set /deos_ros_bridge packet_log_mode control'
docker logs --follow --since 1s deos-ros-bridge 2>&1 | grep --line-buffered 'PACKET '
```

Yalnız gelenler için grep desenini `PACKET RX`, yalnız gidenler için `PACKET TX` yapın.
IMU ve heartbeat dahil görmek için `control` yerine `all` kullanın.
İzleyiciden Ctrl+C ile çıkmak loglamayı kapatmaz. İşiniz bitince kapatın:

```bash
docker exec deos-ros-bridge bash -c "source /opt/ros/jazzy/setup.bash; ros2 param set /deos_ros_bridge packet_log_mode '\"off\"'"
```

Her satırda RX/TX, kaynak/hedef node, sıra numarası, sınıf, servis, komut ve hex
payload bulunur. PING/PONG için ayrıca ondalık `id` yazılır. `TX OK` yalnız yerel
UDP gönderiminin başarılı olduğunu gösterir; karşı tarafın aldığını doğrulamak
için ilgili RX yanıtını kontrol edin. `RX OK` protokol doğrulamasını geçtiğini
ifade eder; handler tarafından işlendiği veya ROS'a yayınlandığı garantisi değildir.
Geçersiz RX paketleri etkin modda en fazla saniyede bir uyarılır.
Docker logları 3 × 10 MB ile sınırlıdır. Kalıcı açılış modu `config/params.yaml`
üzerinden belirlenir; `ros2 param set` değişikliği konteyner yeniden başlatılana kadardır.

### Heartbeat iletimi

Varsayılan olarak `std_msgs/msg/Empty` tipindeki `/deos/vehicle/heartbeat`
mesajları Main STM32'ye iletilir. `require_autonomy_heartbeat: true` iken
ROS heartbeat kesilirse bridge kendisi heartbeat üretmez; IMU abonelik kontrolü
`heartbeat_interval_ms` periyoduyla devam eder. Gelen heartbeat'ler
`autonomy_heartbeat_min_period_ms` ile sınırlandırılır (varsayılan 50 ms / en çok 20 Hz).
BEST_EFFORT ve RELIABLE yayıncılar tek BEST_EFFORT aboneliğiyle desteklenir.

Topic adı `vehicle_heartbeat_topic` ile değiştirilebilir. Önceki `main`
sürümündeki `heartbeat_topic` parametresi de desteklenir; ikisi verilirse
`vehicle_heartbeat_topic` önceliklidir. `require_autonomy_heartbeat: false`
yalnız açıkça seçilen test kullanımı için zamanlayıcıdan heartbeat üretir.

Heartbeat entegrasyon testi (Docker gerekir, Pi'ye veya fiziksel STM32'ye bağlanmaz):

```bash
docker build -t deos-ros-bridge:ci .
python3 test/heartbeat_integration.py
```

Test eski topic parametresini, BEST_EFFORT/RELIABLE uyumluluğunu, frekans sınırını,
ROS heartbeat kesilince iletimin durmasını ve açıkça seçilen test fallback'ini doğrular.
Oluşturduğu iki konteyneri ve izole ağı sonunda kaldırır.
