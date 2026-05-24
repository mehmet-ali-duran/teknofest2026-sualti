# TEKNOFEST 2026 — İleri Kategori Sualtı Simülasyon Ortamı

BlueROV2 + ArduSub SITL + MAVROS + Gazebo DAVE ortamında çalışan sualtı aracı simülasyonu
ve PySide6 tabanlı kontrol arayüzü (GUI).

**Platform:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic

---

## İçerik

| Paket | Açıklama |
|---|---|
| `sualti_bringup` | Tek komutla tüm simülasyonu başlatan launch paketi |
| `sualti_gui` | PySide6 tabanlı kontrol ve izleme arayüzü |
| `overlays/` | DAVE kaynak dosyalarına uygulanan değişiklikler (underwater camera, parkur) |
| `scripts/apply_overlays.sh` | Overlay değişikliklerini dave kaynak ağacına kopyalayan script |

---

## Kurulum

> **Toplam süre:** ~60–90 dakika (bağlantı hızına göre değişir)

### Adım 1 — Ubuntu 24.04 + ROS 2 Jazzy

ROS 2 Jazzy kurulu değilse: https://docs.ros.org/en/jazzy/Installation.html

### Adım 2 — DAVE workspace kurulumu

Resmi DAVE kurulum talimatlarını takip edin:
https://dave-ros2.notion.site/Installation-Tutorial-fcc36eee94cb4c76a0b06f71d17bb360

Kurulum sonunda şu yapı oluşmalı:

```
~/dave_ws/
├── src/
│   ├── dave/
│   ├── dockwater/
│   └── rocker/
└── install/
```

Build:
```bash
cd ~/dave_ws
colcon build --symlink-install
source install/setup.bash
```

`.bashrc`'ye ekleyin (kurulum talimatında da belirtiliyor):
```bash
source /opt/ros/jazzy/setup.bash
source ~/dave_ws/install/setup.bash
```

### Adım 3 — ArduPilot / ArduSub SITL kurulumu

```bash
cd ~
git clone https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git submodule update --init --recursive

# Bağımlılıklar
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile

# ArduSub build
./waf configure --board sitl
./waf sub
```

Doğrulama:
```bash
~/ardupilot/build/sitl/bin/ardusub --version
```

### Adım 4 — ArduPilot Gazebo Plugin kurulumu

```bash
cd ~
git clone https://github.com/ArduPilot/ardupilot_gazebo.git
cd ~/ardupilot_gazebo
export GZ_VERSION=harmonic

sudo apt update
sudo apt install -y libgz-sim8-dev rapidjson-dev
sudo apt install -y libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev

mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
make -j$(nproc)
```

Plugin path'i `.bashrc`'ye ekleyin:
```bash
echo 'export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH}' >> ~/.bashrc
source ~/.bashrc
```

Doğrulama:
```bash
ls ~/ardupilot_gazebo/build/libArduPilotPlugin.so
```

### Adım 5 — GeographicLib veri setleri

MAVROS için gereklidir:
```bash
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh
```

### Adım 6 — Bu repoyu kurun

```bash
cd ~/dave_ws/src
git clone https://github.com/mehmet-ali-duran/teknofest2026-sualti.git

# Klasör adı kontrol: sualti_bringup ve sualti_gui src/ altında görünmeli
ls ~/dave_ws/src/teknofest2026-sualti/
```

> **Not:** Repoyu doğrudan `dave_ws/src/` içine clone'layın. Alt klasör oluşturmayın.

### Adım 7 — Overlay dosyalarını uygulayın

Bu script DAVE kaynak dosyalarını (bluerov2 model + world) değiştirir ve yedek alır:

```bash
cd ~/dave_ws/src/teknofest2026-sualti/sualti_bringup
bash scripts/apply_overlays.sh
```

### Adım 8 — Workspace build edin

```bash
cd ~/dave_ws
colcon build --symlink-install
source install/setup.bash
```

### Adım 9 — PySide6 kurulumu (GUI için)

```bash
/usr/bin/python3 -m pip install --user --break-system-packages PySide6
```

---

## Kullanım

### Simülasyonu başlat

```bash
# Eski süreçleri temizle (gerekirse)
pkill -f "gz sim"; pkill -f ardusub; pkill -f mavros
pkill -f keyboard_publisher; pkill -f ardusub_manual_control
pkill -f parameter_bridge; pkill -f joy_node; pkill -f robot_config.py

# Terminal 1 — Simülasyon (Gazebo + ArduSub + MAVROS + joystick + kamera)
source ~/dave_ws/install/setup.bash
ros2 launch sualti_bringup gorev1_manual_bringup.launch.py
```

~35 saniye içinde sistem hazır hale gelir. Durum kontrolü:
```bash
# Terminal 2
source ~/dave_ws/install/setup.bash
ros2 topic echo --once /mavros/state
```

Beklenen:
```yaml
connected: true
armed: true
manual_input: true
mode: ALT_HOLD
```

### GUI'yi başlat

```bash
# Terminal 2 (veya farklı terminal)
source ~/dave_ws/install/setup.bash
ros2 run sualti_gui sualti_gui
```

> **Not:** Bringup ile başlatınca GUI içindeki Joystick/Bridge butonlarına **basmayın** — zaten çalışıyor.

### Manuel mod/arm komutları

```bash
source ~/dave_ws/install/setup.bash

# Durum kontrolü
ros2 topic echo --once /mavros/state

# STABILIZE mod
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{base_mode: 0, custom_mode: 'STABILIZE'}"

# ALT_HOLD (derinlik tutucu) mod
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{base_mode: 0, custom_mode: 'ALT_HOLD'}"

# Arm
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"

# Disarm
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: false}"
```

---

## Spawn parametreleri

Araç başlangıç konumunu değiştirmek için:
```bash
ros2 launch sualti_bringup gorev1_manual_bringup.launch.py \
  rov_x:=21.0 rov_y:=4.0 rov_z:=-92.0
```

Mevcut varsayılan değerler Görev 1 parkurunun (~3 metre) üzerinde bir başlangıç noktası verir:
- Parkur: `x=13, y=0, z=-95`
- BlueROV2: `x=21, y=4, z=-92`

---

## Sorun giderme

### `No JSON sensor message received`
ArduPilotPlugin yüklenmemiş demektir.
```bash
echo $GZ_SIM_SYSTEM_PLUGIN_PATH
# ~/ardupilot_gazebo/build göründüğünden emin olun
```

### MAVROS `connected: false`
ArduPilotPlugin ile ArduSub arasında UDP bağlantı sorunu. `~/ardupilot_gazebo/build/libArduPilotPlugin.so` dosyasının mevcut olduğunu doğrulayın.

### GeographicLib hatası
```bash
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh
```

### Parkur görünmüyor
```bash
# GZ_SIM_RESOURCE_PATH parkur modelini içermeli
echo $GZ_SIM_RESOURCE_PATH
# veya
gz model --list
```

### Joystick algılanmıyor
```bash
ls /dev/input/js*
ros2 run joy joy_node --ros-args -p device_id:=0
ros2 topic echo /joy
```

---

## Sistem mimarisi

```
Gazebo BlueROV2
↔ ArduPilotPlugin  (~/ardupilot_gazebo/build/libArduPilotPlugin.so)
↔ ArduSub SITL     (~/ardupilot/build/sitl/bin/ardusub)
↔ MAVROS
↔ ardusub_manual_control.py
↔ /joy (joy_node) veya /keyboard/joy (keyboard_publisher.py)

sualti_gui (PySide6)
↔ /mavros/state, /mavros/battery, /mavros/local_position/pose
↔ /model/bluerov2/camera (ROS2 topic, bridge ile)
↔ /sim_underwater_camera/simulated_image (DAVE direkt yayar)
↔ /joy (görselleştirme)
```

---

## Lisans

MIT
