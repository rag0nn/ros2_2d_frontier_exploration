
# maze_package Projesi

Bu proje TurtleBot3 (TB3) robotu için özel labirent dünyalarında simülasyon çalıştırmayı ve robotun labirentte gezinmesini sağlamayı amaçlar. Proje ROS 2 ve Gazebo tabanlıdır. Haritalama gibi diğer node'ları da içerir.

## Klasör Yapısı

- `src/maze_pkg/` : Ana ROS paketi ve kaynak kodlar
- `config/` : Konfigürasyon dosyaları (ör: tb3_maze_world.yaml)
- `build/`, `install/`, `log/` : ROS2 Derleme, kurulum ve log klasörleri

## Kurulum

### 1. Bağımlılıklar
- ROS 2 (Önerilen: Foxy veya üstü)
- Gazebo
- Python 3
- Gerekli Python paketleri: `numpy`, `opencv-python`

Python paketlerini yüklemek için:
```bash
pip install numpy opencv-python
```

### 2. Workspace Kurulumu
```bash
cd ~/Desktop/ene_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## Labirent Haritası Üretimi
Bu proje doğrudan world_genration reposu ile entegre olarak çalıştırılabilir.

### Örnek Kullanım
```bash

Turtlebot3 modelini tanımlayın.
export TURTLEBOT3_MODEL=burger 

BU ROS2 komutuyla dünyayı başlatın. Tb3 haritanın config dosyasında tanımlanan x,y kombinasyonlarının birinde rastgele olarak spawn edilecektir.
ros2 launch maze_pkg tb3_maze_world.launch.py
```

### Sadece Haritayı Görüntülemek
```bash
ros2 launch maze_pkg maze_world.launch.py
```

## Robotu Kontrol Etme
Robotun sol taraftaki ve ön taraftaki duvarları hesaba katarak haritayı dolaşmasını sağlamak.
```bash
ros2 run maze_pkg wall_fallower1
```

## Lidar Kullanarak Haritalama Yapmak
Robotun içerisindeki Lidar sensörünün gördüğü noktaların haritasını çıkartmak.
```bash
ros2 run maze_pkg cartographer
```

## Konfigürasyon
Harita parametreleri farklı launch şekiilerine göre `config/tb3_maze_world.yaml` ve `config/maze_world.yaml` dosyalarında ayarlanmalıdır.

## Diğer Yardımcı Node'lar

- `lidar_odom_listener.py` : Yayınlanan LıdarScan sınıfını bir kereliğine dinlerek bir .txt dosyasına kaydetmeye yarar.
```bash
ros2 run maze_pkg scan_listener
```
- `tf_baselink_listener.py` : Yayınlanan odom'dan base_link'e olan TF dönüşümlerini dinleyen node'dur.
```bash
ros2 run maze_pkg tf_base_link_listener`
```
