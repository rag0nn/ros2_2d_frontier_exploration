
# wall_fallowing Projesi

`wall_fallowing` projesi, TurtleBot3 (TB3) robotu için özel labirent dünyalarında simülasyon çalıştırmayı ve robotun labirentte gezinmesini sağlamayı amaçlar. Proje ROS 2 ve Gazebo tabanlıdır.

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
source /opt/ros/foxy/setup.bash
colcon build
source install/setup.bash
```

## Labirent Haritası Üretimi
Bu proje doğrudan world_genration reposu ile entegredir.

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

## Konfigürasyon
Harita parametreleri farklı launch şekiilerine göre `config/tb3_maze_world.yaml` ve `config/maze_world.yaml` dosyalarında ayarlanmalıdır.
