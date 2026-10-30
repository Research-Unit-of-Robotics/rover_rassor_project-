# offboard_ws — Estación Terrestre & Receptor (PC Central)

Este espacio de trabajo (`offboard_ws`) está diseñado para ejecutarse en la **PC Central / Estación Terrestre** del operador.

Actúa como el **Receptor (Receiver)** de telemetría y sensores del Rover RASSOR, emparejándose directamente con el emisor que corre en el robot ([onboard_ws](https://github.com/Research-Unit-of-Robotics/rover_rassor_project-/blob/main/onboard_ws/)).

---

## Proposito del Espacio de Trabajo

1. **Receptor LiveKit WebRTC:** Se conecta a la sala de LiveKit Cloud y se suscribe a los canales transmitidos por el robot desde `onboard_ws`.
2. **Reconstructor 3D de Nube de Puntos:** Descomprime el payload de profundidad (LZ4), toma los intrínsecos de la cámara (`CameraInfo`) recibidos dinámicamente y el stream RGB para generar en tiempo real una nube de puntos densa y coloreada (`sensor_msgs/msg/PointCloud2`).
3. **Conversión a Láser 2D (`/scan`):** Convierte el plano de profundidad a un escáner láser virtual 2D mediante `depthimage_to_laserscan` para permitir mapeo y navegación sin necesidad de un sensor LiDAR físico adicional de 360°.
4. **Mapeo y Navegación:** Alimenta `slam_toolbox` ([rover_rassor_mapping](src/rover_rassor_mapping/)) y Nav2 ([rover_rassor_navigation](src/rover_rassor_navigation/)) con los planificadores globales C++ A* y Dijkstra ([rover_rassor_planning](src/rover_rassor_planning/)).
5. **Visualización RViz2:** Configuración predefinida para monitorear la nube de puntos 3D, el video de la cámara y el estado de la cinemática del rover.

---

## Emparejamiento: Rover (`onboard_ws`) <-> PC Central (`offboard_ws`)

```
┌────────────────────────────────────────────────────────┐
│             ROVER / RASPBERRY PI (onboard_ws)          │
│                                                        │
│  • realsense2_camera (Intel L515 LiDAR Camera)         │
│  • livekit_client (EMISOR WebRTC):                     │
│     - VideoTrack: RGB (VP8)                            │
│     - DataTrack 'depth': Imagen Profundidad (LZ4)      │
│     - DataTrack 'joint_state': IMU + Articulaciones    │
│     - DataTrack 'config': Calibración / CameraInfo     │
└───────────────────────────┬────────────────────────────┘
                            │ LiveKit WebRTC Cloud
                            ▼
┌────────────────────────────────────────────────────────┐
│             PC CENTRAL / OPERADOR (offboard_ws)        │
│                                                        │
│  • livekit_agent (RECEPTOR WebRTC):                    │
│     - livekit_camera_receiver.py                       │
│     - Publica: /camera/depth/color/points (PointCloud2)│
│     - Publica: /camera/depth/image_rect_raw            │
│     - Publica: /camera/color/image_raw + camera_info   │
│     - Publica: /camera/imu + /joint_states             │
│     - Emite: TFs estáticos del sensor (TF2)            │
│  • depthimage_to_laserscan -> publica /scan            │
│  • RViz2 con perfil l515_pointcloud.rviz               │
└────────────────────────────────────────────────────────┘
```

---

## Requisitos Previos

* **Sistema Operativo:** Ubuntu 22.04 (ROS 2 Humble) o Ubuntu 24.04 (ROS 2 Jazzy).
* **ROS 2:** Instalado (`desktop` recomendado).
* **Python:** 3.10 o superior con `pip`.
* **Paquetes ROS 2:**
  ```bash
  sudo apt-get update && sudo apt-get install -y \
    ros-$ROS_DISTRO-depthimage-to-laserscan \
    ros-$ROS_DISTRO-sensor-msgs-py \
    ros-$ROS_DISTRO-slam-toolbox \
    ros-$ROS_DISTRO-nav2-bringup
  ```

---

## Guia de Instalacion y Uso (Paso a Paso)

### 1. Instalar Dependencias Python del Receptor
En la raíz de `offboard_ws`, ejecuta:
```bash
pip install -r requirements.txt
```
*(O si usas un entorno virtual como `~/venvs/l515-livekit`, actívalo antes de instalar).*

### 2. Configurar Credenciales de Conexión
Copia la plantilla de variables de entorno y agrega tus credenciales de LiveKit:
```bash
cp .env.example .env
nano .env  # o abre con tu editor favorito
```
Define tu URL y Token:
```env
LIVEKIT_URL=wss://<tu-instancia>.livekit.cloud
LIVEKIT_TOKEN=<tu_token_jwt>
```

### 3. Compilar el Espacio de Trabajo
```bash
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --packages-select livekit_agent rover_rassor_bringup rover_rassor_planning rover_rassor_navigation rover_rassor_mapping
source install/setup.bash
```

### 4. Iniciar el Receptor Completo con RViz2
Para arrancar el receptor, generar la nube de puntos y abrir RViz2:
```bash
ros2 launch rover_rassor_bringup livekit_receiver.launch.py
```

*Argumentos adicionales:*
* Sin interfaz gráfica (headless / SSH):
  ```bash
  ros2 launch rover_rassor_bringup livekit_receiver.launch.py use_rviz:=false
  ```
* Desactivar conversión a láser virtual:
  ```bash
  ros2 launch rover_rassor_bringup livekit_receiver.launch.py enable_laser_scan:=false
  ```

### 5. (Opcional) Ejecutar Solo el Nodo Receptor sin Launch
```bash
source install/setup.bash
ros2 run livekit_agent livekit_camera_receiver.py
```

---

## Topicos ROS 2 Publicados por el Receptor

| Tópico | Tipo de Mensaje | Descripción |
| :--- | :--- | :--- |
| `/camera/depth/color/points` | `sensor_msgs/PointCloud2` | **Nube de puntos 3D coloreada** reconstruida a partir de la profundidad L515 y RGB. |
| `/camera/depth/image_rect_raw` | `sensor_msgs/Image` | Imagen de profundidad descomprimida (`16UC1`). |
| `/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | Intrínsecos ópticos de profundidad (`K, D, R, P`). |
| `/camera/color/image_raw` | `sensor_msgs/Image` | Imagen RGB en color (`rgb8`). |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | Intrínsecos ópticos del sensor de color. |
| `/camera/imu` | `sensor_msgs/Imu` | Inerciales del L515 sincronizados con los timestamps de profundidad. |
| `/joint_states` | `sensor_msgs/JointState` | Posiciones y velocidades de las ruedas y articulaciones del rover. |
| `/scan` | `sensor_msgs/LaserScan` | Escáner 2D virtual generado por `depthimage_to_laserscan`. |

---

## Estructura de Scripts y Archivos Clave

* [src/livekit_agent/scripts/livekit_camera_receiver.py](src/livekit_agent/scripts/livekit_camera_receiver.py): Nodo receptor WebRTC completo, descompresor LZ4, generador de nube de puntos 3D y sincronizador de timestamps.
* [src/livekit_agent/scripts/rover_payload_pb2.py](src/livekit_agent/scripts/rover_payload_pb2.py): Clases serializadoras generadas por Protobuf para deserializar la telemetría del rover.
* [src/rover_rassor_bringup/launch/livekit_receiver.launch.py](src/rover_rassor_bringup/launch/livekit_receiver.launch.py): Launcher oficial de la estación base.
* [src/rover_rassor_bringup/rviz/l515_pointcloud.rviz](src/rover_rassor_bringup/rviz/l515_pointcloud.rviz): Perfil de visualización RViz2 preparado con PointCloud2, imagen de cámara y TFs.
* [requirements.txt](requirements.txt): Lista de librerías Python necesarias.
* [.env.example](.env.example): Plantilla de credenciales.
