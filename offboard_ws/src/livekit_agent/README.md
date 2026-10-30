# livekit_agent (LiveKit Receiver - PC Central)

Paquete receptor ROS 2 que se ejecuta en la **PC Central (Ground Station)** para recibir la telemetría, video y datos de profundidad transmitidos por el rover desde `onboard_ws/src/livekit_client` a través de LiveKit WebRTC.

---

## Arquitectura Emisor / Receptor

```
┌──────────────────────────────────────────────┐
│        ROBOT / RASPBERRY PI (onboard_ws)     │
│  - realsense2_camera (L515 LiDAR/RGB/IMU)    │
│  - livekit_client (Emisor WebRTC)            │
└──────────────────────┬───────────────────────┘
                       │ LiveKit Cloud (WebRTC)
                       ▼
┌──────────────────────────────────────────────┐
│             PC CENTRAL (offboard_ws)         │
│  - livekit_agent (Receptor WebRTC)           │
│    • livekit_camera_receiver.py              │
│    • Reconstrucción 3D PointCloud2           │
│    • depthimage_to_laserscan -> /scan        │
│    • RViz2 / SLAM Toolbox / Nav2             │
└──────────────────────────────────────────────┘
```

---

## Canales y Emparejamiento con `onboard_ws`

| Canal LiveKit | Enviado por `onboard_ws` | Recibido y Publicado en ROS 2 por `livekit_agent` (PC Central) | Tipo de Mensaje |
| :--- | :--- | :--- | :--- |
| **`depth`** (DataTrack) | `DepthFrame` (LZ4) | `/camera/depth/image_rect_raw`<br>`/camera/depth/color/points` (3D Nube de Puntos) | `sensor_msgs/Image`<br>`sensor_msgs/PointCloud2` |
| **`camera`** (VideoTrack) | Video RGB VP8 | `/camera/color/image_raw`<br>`/camera/color/camera_info` | `sensor_msgs/Image`<br>`sensor_msgs/CameraInfo` |
| **`joint_state`** (DataTrack) | `VehicleTelemetry` | `/camera/imu`<br>`/joint_states` | `sensor_msgs/Imu`<br>`sensor_msgs/JointState` |
| **`config`** (DataTrack) | `RobotConfig` | Intrínsecos de cámara (`fx, fy, cx, cy, depth_scale`) y covarianzas | Calibración interna |

---

## Ejecucion en la PC Central

### Opcion 1: Launch Completo (Receptor + Nube de Puntos + LaserScan + RViz2)
```bash
cd ~/RUR/rover_rassor_project-/offboard_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rover_rassor_bringup livekit_receiver.launch.py
```

*Argumentos disponibles:*
* `use_rviz:=true|false` (por defecto `true`): Inicia RViz2 con el perfil de nube de puntos.
* `enable_laser_scan:=true|false` (por defecto `true`): Convierte la profundidad a `/scan` para SLAM y Nav2.

### Opcion 2: Ejecucion del Nodo Receptor Independiente
```bash
ros2 run livekit_agent livekit_camera_receiver.py
```

### Opcion 3: Nodo C++ (Componente)
```bash
ros2 run livekit_agent livekit_node
```

---

## Configuracion y Credenciales
El receptor lee automáticamente las credenciales desde `offboard_ws/.env`:
```env
LIVEKIT_URL=wss://<tu-instancia>.livekit.cloud
LIVEKIT_TOKEN=<token_de_acceso>
# Opcional (si se usa API key/secret):
# LIVEKIT_API_KEY=...
# LIVEKIT_API_SECRET=...
```
