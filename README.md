# Rover RASSOR Project

Repositorio de software para el Rover RASSOR de la Research Unit of Robotics (RUR).

El proyecto está dividido en dos espacios de trabajo ROS 2:
1. **`onboard_ws` (Robot / Raspberry Pi):** Control de bajo nivel, cinemática de motores (micro-ROS), captura de sensores (Intel RealSense L515) y **emisor** de telemetría, profundidad y video hacia LiveKit Cloud.
2. **`offboard_ws` (PC Central / Ground Station):** **Receptor** de datos LiveKit, reconstrucción de nube de puntos 3D (`PointCloud2`), odometría, SLAM Toolbox, visualización en RViz2 y navegación autónoma Nav2.

---

## Arquitectura General

```
┌─────────────────────────────────────────────────────────────────┐
│                    ROBOT / ROVER (onboard_ws)                   │
├────────────────────────────────┬────────────────────────────────┤
│   Hardware & Sensores          │   Nodos ROS 2                  │
│   • Intel RealSense L515       │   • realsense2_camera          │
│   • Microcontrolador Motores   │   • micro_ros_agent            │
│   • Raspberry Pi               │   • rassor_kinematics          │
│                                │   • livekit_client (EMISOR)    │
└────────────────────────────────┴───────────────┬────────────────┘
                                                 │
                                 LiveKit WebRTC Cloud
                                                 │
┌────────────────────────────────────────────────▼────────────────┐
│                   PC CENTRAL (offboard_ws)                      │
├────────────────────────────────┬────────────────────────────────┤
│   Recepción & Procesamiento    │   Navegación & Control         │
│   • livekit_agent (RECEPTOR)   │   • depthimage_to_laserscan    │
│   • PointCloud2 (RGB + Depth)  │   • slam_toolbox               │
│   • Extracción IMU/Odometría   │   • nav2_planner (A* / Dijk.)  │
│   • RViz2                      │   • rover_teleop_joy           │
└────────────────────────────────┴────────────────────────────────┘
```

---

## Guia de Inicio Rapido

### 1. En el Robot (Raspberry Pi - `onboard_ws`)
Inicia la cámara RealSense L515 y el cliente emisor LiveKit:
```bash
cd ~/RUR/rover_rassor_project-/onboard_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rassor_bringup launch_composable_realsense.py
```

### 2. En la PC Central (`offboard_ws`)
Inicia el receptor de nube de puntos, la conversión a escáner láser y RViz2:
```bash
cd ~/RUR/rover_rassor_project-/offboard_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rover_rassor_bringup livekit_receiver.launch.py
```

---

## Estructura del Repositorio

* [onboard_ws/](onboard_ws/): Espacio de trabajo del rover (emisor).
  * `livekit_client`: Emisor WebRTC de cámara, compresión LZ4 de profundidad y sincronización IMU.
  * `rassor_bringup`: Launch composable de cámara RealSense y puente de cinemática.
  * `rassor_kinematics`: Cinemática diferencial de tracción del rover.
* [offboard_ws/](offboard_ws/): Espacio de trabajo de la estación base (receptor).
  * `livekit_agent`: Receptor de streams LiveKit y generador de nube de puntos 3D. Ver [documentación detallada](offboard_ws/src/livekit_agent/README.md).
  * `rover_rassor_bringup`: Launchers de estación base (`livekit_receiver.launch.py`, simulación y RViz).
  * `rover_rassor_description`: Modelos URDF/XACRO y mallas del rover.
  * `rover_rassor_mapping`: Mapeo 2D (`slam_toolbox`).
  * `rover_rassor_navigation`: Servidor de navegación Nav2 y mapas de costos.
  * `rover_rassor_planning`: Plugins globales C++ (A* y Dijkstra).
* [firmware/](firmware/): Firmware de control de actuadores para el microcontrolador.
