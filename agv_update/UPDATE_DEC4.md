# Update — December 4, 2026 (AGV + RFID area)

Latest versions of the code tested on the robot.

## Contents

| Folder | What |
|---|---|
| `agv_navigation/agv_navigation/` | ROS 2 nodes (copy into `~/ros2_ws/src/agv_navigation/agv_navigation/`) |
| `agv_navigation/launch/` | `agv_sistema.launch.py` (AprilTag, map, RFID, MQTT telemetry, AWS link, camera stream) |
| `dashboard/` | `agv_dashboard.html` — open in any browser (`?sim=1` = simulation mode) |
| `simulation/` | Offline A* route planner and route animation |
| `docs/` | Final engineering report of the AGV + RFID area |

## Nodes

- `navegacion_obstaculos` — mission state machine, A* / taught routes, gyro heading PID, LiDAR obstacle stop, remote orders, emergency stop.
- `navegacion_astar` — same navigation without LiDAR and remote orders (fallback).
- `grabar_rutas` — keyboard teach-and-repeat recorder (station routes and exits) → `~/rutas_agv.yaml`.
- `lector_rfid` — checks `STATION:02` (block 4) and writes the inventory `BOX:nn GOOD:nnn` (block 8) when the PLC releases the AGV.
- `escribir_tarjeta` — provisioning tool for new cards.
- `enlace_aws` — AWS IoT Core bridge (`mps/agv/estado`, `mps/agv/cmd`).
- `telemetria_mqtt` — HiveMQ bridge (pose, events, dashboard commands).
- `camara_web` — MJPEG stream of the AprilTag camera (port 8081).

## Run

```bash
cd ~/ros2_ws && colcon build --packages-select agv_navigation && source install/setup.bash
ros2 launch agv_navigation agv_sistema.launch.py
ros2 run agv_navigation navegacion_obstaculos --ros-args --params-file ~/rutas_agv.yaml
```

`setup.py` must list the entry points `navegacion_obstaculos`, `grabar_rutas`, `escribir_tarjeta`, `camara_web`, `telemetria_mqtt`, `enlace_aws`, `lector_rfid`.

**AWS certificates are NOT in the repository** (`*.pem`, `*.crt`, `*.key`, `agv_aws/` are in `.gitignore`).
