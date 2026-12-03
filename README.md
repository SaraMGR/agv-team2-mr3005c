# Tracked AGV – Team 2 (MR3005C.602 Cyber-physical Systems)

ROS 2 Jazzy package for a skid-steer tank robot (Rubik Pi 3 + ESP32-S3 micro-ROS) that
identifies its start point with AprilTags (IDs 1–4), plans with A* on an occupancy grid of the
corridor ring, follows the path with an IMU heading PID + cross-track correction, docks at Station 2
(AprilTag 200 + MFRC522 RFID) and hands over to the Festo MPS PLC through Node-RED (AWS IoT Core).

**Team:** Cesar López Manzo (A01660536) · Carlos Elías Sumano (A01667022) ·
Sara Manuela Gil Ramírez (A01665258) · Regina Elena Alcántara López (A01659176)

## Main nodes (`agv_navigation/agv_navigation/`)
| Node | Role |
|---|---|
| `navegacion_astar` | State machine: IMU calibration → start tag → A* → turn/straight → docking → PLC wait → exit. Encoder + gyro odometry, heading PID. Publishes `/motors_pwm`, `/robot_pose`, `/agv_evento`. |
| `mapa_anillo` | Occupancy grid (150×190, 0.05 m) of the corridor ring on `/map`. |
| `apriltag_alineacion` | Camera AprilTag detection/alignment (tag ID, pixel error, size). |
| `lector_rfid` | MFRC522 reader: validates `STATION:02` after docking (`/rfid_estacion`). |
| `enlace_aws` | AWS IoT Core link: `mps/agv/estado` every 1 s (heartbeat, en_estacion, note, x, y, yaw); `mps/agv/cmd` → `/agv_salir`. |
| `telemetria_mqtt` | Pose/events to HiveMQ at 5 Hz (Node-RED / Process Simulate). |
| `odom_tf_node`, `teleop_recto`, `calibrar_distancia`, `calibrar_giro` | Odometry TF, teleoperation and calibration tools. |

`launch/` and `config/` contain the LiDAR mapping (slam_toolbox + rf2o) and AMCL experiments.
`tools/simular_telemetria.py` publishes simulated telemetry; `node-red/` has the test flow.

## Run
```bash
colcon build --packages-select agv_navigation && source install/setup.bash
ros2 run agv_navigation mapa_anillo
ros2 run agv_navigation apriltag_alineacion
ros2 run agv_navigation lector_rfid
ros2 run agv_navigation enlace_aws        # needs AWS certificates in ~/agv_aws (not in this repo)
ros2 run agv_navigation navegacion_astar  # choose the destination station in the menu
```
AWS IoT certificates are **not** included in this repository.
