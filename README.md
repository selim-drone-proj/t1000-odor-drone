# PX4 (Pixhawk 2.4.8) 텔레메트리 + ROS 2 작업 환경

```
 [Pixhawk 2.4.8 / PX4]
        │ TELEM1 (MAVLink, 57600)
   ~~~ 텔레메트리 라디오 ~~~
        │ USB  (/dev/ttyUSB0)
 ┌──────▼──────────── Docker: px4_mavros ─────────────┐
 │ MAVROS (ROS 2 Jazzy)  →  /mavros/* 토픽·서비스       │
 │        └─ gcs_url: UDP 127.0.0.1:14550 로 중계 ───────┼──▶ QGroundControl (호스트)
 └───────────────────────────────────────────────────┘
```
하나의 시리얼 포트는 한 프로그램만 열 수 있으므로 **MAVROS가 포트를 잡고 QGC로 중계**한다.
→ ROS 와 QGC 를 동시에 사용 가능.

## 구성
| 파일 | 역할 |
|---|---|
| `docker/Dockerfile` | `jcw202017/px4-mavros:jazzy` 이미지 (Docker Hub 공개) (ros2-jazzy-gui + MAVROS + GeographicLib + MAVProxy/pymavlink(`/opt/mav` venv)) |
| `docker-compose.yml` | `mavros`(상시), `shell`(작업용), `sitl`(시뮬레이터) |
| `.env` | `FCU_URL`(연결 포트), `GCS_URL`(QGC 중계) |
| `scripts/host_setup.sh` | 호스트 1회 설정 (dialout, brltty/modemmanager 제거, QGC 의존성, udev) |
| `scripts/find_fcu.py` | 포트×보율 자동 탐색, MAVLink 하트비트 확인 (ROS 불필요) |
| `scripts/drone_check.py` | ROS 2 점검 노드: 연결/모드/배터리/GPS/자세/링크품질/PX4 경고 → PASS/WARN/FAIL |
| `sim/` | T1000 제원(yaml) → Gazebo 모델·PX4 airframe·URDF 생성기 |
| `ros_ws/src/t1000_description` | T1000 URDF + RViz 설정 + launch |
| `ros_ws/src/px4_mission` | ROS 2 패키지 템플릿 (OFFBOARD 이륙→호버→착륙 예제, SITL 검증 완료) |
| `tools/QGroundControl-x86_64.AppImage` | GCS (Mission Planner 대체, PX4 공식) |

## 1. 최초 1회
```bash
sudo bash ~/drone_ws/scripts/host_setup.sh
# → 로그아웃/로그인 (dialout 그룹 적용)
```

## 2. 펌웨어 / 초기 설정 (QGroundControl)
```bash
~/drone_ws/tools/QGroundControl-x86_64.AppImage
```
- Pixhawk 를 **USB 로 직결** → Vehicle Setup → Firmware → PX4 안정 버전 플래시
  - 2.4.8 은 FMUv2/v3 보드. 플래시 2MB 칩이면 QGC 가 자동으로 `fmu-v3` 펌웨어를 넣는다 (기능 더 많음)
- Airframe, Sensors(가속도/자이로/지자기/레벨), Radio(조종기), Flight Modes, Power(배터리 전압 분배비) 캘리브레이션
- 텔레메트리 포트 확인: `MAV_0_CONFIG = TELEM 1`, `SER_TEL1_BAUD = 57600 8N1`, `MAV_0_MODE = Normal`

## 3. 텔레메트리 연결 확인
```bash
lsusb ; sudo dmesg | tail          # 칩 확인: 0403=FTDI, 10c4=CP210x, 1a86=CH340, 26ac=Pixhawk
ls -l /dev/ttyUSB* /dev/ttyACM* /dev/telemetry /dev/pixhawk

cd ~/drone_ws
docker compose stop mavros          # 포트 비우기
docker compose run --rm shell /opt/mav/bin/python scripts/find_fcu.py
# → ">>> 찾음! FCU_URL=/dev/ttyUSB0:57600" 를 .env 에 반영
```

## 4. ROS 2 (MAVROS) 실행 + 작동 점검
```bash
cd ~/drone_ws
docker compose up -d mavros
docker logs -f px4_mavros           # "CON: Got HEARTBEAT, connected. FCU: PX4 Autopilot" 확인

docker compose run --rm shell python3 scripts/drone_check.py -d 20 -w
```
QGC 를 켜 두면 MAVROS 중계(UDP 14550)로 자동 연결된다.
(QGC 설정 → Comm Links → AutoConnect 에서 **SiK Radio / Pixhawk 자동연결 해제** — 포트 충돌 방지)

## 5. 자주 쓰는 ROS 2 명령 (shell 컨테이너 안)
```bash
docker compose run --rm shell bash
ros2 topic list | grep mavros
ros2 topic echo /mavros/state
ros2 topic echo /mavros/battery
ros2 topic hz /mavros/imu/data
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"   # ⚠ 프로펠러 제거 후!
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: 'POSCTL'}"
ros2 run mavros mav param get MAV_0_CONFIG
rqt                                   # GUI (사전에 호스트에서: xhost +local:root)
```

## 6. 실기체 없이 테스트 (PX4 SITL)
```bash
docker compose --profile sim up -d sitl
FCU_URL="udp://:14540@127.0.0.1:14580" docker compose up -d --force-recreate mavros
docker logs px4_mavros | grep CON          # "CON: Got HEARTBEAT, connected. FCU: PX4 Autopilot"
docker compose run --rm shell python3 scripts/drone_check.py

# QGC 없이 아밍하려면 (⚠ SITL 전용! 실기체에서는 절대 끄지 말 것)
docker exec px4_sitl bash -c 'cd /root/px4/build/bin && ./px4-param set NAV_DLL_ACT 0'

# 실기체 모드로 복귀
docker compose --profile sim stop sitl && docker compose up -d --force-recreate mavros
```

## 7. 내 ROS 2 노드 개발 (`ros_ws/`)
`ros_ws/src/px4_mission` 이 템플릿. 호스트에서 편집 → 컨테이너에서 빌드/실행 (볼륨 마운트라 바로 반영).
```bash
docker compose run --rm shell bash
cd ros_ws && colcon build --symlink-install && source install/setup.bash
ros2 run px4_mission offboard_hover --ros-args -p altitude:=2.0 -p hover_sec:=10.0
```
- 새 노드: `px4_mission/<이름>.py` 작성 → `setup.py` 의 `console_scripts` 에 등록 → `colcon build`
- 새 패키지: `cd ros_ws/src && ros2 pkg create --build-type ament_python <패키지> --dependencies rclpy mavros_msgs`
- 주요 MAVROS 인터페이스: `/mavros/state`, `/mavros/local_position/pose`, `/mavros/global_position/global`,
  `/mavros/setpoint_position/local`, `/mavros/setpoint_velocity/cmd_vel`, `/mavros/cmd/arming`, `/mavros/set_mode`,
  `/mavros/cmd/takeoff|land`, `/mavros/mission/push`

## 8. 다른 PC 에서 사용
이미지는 Docker Hub 공개 이미지 `jcw202017/px4-mavros:jazzy` (x86_64, ROS 2 Jazzy/Ubuntu 24.04).
```bash
git clone <이 폴더를 올린 저장소> drone_ws   # 또는 drone_ws 폴더 복사
cd drone_ws
docker compose pull                         # 공개 이미지 받기 (빌드 불필요)
docker compose up -d mavros
```
- 단독 실행: `docker run --rm -it --network host --device /dev/ttyUSB0 jcw202017/px4-mavros:jazzy \
  ros2 launch mavros px4.launch fcu_url:=/dev/ttyUSB0:57600`
- 로컬에서 고친 Dockerfile 로 다시 만들기: `docker build -t px4-mavros:jazzy docker/` 후 `.env` 의 `PX4_MAVROS_IMAGE=px4-mavros:jazzy`
- Jetson/라즈베리파이 등 ARM 보드는 이 이미지가 동작하지 않음 → `docker buildx` 로 arm64 빌드 필요

## 9. T1000 옥토콥터 시뮬레이션 (Gazebo + RViz2)
```
sim/t1000_octo.yaml ──▶ sim/gen_t1000.py ──┬─▶ sim/models/t1000_octo/model.sdf     (Gazebo 물리모델)
   (제원 1곳에서 관리)                       ├─▶ sim/airframes/4099_gz_t1000_octo   (PX4 기체/믹서)
                                            └─▶ ros_ws/src/t1000_description/urdf (RViz 모델)
```
- 모터 번호/위치/회전방향 = PX4 표준 **Octo X (8001)** = 실기체 Pixhawk MAIN1~8 배선 순서
- 제원(질량·프롭·모터) 변경 → `python3 sim/gen_t1000.py` → `docker compose --profile sim up -d --force-recreate sitl`

```bash
docker compose --profile sim up -d sitl                                   # 기본 기체: gz_t1000_octo
FCU_URL="udp://:14540@127.0.0.1:14580" docker compose up -d --force-recreate mavros
xhost +local:root                                                          # RViz 창 허용 (로그인마다 1회)
docker compose run --rm shell bash -c "cd ros_ws && colcon build --symlink-install && \
  source install/setup.bash && ros2 launch t1000_description view_drone.launch.py"
# 다른 터미널: 5 m 이륙 → 8 m 사각형 → 정지 → 착륙
docker compose run --rm shell bash -c "source ros_ws/install/setup.bash && \
  ros2 run px4_mission offboard_hover --ros-args -p altitude:=5.0 -p square_size:=8.0"
```
RViz 표시: T1000 모델(파랑=CCW, 빨강=CW, 주황=전방), 비행 궤적 `/drone/path`, 목표점 `/drone/setpoint_marker`, 상태 텍스트.
x500 으로 되돌리기: `SIM_VEHICLE=gz_x500 docker compose --profile sim up -d --force-recreate sitl`

> 컨테이너는 root 로 동작하므로 `ros_ws/build|install|log` 가 root 소유가 됨 → 호스트에서 수정이 막히면
> `sudo chown -R $USER:$USER ~/drone_ws`

## 10. 드론 악취 모니터링 시스템 (T1000 / ArduCopter 4.7.3)

> 실기체 확인 결과: **ArduCopter 4.7.3** (PX4 아님), Pixhawk1(fmuv3), Octa X, 6S 22000 mAh(DroneCAN 배터리 모니터),
> 텔레메트리 CP2102 `/dev/ttyUSB0:57600` (FC 쪽 SERIAL2). MAVROS 는 `config/mavros/apm_odor.launch` 사용(기본값).

```
 [악취센서]─Pi 4─LoRa ~~~~~~~~~~~~~~~~~~~~~~ LoRa(USB) ─┐
     │       └ MAVLink(SERIAL4) ┐                      ├─ 노트북 ROS 2 ── odor_mapper ── RViz2 (히트맵/추정 악취원)
     │                     [Pixhawk]─텔레메트리 ~~~~~~~ ┘        │          ├ battery_monitor (SOH/잔존수명)
     └(대안) FC Lua 스크립트 → NAMED_VALUE_FLOAT ─────────────────┘          ├ web_dashboard :8080 (휴대폰/태블릿)
                                                                            └ CSV / GeoJSON / 배터리 이력
```

| 구성요소 | 위치 | 역할 |
|---|---|---|
| `pi4/odor_node/odor_lora_node.py` | 드론 Pi 4 | 센서(ADS1115/시리얼/모사) + Pixhawk 위치·배터리 → LoRa 바이너리 프레임(48 B, CRC16), 지상 명령 수신(ping/rate/mark), SD CSV 백업 |
| `pi4/odor_node/lora_protocol.py` | 공용 | 프레임 형식 (UART 투명모드 LoRa: EBYTE E22/E32, Waveshare SX126x HAT 등) |
| `odor_monitor/lora_receiver` | 지상 | LoRa → `/odor/reading`, 링크 품질 `/lora/link`, Pi 중계 배터리 `/lora/battery`, 하향 명령 `/lora/cmd` |
| `odor_monitor/odor_sensor` | 지상 | 대안 입력: `mavlink`(FC Lua) / `serial` / `sim` |
| `odor_monitor/odor_mapper` | 지상 | RViz 히트맵·측정점·추정 악취원, `data/flights/<시각>/odor_readings.csv, odor_map.geojson` |
| `odor_monitor/battery_monitor` | 지상 | 전압/셀/전류/소모량, 이번 비행 남은 시간, **SOH·잔존 수명(RUL) 예측** (`data/battery/<battery_id>.json`) |
| `odor_monitor/survey_planner` | 지상 | 잔디깎기 측량 미션 생성(지형추종 기본) → `missions/*.waypoints` + FC 업로드 |
| `odor_monitor/mission_runner` | 지상 | **SITL 전용** 자동 수행(GUIDED→시동→이륙→AUTO). 실기체(FCU_URL=/dev/..)는 거부 |
| `odor_monitor/web_dashboard` | 지상 | `http://<노트북IP>:8080` 현장 대시보드 + 선택 업링크(`uplink_url`, HTTP POST) |
| `sim/ardupilot/` | SITL | ArduCopter 4.7.3 SITL 바이너리, `t1000.parm`, FC Lua 악취 스크립트 |

### 실기체 (지상 수신)
```bash
docker compose up -d mavros                       # FCU_URL=/dev/ttyUSB0:57600 (.env)
docker exec -it px4_mavros bash
ros2 launch odor_monitor odor_system.launch.py sensor_source:=lora lora_port:=/dev/ttyUSB1 battery_id:=t1000_pack1
#   stream_rate:=3   텔레메트리 위치/자세 주기 상향(기본은 FC 설정 유지, 현재 약 1~2 Hz)
ros2 topic pub --once /lora/cmd std_msgs/String "data: 'ping'"     # 'rate 2' | 'mark'
```
미션: `survey_planner ... upload:=true` 로 업로드 후 **QGC 에서 경로 확인 → RC 대기 상태로 시작**.

### Pi 4 설치
```bash
sudo apt install python3-serial python3-smbus2 && pip install pymavlink   # (venv 권장)
# Pixhawk SERIAL4: SERIAL4_PROTOCOL=2, SERIAL4_BAUD=115 (TELEM1 은 RC 수신기(SERIAL1=23 RCIN), TELEM2 는 텔레메트리)
python3 odor_lora_node.py --lora /dev/serial0:9600 --mav /dev/ttyAMA1:115200 --sensor ads1115 --rate 1
```
LoRa 모듈 두 개는 같은 채널/주소/공중속도로 설정(예: E22 2.4 kbps → 1 Hz 권장). 센서 교정값은 `--ads-cal`.

### SITL 전체 검증 (실기체 없이)
```bash
PX4_MAVROS_IMAGE=px4-mavros:jazzy docker compose --profile apsim up -d ap_sitl
FCU_URL=tcp://127.0.0.1:5760 docker compose up -d --force-recreate mavros
# 컨테이너 안:
ros2 launch odor_monitor odor_system.launch.py sensor_source:=lora lora_port:=udp:5600 battery_id:=sitl_pack
LORA_SIM_LOSS=0.05 /opt/mav/bin/python pi4/odor_node/odor_lora_node.py --lora udp:127.0.0.1:5600 --mav tcp:127.0.0.1:5762 --sensor sim --rate 2
ros2 run odor_monitor survey_planner --ros-args -p offset_n:=100.0 -p offset_e:=-10.0 -p spacing:=15.0 -p heading_deg:=135.0 -p altitude:=8.0 -p upload:=true
ros2 run odor_monitor mission_runner --ros-args -p takeoff_alt:=8.0
```
끝나면 실기체로: `docker compose up -d --force-recreate mavros` (.env 의 FCU_URL), `docker compose --profile apsim stop ap_sitl`.

### 배터리 잔존 수명
- 비행마다 이륙 전/착륙 20초 후 **휴지 전압 → SOC(OCV 표)** 변화와 적산 소모 mAh 로 실제 용량, 비행 중 V-I 회귀로 내부저항 추정
- SOH = 최근 용량 / 공칭, RUL = SOH 추세가 80% 에 닿는 등가 사이클까지 (3회 이상 유효 측정 전엔 정격 300 사이클 기준으로 표시)
- 유효 용량 측정에는 비행당 SOC 15% 이상 사용 필요. **팩마다 `battery_id` 를 다르게**
- 참고: FC 의 잔량 %는 부팅 시 만충 가정 후 소모량으로 계산 → 완충 안 된 팩은 실제보다 높게 표시됨 (벤치 측정: FC 99% vs 휴지전압 4.06 V/셀 ≈ 83%)

### 주의
- `t1000.parm` 의 `FS_THR_ENABLE 0` 등은 SITL 전용. 실기체 파라미터에 적용 금지
- 저고도 측정은 **지형추종 필수**: 홈 상대고도 8 m 미션이 SITL 실제 지형(+8 m)에 충돌하는 것을 확인 → 기본 `terrain_follow:=true` (FC 지형 데이터 loaded>0·pending=0 확인 후에만 업로드, 아니면 보류/취소). 실기체는 TERRAIN_ENABLE + 지형 데이터(SD/Mission Planner) 또는 하향 거리센서 필요

## 트러블슈팅
| 증상 | 원인 / 조치 |
|---|---|
| `/dev/ttyUSB0` 가 잠깐 생겼다 사라짐 | brltty 가 가로챔 → `host_setup.sh` 실행 |
| `Permission denied` | dialout 그룹 미적용 → 재로그인 |
| MAVROS `CON` 메시지 없음 | 보율 불일치, TX/RX 배선, 라디오 미페어링(LED 깜빡임), `MAV_0_CONFIG` 확인 → `find_fcu.py` |
| 텔레메트리 링크 WARN (RSSI 낮음) | 안테나 장착/방향, 두 라디오 NetID·주파수 일치 확인 |
| 아밍 거부 | `drone_check.py` 의 Pre-arm 메시지 확인 (캘리브레이션, GPS, 안전 스위치, RC 미연결 등) |
| SITL 연결 안 됨 | sitl 서비스의 `command: [127.0.0.1, 127.0.0.1]` 확인 (없으면 LAN 게이트웨이로 송신) |
| 아밍 거부 `No connection to the GCS` | QGC 실행(중계로 GCS 하트비트 제공). SITL 에서만 `NAV_DLL_ACT=0` 허용 |
| 비행 전 | **벤치 테스트는 반드시 프로펠러 제거 상태에서** |
