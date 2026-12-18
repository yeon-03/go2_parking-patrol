# go2_parking-patrol (`parking_guard`)

Unitree **Go2** 가 지하주차장 통로를 네모로 돌면서 주차 칸의 번호판을 읽고, 빈 칸과 미등록 차량을 음성으로 알리는 ROS 2 Humble 패키지입니다.
지도(SLAM) 없이 **출발점 기준 좌표 + 기둥의 ArUco 마커**로 위치를 고칩니다.

<p align="center"><img src="docs/img/patrol_3d.gif" width="820" alt="3D 시뮬레이션에서 한 바퀴 도는 모습"></p>
<p align="center"><sub>3D 시뮬레이션 한 바퀴 (가짜 주차장, 번호판은 예시, 실제 영상 아님). 파란 표시 = 번호판 판독, 초록 = 빈자리, 노란 선 = 지나온 길.</sub></p>

> 상태 (2026-12-11): 실물에서 한 바퀴 완주 5번 (가장 빠른 것 3분 51초). 자세한 기록은 [`docs/작업정리_20261211.md`](docs/작업정리_20261211.md).
> 이전 설명(지도 기반 방식, 옛 현장 값)은 [`docs/README_이전_20261205.md`](docs/README_이전_20261205.md) 에 있습니다.

## 1. 하는 일
| 기능 | 설명 |
|---|---|
| 순찰 | A → B → C → D → A (반시계). 긴 변 2줄을 걸으며 칸마다 서서 차 쪽으로 90° 돌아봄 |
| 위치 보정 | 기둥에 붙인 ArUco 마커 6개를 보고 위치를 고침 (odom 은 10 ~ 30% 어긋남) |
| 번호판 | YOLO 로 차·번호판 검출 → OCR → 등록 차량 목록과 비교 |
| 빈 칸 건너뛰기 | 칸을 본 뒤 옆 칸 쪽으로 살짝 더 돌아보고, 비어 보이면 그 칸은 안 섬 |
| 장애물 | 앞 0.8 m 에서 정지 → 3초 기다림 → **왼쪽으로만** 비켜 지나감. 지나친 칸은 뒤로 걸어가 다시 봄 |
| 음성 | "순찰을 시작합니다", "미등록된 차량입니다", "삼번, 빈자리입니다" 등 (로봇 스피커) |
| 대시보드 | `http://localhost:8080` — 점검, 시작/일시정지/복귀, 칸별 결과 지도 |

## 2. 현장 지도 (`config/site.yaml`)
<p align="center"><img src="docs/img/map.png" width="820" alt="주차장 순찰 지도"></p>

| 항목 | 값 |
|---|---|
| 긴 변 / 짧은 변 | 15 m / 1.8 m |
| 걷는 줄 ~ 주차선 | 2.0 m |
| 걷는 줄 ~ 기둥 마커 | 2.9 m (기둥이 주차선보다 0.9 m 안쪽) |
| 칸 | 한 줄 6칸, 칸 폭 2.2 m, 3칸 뒤 기둥 0.9 m |
| 마커 | DICT_4X4_50, ID 10 ~ 15, 한 변 16 cm, 종이 아래가 바닥에서 25 cm |
| 출발점 A | 마커 10 앞 2.9 m, B 쪽을 보게 |

- 인쇄용 마커: [`docs/마커_A4/아르코마커_6장_A4.pdf`](docs/마커_A4/아르코마커_6장_A4.pdf) (A4, 배율 100%. 종이에 적힌 위치 설명은 옛 배치라 **번호만** 볼 것).
- 다른 현장에서는 `config/site.yaml` 의 `corners`, `markers`, `segments.row` 값을 바꾸면 됩니다.

## 3. 칸을 확인하는 방법
<p align="center"><img src="docs/img/slot_check.png" width="100%" alt="칸 확인 방법 세 가지"></p>

```mermaid
flowchart LR
    W[걷기] --> S{칸 가운데?}
    S -- 예 --> T[차 쪽으로 90° 회전]
    T --> V{차가 보이나}
    V -- 예 --> P[번호판 판독<br/>등록 / 미등록 음성]
    V -- 아니오 --> E[빈자리 음성]
    P --> K[옆 칸 35° 살짝 보기]
    E --> K
    K -- 비어 있음 --> X[다음 칸 건너뜀]
    K -- 차 있음 --> W
    X --> W
    W --> M{기둥 앞?}
    M -- 예 --> A[마커 보고 위치 고침] --> W
    W --> O{앞 0.8 m 장애물?}
    O -- 예 --> L[정지 3초 → 왼쪽 회피] --> B[지나친 칸은 뒤로 가서 확인] --> W
```

## 4. 구성
```mermaid
flowchart LR
    subgraph 로봇
      R[Go2]
    end
    R <-- WebRTC --> G[go2_link]
    G -- 카메라 --> MK[marker_node]
    G -- 카메라 --> VO[vehicle_observer]
    G -- LiDAR · 위치 --> PN[patrol_node]
    OR[origin_node] -- 출발점 좌표 --> PN
    MK -- 마커 위치 --> PN
    VO -- 차 · 번호판 --> PN
    VO --> LT[lap_tracker]
    PN -- 속도 명령 --> G
    PN -- 사건 --> AL[alarm]
    AL -- 음성 --> G
    PN --> DB[dashboard_server :8080]
    LT --> DB
```

`ros2 launch parking_guard patrol.launch.py` 가 프로그램 7개를 띄웁니다.

| 프로그램 | 역할 |
|---|---|
| `origin_node` | 켠 순간의 로봇 자리를 출발점(`aisle` 좌표)으로 잡음 |
| `marker_node` | 카메라에서 ArUco 마커 검출 → `/parking/marker_obs` |
| `vehicle_observer` | 차·번호판 검출과 OCR |
| `patrol_node` | 순찰 두뇌 (`patrol_logic.py`), LiDAR 장애물 처리, 속도 명령 |
| `lap_tracker` | 바퀴별 차량 기록·판정 |
| `alarm` (`parking_alarm`) | 사건별 음성·경고음 |
| `dashboard_server` | 웹 대시보드 (포트 8080) |

`sim:=true` 면 로봇 대신 `sim_world` 가 가짜 주차장을 만들어 줍니다.

로봇과의 연결은 이 저장소에 없는 별도 프로그램(**go2_link**, WebRTC)이 맡습니다. 필요한 토픽:

| 방향 | 토픽 | 내용 |
|---|---|---|
| 로봇 → | `/camera/image_raw/compressed` | 앞 카메라 (화각 약 79°) |
| 로봇 → | `/go2/cloud_near` | 로봇 주변 2.2 m LiDAR 점 (10 cm 격자) |
| 로봇 → | TF `odom → base_link` 등 | 위치 |
| → 로봇 | `/go2/key_cmd_vel` | 속도 명령 (go2_link 를 `--move` 로 켰을 때만 전달) |
| → 로봇 | `/go2/audio_req` | 로봇 스피커 재생 |

## 5. 설치
```bash
# ROS 2 Humble, Ubuntu 22.04
cd ~/ros2_ws/src && git clone https://github.com/yeon-03/go2_parking-patrol.git parking_guard
pip install ultralytics easyocr "numpy<2"        # NumPy 2.x 면 vehicle_observer 가 시작하자마자 죽음
cd ~/ros2_ws && colcon build --packages-select parking_guard && source install/setup.bash
```
- 모델 파일: `yolov8n.pt` (차 검출), `parking_guard/plate/weights/` 의 2개 (번호판 검출·OCR).
- 음성 파일(wav)은 `sounds/` 에 있습니다. `mkdir -p ~/parking_guard_logs && cp -r sounds ~/parking_guard_logs/` 로 복사하면 그 소리가 납니다. 없으면 신호음이 납니다. 시작 음성의 날짜별 파일(`sounds/start/full_*.wav`)은 2026-12-23 까지만 있고, 그 뒤는 `tools/make_start_voice.py` 로 만듭니다 (없으면 조각 파일을 이어서 말함).
- 등록 차량 목록은 대시보드의 '등록 차량'에서 넣습니다 (`~/parking_guard_logs/registered.json`).

## 6. 실행
### 로봇 없이 (시뮬)
```bash
ros2 launch parking_guard patrol.launch.py sim:=true \
  params:=$(ros2 pkg prefix parking_guard)/share/parking_guard/config/params_lap.yaml
# http://localhost:8080 → '순찰 시작'
```

<p align="center"><img src="docs/img/patrol_sim.gif" width="640" alt="시뮬레이션 한 바퀴 (위에서 본 그림)"></p>
<p align="center"><sub>같은 시뮬을 위에서 본 그림.</sub></p>

### 실제 로봇
```bash
# 터미널 1: 로봇 연결 (go2_link). --move 가 있어야 속도 명령이 나감
# 터미널 2: 로봇을 A 에 B 쪽을 보게 세운 뒤
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; unset ROS_DOMAIN_ID
rm -f ~/parking_guard_logs/origin.yaml
ros2 launch parking_guard patrol.launch.py plates:=true \
  params:=$(ros2 pkg prefix parking_guard)/share/parking_guard/config/params_lap.yaml
```
1. **켠 자리가 출발점이 됩니다.** 로봇을 A 에 세우고 나서 켜세요.
2. 프로그램 7개가 모두 살아 있는지 확인합니다 (로그에 `process has died` 가 없어야 함).
3. 대시보드 점검이 모두 통과면 '순찰 시작'을 누릅니다. **누르기 전에는 로봇이 움직이지 않습니다.**

<p align="center"><img src="docs/img/dashboard_sim.png" width="100%" alt="대시보드 화면 (시뮬)"></p>
<p align="center"><sub>대시보드 (시뮬 화면). 왼쪽 지도에 칸별 결과와 로봇 위치, 오른쪽에 미등록 차량 알림.</sub></p>

| launch 인자 | 기본값 | 뜻 |
|---|---|---|
| `sim` | `false` | `true` 면 가짜 주차장으로 실행 |
| `plates` | `true` | `false` 면 번호판 없이 순찰만 |
| `params` | `config/params.yaml` | 한 바퀴 시험은 `params_lap.yaml` |
| `site` | `config/site.yaml` | 현장 지도 |

코드를 고치면 다시 빌드하고 launch 를 다시 켜야 적용됩니다 (colcon 설치본은 복사본).

## 7. 주요 설정 (`config/params_lap.yaml`)
| 이름 | 값 | 뜻 |
|---|---|---|
| `p_v_walk` / `p_w_turn` | 0.50 m/s / 1.0 rad/s | 직진·회전 속도 |
| `p_slot_check` | true | 칸마다 서서 차 쪽으로 돌아봄 |
| `p_slot_peek` | true | 옆 칸을 살짝 보고 비어 있으면 건너뜀 |
| `p_slot_go_back` | true | 회피로 지나친 칸은 뒤로 걸어가 다시 봄 |
| `p_mark_across` | false | 가운데 기둥에서 맞은편 마커(11 ↔ 14)를 돌아봐 방향을 고침. **차 쪽으로 쏠리면 true** |
| `p_mark_dist` | true | 마커를 볼 때 거리도 맞춰 걷는 줄로 돌아옴 (실물 미확인) |
| `p_marker_plane_yaw` | false | 마커 면 기울기로 방향 고치기 (값이 뒤집혀서 끔) |
| `speck_span` | 0.19 m | LiDAR 점이 위아래로 이만큼 이어져야 장애물 |
| `avoid_right` | false | 오른쪽(차 쪽)으로는 피하지 않음 |

## 8. 안전
- **진짜 비상정지는 Go2 리모컨입니다.** 화면 버튼은 보조입니다. 순찰 중에는 항상 리모컨을 들고 있으세요.
- 시작 전에 차 인식 프로그램(`vehicle_observer`)이 살아 있는지 꼭 확인하세요. 죽은 채 출발한 적이 있습니다.
- **키 40 cm 보다 낮은 물체는 장애물로 안 잡힐 수 있습니다** (LiDAR 흔적 점을 거르는 조건 때문).
- 로봇을 데려올 때 로봇 바로 옆(1 m 안)을 따라 걷지 마세요. LiDAR 지도에 흔적이 남아 회전이 막힙니다.
- 지나친 칸을 다시 보려고 **뒤로 걸을 수 있습니다.** 로봇 뒤에 서지 마세요.
- 같은 PC 에서 ROS 프로그램은 10개쯤까지만 뜹니다 (`ROS_LOCALHOST_ONLY=1`). rqt 를 같이 켜면 노드가 죽을 수 있습니다.

## 9. 아직 확인 못 한 것
- `p_mark_across: false` + `p_mark_dist: true` 조합은 실물에서 안 돌려 봤습니다.
  맞은편 확인을 켠 바퀴는 걷는 줄에서 0.02 ~ 0.06 m, 끈 바퀴는 차 쪽으로 약 1 m 치우쳤습니다.
- 칸 번호 음성은 로봇 스피커로 아직 안 들어 봤습니다.
- 짧은 변 1.8 m 는 계산값입니다 (기둥 사이 7.6 m − 2.9 m × 2).
- 단위 시험 69개 중 1개(`test_markers.py::test_robot_pose_recovered_from_marker[robot0]`)는 실패합니다.

## 10. 문서
| 파일 | 내용 |
|---|---|
| [`docs/작업정리_20261211.md`](docs/작업정리_20261211.md) | 새 지도 실물 시험 13번의 기록과 고친 것 |
| [`docs/작업정리_20261209.md`](docs/작업정리_20261209.md), [`_20261205.md`](docs/작업정리_20261205.md) | 이전 현장 시험 |
| [`docs/현장시험_체크리스트.md`](docs/현장시험_체크리스트.md) | 현장 시험 순서 |
| [`docs/시연절차.md`](docs/시연절차.md) | 시연 절차 |
| [`docs/README_이전_20261205.md`](docs/README_이전_20261205.md) | 이전 README (판정 규칙, 통로 구역, 토픽·로그 설명) |

시험: `python3 -m pytest test -q`
