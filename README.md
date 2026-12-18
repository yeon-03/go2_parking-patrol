# go2_parking-patrol (`parking_guard`)

4족 보행 로봇 **Unitree Go2** 가 지하주차장을 스스로 돌면서 번호판을 읽고, 미등록 차량과 통로를 막은 물체를 알리는 ROS 2 Humble 패키지입니다.
지도(SLAM) 없이 **출발점 기준 좌표 + 기둥의 ArUco 마커**로 위치를 고칩니다.

<p align="center"><img src="docs/img/patrol_3d.gif" width="820" alt="3D 시뮬레이션에서 한 바퀴 도는 모습"></p>
<p align="center"><sub>3D 시뮬레이션 한 바퀴 (가짜 주차장, 번호판은 예시). 파란 표시 = 번호판 판독, 초록 = 빈자리, 노란 선 = 지나온 길.</sub></p>

> **상태 (2026-12-18)**: 실제 지하주차장에서 2회 연속 자동 순찰 완주 (9분 8초, 장애물 회피와 알림 메일 포함).
> 그날 기록은 [`docs/작업기록/작업정리_20261218.md`](docs/작업기록/작업정리_20261218.md) 에 있습니다.

## 목차
1. [하는 일](#1-하는-일)
2. [실물 결과](#2-실물-결과)
3. [현장 지도](#3-현장-지도-configsiteyaml)
4. [동작 방식](#4-동작-방식)
5. [구성](#5-구성)
6. [설치](#6-설치)
7. [실행](#7-실행)
8. [주요 설정](#8-주요-설정-configparams_lapyaml)
9. [안전](#9-안전)
10. [한계와 아직 확인 못 한 것](#10-한계와-아직-확인-못-한-것)
11. [폴더와 문서](#11-폴더와-문서)

## 1. 하는 일
| 기능 | 설명 |
|---|---|
| 자율 순찰 | A → B → C → D → A 네모 길을 반시계로 **2회 연속** 순찰. 1회가 끝나면 출발점에서 30초 쉬고 2회를 시작 |
| 번호판 판독 | 칸 가운데에서 차 쪽으로 90° 돌아보고 여러 장을 읽어 다수결. 등록 / 미등록 / 빈자리를 음성으로 안내 |
| 위치 보정 | 기둥에 붙인 ArUco 마커 6개를 보고 위치를 고침 (로봇은 계산보다 15 ~ 30% 더 걸음) |
| 장애물 회피 | 앞 0.8 m 에서 정지 → 3초 기다림 → **왼쪽으로만** 비켜 지나감 (오른쪽은 주차된 차 쪽) |
| 장애물 2단계 알림 | 1회차에 발견하면 사진 저장. 2회차에도 같은 자리에 있으면 "장애물 재확인" 알림 + 음성 + **메일** |
| 음성 안내 | "일번, 미등록된 차량입니다", "삼번, 빈자리입니다", "장애물을 확인했습니다" 등 (로봇 스피커) |
| 관제 대시보드 | `http://localhost:8080` 한 페이지에 카메라, LiDAR, 순찰 지도, 알림, 칸 현황, 판독 기록 |

<p align="center"><img src="docs/img/robot_marker.jpg" width="300" alt="기둥 마커 앞의 Go2"></p>
<p align="center"><sub>기둥의 ArUco 마커 앞에서 위치를 고치는 Go2.</sub></p>

## 2. 실물 결과
한성대학교 상상관 B2 지하주차장에서 Go2 X 실물로 잰 값입니다 (2026-12-05 ~ 12-18).

| 항목 | 값 | 비고 |
|---|---|---|
| 2회 연속 자동 순찰 | 9분 8초 | 1회 4분 12초 + 30초 쉼 + 2회 4분 26초, 장애물 회피 2번 포함 (12/18) |
| 가장 빠른 한 바퀴 | 3분 51초 | 상자 회피 포함 (12/11) |
| 마커 보정 뒤 줄에서 벗어난 거리 | 0.02 ~ 0.06 m | 맞은편 마커 확인을 켠 바퀴 (12/11) |
| 회피 옆걸음 | 약 0.9 m | 돌아온 뒤 줄에서 약 4 cm |
| 번호판 정면 판독 거리 | 약 4.9 m | 서서 읽으면 약 100%, 걸으며 읽으면 60 ~ 90% → 칸마다 서서 읽는 방식을 택함 |

<table>
<tr>
<td width="50%"><img src="docs/img/plate_read.jpg" alt="번호판을 읽은 순간"></td>
<td width="50%"><img src="docs/img/obstacle_evidence.jpg" alt="통로 장애물 증거 사진"></td>
</tr>
<tr>
<td align="center"><sub>칸을 돌아보고 번호판을 읽은 순간 (로봇 카메라, 번호 가림)</sub></td>
<td align="center"><sub>통로 장애물 증거 사진. 알림과 메일에 붙음 (번호·사람 가림)</sub></td>
</tr>
</table>

## 3. 현장 지도 (`config/site.yaml`)
<p align="center"><img src="docs/img/map.png" width="820" alt="주차장 순찰 지도"></p>

| 항목 | 값 |
|---|---|
| 긴 변 / 짧은 변 | 15 m / 1.8 m |
| 걷는 줄 ~ 주차선 | 2.0 m |
| 걷는 줄 ~ 기둥 마커 | 2.9 m (기둥이 주차선보다 0.9 m 안쪽) |
| 칸 | 한 줄 6칸, 칸 폭 2.2 m, 3칸 뒤 기둥 0.9 m. 아래 줄 1 ~ 6번, 위 줄 7 ~ 12번 |
| 마커 | DICT_4X4_50, ID 10 ~ 15, 한 변 16 cm, 종이 아래가 바닥에서 25 cm |
| 출발점 A | 마커 10 앞 2.9 m, B 쪽을 보게 |

- 인쇄용 마커: [`docs/마커_A4/아르코마커_6장_A4.pdf`](docs/마커_A4/아르코마커_6장_A4.pdf) (A4, 배율 100%. 종이에 적힌 위치 설명은 옛 배치라 **번호만** 볼 것).
- 다른 현장에서는 `config/site.yaml` 의 `corners`, `markers`, `segments.row` 값만 바꾸면 됩니다. 미리 지도를 만들 필요가 없습니다.

## 4. 동작 방식
### 칸을 확인하는 방법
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
    O -- 예 --> L[정지 3초 → 왼쪽 회피] --> B[지나친 칸·마커는 뒤로 가서 확인] --> W
```

### 번호판 판독
차 검출(YOLOv8n) → 번호판 검출 → 문자 인식(EasyOCR, 번호판 데이터로 추가 학습) → 번호판 형식에 맞춘 디코딩 → 여러 장 다수결.

| 읽은 번호 | 결과 | 안내 |
|---|---|---|
| 등록 목록에 그대로 있음 | 등록 차량 | "○번, 등록된 차량입니다" |
| 목록 번호와 한 글자 다름 | 확인 필요 | 화면에만 표시 |
| 두 글자 이상 다름 | 미등록 차량 | 알림 + "○번, 미등록된 차량입니다" |
| 읽지 못함 | 판독 불가 | "번호판을 확인하지 못했습니다" |

번호판은 못 읽었지만 LiDAR 에 물체가 많이 잡히면 "빈자리"가 아니라 "판독 불가"로 처리합니다.

### 장애물 2단계 알림과 메일
```mermaid
flowchart LR
    A[1회차<br/>통로에서 장애물 만남] --> B[왼쪽으로 회피<br/>사진 저장 · 음성]
    B --> C{2회차에도<br/>같은 자리 1.5 m 안?}
    C -- 아니오 --> D[기록만 남김]
    C -- 예 --> E[장애물 재확인 알림<br/>음성 · 대시보드]
    E --> F[가까운 칸 번호 계산<br/>'3번 칸 앞']
    F --> G[사진을 붙인 메일 발송]
```

<p align="center"><img src="docs/img/mail_preview.png" width="560" alt="알림 메일 본문"></p>
<p align="center"><sub>알림 메일 본문. 아래에 현장 사진이 이어집니다.</sub></p>

- 판단은 LiDAR 로 합니다. 위아래로 20 cm 이상 이어진 점만 장애물로 봅니다 (사람이 지나간 흔적 점을 거르기 위해).
- 사람은 장애물로 기록하지 않습니다. 가까이 있으면 멈췄다가 비키면 다시 갑니다.
- 메일은 파이썬 기본 기능(`smtplib`)만 씁니다. 실패해도 순찰은 멈추지 않습니다.
- 메일 계정은 저장소에 넣지 않고 `~/.parking_guard_mail` 파일에 둡니다 ([6. 설치](#6-설치) 참고).

### 관제 대시보드
<p align="center"><img src="docs/img/dashboard_real.png" width="100%" alt="실물 연결 상태의 대시보드"></p>
<p align="center"><sub>실물 연결 화면. 왼쪽 위 로봇 카메라(인식 상자), 왼쪽 아래 LiDAR 3D, 오른쪽에 순찰 지도·알림함·칸 현황. 맨 아래 빨간 띠는 비상정지.</sub></p>

- 점검(카메라, LiDAR, 위치 등)이 모두 통과해야 '순찰 시작'이 눌립니다.
- 지도의 장애물 표시를 누르면 그때 찍은 사진이 나옵니다.
- 비상정지: 화면 아래 빨간 띠, 스페이스바, Esc.

## 5. 구성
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
    DB -- 메일 --> ML[경비실]
```

`ros2 launch parking_guard patrol.launch.py` 가 프로그램 7개를 띄웁니다.

| 프로그램 | 역할 |
|---|---|
| `origin_node` | 켠 순간의 로봇 자리를 출발점(`aisle` 좌표)으로 잡음 |
| `marker_node` | 카메라에서 ArUco 마커 검출 → `/parking/marker_obs` |
| `vehicle_observer` | 차·번호판·사람·물체 검출과 OCR, 카메라 화면에 인식 상자와 마커 표시 |
| `patrol_node` | 순찰 두뇌 (`patrol_logic.py`), LiDAR 장애물 처리, 속도 명령 |
| `lap_tracker` | 바퀴별 기록, 같은 차·물체가 다시 보였는지 판정 |
| `alarm` (`parking_alarm`) | 사건별 음성·경고음 |
| `dashboard_server` | 웹 대시보드 (포트 8080), 알림 메일 발송 (`mailer.py`) |

`sim:=true` 면 로봇 대신 `sim_world` 가 가짜 주차장을 만들어 줍니다.

로봇과의 연결은 이 저장소에 없는 별도 프로그램(**go2_link**, WebRTC)이 맡습니다. 필요한 토픽:

| 방향 | 토픽 | 내용 |
|---|---|---|
| 로봇 → | `/camera/image_raw/compressed` | 앞 카메라 (화각 약 79°) |
| 로봇 → | `/go2/cloud_near` | 로봇 주변 2.2 m LiDAR 점 (10 cm 격자) |
| 로봇 → | TF `odom → base_link` 등 | 위치 |
| → 로봇 | `/go2/key_cmd_vel` | 속도 명령 (go2_link 를 `--move` 로 켰을 때만 전달) |
| → 로봇 | `/go2/audio_req` | 로봇 스피커 재생 |

## 6. 설치
```bash
# ROS 2 Humble, Ubuntu 22.04
cd ~/ros2_ws/src && git clone https://github.com/yeon-03/go2_parking-patrol.git parking_guard
pip install ultralytics easyocr "numpy<2"        # NumPy 2.x 면 vehicle_observer 가 시작하자마자 죽음
cd ~/ros2_ws && colcon build --packages-select parking_guard && source install/setup.bash
```
- **모델 파일**: `yolov8n.pt` (차 검출), `parking_guard/plate/weights/` 의 2개 (번호판 검출·OCR).
- **음성 파일**: `mkdir -p ~/parking_guard_logs && cp -r sounds ~/parking_guard_logs/` 로 복사하면 그 소리가 납니다. 없으면 신호음이 납니다.
  시작 음성("○월 ○일 ○시, 일회 순찰을 시작합니다")은 `sounds/start/` 의 조각 파일을 이어서 말합니다. 한 문장으로 매끄럽게 하려면 `tools/make_start_voice.py` 로 그날 것을 만듭니다.
- **등록 차량 목록**: 대시보드의 '등록 차량'에서 넣습니다 (`~/parking_guard_logs/registered.json`).
- **알림 메일** (선택): `~/.parking_guard_mail` 파일을 만들고 `chmod 600` 합니다. 파일이 없으면 메일만 안 나갑니다.
  ```
  host=smtp.gmail.com
  port=587
  user=보내는_계정@gmail.com
  password=앱_비밀번호
  to=받는_주소@example.com
  ```
  Gmail 은 2단계 인증을 켠 뒤 "앱 비밀번호"를 만들어 넣습니다.

## 7. 실행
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
# 두 터미널 모두 같은 통신 설정이어야 서로 보입니다
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; unset ROS_DOMAIN_ID

# 터미널 1: 로봇 연결 (go2_link). --move 가 있어야 속도 명령이 나감
# 터미널 2: 로봇을 A 에 B 쪽을 보게 세운 뒤
rm -f ~/parking_guard_logs/origin.yaml
ros2 launch parking_guard patrol.launch.py plates:=true \
  params:=$(ros2 pkg prefix parking_guard)/share/parking_guard/config/params_lap.yaml
```
1. **켠 자리가 출발점이 됩니다.** 로봇을 A 에 세우고 나서 켜세요.
2. 프로그램 7개가 모두 살아 있는지 확인합니다 (로그에 `process has died` 가 없어야 함).
3. 브라우저에서 `http://localhost:8080` 을 열고 '기록 초기화'를 누릅니다 (지난 기록이 같이 불러와짐).
4. 점검이 모두 통과면 '순찰 시작'을 누릅니다. **누르기 전에는 로봇이 움직이지 않습니다.** 시작 안내가 끝나고 약 6초 뒤에 출발합니다.

| launch 인자 | 기본값 | 뜻 |
|---|---|---|
| `sim` | `false` | `true` 면 가짜 주차장으로 실행 |
| `plates` | `true` | `false` 면 번호판 없이 순찰만 |
| `params` | `config/params.yaml` | 순찰은 `params_lap.yaml` |
| `site` | `config/site.yaml` | 현장 지도 |

코드를 고치면 다시 빌드하고 launch 를 다시 켜야 적용됩니다 (colcon 설치본은 복사본).

## 8. 주요 설정 (`config/params_lap.yaml`)
| 이름 | 값 | 뜻 |
|---|---|---|
| `p_v_walk` / `p_w_turn` | 0.50 m/s / 1.0 rad/s | 직진·회전 속도 |
| `p_max_laps` | 2 | 이어서 도는 바퀴 수 |
| `p_lap_rest` | 30 초 | 한 바퀴가 끝나고 출발점에서 쉬는 시간 |
| `p_start_hold` | 6 초 | 시작 안내를 말하는 동안 제자리에 서 있는 시간 |
| `p_slot_check` | true | 칸마다 서서 차 쪽으로 돌아봄 |
| `p_slot_peek` | true | 옆 칸을 살짝 보고 비어 있으면 건너뜀 |
| `p_slot_go_back` | true | 회피로 지나친 칸은 뒤로 걸어가 다시 봄 |
| `p_mark_across` | false | 가운데 기둥에서 맞은편 마커(11 ↔ 14)를 돌아봐 방향을 고침. **차 쪽으로 쏠리면 true** |
| `p_marker_plane_yaw` | false | 마커 면 기울기로 방향 고치기 (값이 뒤집혀서 끔) |
| `speck_span` | 0.19 m | LiDAR 점이 위아래로 이만큼 이어져야 장애물 |
| `avoid_right` | false | 오른쪽(차 쪽)으로는 피하지 않음 |
| `open_camera` | false | 카메라 창을 따로 띄우지 않음 (대시보드 왼쪽에 들어 있음) |

## 9. 안전
- **진짜 비상정지는 Go2 리모컨입니다.** 화면 버튼은 보조입니다. 순찰 중에는 항상 리모컨을 들고 있으세요.
- 시작 전에 차 인식 프로그램(`vehicle_observer`)이 살아 있는지 꼭 확인하세요. 죽은 채 출발한 적이 있습니다.
- 안전막: 어떤 상태에서도 몸 가까이에 물체가 있으면 그 방향 이동과 회전을 막습니다.
- 지나친 칸이나 마커를 다시 보려고 **뒤로 걸을 수 있습니다.** 로봇 뒤에 서지 마세요.
- 로봇을 데려올 때 로봇 바로 옆(1 m 안)을 따라 걷지 마세요. LiDAR 지도에 흔적이 남아 회전이 막힙니다.
- 같은 PC 에서 ROS 프로그램은 10개쯤까지만 뜹니다 (`ROS_LOCALHOST_ONLY=1`). rqt 를 같이 켜면 노드가 죽을 수 있습니다.

## 10. 한계와 아직 확인 못 한 것
- **키 40 cm 보다 낮은 물체는 장애물로 안 잡힐 수 있습니다** (LiDAR 흔적 점을 거르는 조건 때문).
- YOLO 에 "상자" 종류가 없어 장애물에 이름이 안 붙을 때가 있습니다.
- 방향 보정이 약합니다. 맞은편 마커 확인(`p_mark_across`)을 끈 바퀴에서 차 쪽으로 약 1 m 치우친 적이 있습니다.
- 1초 미만으로 끊겨도 "연결 끊김" 알림이 뜹니다.
- 칸 앞이 막혀 못 돌 때 회피를 먼저 하는 동작은 실물에서 아직 한 번도 안 탔습니다.
- 짧은 변 1.8 m 는 계산값입니다 (기둥 사이 7.6 m − 2.9 m × 2).
- 단위 시험 69개 중 1개(`test_markers.py::test_robot_pose_recovered_from_marker[robot0]`)는 실패합니다.

## 11. 폴더와 문서
```
parking_guard/     노드, 순찰 로직, 번호판 인식(plate/), 현장 도구(tools/)
config/            현장 지도 site.yaml, 순찰 설정 params_lap.yaml
launch/            patrol.launch.py (프로그램 7개를 한 번에 실행)
dashboard/         웹 관제 화면 (index.html, cam.html)
sounds/            음성 안내 wav (칸 번호, 날짜·시각 조각 포함)
tools/             시작 음성 만들기 등 보조 스크립트
test/              단위 시험, 카메라·판독 확인 도구
docs/              아래 표
```

| 문서 | 내용 |
|---|---|
| [`docs/현장시험_체크리스트.md`](docs/현장시험_체크리스트.md) | 현장 시험 순서 |
| [`docs/시연절차.md`](docs/시연절차.md) | 시연 전날·당일 절차 |
| [`docs/시뮬결과_실측오차.md`](docs/시뮬결과_실측오차.md) | 실측 오차를 넣은 무작위 시뮬 결과 |
| [`docs/go2_link_IMU추가.md`](docs/go2_link_IMU추가.md) | go2_link 에 IMU 를 넣은 방법 |
| [`docs/작업기록/`](docs/작업기록) | 날짜별 현장 시험 기록 ([12/18](docs/작업기록/작업정리_20261218.md), [12/11](docs/작업기록/작업정리_20261211.md), [12/09](docs/작업기록/작업정리_20261209.md), [12/05](docs/작업기록/작업정리_20261205.md)), [이전 README](docs/작업기록/README_이전_20261205.md) |
| [`docs/지도/`](docs/지도) | 현장 지도 그림과 그리는 스크립트 |
| [`docs/마커_A4/`](docs/마커_A4) | 인쇄용 ArUco 마커 |
| `docs/측정시트*.csv`, `docs/마커위치*.csv` | 현장 측정값 (`site_from_sheet` 가 읽어 `site.yaml` 을 만듦) |

시험: `python3 -m pytest test -q`
