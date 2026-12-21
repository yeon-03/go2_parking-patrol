# Go2 지하주차장 순찰 + 3D 지도

Unitree Go2 X가 지하주차장(B2)을 자율 순찰하며 주차 칸을 확인하는 프로젝트입니다. ROS2 Humble과 CycloneDDS를 썼습니다.

## 구성

| 폴더 | 내용 |
|---|---|
| `field/` | 실시간 3D 지도 (RTAB-Map), 라이다·IMU 장착 보정, 센서 점검 |
| `tools/` | 바닥·잡음 제거 점군 필터 (`struct_filter.py`) |
| `nav/` | 순찰 주행: 2D 거리장 스캔 매칭 위치 추정, Nav2 (RPP + Smac), 안전 정지, 장애물 회피, 순찰 경로 |
| `isaac/` | Isaac Sim 가상 Go2와 주차장 장면, 장애물 시나리오 |
| 루트 `*.py` / `*.sh` | SLAM 방식 비교 시뮬 (RTAB-Map / Point-LIO / GLIM) |
| `images/` | 3D 지도, 주행용 지도, 시뮬 결과 |

## 결과

**3D 지도**
- 실내 지도: 6분 동안 127 m를 걸었고, 끝점과 시작점 차이는 0.03 m였습니다. odom만 썼을 때는 0.70 m였습니다.
- 지하주차장 지도: 4.2 × 15.4 m 고리를 돌았고, 끝점과 시작점 차이는 0.63 m였습니다. odom만 썼을 때는 1.50 m였습니다.
- 라이다 장착 보정: 제자리 회전과 몸 기울이기 데이터로 자이로 3축을 보정했습니다.

**순찰**
- 위치 추정: 스캔 매칭 7~11 ms, 매칭률 96.9%
- Isaac 무작위 주차 시험 65회:
  - 한 번도 안 틀린 회차가 59회(91%)입니다.
  - 주차 칸 판정은 728/780칸(93%)이 맞았습니다.
  - 회차마다 가장 큰 위치 오차를 모으면 그 중앙값이 20.3 cm입니다.
- 출발 위치 자동 찾기: 22.6 s → 0.45 s

## 실행

```bash
bash field/run_map3d_live.sh       # 3D 지도 (리모컨으로 몰면서 기록)
bash nav/nav_go2.sh                # 위치 추정 + Nav2
python3 nav/go2_cmd_bridge.py --go # 주행 명령 연결 (안전 정지 포함)
python3 nav/patrol_lap.py          # 순찰 한 바퀴
bash nav/run_sim_test.sh <이름>    # Isaac 시뮬 시험
```

이 폴더를 `~/map_sim`에 두면 경로가 맞습니다. `nav/nav2_go2.yaml`과 `field/go2_model.urdf`에 있는 절대경로는 자기 환경에 맞게 바꿔 주세요.
