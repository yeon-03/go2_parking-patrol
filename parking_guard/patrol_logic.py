"""
patrol_logic.py — 순찰 두뇌 (ROS 의존 없음, 시뮬레이션으로 시험)

매 주기 step() 에 넣는 것
  pose   (x, y, yaw)            출발점 기준(aisle) 로봇 위치
  pts    N×2 numpy             로봇 기준(base_link: x 앞, y 왼쪽) 장애물 점. 바닥·천장은 이미 뺀 것
  obs    [관측, ...]            vehicle_observer 관측 (aisle 좌표): kind, cls, zone_kind, x, y, plate, valid, conf, front
  now    초
내보내는 것
  cmd    (vx, vy, wz)          로봇 기준 속도
  events [{"event": ...}, ...]  LAP_DONE, PLATE_READ, PLATE_BLOCKED, PLATE_UNREADABLE, PATH_BLOCKED, ...
  상태    self.status()          대시보드용

규칙 (현장 합의)
  - 반시계 A→B→C→D→A, 꼭짓점에서 왼쪽 90° 회전
  - 회피는 무조건 왼쪽(네모 안쪽). 왼쪽이 막히면 멈추고 알림
  - 앞 stop_dist 안 장애물 → 정지. 다가오는 물체(차)면 그 자리에서 기다리며 삐
  - 지나가며 못 읽은 주차 차량은 오른쪽 90° 돌아 정면에서 읽고 복귀
  - 번호판 앞 물체 → 물체 앞 정지 → 옆으로 비켜 비스듬히 재시도 → 실패면 PLATE_BLOCKED
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class PatrolParams:
    v_walk: float = 0.45         # 직진 속도 (m/s). 2026-12-05 실물: 0.45 에서 똑바로 서서 걷고 상자 0.7 m 앞에 섬
    v_slow: float = 0.3          # 차 근처·회피 속도
    v_min: float = 0.3           # 이보다 느린 직진 명령은 이 값으로 올림 (실물: 0.22 는 가다 서다, 0.3 은 걸음)
    w_min: float = 0.4           # 제자리 회전 최소 (실물: 0.30 rad/s 명령으로는 65초 동안 0°)
    goto_tol: float = 0.15       # 짧은 이동(번호판 앞·경로 복귀)을 끝으로 보는 거리. 실물은 느린 명령으로 못 걸어 6cm 까지 못 맞춤
    turn_tol: float = 0.052      # 제자리 회전 끝으로 보는 오차 (rad, 3°). w_min 으로 돌다 멈추므로 더 좁히면 왔다 갔다 함
    v_side: float = 0.15         # 옆걸음 속도
    w_turn: float = 0.6          # 제자리 회전 (rad/s)
    k_head: float = 1.5          # 방향 보정 이득
    v_side_min: float = 0.25     # 제자리 옆걸음의 최소 속도. 이보다 작으면 실물이 안 움직임 (실측: 0.15 안 움직임, 0.30 움직임 → 0.25 는 추정). 2026-12-09 회피 복귀가 줄 20~30 cm 앞에서 멈춘 원인
    k_lat: float = 0.8           # 좌우 보정 이득 (옆걸음)
    corner_overshoot: float = 0.0  # 꼭짓점을 이만큼 지나서 회전
    robot_half_len: float = 0.35
    robot_half_w: float = 0.2
    stop_dist: float = 0.8       # 로봇 앞면에서 이 거리 안이면 정지 (차 근처라 넉넉히)
    look_ahead: float = 1.6      # 앞 장애물 감시 거리 (정지 판단 외 감속)
    wait_before_avoid: float = 3.0  # 멈춘 뒤 이만큼 기다렸다 회피 판단 (지나가는 사람·차)
    approach_speed_trigger: float = 0.3  # 정지 중 이 속도 이상 다가오면 '다가오는 차' → 대기
    avoid_margin: float = 0.6    # 장애물 옆을 지날 때 여유
    safety_margin: float = 0.3   # 마지막 안전막: 0.6초 뒤 로봇 몸 + 이 거리 안에 점이 들어오면 그 방향 이동 차단
    blocked_retry: float = 5.0   # 왼쪽도 막혔을 때 다시 볼 간격
    person_stop: float = 1.0     # 사람이 이 거리 안이면 정지
    plate_approach: float = 1.8  # 번호판 정면 접근 거리 (차 앞면에서). 차와 거리를 두기로 해서 1.8
    marker_clear_r: float = 0.45  # 방금 본 마커의 좌우 이 거리 안 LiDAR 점은 장애물로 안 봄
    marker_clear_x: float = 0.60  # 〃 앞뒤 이 거리 안
    pillar_fix: bool = True      # 긴 변 중간의 기둥(지도에 자리가 있음)을 LiDAR 로 보고 옆·앞뒤 위치를 바로잡음. LiDAR 거리는 믿을 만하고 걸은 거리(odom)는 매번 다르게 틀림 (2026-12-11)
    pillar_gain: float = 0.3     # 한 번에 오차의 몇 %를 고칠지
    pillar_win: float = 0.9      # 기둥이 있을 자리 앞뒤로 이만큼 안의 점을 봄 (앞뒤 위치가 틀어져 있어도 잡히게)
    bearing_yaw: bool = True     # 가까운 마커로 위치를 맞춘 직후(거의 안 걷고 돌기만 한 뒤) 다른 먼 마커가 보이면, 그 마커가 보이는 각도로 방향을 고치고 '돌 때 몇 % 덜 도는지'도 배움
    bearing_near: float = 3.4    # 위치 기준으로 믿는 마커 거리
    bearing_walk: float = 1.5    # 기준을 잡은 뒤 이만큼 걷기 전까지만
    mark_look: bool = True       # 긴 변 끝에서 오른쪽 기둥의 마커를 돌아보고 위치·방향을 바로잡은 뒤 돎 (2026-12-11 새 지도: 받침대 없이 바깥 기둥 4개에만 마커)
    mark_look_n: int = 8         # 마커 보정이 이만큼 들어오면 충분
    mark_look_wait: float = 3.0
    slot_seen_min: int = 3               # 번호판이 안 읽힌 차 관측이 이만큼 쌓여야 '차 있음'
    slot_skip_next: bool = False         # 칸을 볼 때 다음 칸 쪽에 차가 하나도 안 보였으면 다음 칸은 안 돌아봄. 꺼져 있어도 SLOT_NEXT 로 '건너뛰었을지'만 기록 (사용자가 켜 달라고 할 때까지 False)
    slot_peek: bool = False              # 칸을 본 뒤 옆 칸 쪽으로 더 돌아 잠깐 보고, 차가 안 보이면 그 칸은 건너뜀
    slot_go_back: bool = False           # 회피로 지나친 칸은 뒤로 걸어가 정면에서 다시 봄
    slot_back_max: float = 3.0           # 이보다 멀리 지나쳤으면 안 돌아감
    slot_back_v: float = 0.3
    slot_back_clear: float = 0.5         # 뒤로 갈 때 몸 뒤 이 거리 안에 뭐가 있으면 멈춤
    slot_back_wait: float = 15.0
    slot_peek_in: float = 1.0            # 옆 칸의 주차선 안쪽 이 거리 지점을 겨눔
    slot_peek_w: float = 1.5             # 겨눈 방향에서 좌우 이 안의 차만 옆 칸 것으로 봄
    slot_peek_look: float = 1.2          # 이 시간 동안 차가 안 보이면 비어 있는 것
    slot_next_w: float = 3.4             # 다음 칸 쪽(왼쪽) 이 거리 안에 차가 보이면 '다음 칸에 차 있을 수 있음' (실측 2026-12-09: 옆 칸 차가 1.1~1.4 m, 두 칸 옆 차가 2.0~2.4 m 로 잡힘)
    mark_across: bool = True             # 가운데 기둥에서 맞은편 마커도 돌아봐 방향 오차를 잼
    mark_across_wait: float = 3.0
    mark_dist: bool = True               # 마커 확인 때 마커까지 거리를 지도 값(걷는 줄 ~ 마커)에 맞춤
    mark_dist_tol: float = 0.15
    mark_dist_v: float = 0.3             # 앞뒤로 맞출 때 속도 (0.3 아래는 로봇이 잘 못 걸음)
    mark_dist_max: float = 1.5           # 이보다 많이 옮기지는 않음
    mark_dist_wait: float = 8.0
    mark_center: bool = True             # 마커 확인 때 마커가 정면에 오도록 옆걸음으로 맞춤
    mark_center_tol: float = 0.20        # 정면에서 이 거리 안이면 맞춘 것
    mark_center_max: float = 1.8         # 이보다 많이 옮기지는 않음
    mark_center_wait: float = 5.0       # 맞추는 데 쓰는 최대 시간
    mark_with_slot: bool = True          # 가운데 기둥 마커를 바로 앞 칸을 볼 때 같이 봄  # 돌아선 뒤 이 시간까지 기다림. 그래도 안 보이면 알리고 그냥 돎
    marker_map_clear: float = 0.55  # 지도상 마커 자리에서 이 거리 안 LiDAR 점은 보이든 안 보이든 장애물로 안 봄 (0 = 끔). 2026-12-09 실물: 꼭짓점에서 몸을 돌려 마커가 화면에서 사라지면 마커 상자 때문에 '안전 정지·길 막힘'이 꼭짓점마다 남
    marker_clear_hold: float = 1.0  # 마커를 마지막으로 본 뒤 이 시간(초) 동안 유지
    slot_check: bool = False     # (현장은 params 의 p_slot_check: true 로 켬) 칸 가운데마다 서서 차 줄 쪽으로 돌아봄 (2026-12-05 실측: 옆에 붙은 차는 위치를 2 m 넘게 틀리게 잡고, 번호판은 정면 ±1 m 에서만 100%)
    slot_skip_empty: bool = True # 차가 없어 보이는 칸은 돌아보지 않음: 멀리서 카메라로도 안 보였고, 옆에서 LiDAR 로도 안 잡힐 때만
    slot_behind_pillar: bool = True  # 기둥 바로 뒤 칸은 멀리서 가려지므로(특히 깊이 들어간 작은 차) 항상 돌아봄
    slot_far_view: float = 4.0   # 이 거리 이상 뒤에서부터 걸어온 칸만 '카메라로 미리 봤다'고 침 (구간 시작 바로 옆 칸은 못 봤으니 무조건 돌아봄)
    slot_cam_tol: float = 3.3    # 카메라가 본 차 위치에서 이 거리 안의 칸은 전부 '차 있을 수 있음' (실측: 옆으로 잘린 차는 2.6 m 까지 틀림)
    slot_lidar_min: int = 6      # 칸 앞쪽 LiDAR 점이 이만큼이면 '차 있음'
    slot_lidar_seen: int = 30    # 돌아보기 직전 칸 앞쪽 LiDAR 점이 이만큼이면 카메라가 차를 못 잡아도 '차 있음'으로 보고 번호판을 끝까지 읽음 (0 이면 끔). 2026-12-18 실물: ①-1 차가 너무 가까워 카메라가 차로 못 잡고 빈자리로 말함 (LiDAR 107점)
    slot_early: float = 1.6      # 앞이 막혀 멈췄을 때, 이 거리 안에 아직 안 본 칸이 있으면 피하기 전에 그 자리에서 먼저 돌아봄 (피하는 동안 칸을 지나쳐 못 읽는 것 방지)
    slot_lead: float = 0.15      # 칸 가운데보다 이만큼 앞에서 멈추기 시작 (서는 동안 조금 더 감)
    slot_votes: int = 2          # 정면에서 같은 번호가 이만큼 나오면 바로 확정하고 돌아섬 (실측: 정면 ±1 m 정지 판독 100%)
    slot_settle: float = 1.0     # 돌고 나서 이 시간은 버림 (돌기 전에 찍힌 영상이 늦게 올 수 있음)
    slot_look: float = 1.5       # 그 뒤 이 시간 안에 차가 안 보이면 빈 칸 (2026-12-09: 빈 칸 보는 시간 줄임 2.0+3.0 → 1.0+1.5 초. 인식은 약 1초에 1장이라 1~2장으로 판단함)
    slot_read: float = 8.0       # 차가 보이면 번호판을 이 시간까지 읽음
    slot_other_car: float = 1.5  # 이번 바퀴에 다른 칸에서 이미 읽은 차에서 이 거리 안의 관측은 그 차로 보고 버림 (옆 칸 차를 비스듬히 본 것)
    slot_half_w: float = 0.9     # (1.4 → 0.9: 2026-12-05 옆 칸 빨간 차를 0.8~1.0 m 옆으로 잡아 '차 있음'으로 오판)
    slot_half_w_old: float = 1.4     # 정면 좌우 이 거리 안의 차만 이 칸 것 (칸 폭 2.21 m → 옆 칸 차 중심은 2.2 m 옆)
    slot_range: float = 5.0      # 정면 이 거리 안의 차·번호판만 이 칸 것으로 봄
    stop_at_corner: int = 0      # 현장 단계 시험용: 1 = 첫 꼭짓점(B)에 도착하면 일시정지, 0 = 안 씀
    plate_votes: int = 3         # 정면에서 같은 번호 이만큼 읽으면 끝
    pass_votes: int = 2          # 지나가며 이만큼 확실히 읽으면 접근 안 함
    read_time: float = 6.0       # 정면 읽기 최대 시간
    car_timeout: float = 40.0    # 한 대에 쓰는 최대 시간
    side_shift: float = 0.9      # 가림 시 옆으로 비켜서는 거리 (+물체 반폭)
    car_match: float = 1.2       # 같은 차로 볼 거리
    skip_known: bool = True      # 이전 바퀴에 같은 자리에서 읽은 차는 접근 생략
    auto_next_lap: bool = False  # 한 바퀴 끝나면 바로 다음 바퀴 (False 면 시작 버튼 대기)
    max_laps: int = 0            # auto_next_lap 일 때 이 바퀴 수까지만 이어서 돌고 멈춤 (0 이면 계속). 2026-12-18 사용자: 2회까지 자동으로
    lap_rest: float = 0.0        # 다음 바퀴로 자동으로 넘어갈 때 출발점에서 이 시간(초) 서 있다가 시작 음성을 내고 출발 (2026-12-18 사용자: 2회 시작 음성이 너무 바로 나옴)
    start_hold: float = 0.0      # 시작 음성("…N회 순찰을 시작합니다")을 다 말할 때까지 이만큼 서 있다가 출발. 2026-12-18 사용자: 2회 시작 안내와 1번 칸 안내가 겹침 → 말하고 나서 움직이게
    obst_same_dist: float = 1.5  # 앞 바퀴에 피해 간(또는 막혀서 기다린) 장애물과 같은 구간 이 거리 안에서 또 만나면 '그대로 있음' 알림 (0 이면 끔). 2026-12-18 사용자
    obst_skip_person: bool = True  # 멈춘 자리 앞에서 카메라가 '사람'만 잡았으면 통로 장애물로 안 적음 (물체가 한 번이라도 잡혔거나 아무것도 못 잡았으면 적음 — YOLO 가 깜빡여도 놓치지 않게). 2026-12-18
    slot_retreat: float = 0.0    # 칸 앞에서 돌 공간이 없을 때(앞에 장애물): 0 이면 장애물 먼저 — 바로 정지·회피로 넘어가고 그 칸은 지나간 뒤에 다시 봄 (2026-12-18 사용자: 장애물 우선). >0 이면 이만큼 뒤로 물러나서 칸부터 봄
    mark_late: float = 4.0       # 회피하느라 가운데 기둥 마커를 지나쳤으면 이 거리까지는 뒤로 걸어가서 봄 (전: 1 m 넘게 지나치면 건너뜀). 2026-12-18 실물: 상자 회피 뒤 마커 11 을 건너뛰어 한 변 내내 보정 0회 → 차 쪽으로 쏠려 B 앞에서 막힘
    mark_late_e: float = 1.2     # 걷는 줄에서 옆으로 이만큼 벗어나 있어도 봄 (전 0.6)
    line_lateral: bool = False   # 차 줄로 옆 위치까지 고칠지 (차마다 주차 깊이가 달라 틀리기 쉬움 → 기본은 방향만)
    avoid_right: bool = False    # 왼쪽이 막혔을 때 오른쪽(주차 차 쪽)으로도 피할지. 같은 여유(60cm) 기준으로만
    stuck_replan: float = 4.0    # 회피 중 이 시간 동안 못 움직이면 그 자리에서 다시 판단
    end_by_marker: bool = True   # 끝에 마커가 있는 구간은 마커를 보고서야 꼭짓점으로 판단 (odom 거리만 믿지 않음)
    marker_recent: float = 2.0   # 이 시간 안에 마커로 위치를 맞췄으면 '마커 보고 있음'
    end_search: float = 1.5      # 마커가 안 보이면 odom 거리 기준 끝에서 이만큼 더 천천히 찾다가 멈추고 알림
    end_no_avoid: float = 2.5    # 구간 끝 이 거리 안의 장애물은 피하지 않음 (마커 박스·끝 벽일 수 있음) → 멈추고 알림
    stop_confirm: int = 3        # 앞 장애물이 연속 이만큼(주기) 보여야 정지 (LiDAR 순간 헛점 무시. 안전막은 바로 동작)
    plates: bool = True          # False = 순찰만 (번호판 보러 차 앞으로 가지 않음, 네모 돌기·정지·회피·마커 보정만)
    marker_confirm: int = 2      # 같은 마커가 1초 안에 연속 이만큼 보여야 보정에 씀 (오탐 방지)
    line_correct: bool = True    # 오른쪽 차 앞면·기둥 줄로 방향·옆 위치 보정 (마커 없이)
    line_gain: float = 0.15      # 한 번에 오차의 몇 %를 고칠지
    marker_gain: float = 0.5     # 마커가 보일 때 위치 오차를 한 번에 몇 % 고칠지
    marker_yaw_gain: float = 0.2
    marker_aim: bool = True          # 구간 끝 마커가 보이면 마커가 화면 가운데 오게 돌면서 걸음 (2026-12-05 실물: 16° 틀어 출발해도 옆 오차 2cm)
    aim_gain: float = 1.0            # 마커 좌우 각도(rad) → 회전 속도
    aim_max_w: float = 0.3
    marker_plane_yaw: bool = True    # 마커 면 기울기로 방향 보정 (marker_yaw_dist 안에서만). 실물 2.5 m 정면에서는 값이 크게 흔들렸음 → 2 m 안에서 쓸 만한지 현장 확인 필요.
                                     # 실물 오차 시뮬(test/real_sim.py)에서는 이게 없으면 한 바퀴를 못 돎 (방향을 바로잡을 다른 기준이 없음)
    marker_max_dist: float = 3.5     # 이보다 멀리 보인 마커는 안 씀
    marker_yaw_dist: float = 2.0     # 방향 보정은 이보다 가까울 때만 (멀면 마커 기울기 추정이 흔들림)
    marker_max_jump: float = 2.5     # 한 번에 이보다 크게 바꾸라고 하면 잘못 본 것으로 무시 (+ 지난 보정 뒤 걸은 거리의 jump_per_m 배)
    marker_jump_cap: float = 4.0     # 아무리 오래 걸었어도 이보다 큰 보정은 안 받음 (마커 6개: 마커 없이 걷는 거리 최대 7.5 m × 오차 40%)
    marker_lat_cap: float = 2.5      # 길 옆 방향으로 이보다 크게 옮기라는 보정은 안 받음
    jump_per_m: float = 0.6          # 로봇이 명령보다 10~50% 더 걸어서, 오래 걸었으면 큰 오차도 받아들임
    odom_scale: float = 1.0          # 실제 이동 / odom 이동 (줄자로 재서 넣거나, 마커로 자동 학습)
    scale_learn: bool = True         # 마커에 도착할 때마다 odom_scale 을 조금씩 고침
    scale_min: float = 0.8
    scale_max: float = 1.8
    yaw_learn: bool = True           # 걸을수록 방향이 한쪽으로 휘는 양(°/m)을 마커로 배워서 미리 빼 줌
    yaw_per_m_max: float = 0.06      # 배울 수 있는 최대 (rad/m, 약 3.4°/m)
    yaw_per_m_deg: float = 0.0       # 미리 잰 방향 휨 (°/m, 왼쪽 +). imu_check 3번(직진)에서 마커로 잰 값
    turn_scale: float = 1.0          # 실제 회전 / odom 회전 (imu_check 2번: 마커로 잰 회전 ÷ tf 회전)
    yaw_per_min_deg: float = 0.0     # 미리 잰 '가만히 있어도 방향 값이 도는 양' (°/분). imu_check 1번 값 그대로 (빼 줌)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def in_box(pts, x0, x1, y0, y1):
    if pts is None or len(pts) == 0:
        return np.zeros((0, 2))
    m = (pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)
    return pts[m]


def blocking_cluster_left(pts, half_w, x_max, gap=0.3):
    """앞을 막은 덩어리의 왼쪽 끝 y. 로봇 폭 안 점에서 시작해 gap 보다 촘촘한 점만 왼쪽으로 이어 붙임"""
    p = in_box(pts, 0.0, x_max, -1.5, 3.0)
    if not len(p):
        return 0.3
    ys = np.sort(p[:, 1])
    inside = ys[np.abs(ys) <= half_w + 0.1]
    if not len(inside):
        return 0.3
    y = float(inside.max())
    for v in ys[ys > y]:
        if v - y > gap:
            break
        y = float(v)
    return y


def fit_row_line(pts, offset, half_band=1.2, x0=-1.0, x1=3.0, min_pts=25, min_span=2.0):
    """
    로봇 오른쪽 주차줄(차 앞면·기둥)이 만드는 직선 찾기. 로봇 기준 점에서 y ≈ -offset 근처 띠만 씀.
    x 를 0.25m 칸으로 나눠 칸마다 가장 통로 쪽(가장 큰 y) 점 → 직선 맞춤 (차 깊이 차이는 큰 잔차로 걸러냄)
    반환: (각도 rad, 로봇에서 줄까지 거리 m) 또는 None
    """
    p = in_box(pts, x0, x1, -offset - half_band, -offset + half_band)
    if len(p) < min_pts:
        return None
    bins = {}
    for x, y in p:
        k = int((x - x0) / 0.1)
        if k not in bins or y > bins[k][1]:
            bins[k] = (x, y)
    q = np.array(list(bins.values()))
    if len(q) < 8 or q[:, 0].max() - q[:, 0].min() < min_span:
        return None
    # 작은 허프 변환: 각도를 조금씩 바꿔 가며 '같은 줄에 선 점'이 가장 많은 각도를 찾음
    #  (차 앞면 깊이가 조금씩 달라도, 기둥 모서리가 튀어나와도 가장 많은 점이 맞는 줄을 고름)
    best = None
    for th in np.arange(-0.15, 0.1501, 0.004):
        yp = q[:, 1] - math.tan(th) * q[:, 0]
        for c in np.unique(np.round(yp / 0.02)):
            inl = np.abs(yp - c * 0.02) < 0.025
            n = int(inl.sum())
            if best is None or n > best[0] or (n == best[0] and abs(th) < abs(best[2])):
                best = (n, inl, th)
    if best is None or best[0] < 6:
        return None
    keep = best[1]
    if np.ptp(q[keep, 0]) < min_span * 0.75:
        return None
    a, b = np.polyfit(q[keep, 0], q[keep, 1], 1)
    ang = math.atan(a)
    return ang, -b * math.cos(ang)


def safety_filter(cmd, pts, half_len, half_w, margin=0.3, horizon=0.6):
    """
    어떤 상태든 마지막에 거치는 안전막 (순찰 두뇌가 잘못 판단해도 차에 안 닿게)
      이동: 지금 속도로 horizon 초 가는 동안 로봇 몸(+margin) 안에 점이 들어오면 이동 성분을 0
      회전: 몸 대각선 + margin/2 안에 점이 있으면 회전도 0
    반환: (걸러진 cmd, 막았는지)
    """
    vx, vy, wz = cmd
    if pts is None or len(pts) == 0 or (vx == 0 and vy == 0 and wz == 0):
        return cmd, False
    hit = False

    def blocked(v):
        if not (v[0] or v[1]):
            return False
        for t in (0.0, horizon / 3, 2 * horizon / 3, horizon):
            q = pts - v * t
            inside = (np.abs(q[:, 0]) <= half_len + margin) & (np.abs(q[:, 1]) <= half_w + margin)
            # 이미 가까이 있는 점에서 멀어지는 움직임은 허용 (갇혀서 못 빠져나오는 일 방지)
            if inside.any() and (pts[inside] @ v > 0).any():
                return True
        return False
    if (vx or vy) and blocked(np.array([vx, vy])):
        hit = True
        # 앞·옆 중 안전한 성분만 남김 (옆 보정 때문에 앞으로도 못 가서 갇히는 일 방지)
        fx = not blocked(np.array([vx, 0.0])); fy = not blocked(np.array([0.0, vy]))
        vx, vy = (vx if fx else 0.0), (vy if fy and not fx else 0.0)
    if wz:
        # 제자리 회전: 몸 모서리가 휩쓰는 동안 몸(+margin) 안으로 새로 들어오는 점이 있으면 회전 0
        #  (좁은 통로에서 번호판 보려고 돌다가 반대편 통로 차에 모서리가 붙던 문제)
        r = math.hypot(half_len, half_w) + 0.05
        near = pts[np.hypot(pts[:, 0], pts[:, 1]) < math.hypot(half_len + margin, half_w + margin) + 0.1]
        if (np.hypot(near[:, 0], near[:, 1]) < r).any():
            wz, hit = 0.0, True
        elif len(near):
            box = lambda q: (np.abs(q[:, 0]) <= half_len + margin) & (np.abs(q[:, 1]) <= half_w + margin)
            now_in = box(near)
            for t in (horizon / 3, 2 * horizon / 3, horizon, 1.5 * horizon):
                a = -wz * t; c, s_ = math.cos(a), math.sin(a)
                q = near @ np.array([[c, s_], [-s_, c]])
                if (box(q) & ~now_in).any():
                    wz, hit = 0.0, True
                    break
    return (vx, vy, wz), hit


def front_distance(pts, half_w, half_len, width_margin=0.1, max_d=5.0):
    """로봇 앞 통로(로봇 폭 + 여유) 안 가장 가까운 점까지 거리 (로봇 앞면 기준). 없으면 inf"""
    p = in_box(pts, half_len, half_len + max_d, -half_w - width_margin, half_w + width_margin)
    return float(p[:, 0].min() - half_len) if len(p) else math.inf


class Car:
    def __init__(self, x, y, seg, front, now):
        self.x, self.y, self.seg, self.front = x, y, seg, np.asarray(front, float)
        self.reads = []          # (text, conf, valid, how)  how: pass | face
        self.obj = None          # 차 앞 물체 정보
        self.done = False
        self.result = None
        self.first = now

    def add(self, o):
        n = len(self.reads) + 1
        self.x += (o["x"] - self.x) / n; self.y += (o["y"] - self.y) / n
        if o.get("plate"):
            self.reads.append((o["plate"], float(o.get("plate_conf", 0)), bool(o.get("valid")), o.get("_how", "pass")))
        if o.get("front"):
            self.obj = o["front"]

    def vote(self, how=None):
        tally = {}
        for t, c, v, h in self.reads:
            if v and (how is None or h == how):
                tally[t] = tally.get(t, 0) + 1
        if not tally:
            return None, 0
        t = max(tally, key=tally.get)
        return t, tally[t]


class PatrolBrain:
    def __init__(self, site, params=None):
        self.site, self.p = site, params or PatrolParams()
        self.state = "IDLE"; self.reason = "대기"
        self.seg_i = 0; self.lap = 0
        self.cars = []; self.known = {}      # 이전 바퀴: (x,y) -> 번호판
        self.t_state = 0.0; self.now = 0.0
        self.paused = False; self.estop = False
        self.events = []
        self.target = None; self.ctx = {}
        self.front_hist = []
        self.going_home = False
        # 위치 보정: 오도메트리 → 진짜 위치 변환 (회전 dyaw + 이동 t). est = R(dyaw)·odom + t
        #  (이동만 빼면 방향 오차가 남은 채로 걸을 때 위치가 계속 틀어져서, 회전까지 같이 둠)
        self.corr = np.zeros(3)      # [dyaw, tx, ty]
        self._raw = None
        if not hasattr(self, "scale"):
            self.scale = self.p.odom_scale            # 바퀴가 바뀌어도 배운 값은 유지
        self._so = None; self._lu = None; self._since = 0.0; self._since_yaw = 0.0
        if not hasattr(self, "yaw_per_m"):
            self.yaw_per_m = math.radians(self.p.yaw_per_m_deg)   # 배운 방향 휨 (바퀴가 바뀌어도 유지)
        self._yaw_last_t = -99.0
        self.slot_checked = set()    # 이번 바퀴 LiDAR 로 확인한 칸
        self.slot_looked = set()     # 이번 바퀴 돌아본 칸
        self.slot_res = {}           # (바퀴, 칸) → {'st': read|unread|empty|clear, 'plate', 'xy'}
        self.slot_cam = {}           # (바퀴, 칸) → 카메라가 그 근처에서 차를 본 횟수
        self.seg_s0 = {}             # (바퀴, 구간) → 이 구간에서 걷기 시작한 위치
        self._obs_now = []
        self.marker_n = 0; self.marker_last = None
        self.lost = False
        # 구간마다 끝 꼭짓점 너머에 마커가 있는지 (긴 변 끝 마커 박스)
        self.end_marker = {}
        for g in self.site.segments:
            for m in self.site.markers.values():
                d = np.array([float(m["x"]), float(m["y"])]) - g.p1
                ahead, lat = float(d @ g.dir), float(abs(d @ g.left))
                if 0.2 < ahead < 4.0 and lat < 1.0:
                    self.end_ahead = getattr(self, "end_ahead", {}); self.end_ahead[g.i] = ahead
                    self.end_marker[g.i] = int(m["id"])
        # 구간 끝 꼭짓점의 오른쪽(주차 줄 쪽)에 마커가 있는지 (기둥 마커): 끝에 정면 마커가 없는 구간만
        self.side_marker = {}; self.mark_done = set()
        for g in self.site.segments:
            if g.i in self.end_marker:
                continue
            for m in self.site.markers.values():
                d = np.array([float(m["x"]), float(m["y"])]) - g.p1
                if abs(float(d @ g.dir)) < 1.0 and 0.5 < -float(d @ g.left) < 4.0:
                    self.side_marker[g.i] = int(m["id"])
        # 구간 중간, 오른쪽 기둥에 붙은 마커 (가운데 기둥): 그 옆에 오면 돌아보고 위치·방향·거리 비율을 바로잡은 뒤 다시 길 방향으로
        self.mid_marker = {}
        for g in self.site.segments:
            for m in self.site.markers.values():
                d = np.array([float(m["x"]), float(m["y"])]) - g.p0
                sm = float(d @ g.dir)
                if 1.0 < sm < g.length - 1.0 and 0.5 < -float(d @ g.left) < 4.0:
                    self.mid_marker.setdefault(g.i, []).append((sm, int(m["id"])))      # 줄 보정으로 찾은 위치 오차 (x, y, yaw) — pose 에서 빼서 씀

    # ---------- 외부 명령 ----------
    def command(self, c, now=0.0):
        if c == "start":
            if self.state in ("IDLE", "DONE"):
                self.lap += 1; self.seg_i = 0; self.cars = []; self.going_home = False; self.slot_checked = set(); self.slot_looked = set()
                self._go("LAP_HOLD" if self.p.start_hold > 0 else "WALK", now, f"{self.lap}바퀴 시작")
                self._pending_ev = [{"event": "LAP_START", "lap": self.lap}]      # step() 이 events 를 비우므로 따로 두었다가 다음 step 에 내보냄 (2026-12-11: 시작 소리가 한 번도 안 났음)
        elif c == "pause":
            self.paused = True
        elif c == "resume":
            self.paused = False; self.lost = False
        elif c == "estop":
            self.estop = True
        elif c == "clear_estop":
            self.estop = False; self.paused = True      # 해제해도 바로 안 움직임 → '순찰 재개'를 눌러야 감
        elif c == "home":
            # 남은 구간을 번호판 확인 없이 걸어서 출발점까지 (꼭짓점 회전은 그대로)
            self.going_home = True; self.paused = False
            if self.state.startswith("CAR_") and self.state not in ("CAR_BACK", "CAR_TURN_BACK"):
                self._go("CAR_BACK", now, "복귀 명령 — 경로로 돌아감")
            self.reason = "출발점으로 복귀 중"
        elif c == "stop":
            self._go("IDLE", now, "정지 (명령)")

    def _go(self, st, now, reason=""):
        self.state, self.t_state, self.reason = st, now, reason or st
        if st == "CORNER" and self.p.stop_at_corner and self.seg_i + 1 == self.p.stop_at_corner:
            # 현장 단계 시험용: N번째 꼭짓점에 도착하면 돌기 전에 일시정지 ('순찰 재개'를 누르면 이어서 돎)
            self.paused = True; self.reason = f"시험: 꼭짓점 {self.stop_at_name()} 도착 — 일시정지"
            self._ev(event="TEST_STOP", corner=self.seg_i + 1)

    def stop_at_name(self):
        return "ABCD"[(self.seg_i + 1) % 4]

    def _ev(self, **kw):
        kw.setdefault("lap", self.lap); kw.setdefault("seg", self.seg.name); self.events.append(kw)

    @property
    def seg(self):
        return self.site.segments[self.seg_i]

    def status(self):
        return {"state": self.state, "reason": self.reason, "lap": self.lap, "seg": self.seg.name,
                "plates": self.p.plates, "lost": self.lost, "home": self.going_home, "corr": [round(float(v), 3) for v in self.corr], "scale": round(float(self.scale), 3), "yaw_per_m": round(math.degrees(self.yaw_per_m), 2),
                "markers": {"n": self.marker_n, "last": self.marker_last,
                            "arrival": getattr(self, "marker_arrival", None), "hist": getattr(self, "marker_hist", [])[-8:]}, "cars": len(self.cars), "read": sum(1 for c in self.cars if c.result),
                "paused": self.paused, "estop": self.estop,
                "target": None if self.target is None else {"x": self.target.x, "y": self.target.y}}

    # ---------- 관측 정리 ----------
    def _ingest(self, obs, pose):
        for o in obs or []:
            if o.get("kind", "vehicle") != "vehicle" or o.get("zone_kind") != "slot":
                continue
            seg_i = o.get("seg")
            if seg_i is None:
                r = self.site.nearest_row(o["x"], o["y"])
                if r is None:
                    continue
                seg_i = r[0].i
            seg = self.site.segments[seg_i]
            if not seg.plates or seg.row is None:
                continue
            o = dict(o); o["x"], o["y"] = self._est_xy(*self._obs_scaled(o["x"], o["y"]))     # 위치 보정을 관측에도 똑같이
            o["_how"] = "face" if (self.target is not None and self.state.startswith("CAR_")) else "pass"
            best = None
            for c in self.cars:
                d = math.hypot(c.x - o["x"], c.y - o["y"])
                if d < self.p.car_match and (best is None or d < best[0]):
                    best = (d, c)
            if best:
                best[1].add(o)
            else:
                c = Car(o["x"], o["y"], seg_i, seg.row.front, self.now); c.add(o); self.cars.append(c)

    def _persons_near(self, obs, pose):
        for o in obs or []:
            if o.get("cls") == "person" and math.hypot(o["x"] - pose[0], o["y"] - pose[1]) < self.p.person_stop + self.p.robot_half_len:
                return True
        return False

    # ---------- 제어 기본 ----------
    def _fd(self, pts, extra=0.0):
        """앞 장애물 거리. 통로 폭을 안전막 여유만큼 넓게 봄 (안전막에만 걸려서 멈춘 채 아무 판단도 못 하는 일 방지)
        extra: 폭을 더 넓게 (멈춘 뒤 '사라졌다' 판단은 더 넓게 봐서 경계에서 멈춤/출발을 반복하지 않게)"""
        return front_distance(pts, self.p.robot_half_w, self.p.robot_half_len, width_margin=max(0.1, self.p.safety_margin) + extra)

    def _slot_at_corner(self, s, pose, pts, now):
        """꼭짓점에 닿았는데 아직 안 본 칸이 바로 앞(꼭짓점 너머 포함)에 있으면 돌기 전에 이 자리에서 봄.
        2026-12-09 실물: 줄의 마지막 칸이 꼭짓점 옆·너머에 있어 한 번도 안 봄 (D 옆 칸의 차를 못 읽음)"""
        if not (self.p.slot_check and self.p.plates and self.seg.plates and self.seg.row is not None) or self.going_home:
            return False
        for sl in self.seg.row.slots:
            if sl["id"] not in self.slot_looked and -1.0 <= sl["s"] - s <= self.p.slot_early:
                if self._slot_begin(sl, s, pose, pts, now, early=True):
                    return True
        return False

    def _follow(self, pose, speed, lat_target=0.0, min_side=False):
        s, e = self.seg.local(pose[0], pose[1])
        he = wrap(self.seg.yaw - pose[2])
        wz = float(np.clip(self.p.k_head * he, -self.p.w_turn, self.p.w_turn))
        vy_world_left = float(np.clip(self.p.k_lat * (lat_target - e), -self.p.v_side, self.p.v_side))
        if min_side and abs(lat_target - e) > 0.03 and abs(vy_world_left) < self.p.v_side_min:
            vy_world_left = math.copysign(min(self.p.v_side_min, self.p.v_side), lat_target - e)     # 목표 가까이에서 속도가 작아져 멈춰 버리는 것 방지
        # 경로 왼쪽 방향을 로봇 기준으로
        lv = rot(-pose[2]) @ (self.seg.left * vy_world_left)
        if 0.0 < speed < self.p.v_min:
            speed = self.p.v_min
        fv = rot(-pose[2]) @ (self.seg.dir * speed)
        v = fv + lv
        return float(v[0]), float(v[1]), wz

    def _turn_to(self, pose, yaw):
        err = wrap(yaw - pose[2])
        if abs(err) < self.p.turn_tol:
            return (0.0, 0.0, 0.0), True
        wz = float(np.clip(2.0 * err, -self.p.w_turn, self.p.w_turn))
        if abs(wz) < self.p.w_min:
            wz = math.copysign(self.p.w_min, err)
        return (0.0, 0.0, wz), False

    def _goto(self, pose, xy, yaw, vmax):
        """제자리 방향 유지하며 목표점으로 (옆걸음 포함)"""
        d = np.asarray(xy) - np.asarray(pose[:2])
        dist = float(np.hypot(*d))
        v = rot(-pose[2]) @ d
        if dist < self.p.goto_tol:
            return (0.0, 0.0, 0.0), True
        sp = max(min(vmax, 0.8 * dist), min(vmax, self.p.v_min)) / (dist + 1e-9)    # v_min 아래로는 안 내림 (실물이 안 걸음)
        err = wrap(yaw - pose[2])
        return (float(v[0] * sp), float(np.clip(v[1] * sp, -self.p.v_side, self.p.v_side)), float(np.clip(2 * err, -self.p.w_turn, self.p.w_turn))), False

    # ---------- 메인 ----------
    def step(self, pose, pts, obs, now):
        self.now = now; self.events = list(getattr(self, '_pending_ev', [])); self._pending_ev = []
        if pose is None:
            self.reason = "위치 없음"; return (0.0, 0.0, 0.0), self.events
        self._raw_u = tuple(pose)
        pose = self._scaled(pose)
        self._raw = pose
        if self.p.yaw_per_min_deg:
            lt = getattr(self, "_t_prev", None); self._t_prev = now
            if lt is not None and 0 < now - lt < 1.0:
                self._pending_yaw = getattr(self, "_pending_yaw", 0.0) - math.radians(self.p.yaw_per_min_deg) / 60 * (now - lt)
        if getattr(self, "_pending_yaw", 0.0):
            self._adjust(pose, (0.0, 0.0), self._pending_yaw); self._pending_yaw = 0.0
        pose = self._est(pose)
        self._pose_est = (float(pose[0]), float(pose[1]), float(pose[2]))     # 거리비율·마커 보정까지 들어간 위치 (대시보드 표시용)
        pts = np.zeros((0, 2)) if pts is None else np.asarray(pts, float).reshape(-1, 2)
        # 방금 본 마커(북 스탠드, 높이 약 30 cm)는 장애물에서 뺌: 꼭짓점 1 m 뒤에 세워서, 안 빼면 꼭짓점에 닿기 전에 '앞 장애물'로 섬
        aim = getattr(self, "_aim", None)
        if aim is not None and now - aim["t"] < self.p.marker_clear_hold and len(pts):
            # 실물: LiDAR 에는 북 스탠드가 폭 0.4 m, 깊이 0.5 m 로 번져 보임 (2026-12-05) → 원이 아니라 앞뒤로 긴 네모로 뺌
            pts = pts[(np.abs(pts[:, 0] - aim["bx"]) > self.p.marker_clear_x) | (np.abs(pts[:, 1] - aim["by"]) > self.p.marker_clear_r)]
        if self.p.marker_map_clear > 0 and len(pts) and self.site.markers:
            c, sn = math.cos(pose[2]), math.sin(pose[2])
            for mk in self.site.markers.values():
                dx, dy = float(mk["x"]) - pose[0], float(mk["y"]) - pose[1]
                if abs(dx) + abs(dy) > 4.0:
                    continue
                bx, by = c * dx + sn * dy, -sn * dx + c * dy          # 로봇 기준 마커 위치
                pts = pts[np.hypot(pts[:, 0] - bx, pts[:, 1] - by) > self.p.marker_map_clear]
        if self.estop:
            self.reason = "비상정지"; return (0.0, 0.0, 0.0), self.events
        if self.paused or self.state in ("IDLE", "DONE"):
            if self.paused:
                self.reason = "일시정지"
            return (0.0, 0.0, 0.0), self.events
        self._obs_now = list(obs or [])
        oh = self.__dict__.setdefault("_obj_hist", [])                # 최근 카메라 물체 (통로 장애물에 이름 붙이기·사람 거르기용)
        for o in self._obs_now:
            if (o.get("kind") == "object" or o.get("in_aisle")) and o.get("x") is not None:
                oh.append((now, str(o.get("cls") or ""), float(o["x"]), float(o["y"])))
        if oh and now - oh[0][0] > 12.0:
            self._obj_hist = [h for h in oh if now - h[0] <= 12.0]
        for o in self._obs_now:                                    # 카메라가 본 주차 칸의 차 → 그 근처 칸에 표시
            if o.get("kind", "vehicle") != "vehicle" or o.get("zone_kind") != "slot":
                continue
            ox, oy = self._est_xy(*self._obs_scaled(o["x"], o["y"]))
            si = o.get("seg")
            if si is None:
                r = self.site.nearest_row(ox, oy)
                si = r[0].i if r else None
            sg = self.site.segments[si] if si is not None else None
            if sg is None or sg.row is None:
                continue
            cs = sg.local(ox, oy)[0]
            for sl in sg.row.slots:
                if abs(sl["s"] - cs) < self.p.slot_cam_tol:
                    self.slot_cam[(self.lap, sl["id"])] = self.slot_cam.get((self.lap, sl["id"]), 0) + 1
        self._ingest(obs, pose)
        if self._persons_near(obs, pose):
            self.t_person = now
        if now - getattr(self, "t_person", -99) < 1.5:      # 사람 근처면 어떤 상태든 정지 (카메라는 1초에 1번이라 1.5초 유지)
            self.reason = "사람 근처 — 정지"; return (0.0, 0.0, 0.0), self.events
        # 회피 중 갇힘 감시: 몇 초 동안 위치가 안 바뀌면 지금 자리에서 다시 판단 (비키기 → 안 되면 알림 후 대기)
        if self.state in ("AVOID_SHIFT", "AVOID_PASS", "AVOID_RETURN"):
            mv = self.ctx.get("mv")
            if mv is None or math.hypot(pose[0] - mv[0], pose[1] - mv[1]) > 0.05:
                self.ctx["mv"] = (pose[0], pose[1], now)
            elif now - mv[2] > self.p.stuck_replan:
                self._ev(event="AVOID_REPLAN", x=round(pose[0], 2), y=round(pose[1], 2), was=self.state)
                self.ctx.pop("mv", None)
                self.front_hist = []
                self._go("STOP_WAIT", now - self.p.wait_before_avoid, "회피 막힘 — 다시 판단")
        fn = getattr(self, "_st_" + self.state.lower())
        cmd = fn(pose, pts, now)
        want = cmd
        cmd, hit = safety_filter(cmd, pts, self.p.robot_half_len, self.p.robot_half_w, self.p.safety_margin)
        # 돌고 싶은데 모서리가 걸려 못 돌면: 2초 뒤 가장 가까운 점 반대쪽으로 조금 비켜서 공간 만들기
        if want[2] and not cmd[2] and len(pts):
            rb = self.ctx.setdefault("rot_blocked", now)
            if self.state == "SLOT_TURN" and now - rb > 2.0 and self.p.slot_retreat <= 0 and self.ctx.get("slot"):
                # 2026-12-18 실물: ①-3 앞 상자 때문에 못 돌고 그대로 서 있었음 → 장애물 먼저: 정지·회피 판단으로 넘어감. 칸은 지나간 뒤 뒤로 걸어와 다시 봄 (그때도 못 돌면 건너뜀)
                sid = self.ctx["slot"]; tb = self.__dict__.setdefault("_turn_blocked", set())
                if (self.lap, sid) in tb:
                    self._ev(event="SLOT_SKIPPED", slot=sid, why="돌 공간 부족")
                    self.ctx = {}; self._go("WALK", now, f"칸 {sid}: 돌 공간 부족 — 건너뜀")
                else:
                    tb.add((self.lap, sid)); self.slot_looked.discard(sid)
                    self._ev(event="SLOT_TURN_BLOCKED", slot=sid, x=round(pose[0], 2), y=round(pose[1], 2))
                    self.ctx = {}; self.front_hist = []
                    self._go("STOP_WAIT", now - self.p.wait_before_avoid, f"칸 {sid} 앞 장애물 — 회피 먼저")
                return (0.0, 0.0, 0.0), self.events
            if self.state == "SLOT_TURN" and now - rb > 2.0 and self.p.slot_retreat > 0 and self.ctx.get("slot"):
                sid = self.ctx["slot"]; s_, _ = self.seg.local(pose[0], pose[1])
                if not self.ctx.get("retreated"):
                    self._ev(event="SLOT_RETREAT", slot=sid, x=round(pose[0], 2), y=round(pose[1], 2))
                    self.ctx = {"sl": sid, "t0": now, "s0": float(s_)}
                    self._go("SLOT_RETREAT", now, f"칸 {sid}: 돌 공간 부족 — 뒤로 물러나서 봄")
                else:                                   # 물러나서도 못 돎 → 이 칸은 이번 바퀴에 건너뛰고 계속 감 (앞이 막혔으면 평소대로 정지·회피)
                    self._ev(event="SLOT_SKIPPED", slot=sid, why="돌 공간 부족")
                    self.ctx = {}; self._go("WALK", now, f"칸 {sid}: 돌 공간 부족 — 건너뜀")
                return (0.0, 0.0, 0.0), self.events
            if now - rb > 2.0:
                near = pts[np.argmin(np.hypot(pts[:, 0], pts[:, 1]))]
                away = -near / max(float(np.hypot(*near)), 1e-6) * max(0.1, self.p.v_slow)      # 0.1 m/s 는 실물이 못 걸음 (2026-12-18) → 걸을 수 있는 가장 느린 속도로
                cmd, _ = safety_filter((float(away[0]), float(away[1]), 0.0), pts, self.p.robot_half_len,
                                       self.p.robot_half_w, self.p.safety_margin)
                self.reason = "돌 공간 부족 — 조금 비켜서 다시 회전"
        else:
            self.ctx.pop("rot_blocked", None)
        if hit and not self.reason.startswith("돌 공간"):
            self.reason = "안전막: 너무 가까움 — 그 방향 정지"
            if now - self.ctx.get("safety_ev", -99) > 5:
                self._ev(event="SAFETY_STOP", x=round(pose[0], 2), y=round(pose[1], 2), sound="warn")
                self.ctx["safety_ev"] = now
        return cmd, self.events

    # ----- 순찰 -----
    def _st_walk(self, pose, pts, now):
        s, e = self.seg.local(pose[0], pose[1])
        fd = self._fd(pts)
        if fd < self.p.stop_dist:
            self.ctx["fd_n"] = self.ctx.get("fd_n", 0) + 1
            if self.ctx["fd_n"] >= self.p.stop_confirm:
                self.ctx["fd_n"] = 0
                if self.p.slot_check and self.p.plates and self.seg.plates and self.seg.row is not None and not self.going_home:
                    for sl in self.seg.row.slots:           # 피하면 지나칠 칸: 지금 자리에서 먼저 봄
                        if sl["id"] not in self.slot_looked and -1.0 <= sl["s"] - s <= self.p.slot_early:
                            self.seg_s0.setdefault((self.lap, self.seg_i), s)
                            if self._slot_begin(sl, s, pose, pts, now, early=True):
                                return (0.0, 0.0, 0.0)
                self.front_hist = [(now, fd)]
                self._go("STOP_WAIT", now, "앞 장애물 — 정지")
                return (0.0, 0.0, 0.0)
            return self._follow(pose, 0.0)                  # 확인하는 동안 제자리 (헛점이면 바로 다시 감)
        self.ctx["fd_n"] = 0
        # 칸마다 돌아보기: 칸 가운데에 오면 서서 차 줄 쪽으로 돌아봄 (차 위치 추정을 쓰지 않음)
        slot_mode = self.p.slot_check and self.p.plates and self.seg.plates and self.seg.row is not None and not self.going_home
        if self.p.mark_look and not self.going_home:
            for sm, mid in self.mid_marker.get(self.seg_i, []):
                if (self.lap, self.seg_i, mid) not in self.mark_done and s >= sm:
                    self.mark_done.add((self.lap, self.seg_i, mid))
                    if 1.0 < s - sm <= self.p.mark_late and abs(e) <= self.p.mark_late_e:
                        self.ctx = {"mid": mid, "sm": float(sm), "t0": now, "s0": float(s)}
                        self._go("MARK_REVERSE", now, f"지나친 기둥 마커 {mid} 로 뒤로 이동")
                        return (0.0, 0.0, 0.0)
                    if s > sm + self.p.mark_late or abs(e) > self.p.mark_late_e:           # 회피하느라 이미 지나쳤거나 줄에서 벗어나 있음: 돌아봐도 안 보이니 이번엔 건너뜀
                        self._ev(event="MARKER_SKIPPED", marker=mid, past=round(float(s - sm), 2), e=round(float(e), 2)); continue
                    self.ctx = {"mid": mid}
                    self._go("MARK_LOOK", now, f"가운데 기둥 마커 {mid} 확인")
                    return (0.0, 0.0, 0.0)
        if slot_mode:
            self.seg_s0.setdefault((self.lap, self.seg_i), s)
            for sl in self.seg.row.slots:
                if sl["id"] in self.slot_looked:
                    continue
                if s > sl["s"] + 1.0 and self.p.slot_go_back and s - sl["s"] < self.p.slot_back_max and abs(e) < 0.5 and (self.lap, sl["id"]) not in getattr(self, "_backed", set()):
                    # 2026-12-11 사용자: 회피하느라 지나친 칸은 뒤로 걸어가서 정면에서 다시 봄 (고개만 돌려 보면 옆 칸 차와 헷갈림)
                    self._backed = getattr(self, "_backed", set()) | {(self.lap, sl["id"])}
                    self.ctx = {"sl": sl["id"], "t0": now, "s0": s}
                    self._go("SLOT_REVERSE", now, f"지나친 칸 {sl['id']} 로 뒤로 이동")
                    return (0.0, 0.0, 0.0)
                if s > sl["s"] + 1.0:                       # 이미 많이 지나친 칸 (회피 등): 이번 바퀴는 건너뜀
                    self.slot_looked.add(sl["id"]); self._ev(event="SLOT_SKIPPED", slot=sl["id"]); continue
                if s >= sl["s"] - self.p.slot_lead:
                    if (self.lap, sl["id"]) in getattr(self, "_turn_blocked", set()):
                        continue                            # 방금 장애물 때문에 못 돈 칸: 지나간 뒤(1 m)에 뒤로 걸어와 다시 봄
                    if self._slot_begin(sl, s, pose, pts, now):
                        return (0.0, 0.0, 0.0)
                    continue
                break
        # 카메라가 못 잡은 차: 칸 앞쪽에 LiDAR 점이 많으면 차로 보고 목록에 넣음
        if not slot_mode and self.p.plates and self.seg.plates and self.seg.row is not None and not self.going_home:
            self._slot_lidar(pose, pts, s)
        # 번호판 확인할 차가 옆에 왔는지
        if not slot_mode and self.p.plates and self.seg.plates and not self.going_home:
            for c in self.cars:
                if c.done or c.seg != self.seg_i:
                    continue
                cs, _ = self.seg.local(c.x, c.y)
                if s - cs > 1.5:
                    # 회피하느라 이미 지나친 차: 뒤로 돌아가지 않음 (다음 바퀴에 다시 확인)
                    c.done = True
                    self._ev(event="PLATE_SKIPPED", x=round(c.x, 2), y=round(c.y, 2), why="회피 중 지나침")
                    continue
                if s >= cs - 0.05:
                    self._decide_car(c, pose, now)
                    if self.state != "WALK":
                        return (0.0, 0.0, 0.0)
        aim = getattr(self, "_aim", None)
        aim = aim if (self.p.marker_aim and aim and now - aim["t"] < 0.5 and aim["id"] == self.end_marker.get(self.seg_i) and aim["bx"] > 0.3) else None
        if aim is not None and abs(e) <= 0.6:
            # 끝 마커가 보이는 동안은 마커까지 거리로 꼭짓점을 판단 (위치 추정이 틀어져 있어도 마커 앞 같은 자리에 섬)
            if aim["bx"] <= self.end_ahead[self.seg_i] + 0.03:
                if self._slot_at_corner(s, pose, pts, now):
                    return (0.0, 0.0, 0.0)
                self._go("END_TURN" if self.seg_i == 3 else "CORNER", now, "출발점 도착" if self.seg_i == 3 else "꼭짓점 — 왼쪽 90° 회전 (마커 거리로 판단)")
                return (0.0, 0.0, 0.0)
        need_marker = self.p.end_by_marker and self.seg_i in self.end_marker
        seen = self.marker_last is not None and now - self.marker_last["t"] < self.p.marker_recent
        if s >= self.seg.length + (self.p.corner_overshoot if self.seg_i < 3 else 0.0) and need_marker and not seen:
            # odom 으로는 끝인데 마커를 아직 못 봄: odom 거리는 실제와 10~50% 다를 수 있음
            if s < self.seg.length + self.p.end_search:
                self.reason = f"꼭짓점 마커 {self.end_marker[self.seg_i]} 찾는 중 — 천천히"
                return self._follow(pose, 0.1)
            self._ev(event="MARKER_NOT_FOUND", marker=self.end_marker[self.seg_i], sound="warn")
            self.paused = True; self.lost = True
            self.reason = f"마커 {self.end_marker[self.seg_i]} 를 못 찾음 — 위치 확인 후 재개"
            return (0.0, 0.0, 0.0)
        if s >= self.seg.length + (self.p.corner_overshoot if self.seg_i < 3 else 0.0):
            if abs(e) > 0.15:
                # 경로선에서 벗어난 채 꼭짓점에 옴 (회피 끝 등) → 앞으로 더 가지 말고 옆걸음으로 선에 맞춘 뒤 회전
                self.reason = "꼭짓점 전에 경로선 맞추는 중"
                return self._follow(pose, 0.0, 0.0)
            if self._slot_at_corner(s, pose, pts, now):
                return (0.0, 0.0, 0.0)
            if self.p.mark_look and self.seg_i in self.side_marker and (self.lap, self.seg_i) not in self.mark_done and not self.going_home:
                self.mark_done.add((self.lap, self.seg_i)); self.ctx = {}
                self._go("MARK_LOOK", now, f"꼭짓점 — 오른쪽 기둥 마커 {self.side_marker[self.seg_i]} 확인")
                return (0.0, 0.0, 0.0)
            if self.seg_i == 3:
                self._go("END_TURN", now, "출발점 도착")
            else:
                self._go("CORNER", now, f"꼭짓점 — 왼쪽 90° 회전")
            return (0.0, 0.0, 0.0)
        speed = self.p.v_walk if fd > self.p.look_ahead else self.p.v_slow
        self.reason = f"구간 {self.seg.name} 순찰 중"
        if self.p.line_correct and self.seg.row is not None:
            self._line_correct(pose, pts, s, e)
        if self.p.pillar_fix and self.seg.row is not None:
            self._pillar_fix(pose, pts, s, e)
        vx, vy, wz = self._follow(pose, speed)
        if aim is not None and abs(e) <= 0.6 and aim["bx"] > self.end_ahead[self.seg_i] + 0.03:
            # 마커 조준: 옆걸음 없이, 마커가 화면 가운데 오게 돌면서 걸음. 꼭짓점 0.6 m 전부터는 천천히
            left = aim["bx"] - self.end_ahead[self.seg_i]
            vx = min(speed, max(self.p.v_min, 0.8 * left)) if left < 0.6 else max(speed, self.p.v_min)
            wz = float(np.clip(self.p.aim_gain * math.atan2(aim["by"], aim["bx"]), -self.p.aim_max_w, self.p.aim_max_w))
            self.reason = f"구간 {self.seg.name} — 마커 {aim['id']} 조준 중"
            return (float(vx), 0.0, wz)
        return (vx, vy, wz)

    def _st_slot_reverse(self, pose, pts, now):
        """지나친 칸 가운데까지 뒤로 걸음. 뒤에 뭐가 있거나 너무 오래 걸리면 그 자리에서 판단 (가까우면 보고, 멀면 건너뜀)"""
        c = self.ctx; s, e = self.seg.local(pose[0], pose[1])
        sl = next(z for z in self.seg.row.slots if z["id"] == c["sl"])
        rear = in_box(pts, -self.p.robot_half_len - self.p.slot_back_clear, -self.p.robot_half_len, -self.p.robot_half_w - 0.15, self.p.robot_half_w + 0.15)
        left = s - sl["s"]
        blocked = len(rear) > 0
        if left <= 0.1 or blocked or now - c["t0"] > self.p.slot_back_wait:
            if left <= 0.6:
                self._ev(event="SLOT_REVISIT", slot=sl["id"], back=round(c["s0"] - s, 2), blocked=bool(blocked))
                if self._slot_begin(sl, s, pose, pts, now):
                    return (0.0, 0.0, 0.0)
            else:
                self.slot_looked.add(sl["id"]); self._ev(event="SLOT_SKIPPED", slot=sl["id"], why="뒤가 막힘" if blocked else "시간 초과", left=round(left, 2))
            self.ctx = {}; self._go("WALK", now, "순찰 계속")
            return (0.0, 0.0, 0.0)
        self.reason = f"지나친 칸 {sl['id']} 로 뒤로 이동 (남은 {left:.1f} m)"
        vy = float(np.clip(-1.0 * e, -0.15, 0.15)) if abs(e) > 0.15 else 0.0
        wz = float(np.clip(self.p.k_head * wrap(self.seg.yaw - pose[2]), -0.3, 0.3))
        return (-self.p.slot_back_v, vy, wz)

    def _st_mark_reverse(self, pose, pts, now):
        """회피하느라 지나친 가운데 기둥 마커 앞까지 뒤로 걸음. 뒤가 막혔거나 오래 걸리면 그 자리에서 판단 (1 m 안이면 보고, 멀면 건너뜀)"""
        c = self.ctx; s, e = self.seg.local(pose[0], pose[1])
        rear = in_box(pts, -self.p.robot_half_len - self.p.slot_back_clear, -self.p.robot_half_len, -self.p.robot_half_w - 0.15, self.p.robot_half_w + 0.15)
        left = s - c["sm"]; blocked = len(rear) > 0
        if left <= 0.2 or blocked or now - c["t0"] > 20.0:
            mid = c["mid"]
            if left <= 1.6:                                  # 1.6 m 옆에서도 마커가 화면 안에 들어옴 (2.9 m 거리에서 약 29°)
                self._ev(event="MARKER_REVISIT", marker=mid, back=round(c["s0"] - s, 2), blocked=bool(blocked))
                self.ctx = {"mid": mid}
                self._go("MARK_LOOK", now, f"가운데 기둥 마커 {mid} 확인")
            else:
                self._ev(event="MARKER_SKIPPED", marker=mid, past=round(float(left), 2), why="뒤가 막힘" if blocked else "시간 초과")
                self.ctx = {}; self._go("WALK", now, "순찰 계속")
            return (0.0, 0.0, 0.0)
        self.reason = f"지나친 기둥 마커 {c['mid']} 로 뒤로 이동 (남은 {left:.1f} m)"
        vy = float(np.clip(-1.0 * e, -0.15, 0.15)) if abs(e) > 0.15 else 0.0
        wz = float(np.clip(self.p.k_head * wrap(self.seg.yaw - pose[2]), -0.3, 0.3))
        return (-self.p.slot_back_v, vy, wz)

    def _st_slot_retreat(self, pose, pts, now):
        """칸 앞에서 돌 공간이 없을 때: 온 길로 조금 물러난 뒤 그 자리에서 칸을 봄 (뒤가 막혔거나 오래 걸리면 그만 물러남)"""
        c = self.ctx; s, e = self.seg.local(pose[0], pose[1])
        sl = next(z for z in self.seg.row.slots if z["id"] == c["sl"])
        rear = in_box(pts, -self.p.robot_half_len - self.p.slot_back_clear, -self.p.robot_half_len, -self.p.robot_half_w - 0.15, self.p.robot_half_w + 0.15)
        back = c["s0"] - s
        if back >= self.p.slot_retreat or len(rear) > 0 or now - c["t0"] > 8.0:
            if back >= 0.3 and self._slot_begin(sl, s, pose, pts, now, early=True):
                self.ctx["retreated"] = True
                return (0.0, 0.0, 0.0)
            if back < 0.3:
                self._ev(event="SLOT_SKIPPED", slot=sl["id"], why="돌 공간 부족 · 뒤도 막힘", back=round(float(back), 2))
            self.ctx = {}; self._go("WALK", now, "순찰 계속")
            return (0.0, 0.0, 0.0)
        self.reason = f"칸 {sl['id']}: 돌 공간 부족 — 뒤로 물러나는 중 ({back:.1f}/{self.p.slot_retreat:.1f} m)"
        vy = float(np.clip(-1.0 * e, -0.15, 0.15)) if abs(e) > 0.15 else 0.0
        wz = float(np.clip(self.p.k_head * wrap(self.seg.yaw - pose[2]), -0.3, 0.3))
        return (-self.p.slot_back_v, vy, wz)

    def _slot_begin(self, sl, s, pose, pts, now, early=False):
        """칸 sl 을 돌아볼지 정함. 돌아보면 SLOT_TURN 으로 바꾸고 True, 차가 없어 건너뛰면 False"""
        self.slot_looked.add(sl["id"])
        cam_n = self.slot_cam.get((self.lap, sl["id"]), 0); lid_n = self._slot_points(pose, pts, sl)
        far = sl["s"] - self.seg_s0[(self.lap, self.seg_i)] >= self.p.slot_far_view
        hid = self.p.slot_behind_pillar and any(0 < sl["s"] - pl["s"] < self.seg.row.slot_w for pl in self.seg.row.pillars)
        if self.p.slot_skip_empty and far and not hid and cam_n == 0 and lid_n < self.p.slot_lidar_min:
            self.slot_res[(self.lap, sl["id"])] = {"st": "clear"}
            self._ev(event="SLOT_CLEAR", slot=sl["id"], cam=cam_n, lidar=lid_n); return False      # 차 없음 → 안 돌아봄
        fr = self.seg.row.front
        self.ctx = {"t0": now, "slot": sl["id"], "face_yaw": math.atan2(-fr[1], -fr[0]), "cam": cam_n, "lidar": lid_n, "far": bool(far), "hid": bool(hid),
                    "dy": float(sl["s"] - s), "early": bool(early)}      # dy: 돌아섰을 때 칸 가운데가 로봇 왼쪽으로 얼마나 있는지
        self._go("SLOT_TURN", now, f"칸 {sl['id']} 확인 — 차 쪽으로 돌아봄" + (" (앞이 막혀 미리)" if early else ""))
        return True

    def _slot_points(self, pose, pts, sl):
        """칸 앞쪽(주차선 -0.5 ~ +1.2 m, 칸 폭 안, 기둥 제외)에 있는 LiDAR 점 개수"""
        hi = getattr(self, "pts_high", None)          # 실물: 마커 받침대보다 높은 점만 (patrol_node 가 넣어 줌). 시뮬은 없음
        pts = hi if hi is not None else pts
        if len(pts) == 0:
            return 0
        row = self.seg.row
        W = np.asarray(pose[:2]) + pts @ rot(pose[2]).T
        ls = (W - self.seg.p0) @ self.seg.dir; depth = -((W - self.seg.p0) @ self.seg.left) - row.offset
        m = (np.abs(ls - sl["s"]) < row.slot_w / 2 - 0.4) & (depth > -0.5) & (depth < 1.2)
        if m.any():
            m &= np.array([not self.site.in_pillar(x, y, 0.25) for x, y in W])
        return int(m.sum())

    def _slot_lidar(self, pose, pts, s):
        row = self.seg.row
        for sl in row.slots:
            if sl["id"] in self.slot_checked or not (sl["s"] - 0.3 <= s <= sl["s"] + 0.3):
                continue
            self.slot_checked.add(sl["id"])
            if len(pts) == 0:
                continue
            W = np.asarray(pose[:2]) + pts @ rot(pose[2]).T          # 로봇 기준 → aisle 좌표
            ls = (W - self.seg.p0) @ self.seg.dir
            le = (W - self.seg.p0) @ self.seg.left
            depth = -le - row.offset                                   # 주차선에서 칸 안쪽으로
            m = (np.abs(ls - sl["s"]) < row.slot_w / 2 - 0.4) & (depth > -0.5) & (depth < 1.2)
            m &= np.array([not self.site.in_pillar(x, y, 0.25) for x, y in W]) if m.any() else m   # 기둥 점 빼기
            if m.sum() < 15:
                continue                                               # 빈 칸
            if any(abs(self.seg.local(c.x, c.y)[0] - sl["s"]) < self.p.car_match for c in self.cars if c.seg == self.seg_i):
                continue                                               # 카메라로 이미 잡은 차
            face_e = float(le[m].max())                                # 가장 통로 쪽 점 = 차 앞면
            fx, fy = self.seg.world(sl["s"], face_e)
            self.cars.append(Car(fx, fy, self.seg_i, row.front, self.now))
            self._ev(event="SLOT_CAR_LIDAR", slot=sl["id"], x=round(float(fx), 2), y=round(float(fy), 2))

    def _scaled(self, raw):
        """odom 이동량에 scale 을 곱해서 쌓은 위치 (방향은 그대로). 같은 raw 를 여러 번 넣어도 한 번만 쌓임"""
        raw = tuple(float(v) for v in raw)
        if self._lu is None:
            self._so = [raw[0], raw[1]]
        else:
            dx, dy = raw[0] - self._lu[0], raw[1] - self._lu[1]
            self._so[0] += self.scale * dx; self._so[1] += self.scale * dy
            d = self.scale * math.hypot(dx, dy)
            self._since += d; self._since_yaw += d
            dyw = math.atan2(math.sin(raw[2] - self._lu[2]), math.cos(raw[2] - self._lu[2])) if len(self._lu) > 2 else 0.0
            self._walk_total = getattr(self, "_walk_total", 0.0) + d; self._turn_total = getattr(self, "_turn_total", 0.0) + dyw
            tk = getattr(self, "turn_k", self.p.turn_scale)          # 돌 때 보정 비율: 설정값에서 시작해 마커로 배움
            if tk != 1.0:
                self._pending_yaw = getattr(self, "_pending_yaw", 0.0) + (tk - 1.0) * dyw
            if self.yaw_per_m and d > 0:
                self._pending_yaw = getattr(self, "_pending_yaw", 0.0) + self.yaw_per_m * d
        self._lu = raw
        return (self._so[0], self._so[1], raw[2])

    def _obs_scaled(self, x, y):
        """odom 좌표의 관측점 → scale 을 반영한 좌표 (로봇 기준 상대 위치는 그대로)"""
        if self._lu is None or self.scale == 1.0:
            return x, y
        return self._so[0] + (x - self._lu[0]), self._so[1] + (y - self._lu[1])

    def _est_xy(self, x, y):
        c, s = math.cos(self.corr[0]), math.sin(self.corr[0])
        return c * x - s * y + self.corr[1], s * x + c * y + self.corr[2]

    def _est(self, raw):
        x, y = self._est_xy(raw[0], raw[1])
        return x, y, wrap(raw[2] + self.corr[0])

    def _adjust(self, raw, dxy=(0.0, 0.0), dyaw=0.0):
        """지금 위치 추정을 dxy 만큼 옮기고 dyaw 만큼 돌림 (지금 자리를 중심으로 회전)"""
        ex, ey, _ = self._est(raw)
        self.corr[0] = wrap(self.corr[0] + dyaw)
        c, s = math.cos(self.corr[0]), math.sin(self.corr[0])
        self.corr[1] = ex + dxy[0] - (c * raw[0] - s * raw[1])
        self.corr[2] = ey + dxy[1] - (s * raw[0] + c * raw[1])

    def marker_fix(self, m, now=0.0):
        """
        마커 관측 하나로 위치 보정. m = {"id", "bx", "by": 로봇 기준 마커 위치(m),
                                       "yaw": 마커로 본 로봇 방향(aisle), "dist", "raw": [x, y, yaw] 그 순간 오도메트리}
        위치: 마커 실제 위치 - (지금 아는 방향으로 돌린 로봇→마커 벡터) 쪽으로 추정을 옮김
        반환: 적용했으면 True
        """
        mk = self.site.markers.get(int(m["id"]))
        if mk is None or m.get("dist", 99) > self.p.marker_max_dist:
            return False
        # 오탐 방지: 같은 번호가 1초 안에 연속 marker_confirm 번 보여야 씀
        seen = getattr(self, "_mk_seen", {}); self._mk_seen = seen
        prev = seen.get(int(m["id"]))
        cnt = prev[1] + 1 if prev is not None and now - prev[0] < 1.0 else 1
        seen[int(m["id"])] = (now, cnt)
        if cnt < self.p.marker_confirm:
            return False
        self._aim = {"t": now, "id": int(m["id"]), "bx": float(m["bx"]), "by": float(m["by"])}     # 조준용: 로봇 기준 마커 위치 그대로
        raw = self._scaled(m["raw"])
        ex, ey, eyaw = self._est(raw)
        c, s = math.cos(eyaw), math.sin(eyaw)
        tx = float(mk["x"]) - (c * m["bx"] - s * m["by"])
        ty = float(mk["y"]) - (s * m["bx"] + c * m["by"])
        err = np.array([tx - ex, ty - ey])
        an = getattr(self, "_anchor", None); wt = getattr(self, "_walk_total", 0.0); tt = getattr(self, "_turn_total", 0.0)
        if (self.p.bearing_yaw and an is not None and an["id"] != int(m["id"]) and wt - an["walk"] < self.p.bearing_walk
                and m.get("dist", 0) > self.p.bearing_near):
            # 위치는 방금 가까운 마커로 맞춤 → 이 먼 마커가 '어느 각도에 보여야 하는지'를 앎 → 차이가 곧 방향 오차 (돌면서 생긴 것)
            d = wrap(math.atan2(float(mk["y"]) - ey, float(mk["x"]) - ex) - math.atan2(m["by"], m["bx"]) - eyaw)
            if abs(d) < 0.3:
                self._adjust(raw, (0.0, 0.0), 0.5 * d)
                turned = tt - an["turn"]
                if abs(turned) > 1.0:
                    self.turn_k = float(np.clip(getattr(self, "turn_k", self.p.turn_scale) + 0.5 * d / turned, 0.9, 1.1))
                self.marker_n += 1; self.bearing_n = getattr(self, "bearing_n", 0) + 1
                self.marker_last = {"id": int(m["id"]), "t": now, "err": 0.0}
            return True                                   # 이 구간에서는 먼 마커로 위치를 바꾸지 않음 (가까운 마커 쪽이 정확)
        lat = abs(float(-err[0] * math.sin(self.seg.yaw) + err[1] * math.cos(self.seg.yaw)))     # 길 옆 방향으로 얼마나 옮기라는지
        if (np.hypot(*err) > min(self.p.marker_max_jump + self.p.jump_per_m * self._since, self.p.marker_jump_cap)
                or lat > self.p.marker_lat_cap):
            # 2026-12-11 실물: 지도와 다른 기둥에 붙은 마커를 7.5 m 오차로 받아들여 엉뚱한 곳에서 돎 → 상한을 두고, 버린 것은 알림
            if now - getattr(self, "_rej_t", -99.0) > 3.0:
                self._rej_t = now
                self._pending_ev = list(getattr(self, "_pending_ev", [])) + [{"event": "MARKER_REJECTED", "marker": int(m["id"]), "err": round(float(np.hypot(*err)), 2),
                                                                               "lat": round(lat, 2), "sound": "warn", "lap": self.lap, "seg": self.seg.name}]     # step() 밖에서 불리므로 따로 모았다가 내보냄
            return False
        arrival = self.marker_last is None or now - self.marker_last["t"] > 3.0
        if arrival and self.p.scale_learn and self._since > 4.0:
            # 오래 걷다 마커를 새로 봄: 진행 방향 오차 / 걸은 거리 = odom 거리 오차 비율 → scale 을 절반만큼 고침
            ea = float(err[0] * math.cos(eyaw) + err[1] * math.sin(eyaw))
            r = float(np.clip(1.0 + ea / self._since, 0.7, 1.4))
            self.scale = float(np.clip(self.scale * (1.0 + 0.5 * (r - 1.0)), self.p.scale_min, self.p.scale_max))
        self._since = 0.0
        dyaw = 0.0
        # (마커 하나의 방위각만으로는 로봇 방향을 알 수 없음: 옆으로 벗어난 채 마커를 보고 걸으면 방향이 틀어져 있어도 정면에 보임.
        #  2026-12-05 시뮬에서 그렇게 고쳤다가 다음 구간이 1.5 m 어긋남 → 방위각으로 방향값을 고치지 않음)
        if self.p.marker_plane_yaw and m.get("dist", 99) < self.p.marker_yaw_dist and m.get("yaw") is not None:
            d = wrap(m["yaw"] - eyaw)
            if abs(d) < 0.3:
                dyaw = self.p.marker_yaw_gain * d
                if self.p.yaw_learn and now - self._yaw_last_t > 3.0 and self._since_yaw > 4.0:
                    # 한동안 방향 기준 없이 걷다가 마커로 방향을 다시 봄: 쌓인 방향 오차 / 걸은 거리 = 1m 당 휨
                    self.yaw_per_m = float(np.clip(self.yaw_per_m + 0.5 * d / self._since_yaw,
                                                   -self.p.yaw_per_m_max, self.p.yaw_per_m_max))
                self._yaw_last_t = now; self._since_yaw = 0.0
        self._adjust(raw, self.p.marker_gain * err, dyaw)
        if m.get("dist", 99) < self.p.bearing_near:
            self._anchor = {"id": int(m["id"]), "walk": wt, "turn": tt}
        self.marker_n += 1
        if self.marker_last is None or now - self.marker_last["t"] > 3.0:
            # 한동안 마커를 못 보다가 새로 본 순간의 오차 = 그동안 쌓인 위치 오차 (줄자 없이 정확도 확인용)
            self.marker_arrival = {"id": int(m["id"]), "t": now, "err": round(float(np.hypot(*err)), 3),
                                   "lap": self.lap, "seg": self.seg.name}
            self.marker_hist = (getattr(self, "marker_hist", []) + [self.marker_arrival])[-50:]
        self.marker_last = {"id": int(m["id"]), "t": now, "err": round(float(np.hypot(*err)), 3)}
        return True

    def _line_correct(self, pose, pts, s, e):
        row = self.seg.row
        if not (row.start - 2.0 < s < row.end - 0.5):          # 줄이 로봇 앞 3m 창에 들어오는 동안
            return
        f = fit_row_line(pts, row.offset - e)
        if f is None:
            return
        ang, dist = f
        yaw_true = self.seg.yaw - ang                     # 줄이 로봇 기준으로 ang 만큼 돌아 보임
        dyaw = wrap(pose[2] - yaw_true)
        de = (dist - row.offset) - e                      # 줄까지 거리로 본 옆 위치 - 지금 생각하는 옆 위치
        if abs(dyaw) > 0.2 or abs(de) > 1.2:
            return                                         # 너무 크면 잘못 맞춘 것으로 보고 무시
        k = self.p.line_gain
        self._adjust(self._raw, self.seg.left * (k * de) if self.p.line_lateral else (0.0, 0.0), -k * dyaw)
        self.corr_n = getattr(self, "corr_n", 0) + 1

    def _pillar_fix(self, pose, pts, s, e):
        """긴 변 중간 기둥 옆을 지날 때: 기둥이 있을 자리의 LiDAR 점 중 통로에 가장 가까운 면까지 거리 → 옆 위치,
        그 면이 앞뒤로 어디에 있는지 → 앞뒤 위치. 기둥인지 알아보는 것이 아니라 '지도상 기둥 자리의 점'만 씀"""
        row = self.seg.row
        if len(pts) < 5:
            return
        a = wrap(pose[2] - self.seg.yaw); c, sn = math.cos(a), math.sin(a)
        al = c * pts[:, 0] - sn * pts[:, 1]                   # 구간 방향으로 앞(+)
        rt = -(sn * pts[:, 0] + c * pts[:, 1])               # 구간의 오른쪽(주차 줄 쪽)으로 (+)
        for pl in row.pillars:
            if not (1.0 < pl["s"] < self.seg.length - 1.0):
                continue                                       # 꼭짓점 기둥은 마커로 맞춤
            da = pl["s"] - s
            if abs(da) > 0.6:
                continue                                       # 기둥이 거의 옆에 왔을 때만 (비스듬히 보면 방향 오차가 섞임)
            want = row.offset + e                              # 기둥 면이 있어야 할 옆 거리
            m = (np.abs(al - da) < self.p.pillar_win) & (rt > want - 1.0) & (rt < want + 0.5)
            if int(m.sum()) < 4:
                continue
            d = float(np.percentile(rt[m], 10))                # 통로 쪽 면 (튀는 점 하나에 끌려가지 않게)
            de = (d - row.offset) - e
            if abs(de) > 1.0:
                continue
            key = (self.lap, self.seg_i, round(pl["s"], 1)); st = self.ctx_pillar = getattr(self, "ctx_pillar", {})
            first = key not in st
            if first:
                st[key] = True
                ref = getattr(self, "_pillar_ref", None)
                L = s - (ref[1] if ref is not None and ref[0] == (self.lap, self.seg_i) else 0.0)
                if L > 3.0:
                    # 지난 기준점부터 L 을 걷는 동안 옆으로 de 만큼 틀어짐 → 방향도 그만큼 틀어져 있음
                    self._adjust(self._raw, (0.0, 0.0), float(np.clip(de / L, -0.15, 0.15)))
                    if self.p.yaw_learn:
                        self.yaw_per_m = float(np.clip(self.yaw_per_m + 0.5 * de / (L * L), -self.p.yaw_per_m_max, self.p.yaw_per_m_max))
                self._pillar_ref = ((self.lap, self.seg_i), pl["s"])
            k = self.p.pillar_gain
            mv = self.seg.left * (k * de)
            f = m & (rt < d + 0.2)                             # 그 면에 속한 점들의 앞뒤 범위
            lo, hi = float(al[f].min()), float(al[f].max())
            if 0.3 <= hi - lo <= pl["size"] + 0.35:            # 기둥 하나만 따로 보일 때만 (옆 칸 차가 같은 줄에 붙어 있으면 앞뒤는 안 씀)
                ds = da - 0.5 * (lo + hi)                      # 실제 기둥 가운데가 생각보다 앞(+)·뒤(-)에 보임 → 내가 그만큼 뒤·앞에 있음
                if abs(ds) < self.p.pillar_win:
                    mv = mv - self.seg.dir * (k * ds)
            self._adjust(self._raw, mv, 0.0)
            self.pillar_n = getattr(self, "pillar_n", 0) + 1

    def _st_corner(self, pose, pts, now):
        nxt = self.site.segments[self.seg_i + 1]
        cmd, ok = self._turn_to(pose, nxt.yaw)
        if ok:
            self.seg_i += 1; self._go("WALK", now, f"구간 {self.seg.name} 순찰 중")
        return cmd

    def _st_mark_look(self, pose, pts, now):
        """긴 변 끝: 오른쪽으로 돌아 기둥 마커를 정면으로 보고, 마커 보정이 충분히 들어오면 다음 구간 쪽으로 돎"""
        c = self.ctx
        if "t_look" not in c:
            cmd, ok = self._turn_to(pose, c.get("yaw", wrap(self.seg.yaw - math.pi / 2)))
            if not ok:
                return cmd
            c["t_look"] = now; c["n0"] = self.marker_n; c["t_al"] = now; c["xy_al"] = (pose[0], pose[1])
        if c.get("back") and self.p.mark_across and not c.get("across_done"):
            # 2026-12-11: 맞은편 기둥 마커를 돌아봄 → 방금 가까운 마커로 위치를 맞췄으니, 맞은편 마커가 보이는 각도로 방향 오차를 잼
            if "t_ac" not in c:
                s_, _ = self.seg.local(pose[0], pose[1]); opp = None
                for m in self.site.markers.values():
                    d = np.array([float(m["x"]), float(m["y"])]) - self.seg.p0
                    if abs(float(d @ self.seg.dir) - s_) < 1.0 and self.p.bearing_near < float(d @ self.seg.left) < self.p.marker_max_dist:
                        opp = int(m["id"])
                if opp is None:
                    c["across_done"] = True; return (0.0, 0.0, 0.0)
                cmd, ok = self._turn_to(pose, wrap(self.seg.yaw + math.pi / 2))
                self.reason = f"맞은편 마커 {opp} 로 방향 확인"
                if not ok:
                    return cmd
                c["t_ac"] = now; c["b0"] = getattr(self, "bearing_n", 0); c["opp"] = opp
            nb = getattr(self, "bearing_n", 0) - c["b0"]
            if nb >= 5 or now - c["t_ac"] > self.p.mark_across_wait:
                self._ev(event="HEADING_CHECK", marker=c["opp"], n=nb)
                c["across_done"] = True
            return (0.0, 0.0, 0.0)
        if c.get("back"):                                    # 가운데 기둥: 확인 끝 → 다시 길 방향으로
            cmd, ok = self._turn_to(pose, self.seg.yaw)
            if ok:
                self._go("WALK", now, f"구간 {self.seg.name} 순찰 중")
            return cmd
        # 2026-12-11 사용자: 마커가 정면에 올 때까지 옆걸음으로 맞춘 뒤 확인 (기둥 바로 앞에 서게 됨)
        tgt = c.get("mid", self.side_marker.get(self.seg_i)); a = getattr(self, "_aim", None)
        if self.p.mark_center and not c.get("aligned"):
            moved = math.hypot(pose[0] - c["xy_al"][0], pose[1] - c["xy_al"][1])
            if a is not None and a["id"] == tgt and now - a["t"] < 0.7 and now - c["t_al"] < self.p.mark_center_wait and moved < self.p.mark_center_max:
                if abs(a["by"]) > self.p.mark_center_tol:
                    self.reason = f"마커 {tgt} 정면으로 옆걸음 ({a['by']:+.2f} m)"
                    vy = float(np.clip(1.0 * a["by"], -self.p.v_side, self.p.v_side))
                    if abs(vy) < 0.12: vy = math.copysign(0.12, vy)
                    wz = float(np.clip(self.p.k_head * wrap(c.get("yaw", wrap(self.seg.yaw - math.pi / 2)) - pose[2]), -0.3, 0.3))
                    return (0.0, vy, wz)
                c["aligned"] = True; c["t_look"] = now; c["n0"] = self.marker_n       # 맞췄으면 그때부터 새로 셈
            elif now - c["t_al"] > 2.0 or moved >= self.p.mark_center_max:
                c["aligned"] = True                                                  # 2초 동안 안 보이거나 너무 많이 옮김: 그대로 진행
            else:
                return (0.0, 0.0, 0.0)
        # 2026-12-11 사용자: 마커까지 거리도 맞춤 → 걷는 줄(주차선에서 2 m)로 돌아옴. 맞은편 마커는 안 봄
        if self.p.mark_dist and c.get("aligned", not self.p.mark_center) and not c.get("dist_done"):
            mk = next((m for m in self.site.markers.values() if int(m["id"]) == tgt), None)
            if "t_d" not in c:
                c["t_d"] = now; c["xy_d"] = (pose[0], pose[1])
            moved = math.hypot(pose[0] - c["xy_d"][0], pose[1] - c["xy_d"][1])
            if mk is not None and a is not None and a["id"] == tgt and now - a["t"] < 0.7 and now - c["t_d"] < self.p.mark_dist_wait and moved < self.p.mark_dist_max:
                want = abs(float((np.array([float(mk["x"]), float(mk["y"])]) - self.seg.p0) @ self.seg.left))      # 걷는 줄 ~ 마커 거리 (지도)
                d = a["bx"] - want                                                                                 # + 면 마커에서 너무 멂, - 면 너무 가까움(차 쪽)
                if abs(d) > self.p.mark_dist_tol and want > 1.0:
                    self.reason = f"마커 {tgt} 거리 맞추기 ({a['bx']:.2f} → {want:.2f} m)"
                    wz = float(np.clip(self.p.k_head * wrap(c.get("yaw", wrap(self.seg.yaw - math.pi / 2)) - pose[2]), -0.3, 0.3))
                    return (math.copysign(self.p.mark_dist_v, d), 0.0, wz)
                c["dist_done"] = True; c["t_look"] = now; c["n0"] = self.marker_n
            elif now - c["t_d"] > 2.0 or moved >= self.p.mark_dist_max:
                c["dist_done"] = True
            else:
                return (0.0, 0.0, 0.0)
        got = self.marker_n - c["n0"]
        if got >= self.p.mark_look_n or now - c["t_look"] > self.p.mark_look_wait:
            mid = c.get("mid", self.side_marker.get(self.seg_i))
            if got == 0 and "with_slot" in c:
                pass                                         # 칸에서 비스듬히 봐서 안 보임: 경고 없이, 기둥 앞에서 다시 봄
            elif got == 0:
                self._ev(event="MARKER_NOT_FOUND", marker=mid, sound="warn")
            else:
                if "with_slot" in c:
                    self.mark_done.add((self.lap, self.seg_i, mid))
                self._ev(event="MARKER_CHECK", marker=mid, n=got, x=round(pose[0], 2), y=round(pose[1], 2))
            if "mid" in c:
                c["back"] = True; return (0.0, 0.0, 0.0)
            if self.seg_i == 3:
                self._go("END_TURN", now, "출발점 도착")
            else:
                self._go("CORNER", now, "꼭짓점 — 마커 확인 끝, 다음 구간 쪽으로 회전")
        return (0.0, 0.0, 0.0)

    def _st_end_turn(self, pose, pts, now):
        cmd, ok = self._turn_to(pose, self.site.segments[0].yaw)
        if ok:
            for c in self.cars:
                if c.result:
                    self.known[(round(c.x, 1), round(c.y, 1))] = c.result
            n_cars = len(self.cars); n_read = sum(1 for c in self.cars if c.result)
            if self.p.slot_check and self.p.plates:
                rs = [v for k, v in self.slot_res.items() if k[0] == self.lap]
                n_cars = sum(1 for v in rs if v["st"] in ("read", "unread")); n_read = sum(1 for v in rs if v["st"] == "read")
            more = self.p.auto_next_lap and not self.going_home and not (self.p.max_laps > 0 and self.lap >= self.p.max_laps)
            self._ev(event="LAP_DONE", cars=n_cars, read=n_read, seg="④", sound="lap" if more else "done")
            self.seg_i = 0
            if more and self.p.lap_rest > 0:
                self._go("LAP_REST", now, f"{self.lap}바퀴 끝 — {self.p.lap_rest:.0f}초 뒤 다음 바퀴")
            elif more:
                self._next_lap(now)
            else:
                self._go("DONE", now, f"{self.lap}바퀴 끝 — 시작 버튼 대기")
        return cmd

    def _next_lap(self, now):
        self.lap += 1; self.cars = []; self.slot_checked = set(); self.slot_looked = set(); self._go("LAP_HOLD" if self.p.start_hold > 0 else "WALK", now, f"{self.lap}바퀴 시작")
        self.events.append({"event": "LAP_START", "lap": self.lap})

    def _st_lap_hold(self, pose, pts, now):
        """시작 음성을 말하는 동안 제자리 → 다 말한 뒤 출발"""
        if now - self.t_state >= self.p.start_hold:
            self._go("WALK", now, f"{self.lap}바퀴 시작")
        else:
            self.reason = f"{self.lap}바퀴 시작 안내 중 — {max(0.0, self.p.start_hold - (now - self.t_state)):.0f}초 뒤 출발"
        return (0.0, 0.0, 0.0)

    def _st_lap_rest(self, pose, pts, now):
        if self.going_home:
            self._go("DONE", now, f"{self.lap}바퀴 끝 — 시작 버튼 대기")
        elif now - self.t_state >= self.p.lap_rest:
            self._next_lap(now)
        else:
            self.reason = f"{self.lap}바퀴 끝 — {max(0.0, self.p.lap_rest - (now - self.t_state)):.0f}초 뒤 다음 바퀴"
        return (0.0, 0.0, 0.0)

    def _obst_note(self, pose, s, now, fd=0.8):
        """장애물 때문에 피하거나 막혀 기다린 자리를 적어 두고, 앞 바퀴에도 같은 자리였으면 OBSTACLE_STILL 을 냄"""
        mem = self.__dict__.setdefault("obst_mem", [])               # [(바퀴, 구간, s)]
        if any(m[0] == self.lap and m[1] == self.seg_i and abs(m[2] - s) < 1.0 for m in mem):
            return                                                   # 이번 바퀴에 이미 적은 자리 (회피를 다시 계획한 경우)
        prev = self.p.obst_same_dist > 0 and any(m[0] == self.lap - 1 and m[1] == self.seg_i and abs(m[2] - s) < self.p.obst_same_dist for m in mem)
        _, e = self.seg.local(pose[0], pose[1])
        ox, oy = self.seg.world(float(s) + min(max(float(fd), 0.3), 1.0) + 0.25, float(e))      # 장애물 자리 (로봇 앞)
        # 멈추기 전 8초 동안 그 근처에서 카메라(YOLO)가 잡은 이름. 판단은 LiDAR, 이름은 카메라
        cls = [h[1] for h in getattr(self, "_obj_hist", []) if now - h[0] <= 8.0 and math.hypot(h[2] - float(ox), h[3] - float(oy)) < 2.5]
        things = [c for c in cls if c and c != "person"]
        if self.p.obst_skip_person and "person" in cls and not things:
            self._ev(event="OBSTACLE_PERSON", x=round(float(ox), 2), y=round(float(oy), 2), sound="quiet")      # 사람만 보임 → 장애물로 안 적음
            return
        cam = max(set(things), key=things.count) if things else ""
        mem.append((self.lap, self.seg_i, float(s)))
        if prev:
            self._ev(event="OBSTACLE_STILL", x=round(float(ox), 2), y=round(float(oy), 2), s=round(float(s), 1), cam=cam, cam_n=len(things), sound="obst")
        else:
            self._ev(event="OBSTACLE_FOUND", x=round(float(ox), 2), y=round(float(oy), 2), s=round(float(s), 1), cam=cam, cam_n=len(things), sound="obst1")      # 2026-12-18 사용자: 1회차에도 말함 — "장애물을 확인했습니다"

    # ----- 장애물 -----
    def _st_stop_wait(self, pose, pts, now):
        fd = self._fd(pts)
        if self._fd(pts, extra=0.1) >= self.p.stop_dist + 0.15:
            # 1초 동안 계속 비어 있어야 출발 (경계에 걸친 물체 때문에 섰다 갔다 반복 방지)
            cs = self.ctx.setdefault("clear_since", now)
            if now - cs >= 1.0:
                self.ctx.pop("clear_since", None)
                self._go("WALK", now, "장애물 사라짐 — 순찰 계속")
            return (0.0, 0.0, 0.0)
        self.ctx.pop("clear_since", None)
        self.front_hist.append((now, fd)); self.front_hist = [h for h in self.front_hist if now - h[0] < 2.0]
        H = self.front_hist
        if len(H) >= 8:
            # 다가오는 물체: 처음 3개·마지막 3개의 중앙값으로 비교 (경계 점이 깜빡여서 생기는 가짜 '접근' 무시)
            dt = H[-1][0] - H[0][0]
            d0 = float(np.median([h[1] for h in H[:3]])); d1 = float(np.median([h[1] for h in H[-3:]]))
            if dt > 1.0 and d0 - d1 > 0.4 and (d0 - d1) / dt > self.p.approach_speed_trigger:
                if self.ctx.get("approach_ev", -99) < now - 5:
                    self._ev(event="APPROACHING_VEHICLE", sound="beep"); self.ctx["approach_ev"] = now
                self.t_state = now; self.reason = "다가오는 물체 — 제자리 대기"
                return (0.0, 0.0, 0.0)
        if now - self.t_state < self.p.wait_before_avoid:
            self.reason = "앞 장애물 — 잠시 대기"; return (0.0, 0.0, 0.0)
        s0, _ = self.seg.local(pose[0], pose[1])
        if s0 > self.seg.length - self.p.end_no_avoid:
            if self.ctx.get("blocked_ev", -99) < now - 30:
                self._ev(event="PATH_BLOCKED", x=round(pose[0], 2), y=round(pose[1], 2), why="꼭짓점 근처 장애물 (마커 박스·벽?)")
                self.ctx["blocked_ev"] = now
            self.t_state = now - self.p.wait_before_avoid + self.p.blocked_retry
            self.reason = "꼭짓점 근처 장애물 — 피하지 않고 대기"
            return (0.0, 0.0, 0.0)
        # 회피 계획: 왼쪽 먼저. 왼쪽이 안 되고 avoid_right 가 켜져 있으면 오른쪽 (오른쪽도 같은 여유 기준)
        s, e = self.seg.local(pose[0], pose[1])
        sides = [1] + ([-1] if self.p.avoid_right else [])
        plans = []
        for side in sides:
            P = pts * np.array([1.0, side])                  # 오른쪽 계획은 좌우를 뒤집어 같은 계산
            y_edge = blocking_cluster_left(P, self.p.robot_half_w + max(0.1, self.p.safety_margin) - 0.1,
                                           fd + self.p.robot_half_len + 2.0)
            shift = max(0.0, y_edge) + self.p.robot_half_w + self.p.avoid_margin
            # 비켜서 지나갈 길 전체(차 한 대 길이 + 여유)를 미리 봄: 중간에 튀어나온 차·물체가 있으면 그쪽은 안 감
            busy = in_box(P, -0.4, fd + self.p.robot_half_len + 5.0, y_edge + 0.1,
                          shift + self.p.robot_half_w + max(0.1, self.p.safety_margin) + 0.05)   # 걸을 때 보는 폭과 같게
            tgt_e = e + side * shift
            ok_site = (self.site.free_point(*self.seg.world(s, tgt_e), 0.35)
                       and self.site.free_point(*self.seg.world(s + 2.5, tgt_e), 0.35))
            if len(busy) == 0 and ok_site:
                plans.append((shift, side, tgt_e))
        if plans:
            # 왼쪽만이면 왼쪽. 오른쪽도 허용이면 덜 비켜도 되는 쪽 (통로 한가운데 차를 멀리 돌아가지 않게)
            shift, side, tgt_e = min(plans) if self.p.avoid_right else plans[0]
            self.ctx = {"shift": tgt_e, "side": side, "s0": s, "e0": e}
            self._go("AVOID_SHIFT", now, f"{'왼쪽' if side > 0 else '오른쪽'}으로 회피")
            self._ev(event="AVOID_LEFT" if side > 0 else "AVOID_RIGHT", shift=round(shift, 2))
            self._obst_note(pose, s, now, fd)
            return (0.0, 0.0, 0.0)
        if self.ctx.get("blocked_ev", -99) < now - 30:
            self._ev(event="PATH_BLOCKED", x=round(pose[0], 2), y=round(pose[1], 2)); self.ctx["blocked_ev"] = now
            self._obst_note(pose, s, now, fd)
        self.t_state = now - self.p.wait_before_avoid + self.p.blocked_retry
        self.reason = "경로 막힘 (피할 공간 부족) — 대기"
        return (0.0, 0.0, 0.0)

    def _st_avoid_shift(self, pose, pts, now):
        s, e = self.seg.local(pose[0], pose[1]); sd = self.ctx.get("side", 1)
        # 끝: 계획한 옆 위치에 왔거나, LiDAR 로 봐서 앞길(오른쪽 여유 포함)이 이미 비었을 때
        #  (로봇이 odom 보다 더 걸어서 계획 위치까지 가면 반대쪽 차에 너무 붙음 → LiDAR 기준으로 먼저 멈춤)
        P = pts * np.array([1.0, sd])
        clear = not len(in_box(P, 0.0, 3.0, -(self.p.robot_half_w + self.p.avoid_margin - 0.1), self.p.robot_half_w + 0.1))
        if sd * (e - self.ctx["shift"]) >= -0.04 or (clear and abs(e - self.ctx.get("e0", e)) > 0.3):
            if sd * (e - self.ctx["shift"]) < -0.04:
                self.ctx["shift"] = e                             # 실제로 멈춘 자리를 새 옆 위치로
            self.ctx["s_pass"] = s; self._go("AVOID_PASS", now, "옆으로 지나가는 중"); return (0.0, 0.0, 0.0)
        # 옆걸음 하는 쪽에 뭐가 생기면 정지 (갇히면 감시가 다시 판단)
        if len(in_box(pts * np.array([1.0, sd]), -0.3, 0.5, self.p.robot_half_w, self.p.robot_half_w + 0.3)):
            return (0.0, 0.0, 0.0)
        return self._follow(pose, 0.0, self.ctx["shift"], min_side=True)

    def _st_avoid_pass(self, pose, pts, now):
        s, e = self.seg.local(pose[0], pose[1]); sd = self.ctx.get("side", 1)
        fd = self._fd(pts)
        # 원래 경로선 쪽에 장애물이 남아 있는지: 옆·뒤 띠 (오른쪽 회피면 좌우 뒤집어서)
        P = pts * np.array([1.0, sd])
        band = in_box(P, -1.0, 0.8, -max(sd * e, 0.0) - self.p.robot_half_w - 0.5, -self.p.robot_half_w - 0.05)
        if fd < self.p.stop_dist:
            if len(band) == 0:
                # 피하던 차는 이미 지나쳤는데 앞이 막힘 → 기다리지 말고 경로선으로 옆걸음 복귀
                self._go("AVOID_RETURN", now, "앞이 막혀 경로선으로 복귀")
            return (0.0, 0.0, 0.0)
        moved = s - self.ctx["s_pass"]
        if moved > 1.0 and len(band) == 0:
            self._go("AVOID_RETURN", now, "원래 경로로 복귀"); return (0.0, 0.0, 0.0)
        if s >= self.seg.length - 0.2:
            self._go("AVOID_RETURN", now, "원래 경로로 복귀")
        return self._follow(pose, self.p.v_slow, self.ctx["shift"])

    def _st_avoid_return(self, pose, pts, now):
        s, e = self.seg.local(pose[0], pose[1]); sd = self.ctx.get("side", 1)
        if sd * e < 0.05:                                         # 줄에 닿았거나 넘어섬 (넘어선 만큼은 걸으면서 바로잡음 — 되돌아가려다 왔다 갔다 하지 않게)
            self._go("WALK", now, "순찰 계속"); return (0.0, 0.0, 0.0)
        if s >= self.seg.length - 0.3 or self._fd(pts) < self.p.stop_dist:
            return self._follow(pose, 0.0, 0.0, min_side=True)   # 구간 끝·앞 장애물: 옆으로만 경로선 복귀
        if len(in_box(pts * np.array([1.0, sd]), -0.3, 0.6, -self.p.robot_half_w - 0.3, -self.p.robot_half_w)):
            return self._follow(pose, self.p.v_slow, e)       # 경로선 쪽에 아직 뭔가 있으면 더 감
        return self._follow(pose, self.p.v_slow, 0.0)

    # ----- 번호판 정면 맞추기 -----
    def _decide_car(self, c, pose, now):
        txt, n = c.vote("pass")
        if n >= self.p.pass_votes:
            c.done, c.result = True, txt
            self._ev(event="PLATE_READ", plate=txt, x=round(c.x, 2), y=round(c.y, 2), how="pass")
            return
        if self.p.skip_known:
            for (kx, ky), plate in self.known.items():
                if math.hypot(kx - c.x, ky - c.y) < self.p.car_match and (txt is None or txt == plate):
                    c.done, c.result = True, plate
                    return
        self.target = c
        s, _ = self.seg.local(pose[0], pose[1])
        self.ctx = {"t0": now, "lane": self.seg.world(s, 0.0).tolist(), "face_yaw": math.atan2(-c.front[1], -c.front[0])}
        self._go("CAR_TURN", now, "못 읽음 → 오른쪽 90° 회전")

    def _face_point(self, c, extra=0.0):
        """차 앞면에서 front 방향으로 plate_approach 떨어진 서는 점. c.x,c.y 는 차 앞면(LiDAR) 기준"""
        return np.array([c.x, c.y]) + c.front * (self.p.plate_approach + self.p.robot_half_len + extra)

    def _car_timeout(self, now):
        if now - self.ctx["t0"] > self.p.car_timeout:
            self.target.done = True                 # 같은 차에 다시 매달리지 않게
            self._ev(event="PLATE_TIMEOUT", x=round(self.target.x, 2), y=round(self.target.y, 2))
            self._go("CAR_BACK", now, "시간 초과 — 복귀"); return True
        return False

    def _st_car_turn(self, pose, pts, now):
        if self._car_timeout(now):
            return (0.0, 0.0, 0.0)
        cmd, ok = self._turn_to(pose, self.ctx["face_yaw"])
        if ok:
            self._go("CAR_APPROACH", now, "번호판 앞으로 접근")
        return cmd

    def _st_car_approach(self, pose, pts, now):
        c = self.target
        if self._car_timeout(now):
            return (0.0, 0.0, 0.0)
        goal = self._face_point(c)
        dist_face = float(np.hypot(c.x - pose[0], c.y - pose[1])) - self.p.robot_half_len
        fd = self._fd(pts)
        # 차 앞면보다 0.3m 이상 앞에 뭔가 있으면 = 차 앞 물체
        if fd < dist_face - 0.3 and fd < self.p.stop_dist + 0.05:
            self.ctx["obj_d"] = fd
            ob = in_box(pts, 0, fd + self.p.robot_half_len + 0.4, -1.5, 1.5)
            self.ctx["obj_w"] = float(ob[:, 1].max() - ob[:, 1].min()) if len(ob) else 0.6
            self._go("CAR_BLOCK_STOP", now, "차 앞 물체 — 정지"); return (0.0, 0.0, 0.0)
        cmd, ok = self._goto(pose, goal, self.ctx["face_yaw"], self.p.v_slow)
        # 4초 동안 목표에 가까워지지 않으면(안전막에 막힘 등) 그 차는 포기
        dg = float(np.hypot(goal[0] - pose[0], goal[1] - pose[1]))
        if dg < self.ctx.get("best", 1e9) - 0.05:
            self.ctx["best"], self.ctx["t_best"] = dg, now
        elif now - self.ctx.get("t_best", now) > 4.0:
            c.done = True
            self._ev(event="PLATE_NO_ACCESS", x=round(c.x, 2), y=round(c.y, 2), why="번호판 앞으로 갈 수 없음")
            self._go("CAR_BACK", now, "접근 불가 — 복귀"); return (0.0, 0.0, 0.0)
        if ok:
            # 멀리서 서도 차 앞면과 로봇 사이에 물체가 있으면 가림으로 처리
            between = in_box(pts, self.p.robot_half_len, dist_face + self.p.robot_half_len - 0.3, -0.5, 0.5)
            if len(between) >= 5:
                self.ctx["obj_d"] = float(between[:, 0].min() - self.p.robot_half_len)
                self.ctx["obj_w"] = float(np.ptp(between[:, 1])) or 0.6
                self._go("CAR_BLOCK_STOP", now, "차 앞 물체 — 정지"); return (0.0, 0.0, 0.0)
            self.ctx["t_read"] = now; self._go("CAR_READ", now, "번호판 읽는 중")
        return cmd

    def _st_car_read(self, pose, pts, now):
        c = self.target
        txt, n = c.vote("face")
        if n >= self.p.plate_votes or (txt and now - self.ctx["t_read"] > self.p.read_time):
            c.done, c.result = True, txt
            self._ev(event="PLATE_READ", plate=txt, votes=n, x=round(c.x, 2), y=round(c.y, 2), how="face")
            self._go("CAR_BACK", now, f"판독 {txt} — 복귀"); return (0.0, 0.0, 0.0)
        if now - self.ctx["t_read"] > self.p.read_time:
            if self.ctx.get("side"):
                c.done = True
                self._ev(event="PLATE_BLOCKED", x=round(c.x, 2), y=round(c.y, 2), obj=c.obj or {"width": round(self.ctx.get("obj_w", 0), 2)}, sound="beep2")
                self._go("CAR_BACK", now, "번호판 가림 — 알림 후 복귀")
            else:
                c.done = True
                self._ev(event="PLATE_UNREADABLE", x=round(c.x, 2), y=round(c.y, 2))
                self._go("CAR_BACK", now, "판독 실패 — 복귀")
        return (0.0, 0.0, 0.0)

    def _st_car_block_stop(self, pose, pts, now):
        if now - self.t_state < 1.0:
            return (0.0, 0.0, 0.0)
        c = self.target
        # 로봇 왼쪽(정면 바라본 상태 기준)으로 비켜섬: 차 줄 방향 = 진행 방향
        shift = self.p.side_shift + self.ctx.get("obj_w", 0.6) / 2
        left = rot(pose[2]) @ np.array([0.0, 1.0])
        tgt = np.asarray(pose[:2]) + left * shift
        if not self.site.free_point(tgt[0], tgt[1], 0.3):
            left = -left; tgt = np.asarray(pose[:2]) + left * shift      # 왼쪽이 안 되면 오른쪽
        yaw = math.atan2(c.y - tgt[1], c.x - tgt[0])
        self.ctx.update(side_tgt=tgt.tolist(), side_yaw=yaw, side=True)
        self._go("CAR_SIDE", now, "옆으로 비켜서 비스듬히 다시 시도")
        return (0.0, 0.0, 0.0)

    def _st_car_side(self, pose, pts, now):
        if self._car_timeout(now):
            return (0.0, 0.0, 0.0)
        cmd, ok = self._goto(pose, self.ctx["side_tgt"], self.ctx["face_yaw"], self.p.v_side)
        if ok:
            self._go("CAR_SIDE_TURN", now, "번호판 쪽으로 회전")
        return cmd

    def _st_car_side_turn(self, pose, pts, now):
        cmd, ok = self._turn_to(pose, self.ctx["side_yaw"])
        if ok:
            self.ctx["t_read"] = now; self._go("CAR_READ", now, "비스듬히 읽는 중")
        return cmd

    def _st_car_back(self, pose, pts, now):
        cmd, ok = self._goto(pose, self.ctx["lane"], self.ctx["face_yaw"], self.p.v_slow)
        # 뒤에 뭐가 있어 못 물러나면(3초 제자리) 그 자리에서 진행 방향으로 돌고 걷기로 경로 복귀
        mv = self.ctx.get("cb_mv")
        if mv is None or math.hypot(pose[0] - mv[0], pose[1] - mv[1]) > 0.05:
            self.ctx["cb_mv"] = (pose[0], pose[1], now)
        elif now - mv[2] > 3.0:
            ok = True
        if ok:
            self.ctx.pop("cb_mv", None)
            self._go("CAR_TURN_BACK", now, "경로로 복귀 — 회전")
        return cmd

    # ----- 칸마다 돌아보기 -----
    def _st_slot_turn(self, pose, pts, now):
        cmd, ok = self._turn_to(pose, self.ctx["face_yaw"])
        if ok:
            self.ctx.update(t_look=now, votes={}, seen=False)
            self._go("SLOT_LOOK", now, f"칸 {self.ctx['slot']} 보는 중")
        return cmd

    def _st_slot_look(self, pose, pts, now):
        c = self.ctx; dt = now - c["t_look"]
        if c.get("peek"):
            # 2026-12-11 사용자: 칸을 본 뒤 옆 칸 쪽으로 조금 더 돌아(약 35°) 잠깐 보고, 차가 안 보이면 그 칸은 건너뜀
            pk = c["peek"]
            if "t" not in pk:
                cmd, ok = self._turn_to(pose, pk["yaw"])
                self.reason = f"옆 칸 {pk['id']} 살짝 보기"
                if not ok:
                    return cmd
                pk["t"] = now; pk["n"] = 0
            pt = now - pk["t"]
            if pt >= self.p.slot_settle:
                for o in self._obs_now:
                    if o.get("kind", "vehicle") != "vehicle" or o.get("cls") == "person":
                        continue
                    ox, oy = self._est_xy(*self._obs_scaled(o["x"], o["y"]))
                    rel = rot(-pose[2]) @ (np.array([ox, oy]) - np.asarray(pose[:2]))
                    if not (0.3 < rel[0] < self.p.slot_range + 1.0 and abs(rel[1]) < self.p.slot_peek_w):
                        continue
                    if any(k[0] == self.lap and v.get("st") == "read" and v.get("oxy") is not None and math.hypot(v["oxy"][0] - ox, v["oxy"][1] - oy) < self.p.slot_other_car
                           and not (o.get("plate") and o.get("plate") != v.get("plate")) for k, v in self.slot_res.items()):
                        continue                    # 방금 읽은 차
                    pk["n"] += 1
                    if o.get("plate") and o.get("valid"):
                        pk.setdefault("votes", {})[o["plate"]] = pk.get("votes", {}).get(o["plate"], 0) + 1
            if pk["n"] >= 2 or pt >= self.p.slot_settle + self.p.slot_peek_look:
                clear = pk["n"] == 0
                self._ev(event="SLOT_NEXT", slot=pk["id"], seen_from=c["slot"], clear=bool(clear), n=pk["n"], applied=bool(clear), how="peek")
                if clear:
                    self.slot_looked.add(pk["id"]); self.slot_res[(self.lap, pk["id"])] = {"st": "clear"}
                    self._ev(event="SLOT_CLEAR", slot=pk["id"], how="peek")
                self._go("SLOT_BACK", now, f"옆 칸 {pk['id']}: " + ("비어 보임 — 건너뜀" if clear else "차 보임 — 가서 확인"))
            return (0.0, 0.0, 0.0)
        if True:                                   # 번호판은 돌자마자 셈 (이 칸 정면 위치의 것만 받으므로 돌기 전 영상이 섞여도 걸러짐). '빈 칸' 판단만 slot_settle 을 기다림
            for o in self._obs_now:
                if o.get("kind", "vehicle") != "vehicle" or o.get("cls") == "person":
                    continue
                ox, oy = self._est_xy(*self._obs_scaled(o["x"], o["y"]))
                rel = rot(-pose[2]) @ (np.array([ox, oy]) - np.asarray(pose[:2]))
                if 0.3 < rel[0] < self.p.slot_range and self.p.slot_half_w <= rel[1] - c.get("dy", 0.0) < self.p.slot_next_w:
                    c["nb"] = c.get("nb", 0) + 1                 # 다음 칸 쪽에 차가 보임
                if not (0.3 < rel[0] < self.p.slot_range and abs(rel[1] - c.get("dy", 0.0)) < self.p.slot_half_w):      # 정면의 이 칸 것만 (옆 칸 차는 뺌)
                    if len(c.setdefault("out", [])) < 6:        # (아래 두 조건으로 버린 것도 같은 칸에 적음)        # 조건 밖이라 버린 것도 적어 둠 (현장에서 '차가 있는데 빈 칸' 원인 찾기용)
                        c["out"].append([round(float(rel[0]), 1), round(float(rel[1]), 1), o.get("plate") or ""])
                    continue
                if o.get("method") == "lidar_plate" and not (o.get("plate") and o.get("valid")):
                    c.setdefault("out", []).append(["plate_only", round(float(rel[1]), 1), ""]) if len(c.get("out", [])) < 6 else None
                    continue        # 차 없이 '번호판 같은 것'만 잡혔고 읽히지도 않음 = 기둥 글씨 등 (2026-12-05 ①-4 에서 기둥을 차로 오판)
                if any(k[0] == self.lap and k[1] != c["slot"] and v.get("st") == "read" and v.get("oxy") is not None
                       and math.hypot(v["oxy"][0] - ox, v["oxy"][1] - oy) < self.p.slot_other_car and not (o.get("plate") and o.get("plate") != v.get("plate"))
                       for k, v in self.slot_res.items()):
                    c.setdefault("out", []).append(["other_car", round(float(rel[1]), 1), o.get("plate") or ""]) if len(c.get("out", [])) < 6 else None
                    continue        # 옆 칸에서 이미 읽은 차
                if dt >= self.p.slot_settle or o.get("plate"):
                    c["seen_n"] = c.get("seen_n", 0) + 1         # 2026-12-11: 빈 칸이 '미판독'으로 뜸 → 번호판 없이 한 번 스친 것만으로는 '차 있음'으로 안 봄
                    if o.get("plate") or c["seen_n"] >= self.p.slot_seen_min:
                        c["seen"] = True
                c["oxy"] = (float(ox), float(oy)); c["xy"] = (round(float(ox), 2), round(float(oy), 2))
                if o.get("plate") and o.get("valid"):
                    c["votes"][o["plate"]] = c["votes"].get(o["plate"], 0) + 1
        if (not c["seen"] and self.p.slot_lidar_seen > 0 and (c.get("lidar") or 0) >= self.p.slot_lidar_seen
                and ((c.get("cam") or 0) > 0 or c.get("out") or c.get("seen_n"))):      # 카메라에 아무것도 안 잡힌 칸은 LiDAR 만으로 '차 있음'이라 하지 않음 (벽·받침대 점일 수 있음)
            c["seen"] = True; c["by_lidar"] = True        # LiDAR 에 물체가 뚜렷함 → 빈자리로 말하지 않음
        best = max(c["votes"], key=c["votes"].get) if c["votes"] else None
        n = c["votes"].get(best, 0) if best else 0
        sl0 = next(z for z in self.seg.row.slots if z["id"] == c["slot"])
        xy = (round(float(sl0["center"][0]), 2), round(float(sl0["center"][1]), 2))        # 보고 위치는 칸 가운데 (추정 위치는 옆 칸으로 찍힐 수 있음)
        done = None; res = None
        if n >= self.p.slot_votes or (best and dt > self.p.slot_settle + self.p.slot_read):
            self._ev(event="PLATE_READ", plate=best, votes=n, look_s=round(dt, 1), x=xy[0], y=xy[1], how="slot", slot=c["slot"], cam=c.get("cam"), lidar=c.get("lidar"), far=c.get("far")); done = f"판독 {best}"; res = {"st": "read", "plate": best, "oxy": c.get("oxy")}
        elif c["seen"] and dt > self.p.slot_settle + self.p.slot_read:
            self._ev(event="PLATE_UNREADABLE", x=xy[0], y=xy[1], slot=c["slot"], sound="unread", votes=dict(c["votes"]), ignored=c.get("out", []), by_lidar=bool(c.get("by_lidar")), lidar=c.get("lidar")); done = "차는 있는데 번호판 못 읽음"; res = {"st": "unread"}
        elif not c["seen"] and dt > self.p.slot_settle + self.p.slot_look:
            self._ev(event="SLOT_EMPTY", slot=c["slot"], ignored=c.get("out", []), cam=c.get("cam"), lidar=c.get("lidar"), far=c.get("far")); done = "빈 칸"; res = {"st": "empty"}
        if done:
            self.slot_res[(self.lap, c["slot"])] = res
            nx = next((z for z in self.seg.row.slots if z["id"] not in self.slot_looked and 0.5 < z["s"] - sl0["s"] < self.seg.row.slot_w + 1.2), None)
            if nx is not None and not c.get("early"):
                clear = c.get("nb", 0) == 0 and dt >= self.p.slot_settle + 0.5
                nx_hid = self.p.slot_behind_pillar and any(0 < nx["s"] - pl["s"] < self.seg.row.slot_w for pl in self.seg.row.pillars)      # 2026-12-18 실물: 기둥 뒤 ①-4 를 ①-3 에서 엿보고 빈자리로 잘못 말함 → 기둥 뒤 칸은 엿보기로 건너뛰지 않고 가서 봄
                use = bool(clear and self.p.slot_skip_next and not nx_hid)
                self._ev(event="SLOT_NEXT", slot=nx["id"], seen_from=c["slot"], clear=bool(clear), n=c.get("nb", 0), applied=use)
                if use:
                    self.slot_looked.add(nx["id"]); self.slot_res[(self.lap, nx["id"])] = {"st": "clear"}
                    self._ev(event="SLOT_CLEAR", slot=nx["id"], how="next")
                elif self.p.slot_peek and not nx_hid:
                    aim = self.seg.world(nx["s"]) - self.seg.left * (self.seg.row.offset + self.p.slot_peek_in)
                    c["peek"] = {"id": nx["id"], "yaw": math.atan2(float(aim[1]) - pose[1], float(aim[0]) - pose[0])}
            if c.get("peek"):
                self.reason = f"칸 {c['slot']}: {done}"
                return (0.0, 0.0, 0.0)
            # 2026-12-11: 바로 앞 가운데 기둥 마커가 가까우면 이 자리에서 조금만 더 돌아 같이 봄 (기둥 앞에서 따로 안 섬)
            if self.p.mark_look and self.p.mark_with_slot and not self.going_home:
                s_, e_ = self.seg.local(pose[0], pose[1])
                for sm, mid in self.mid_marker.get(self.seg_i, []):
                    mk = next((m for m in self.site.markers.values() if int(m["id"]) == mid), None)
                    if mk is None or (self.lap, self.seg_i, mid) in self.mark_done or not (0.3 < sm - s_ < 2.3) or abs(e_) > 0.6:
                        continue
                    self.ctx = {"mid": mid, "with_slot": c["slot"], "yaw": math.atan2(float(mk["y"]) - pose[1], float(mk["x"]) - pose[0])}
                    self._go("MARK_LOOK", now, f"칸 {c['slot']}: {done} — 이어서 기둥 마커 {mid} 확인")
                    return (0.0, 0.0, 0.0)
            self._go("SLOT_BACK", now, f"칸 {c['slot']}: {done} — 길 방향으로 복귀")
        else:
            self.reason = f"칸 {c['slot']} 보는 중" + (f" — {best} {n}번" if best else (" — 차 보임" if c["seen"] else ""))
        return (0.0, 0.0, 0.0)

    def _st_slot_back(self, pose, pts, now):
        cmd, ok = self._turn_to(pose, self.seg.yaw)
        if ok:
            self._go("WALK", now, "순찰 계속")
        return cmd

    def _st_car_turn_back(self, pose, pts, now):
        cmd, ok = self._turn_to(pose, self.seg.yaw)
        if ok:
            self.target = None; self._go("WALK", now, "순찰 계속")
        return cmd
