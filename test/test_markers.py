"""ArUco 마커: 가상 카메라로 마커 사진을 만들어 위치 역계산이 맞는지 확인"""
import math

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from parking_guard.markers import detect, marker_world_T, render_marker_png, robot_pose_from_marker, view_angle

K = np.array([[600.0, 0, 640], [0, 600.0, 360], [0, 0, 1]])
W, H = 1280, 720
# 로봇 기준 카메라: 앞 0.3m, 위 0.1m (base_link 높이 0.3 → 바닥에서 0.4m), 광축 = 로봇 정면
T_base_cam = np.eye(4)
T_base_cam[:3, 0], T_base_cam[:3, 1], T_base_cam[:3, 2] = [0, -1, 0], [0, 0, -1], [1, 0, 0]
T_base_cam[:3, 3] = [0.3, 0.0, 0.1]


def pose_T(x, y, yaw, z=0.3):
    T = np.eye(4); c, s = math.cos(yaw), math.sin(yaw)
    T[:2, :2] = [[c, -s], [s, c]]; T[:3, 3] = [x, y, z]
    return T


def shoot(robot, marker, size=0.18, mid=3):
    """로봇 자세·마커 위치로 카메라 사진 만들기 (흰 바탕에 마커를 원근 변환)"""
    T_w_cam = pose_T(*robot) @ T_base_cam
    T_w_m = marker_world_T(marker)
    h = size / 2
    corners_m = np.array([[-h, h, 0, 1], [h, h, 0, 1], [h, -h, 0, 1], [-h, -h, 0, 1]]).T
    pc = (np.linalg.inv(T_w_cam) @ T_w_m @ corners_m)[:3]
    uv = (K @ pc)[:2] / pc[2]
    q = 100                                                  # 마커 둘레 흰 여백
    img = np.full((600 + 2 * q,) * 2, 255, np.uint8); img[q:q + 600, q:q + 600] = render_marker_png(mid, 600)
    src = np.float32([[q, q], [q + 600, q], [q + 600, q + 600], [q, q + 600]])
    M = cv2.getPerspectiveTransform(src, np.float32(uv.T))
    out = cv2.warpPerspective(img, M, (W, H), borderValue=200)
    return cv2.cvtColor(out, cv2.COLOR_GRAY2RGB)


@pytest.mark.parametrize("robot", [(13.0, 0.0, 0.0), (13.5, 0.4, 0.15), (14.0, -0.3, -0.2), (12.5, 0.2, 0.05)])
def test_robot_pose_recovered_from_marker(robot):
    marker = {"id": 3, "x": 15.6, "y": 0.2, "z": 0.45, "yaw": 180}   # B 근처 기둥, A 쪽을 봄
    img = shoot(robot, marker)
    found = detect(img, K, None, 0.18)
    assert [f[0] for f in found] == [3]
    _, T_cm, dist, side = found[0]
    # 로봇이 아는 방향이 0.5° 틀려 있어도 위치는 5cm 안
    x, y, yaw = robot_pose_from_marker(marker_world_T(marker), T_cm, np.linalg.inv(T_base_cam),
                                       yaw_hint=robot[2] + math.radians(0.5))
    assert abs(x - robot[0]) < 0.05 and abs(y - robot[1]) < 0.05, (x, y, dist)
    assert abs(math.degrees(yaw - robot[2])) < (2.0 if dist < 2.0 else 4.0)
    assert view_angle(T_cm) < 40


def test_no_marker_no_detection():
    assert detect(np.full((H, W, 3), 128, np.uint8), K, None, 0.18) == []
