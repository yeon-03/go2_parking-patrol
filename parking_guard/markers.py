"""
markers.py — ArUco 마커로 로봇 위치 바로잡기 (ROS 의존 없음)

기둥에 붙인 마커의 위치를 site.yaml 에 적어 두면, 카메라가 마커를 볼 때마다
'마커가 보이는 모양'으로 로봇의 진짜 위치를 거꾸로 계산한다.

좌표 약속
  aisle 프레임: 출발점 A=(0,0), x = A→B, y = A→D, z = 위
  마커 yaw: 마커 앞에 서서 마커를 볼 때, 마커가 바라보는 방향(마커 면에서 밖으로 나오는 방향)의 각도
            0° = A→B 방향, 90° = A→D 방향, 180° = B→A 방향, 270°(-90°) = D→A 방향
  마커 자체 축 (OpenCV): x 오른쪽, y 위, z 마커 면에서 밖으로
"""
import math

import numpy as np

DICT_NAME = "DICT_4X4_50"


def _aruco():
    import cv2
    return cv2, cv2.aruco


def make_detector():
    cv2, ar = _aruco()
    d = ar.getPredefinedDictionary(getattr(ar, DICT_NAME))
    p = ar.DetectorParameters()
    p.cornerRefinementMethod = ar.CORNER_REFINE_SUBPIX      # 모서리 정밀하게 (거리·각도 정확도)
    return ar.ArucoDetector(d, p)


def detect(rgb, K, dist, size, detector=None):
    """
    영상에서 마커 찾기 → [(id, T_cam_marker 4x4, 거리 m, 화면상 한 변 픽셀)]
    solvePnP(IPPE_SQUARE): 정사각형 마커에 맞는 방식
    """
    cv2, ar = _aruco()
    det = detector or make_detector()
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY) if rgb.ndim == 3 else rgb
    corners, ids, _ = det.detectMarkers(gray)
    out = []
    if ids is None:
        return out
    h = size / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)
    D = np.zeros(5) if dist is None else np.asarray(dist, float)
    for c, i in zip(corners, ids.flatten()):
        img = c.reshape(4, 2).astype(np.float64)
        ok, rv, tv = cv2.solvePnP(obj, img, np.asarray(K, float), D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        R, _ = cv2.Rodrigues(rv)
        T = np.eye(4); T[:3, :3] = R; T[:3, 3] = tv.ravel()
        side = float(np.mean(np.linalg.norm(img - np.roll(img, 1, axis=0), axis=1)))
        out.append((int(i), T, float(np.linalg.norm(tv)), side))
    return out


def marker_world_T(m):
    """site.yaml 의 마커 {x, y, z, yaw(도)} → aisle 프레임에서 마커 자세 4x4"""
    yaw = math.radians(float(m["yaw"]))
    zx, zy = math.cos(yaw), math.sin(yaw)
    z_m = np.array([zx, zy, 0.0])          # 마커 면에서 밖으로
    y_m = np.array([0.0, 0.0, 1.0])        # 위
    x_m = np.cross(y_m, z_m)               # 오른쪽 (마커를 마주 볼 때)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2] = x_m, y_m, z_m
    T[:3, 3] = [float(m["x"]), float(m["y"]), float(m.get("z", 0.4))]
    return T


def robot_pose_from_marker(T_world_marker, T_cam_marker, T_cam_base, yaw_hint=None):
    """
    마커로 본 로봇(base_link) 진짜 위치 (x, y, yaw)
      마커만으로:  T_world_base = T_world_marker · (T_cam_marker)^-1 · T_cam_base
      yaw_hint 가 있으면: 위치는 '마커까지 거리·방향(정확)' + 로봇이 아는 방향(yaw_hint)으로 계산.
        마커 자체의 기울기 추정은 멀어질수록 흔들려서(3m 에서 1~2°) 옆 위치가 10cm 씩 틀어짐 → 위치에는 안 씀
    """
    T = T_world_marker @ np.linalg.inv(T_cam_marker) @ T_cam_base
    yaw_m = math.atan2(T[1, 0], T[0, 0])
    if yaw_hint is None:
        return float(T[0, 3]), float(T[1, 3]), yaw_m
    p_base = (np.linalg.inv(T_cam_base) @ T_cam_marker[:, 3])[:2]          # 로봇 기준 마커 위치
    c, s = math.cos(yaw_hint), math.sin(yaw_hint)
    off = np.array([c * p_base[0] - s * p_base[1], s * p_base[0] + c * p_base[1]])
    xy = T_world_marker[:2, 3] - off
    return float(xy[0]), float(xy[1]), yaw_m


def view_angle(T_cam_marker):
    """마커를 정면에서 몇 도 벗어나 보는지 (클수록 부정확)"""
    z = T_cam_marker[:3, 2]                  # 카메라 좌표에서 마커 면 방향
    to_cam = -T_cam_marker[:3, 3] / (np.linalg.norm(T_cam_marker[:3, 3]) + 1e-9)
    return math.degrees(math.acos(float(np.clip(z @ to_cam, -1, 1))))


def render_marker_png(mid, px=600):
    cv2, ar = _aruco()
    d = ar.getPredefinedDictionary(getattr(ar, DICT_NAME))
    return ar.generateImageMarker(d, int(mid), px)
