"""ROS 메시지 <-> numpy 변환 (cv_bridge, sensor_msgs_py 없이도 돌게)"""
import numpy as np

_PF = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def cloud_to_xyz(msg):
    """sensor_msgs/PointCloud2 -> (N,3) float64. NaN 제거"""
    names = {f.name: f for f in msg.fields}
    if not all(k in names for k in ("x", "y", "z")):
        return np.zeros((0, 3))
    endian = ">" if msg.is_bigendian else "<"
    dt = np.dtype({"names": ["x", "y", "z"],
                   "formats": [endian + _PF[names[k].datatype] for k in ("x", "y", "z")],
                   "offsets": [names[k].offset for k in ("x", "y", "z")],
                   "itemsize": msg.point_step})
    n = msg.width * msg.height
    arr = np.frombuffer(bytes(msg.data), dtype=dt, count=n)
    xyz = np.stack([arr["x"], arr["y"], arr["z"]], axis=1).astype(np.float64)
    return xyz[np.isfinite(xyz).all(axis=1)]


def xyz_to_cloud(xyz, frame_id, stamp):
    from sensor_msgs.msg import PointCloud2, PointField
    xyz = np.asarray(xyz, dtype=np.float32)
    m = PointCloud2()
    m.header.frame_id = frame_id; m.header.stamp = stamp
    m.height, m.width = 1, len(xyz)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
    m.is_bigendian = False; m.point_step = 12; m.row_step = 12 * len(xyz); m.is_dense = True
    m.data = xyz.tobytes()
    return m


def image_to_rgb(msg):
    """sensor_msgs/Image -> RGB uint8 (H,W,3). bgr8/rgb8/bgra8/rgba8/mono8 지원"""
    enc = msg.encoding.lower()
    ch = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1}.get(enc)
    if ch is None:
        raise ValueError(f"지원하지 않는 이미지 인코딩: {msg.encoding}")
    a = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)[:, : msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch)
    if enc == "mono8":
        return np.repeat(a, 3, axis=2)
    if enc.startswith("bgr"):
        return a[:, :, 2::-1].copy()
    return a[:, :, :3].copy()


def rgb_to_image(rgb, frame_id, stamp, encoding="rgb8"):
    from sensor_msgs.msg import Image
    m = Image()
    m.header.frame_id = frame_id; m.header.stamp = stamp
    m.height, m.width = rgb.shape[:2]; m.encoding = encoding; m.step = m.width * 3
    m.data = np.ascontiguousarray(rgb).tobytes()
    return m


def tf_to_T(tf_stamped):
    from .geometry import make_T
    t, q = tf_stamped.transform.translation, tf_stamped.transform.rotation
    return make_T((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
