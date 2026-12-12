# go2_link 에 IMU·다리 위치값 추가하기 (imu_check, yaw_source:=imu 용)

`imu_check` 와 `patrol_node yaw_source:=imu` 는 `/go2/imu` (sensor_msgs/Imu) 를 받습니다.
지금 go2_link 는 위치를 `rt/utlidar/robot_pose`(LiDAR 계열 추정)로만 내보내서 IMU 방향이 ROS 에 없습니다.
로봇은 WebRTC 연결을 하나만 받으므로 **별도 프로그램이 아니라 go2_link 안에** 넣어야 합니다.

> 아래 토픽 이름·필드는 unitree_webrtc_connect 의 예제와 공개 이슈에서 확인한 것 (`RTC_TOPIC["LF_SPORT_MOD_STATE"] = "rt/lf/sportmodestate"`).
> 메시지 안 필드 구조는 펌웨어마다 다를 수 있어 **처음엔 받은 메시지를 한 번 출력해서 확인**하세요. [미확인]

## 1. WebRTC 쪽 (go2_link 의 WebRTC 프로세스)

```python
from unitree_webrtc_connect import RTC_TOPIC   # 패키지 이름은 설치된 것에 맞게 (go2_webrtc_driver 등)

_printed = False

def on_sport_state(msg):
    global _printed
    d = msg.get("data", msg)
    if not _printed:                     # 처음 한 번 구조 확인용
        print("sportmodestate keys:", list(d.keys())); print("imu_state:", d.get("imu_state")); _printed = True
    imu = d.get("imu_state", {}) or {}
    q = imu.get("quaternion")            # 보통 [w, x, y, z]
    rpy = imu.get("rpy")                 # [roll, pitch, yaw] (rad)
    pos = d.get("position")              # 다리 기반 위치 [x, y, z]
    out = {"t": time.time(), "q": q, "rpy": rpy, "gyro": imu.get("gyroscope"), "pos": pos,
           "vel": d.get("velocity"), "yaw_speed": d.get("yaw_speed")}
    send_to_ros_process(out)             # go2_link 가 WebRTC→ROS 로 넘기는 방식(큐/소켓 등)에 맞춰서

conn.datachannel.pub_sub.subscribe(RTC_TOPIC["LF_SPORT_MOD_STATE"], on_sport_state)
```

## 2. ROS 쪽 (go2_link 의 ROS 프로세스)

```python
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
import math

imu_pub = node.create_publisher(Imu, "/go2/imu", 50)
leg_pub = node.create_publisher(Odometry, "/go2/leg_odom", 20)

def publish_state(s):
    m = Imu(); m.header.stamp = node.get_clock().now().to_msg(); m.header.frame_id = "base_link"
    if s.get("q"):
        w, x, y, z = s["q"]                       # [w,x,y,z] 가 아니면 순서 바꾸기
        m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = w, x, y, z
    elif s.get("rpy"):
        r, p, yw = s["rpy"]
        cy, sy, cp, sp, cr, sr = math.cos(yw/2), math.sin(yw/2), math.cos(p/2), math.sin(p/2), math.cos(r/2), math.sin(r/2)
        m.orientation.w = cr*cp*cy + sr*sp*sy; m.orientation.x = sr*cp*cy - cr*sp*sy
        m.orientation.y = cr*sp*cy + sr*cp*sy; m.orientation.z = cr*cp*sy - sr*sp*cy
    if s.get("gyro"):
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = s["gyro"]
    imu_pub.publish(m)
    if s.get("pos"):                              # 다리 위치값 (줄자와 비교용, 지금 위치값과 따로)
        o = Odometry(); o.header = m.header; o.header.frame_id = "odom"; o.child_frame_id = "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = s["pos"]
        o.pose.pose.orientation = m.orientation
        leg_pub.publish(o)
```

## 3. 확인
```bash
ros2 topic hz /go2/imu          # 몇 Hz 인지 (lf = 저주파, 수십 Hz 예상)
ros2 topic echo /go2/imu --once
ros2 run parking_guard imu_check
```
- 순찰에서 쓰려면: `ros2 launch parking_guard patrol.launch.py yaw_source:=imu` (또는 params.yaml `yaw_source: imu`)
- `/go2/leg_odom` 이 생기면 `imu_check` 3번(직진)에서 줄자·지금 위치값·다리 위치값을 같이 비교할 수 있음
