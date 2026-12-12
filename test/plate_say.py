"""서 있는 로봇 앞의 차 번호판을 읽어 등록 여부를 말하기 (받기 + 소리만, 로봇을 움직이지 않음):
   python3 test/plate_say.py [초=12]      알림 노드(alarm)가 켜져 있어야 로봇 스피커로 소리가 남
   같은 번호가 2번 읽히면 ~/parking_guard_logs/registered.json 과 비교 → /parking/sound 로 reg / unreg 보냄"""
import sys, os, time, collections
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, ROOT + "/parking_guard/plate"); sys.path.insert(0, ROOT)
import numpy as np, cv2, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from plate_pipeline import PlatePipeline
from parking_guard.registry import Registry


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0
    reg = Registry(os.path.expanduser("~/parking_guard_logs/registered.json")); print("등록 목록:", reg.plates)
    pp = PlatePipeline(); rclpy.init(); n = rclpy.create_node("plate_say"); box = {"img": None}
    n.create_subscription(CompressedImage, "/camera/image_raw/compressed",
                          lambda m: box.update(img=cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)),
                          QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1))
    pub = n.create_publisher(String, "/parking/sound", 10); t0 = time.time(); votes = collections.Counter(); used = 0; said = None
    while time.time() - t0 < secs and said is None:
        rclpy.spin_once(n, timeout_sec=0.2)
        if box["img"] is None:
            continue
        img, box["img"] = box["img"], None; used += 1
        for r in pp(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)):
            if r.get("valid") and r.get("plate_box") is not None:
                votes[r["text"]] += 1
        if votes and votes.most_common(1)[0][1] >= 2:
            plate = votes.most_common(1)[0][0]; st, match = reg.classify(plate); said = (plate, st)
            print("판독 %s (%.1f초, 영상 %d장) → %s%s" % (plate, time.time() - t0, used, {"registered": "등록", "unregistered": "미등록", "check": "확인 필요"}[st], "" if st != "check" else " (등록 번호 %s 와 한 글자 다름)" % match))
            for _ in range(3):
                pub.publish(String(data="reg" if st == "registered" else "unreg")); rclpy.spin_once(n, timeout_sec=0.3)
    if said is None:
        print("번호판을 2번 읽지 못함 (영상 %d장). 읽힌 것: %s" % (used, dict(votes) or "-"))
    time.sleep(0.5); n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
