#!/usr/bin/env python3
"""
회사 guard_dog_patrol/patrol_node.py 에 '순찰 한 바퀴 끝' 이벤트를 추가한다 (한 번만 실행).

  python3 add_lap_event.py ~/ros2_ws/src/guard_dog_edu/src/guard_dog_patrol/guard_dog_patrol/patrol_node.py

무한 순찰(START_PATROL_LOOP)에서 마지막 웨이포인트를 돌고 처음으로 돌아갈 때
/patrol/event 로 {"event": "LAP_COMPLETE", "lap": n} 을 발행한다. lap_tracker 가 이걸 받아 회차를 넘긴다.
원본은 patrol_node.py.bak 으로 남긴다.
"""
import re
import shutil
import sys

p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "LAP_COMPLETE" in s:
    print("이미 추가돼 있음"); sys.exit(0)
anchor = re.search(r"\n(\s*)self\._cycle_success_count = 0\n\s*self\._current_wp_index = 0\n", s)
if not anchor:
    print("넣을 위치를 못 찾음: '_cycle_success_count = 0' 다음 '_current_wp_index = 0' 줄을 찾아 아래 두 줄을 직접 넣으세요")
    print("    if not failed_all:")
    print("        self._lap_count = getattr(self, '_lap_count', 0) + 1")
    print("        self._publish_patrol_event('LAP_COMPLETE', lap=self._lap_count)")
    sys.exit(1)
ind = anchor.group(1)
add = (f"{ind}# [parking_guard] 한 바퀴 끝 알림 -> lap_tracker 가 회차 비교\n"
       f"{ind}# 웨이포인트를 하나도 못 돈 바퀴는 보내지 않음 (차를 못 본 걸 '차가 사라짐'으로 오판하지 않게)\n"
       f"{ind}if not failed_all:\n"
       f"{ind}    self._lap_count = getattr(self, '_lap_count', 0) + 1\n"
       f"{ind}    self._publish_patrol_event('LAP_COMPLETE', lap=self._lap_count)\n")
s = s[:anchor.end()] + add + s[anchor.end():]
shutil.copy(p, p + ".bak")
open(p, "w", encoding="utf-8").write(s)
print("추가 완료 (원본: patrol_node.py.bak). colcon build 다시 하세요")
