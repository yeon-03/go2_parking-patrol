"""새 지도 그림 만들기:  python3 docs/지도/새지도_그림.py   → docs/지도/새지도_이해도.svg (png 는 크롬으로 뽑음)"""
import os
OFF, P, SW, GAP = 2.0, 0.6, 2.2, 0.9          # 주차선~걷는 줄, 기둥 폭, 칸 폭(선 가운데~가운데), 기둥 자리(7.5 - 3칸 6.6)
ACROSS = 7.6; SH = ACROSS - 2 * OFF
S = 52; X0, Y1 = -5.4, 12.4; XR, YB = 22.7, -10.4
yb, yt = -OFF, SH + OFF
W, H = int((XR - X0) * S), int((Y1 - YB) * S)
def px(x): return (x - X0) * S
def py(y): return (Y1 - y) * S
o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" font-family="Noto Sans CJK KR, Noto Sans CJK HK, sans-serif">' % (W, H, W, H),
     '<rect width="100%" height="100%" fill="#fff"/>',
     '<defs><marker id="ar" markerWidth="10" markerHeight="8" refX="9" refY="4" orient="auto"><path d="M0,0 L10,4 L0,8 z" fill="#1565c0"/></marker>'
     '<marker id="rr" markerWidth="10" markerHeight="8" refX="9" refY="4" orient="auto"><path d="M0,0 L10,4 L0,8 z" fill="#c62828"/></marker>'
     '<marker id="g1" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0,0 L8,4 L0,8 z" fill="#2e7d32"/></marker>'
     '<marker id="g0" markerWidth="8" markerHeight="8" refX="1" refY="4" orient="auto"><path d="M8,0 L0,4 L8,8 z" fill="#2e7d32"/></marker></defs>']
def rect(x0, y0, x1, y1, fill, stroke="#555", sw=1.5, dash=""):
    o.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="%s" stroke="%s" stroke-width="%s" %s/>' % (px(min(x0, x1)), py(max(y0, y1)), abs(x1 - x0) * S, abs(y1 - y0) * S, fill, stroke, sw, 'stroke-dasharray="%s"' % dash if dash else ""))
def text(x, y, t, size=17, fill="#222", anchor="middle", bold=False):
    o.append('<text x="%.1f" y="%.1f" font-size="%d" fill="%s" text-anchor="%s"%s>%s</text>' % (px(x), py(y), size, fill, anchor, ' font-weight="bold"' if bold else "", t))
def line(x0, y0, x1, y1, col="#1565c0", sw=3, arrow="", dash="", start=""):
    o.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="%s" stroke-width="%s" %s %s %s/>' % (px(x0), py(y0), px(x1), py(y1), col, sw, 'marker-end="url(#%s)"' % arrow if arrow else "", 'marker-start="url(#%s)"' % start if start else "", 'stroke-dasharray="%s"' % dash if dash else ""))
def dim(x0, y0, x1, y1): line(x0, y0, x1, y1, "#2e7d32", 1.8, "g1", "", "g0")
def gt(x, y, t, anchor="middle"): text(x, y, t, 16, "#1b5e20", anchor, True)
def dim2(x0, y0, x1, y1): line(x0, y0, x1, y1, "#66a86a", 1.2, "g1", "", "g0")
def gt2(x, y, t, anchor="middle"): text(x, y, t, 14, "#2e7d32", anchor)
text(7.5, 11.85, "새 지도 — 마커 6개 (위에서 본 그림)", 23, bold=True)
PX = [0.0, 7.5, 15.0]
for g in range(2):
    for k in range(3):
        x = PX[g] + GAP / 2 + k * SW
        rect(x, yb, x + SW, yb - 5.0, "#f3f3f3"); text(x + SW / 2, yb - 2.9, "아래 %d" % (g * 3 + k + 1), 16, "#888")
        rect(x, yt, x + SW, yt + 5.0, "#f3f3f3"); text(x + SW / 2, yt + 3.1, "위 %d" % (6 - (g * 3 + k)), 16, "#888")
for y0, y1, ty, ids in ((yb, yb - P, yb - 1.1, ("마커 10", "마커 11", "마커 12")), (yt, yt + P, yt + 0.95, ("마커 15", "마커 14", "마커 13"))):
    for i, x in enumerate(PX):
        rect(x - P / 2, y0, x + P / 2, y1, "#e53935", "#333", 2)
        text(x, ty, "기둥 + " + ids[i], 15, "#c62828", bold=True)
        line(x - 0.22, y0, x + 0.22, y0, "#000", 6)
rect(0, 0, 15, SH, "none", "#1565c0", 3, "10,6")
line(4.5, 0, 7.0, 0, arrow="ar"); line(10.5, SH, 8.0, SH, arrow="ar"); line(15, 1.1, 15, 2.5, arrow="ar"); line(0, 2.5, 0, 1.1, arrow="ar")
for n, x, y, dx, dy in (("A (출발)", 0, 0, -1.0, -0.15), ("B", 15, 0, 0.45, -0.15), ("C", 15, SH, 0.45, 0.05), ("D", 0, SH, -0.5, 0.05)):
    o.append('<circle cx="%.1f" cy="%.1f" r="7" fill="#1565c0"/>' % (px(x), py(y))); text(x + dx, y + dy, n, 19, "#0d47a1", bold=True)
text(7.5, SH / 2 - 0.1, "로봇이 걷는 네모 (반시계)", 16, "#1565c0")
text(7.5, -0.55, "가운데: 오른쪽으로 돌아 마커 11 확인 → 다시 앞으로", 14, "#b71c1c"); text(7.5, SH + 0.35, "가운데: 오른쪽으로 돌아 마커 14 확인 → 다시 앞으로", 14, "#b71c1c")
for x, y0, y1 in ((15, -0.15, yb + 0.15), (15, SH + 0.15, yt - 0.15), (0, SH + 0.15, yt - 0.15), (0, -0.15, yb + 0.15), (7.5, -0.75, yb + 0.15), (7.5, SH + 0.55, yt - 0.15)):
    line(x, y0, x, y1, "#c62828", 2.5, "rr", "6,5")
dim(0, yt + 5.45, 15, yt + 5.45); gt(7.5, yt + 5.75, "긴 변 (마커 가운데 ~ 마커 가운데) 15 m")
dim(0, yb - 5.6, 7.5, yb - 5.6); gt(3.75, yb - 6.05, "마커 기둥 ~ 가운데 기둥 7.5 m"); dim(7.5, yb - 5.6, 15, yb - 5.6); gt(11.25, yb - 6.05, "7.5 m")
dim(19.9, yb, 19.9, yt); gt(20.15, SH / 2 + 0.2, "기둥 ~ 기둥", "start"); gt(20.15, SH / 2 - 0.35, "7.6 m", "start")
dim(3.6, 0, 3.6, yb); gt(3.8, yb / 2 - 0.1, "2 m", "start"); dim(3.6, SH, 3.6, yt); gt(3.8, SH + OFF / 2 - 0.1, "2 m", "start")
x1 = GAP / 2; dim(x1, yb - 4.6, x1 + SW, yb - 4.6); gt(x1 + SW / 2, yb - 4.35, "칸 폭 2.2 m")
rect(-P / 2, yb - 0.05, P / 2, yb - P + 0.05, "none", "none"); dim(7.5 - P / 2, yb - 1.75, 7.5 + P / 2, yb - 1.75); gt(7.5, yb - 2.15, "기둥 0.6 m")
dim2(-1.6, 0, -1.6, SH); gt2(-1.8, SH / 2 + 0.15, "짧은 변", "end"); gt2(-1.8, SH / 2 - 0.3, "%.1f m (계산)" % SH, "end")
def note(x, y, lines, anchor="start"):
    for i, t in enumerate(lines): text(x, y - 0.42 * i, t, 14, "#b71c1c", anchor, bold=(i == 0))
note(15.55, -0.6, ["B 에서", "① 오른쪽으로 돌아 마커 12 확인", "② 180° 돌아 C 쪽을 봄"])
note(15.55, SH + 1.45, ["B → C", "③ 정면의 마커 13 을 보며 걸음", "④ C 에서 왼쪽 90°"])
note(-0.55, SH + 1.45, ["D 에서", "⑤ 오른쪽으로 돌아 마커 15 확인", "⑥ 180° 돌아 A 쪽을 봄"], "end")
note(-0.55, -0.6, ["D → A", "⑦ 정면의 마커 10 을 보며 걸음", "⑧ A 에서 왼쪽 90° 돌아 끝"], "end")
text(7.5, -9.0, "짧은 변 = 7.6 − 2 − 2 = %.1f m (계산)      3칸 = 2.2 × 3 = 6.6 m, 기둥 자리 = 7.5 − 6.6 = %.1f m (기둥 0.6 m + 양옆 선·틈)" % (SH, GAP), 14, "#2e7d32")
text(7.5, -9.55, "굵은 초록 = 알려 주신 값      가는 초록 = 계산      기둥의 검은 선 = 마커 붙이는 면 (통로 쪽)      빨간 점선 = 로봇이 마커를 보는 방향", 14, "#333")
o.append("</svg>")
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "새지도_이해도.svg"), "w").write("\n".join(o)); print(W, H)
