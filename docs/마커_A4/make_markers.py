"""기둥에 붙일 ArUco 마커 6장 (A4, 실제 크기) 만들기:  python3 docs/마커_A4/make_markers.py
   DICT_4X4_50, ID 10~15, 검은 네모 한 변 160 mm. 인쇄는 반드시 '실제 크기(100%)'로."""
import os, cv2
HERE = os.path.dirname(os.path.abspath(__file__))
SIDE = 160.0                       # 검은 네모 한 변 (mm) = site.yaml 의 marker_size 0.16
PW, PH = 210.0, 297.0
MX, MY = (PW - SIDE) / 2, 62.0     # 네모 왼쪽 위 (mm). 세로 가운데 = 62 + 80 = 142 mm
WHERE = {10: ("아래쪽 줄 · 왼쪽 바깥 기둥", "A 옆"), 11: ("아래쪽 줄 · 오른쪽 바깥 기둥", "B 옆"), 12: ("위쪽 줄 · 오른쪽 바깥 기둥", "C 옆"),
         13: ("위쪽 줄 · 왼쪽 바깥 기둥", "D 옆"), 14: ("아래쪽 줄 · 가운데 기둥", "A–B 중간"), 15: ("위쪽 줄 · 가운데 기둥", "C–D 중간")}
D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
pages = []
for mid, (where, near) in WHERE.items():
    bits = cv2.aruco.generateImageMarker(D, mid, 6, borderBits=1)
    c = SIDE / 6; r = ['<rect x="%.3f" y="%.3f" width="%.3f" height="%.3f" fill="#000"/>' % (MX, MY, SIDE, SIDE)]
    for i in range(6):
        for j in range(6):
            if bits[i, j] > 127:
                r.append('<rect x="%.3f" y="%.3f" width="%.3f" height="%.3f" fill="#fff"/>' % (MX + j * c - 0.02, MY + i * c - 0.02, c + 0.04, c + 0.04))
    cx, cy = PW / 2, MY + SIDE / 2
    t = lambda x, y, s, size=5, anchor="middle", bold=False, fill="#000": '<text x="%.1f" y="%.1f" font-size="%.1f" text-anchor="%s" fill="%s"%s>%s</text>' % (x, y, size, anchor, fill, ' font-weight="bold"' if bold else "", s)
    ln = lambda x0, y0, x1, y1, w=0.3: '<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="#000" stroke-width="%.2f"/>' % (x0, y0, x1, y1, w)
    r += [t(cx, 20, "마커 %d" % mid, 13, bold=True), t(cx, 31, "%s (%s)" % (where, near), 7),
          t(cx, 41, "▲ 이쪽이 위", 6), t(cx, 50, "기둥의 통로 쪽 면, 가로 가운데에 붙이기", 5, fill="#333"),
          # 가운데 맞춤 눈금 (종이 가장자리)
          ln(cx, 5, cx, 12), ln(cx, PH - 12, cx, PH - 5), ln(5, cy, 12, cy), ln(PW - 12, cy, PW - 5, cy),
          t(14, cy + 1.5, "가운데", 3.5, "start", fill="#555"),
          # 인쇄 크기 확인용 100 mm 선
          ln(55, 240, 155, 240, 0.4), ln(55, 237, 55, 243, 0.4), ln(155, 237, 155, 243, 0.4),
          t(cx, 236, "인쇄 확인: 이 선이 정확히 100 mm (10 cm)", 4.5),
          t(cx, 252, "종이 아래쪽 끝을 바닥에서 25 cm 높이에 맞추기  →  마커 가운데가 바닥에서 40.5 cm", 4.8, bold=True),
          t(cx, 261, "검은 네모 한 변 160 mm · DICT_4X4_50 · ID %d · 인쇄는 '실제 크기 100%%' (용지에 맞춤 끄기)" % mid, 4, fill="#333"),
          t(cx, 268, "흰 여백을 자르지 말 것 · 구겨지거나 휘지 않게 평평하게 · 비닐 코팅(반사) 하지 말 것", 4, fill="#333")]
    pages.append('<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="297mm" viewBox="0 0 210 297" shape-rendering="crispEdges" font-family="Noto Sans CJK KR, Noto Sans CJK HK, sans-serif">%s</svg>' % "".join(r))
html = '<!DOCTYPE html><html><head><meta charset="utf-8"><style>@page{size:210mm 297mm;margin:0}html,body{margin:0;padding:0}svg{display:block;page-break-after:always;break-after:page}</style></head><body>%s</body></html>' % "".join(pages)
open(os.path.join(HERE, "markers.html"), "w").write(html); print("ok", len(pages))
