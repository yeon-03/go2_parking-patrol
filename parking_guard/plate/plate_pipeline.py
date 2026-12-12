#!/usr/bin/env python3
"""
plate_pipeline.py — 사진 한 장에서 번호판 찾고 읽기

  차 검출(YOLO COCO, car/bus/truck) -> 차 잘라내기 -> 번호판 검출(morse_v11n)
  -> OCR(번호판 형식에 맞는 답만 고르는 디코딩) -> 확신도 0.8 미만은 실패 처리
  여러 장을 찍을 수 있으면 plate_vote.vote_whole() 로 다수결 (한 장 81% -> 6장 89%, AI Hub 기준)

  python3 plate_pipeline.py 사진.jpg [--save 결과.jpg]

코드에서:
  from plate_pipeline import PlatePipeline
  pp = PlatePipeline()
  results = pp(bgr_or_rgb_numpy_image)   # [{"text":"12가3456","valid":True,"conf":0.93,"plate_box":[x1,y1,x2,y2],"car_box":[...]}, ...]

판정
  valid=True  : 한국 번호판 형식에 맞게 읽음 -> 믿고 써도 되는 결과
  valid=False : 형식이 안 맞거나 확신도가 낮거나(reason=unreadable) 번호판이 너무 작음(reason=too_small)
                -> '읽기 실패'로 취급. too_small 이면 더 가까이 가서 다시 찍기
"""
import argparse, os, sys

import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from plate_ocr import valid  # noqa: E402

VEHICLE = {2, 5, 7}   # COCO: car, bus, truck  -> 번호판 읽기 대상
TWO_WHEEL = {1, 3}    # bicycle, motorcycle      -> 주차 대상 (오토바이는 번호판도 읽어봄)
# 차 앞 물체로 이름 붙일 것들 (COCO). 사람은 이름만 붙이고 알림에서는 뺌
OBJECTS = {0: "person", 24: "backpack", 26: "handbag", 28: "suitcase", 56: "chair", 58: "potted plant",
           13: "bench", 11: "stop sign", 9: "traffic light", 39: "bottle", 62: "tv"}


class PlatePipeline:
    def __init__(self, car_model="yolov8n.pt", plate_model=None, ocr_weights=None, device=None, min_conf=0.8, min_plate_w=80):
        # min_conf: 이 확신도 미만이면 형식이 맞아도 '읽기 실패'로 처리
        #   (AI Hub 시험셋 기준 0.8 이면 92% 를 받아들이고 그중 92.5% 정답, 0.9 면 85% / 94.9%)
        self.min_conf = min_conf
        # min_plate_w: 사진 속 번호판 폭(px)이 이보다 작으면 글자가 뭉개져 틀리게 읽을 수 있어 '실패(too_small)'
        #   합성 테스트: 폭 ~130px 40장 중 38장 정답 / 폭 ~46px 은 확신도가 높아도 10장 오독
        #   80 은 그 사이 임시값. 로봇 pt 테스트의 '번호판폭px' 기록을 보고 조정할 것
        self.min_plate_w = min_plate_w
        from ultralytics import YOLO
        from finetune_easyocr import PlateReader
        self.car = YOLO(car_model)
        self.plate = YOLO(plate_model or os.path.join(HERE, "weights", "morse_v11n.pt"))
        self.ocr = PlateReader(ocr_weights or os.path.join(HERE, "weights", "plate_easyocr.pth"), device)

    def _read(self, img, box):
        x1, y1, x2, y2 = box; w, h = x2 - x1, y2 - y1
        tight = img.crop((max(0, x1 - .04 * w), max(0, y1 - .08 * h), x2 + .04 * w, y2 + .08 * h))
        loose = img.crop((max(0, x1 - .25 * w), max(0, y1 - .45 * h), x2 + .25 * w, y2 + .45 * h))
        a, ca = self.ocr(tight); b, cb = self.ocr(loose)
        # 두 가지로 잘라 읽고, 형식에 맞는 쪽을 고름 (둘 다 맞으면 확신도 높은 쪽)
        cands = [(t, c) for t, c in ((a, ca), (b, cb)) if valid(t)]
        if cands:
            t, c = max(cands, key=lambda x: x[1]); return t, c, c >= self.min_conf
        return (a, ca, False) if ca >= cb else (b, cb, False)

    def __call__(self, image, car_conf=0.3, plate_conf=0.25):
        """번호판을 찾은 차만 돌려줌"""
        return [r for r in self.analyze(image, car_conf, plate_conf) if r.get("plate_box")]

    def analyze(self, image, car_conf=0.3, plate_conf=0.25, objects=False):
        """차 전부 돌려줌. 번호판을 못 찾은 차는 plate_box=None, reason='no_plate'
        (번호판이 안 보이는 각도의 차도 위치 판정에는 써야 하므로)
        각 결과의 kind: "vehicle"(차/버스/트럭/오토바이/자전거) / "object"(objects=True 일 때 사람·가방 등)
        자전거는 번호판이 없으니 읽지 않음 (reason='no_plate_type')"""
        img = Image.fromarray(image) if isinstance(image, np.ndarray) else image
        img = img.convert("RGB")
        out = []
        cars = self.car(img, conf=car_conf, verbose=False)[0]
        dets = list(zip(cars.boxes.xyxy.tolist(), cars.boxes.cls.tolist(), cars.boxes.conf.tolist()))
        car_boxes = [(b, int(c), float(p)) for b, c, p in dets if int(c) in VEHICLE or int(c) == 3]
        for b, c, p in dets:
            c = int(c)
            if c == 1 or (objects and c in OBJECTS):
                out.append({"kind": "vehicle" if c == 1 else "object", "car_box": [int(v) for v in b],
                            "car_conf": round(float(p), 3), "car_class": self.car.names.get(c, str(c)),
                            "text": "", "valid": False, "reason": "no_plate_type" if c == 1 else "object",
                            "conf": 0.0, "plate_box": None})
        whole = not car_boxes
        if whole:   # 차로 안 잡히면(너무 가깝거나 각도가 이상) 전체 화면에서 고해상도로 번호판 찾기
            car_boxes = [([0, 0, img.width, img.height], -1, 0.0)]
        for cb, cls, cconf in car_boxes:
            cx1, cy1, cx2, cy2 = [int(v) for v in cb]
            base = {"kind": "vehicle", "car_box": [cx1, cy1, cx2, cy2], "car_conf": round(cconf, 3),
                    "car_class": self.car.names.get(cls, "unknown") if cls >= 0 else "none"}
            car_img = img.crop((cx1, cy1, cx2, cy2))
            ps = self.plate(car_img, conf=plate_conf, verbose=False, imgsz=1280 if whole else 640)[0]
            if not len(ps.boxes):
                if not whole:
                    out.append({**base, "text": "", "valid": False, "reason": "no_plate", "conf": 0.0,
                                "plate_box": None})
                continue
            px1, py1, px2, py2 = ps.boxes.xyxy[ps.boxes.conf.argmax()].tolist()
            pbox = [px1 + cx1, py1 + cy1, px2 + cx1, py2 + cy1]
            text, conf, ok = self._read(img, pbox)
            small = (pbox[2] - pbox[0]) < self.min_plate_w
            reason = "too_small" if small else ("ok" if ok else "unreadable")
            out.append({**base, "text": text, "valid": ok and not small, "reason": reason, "conf": round(conf, 3),
                        "plate_box": [round(v) for v in pbox]})
        return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("image"); ap.add_argument("--save")
    a = ap.parse_args()
    pp = PlatePipeline()
    img = Image.open(a.image).convert("RGB")
    res = pp(img)
    for r in res:
        tag = "OK  " if r["valid"] else ("작음 " if r["reason"] == "too_small" else "실패 ")
        print(tag + f"{r['text']}  conf={r['conf']}  번호판={r['plate_box']}")
    if not res:
        print("번호판 못 찾음")
    if a.save:
        d = ImageDraw.Draw(img)
        for r in res:
            d.rectangle(r["car_box"], outline=(0, 160, 255), width=2)
            d.rectangle(r["plate_box"], outline=(0, 255, 0) if r["valid"] else (255, 0, 0), width=3)
        img.save(a.save); print("저장:", a.save)


if __name__ == "__main__":
    main()
