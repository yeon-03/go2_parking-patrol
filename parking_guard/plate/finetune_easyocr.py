#!/usr/bin/env python3
"""
finetune_easyocr.py — EasyOCR 한국어 인식 모델(korean_g2)을 번호판 데이터로 추가 학습

이미 한글을 읽을 줄 아는 모델에서 시작하므로 처음부터 학습하는 것보다 빨리 좋아진다.

  python3 finetune_easyocr.py train --img <이미지폴더> --lbl <라벨폴더> --out plate_easyocr.pth [--epochs 5] [--init 이전가중치.pth]
  python3 finetune_easyocr.py eval  --weights plate_easyocr.pth --img ... --lbl ...

코드에서 사용:
  from finetune_easyocr import PlateReader
  r = PlateReader("plate_easyocr.pth");  text, conf = r(번호판_잘라낸_이미지)
"""
import argparse, os, random, sys, time

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plate_ocr import load_items, split_by_plate, augment, valid  # 데이터 읽기/분할/변형은 공용

IMG_H, IMG_W = 64, 256


def build(device):
    import easyocr
    rd = easyocr.Reader(["ko"], gpu=device != "cpu", quantize=False, verbose=False)
    m = rd.recognizer
    if isinstance(m, nn.DataParallel):
        m = m.module
    return m.to(device), rd.converter


def to_tensor(img):
    """EasyOCR 와 같은 전처리: 흑백, 높이 64 로 비율 유지 리사이즈, 오른쪽 패딩, [-1,1]"""
    if isinstance(img, np.ndarray):
        img = Image.fromarray(img)
    img = img.convert("L")
    w, h = img.size
    nw = min(IMG_W, max(8, int(round(IMG_H * w / h))))
    img = img.resize((nw, IMG_H), Image.BICUBIC)
    a = (np.asarray(img, dtype=np.float32) / 255.0 - 0.5) / 0.5
    out = np.empty((IMG_H, IMG_W), np.float32)
    out[:, :nw] = a
    out[:, nw:] = a[:, -1:]          # 마지막 열로 채움 (EasyOCR 방식)
    return torch.from_numpy(out)[None]


class DS(torch.utils.data.Dataset):
    def __init__(self, items, train):
        self.items, self.train, self.cache = items, train, {}

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        f, v = self.items[i]
        im = self.cache.get(f)
        if im is None:
            im = Image.open(f).convert("L"); self.cache[f] = im
        if self.train:
            im = augment(im)
        return to_tensor(im), v


def collate(b):
    x, v = zip(*b)
    return torch.stack(x), list(v)


def greedy(preds, conv):
    p = preds.softmax(-1)
    conf, idx = p.max(-1)
    res = []
    for b in range(idx.shape[0]):
        prev, s, cs = 0, [], []
        for t, k in enumerate(idx[b].tolist()):
            if k != 0 and k != prev:
                s.append(conv.character[k]); cs.append(conf[b, t].item())
            prev = k
        res.append(("".join(s).replace(" ", ""), float(np.prod(cs)) if cs else 0.0))
    return res


def evaluate(m, conv, items, dev, bs=64):
    dl = torch.utils.data.DataLoader(DS(items, False), bs, collate_fn=collate)
    m.eval(); ok = fmt = n = 0; cat = {"일반": [0, 0], "지역(노란·두줄)": [0, 0]}
    with torch.no_grad():
        for x, vs in dl:
            for (pred, _), v in zip(greedy(m(x.to(dev), None).cpu(), conv), vs):
                n += 1; ok += pred == v; fmt += valid(pred)
                k = "일반" if v[0].isdigit() else "지역(노란·두줄)"
                cat[k][0] += pred == v; cat[k][1] += 1
    return {"완전일치%": round(100 * ok / max(1, n), 2), "형식맞음%": round(100 * fmt / max(1, n), 1),
            **{k + "%": round(100 * a / max(1, b), 2) for k, (a, b) in cat.items()}, "n": n}


def train(a):
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    m, conv = build(dev)
    if a.init:
        m.load_state_dict(torch.load(a.init, map_location=dev)); print("이어서 학습:", a.init, flush=True)
    items = [it for it in load_items(a.img, a.lbl) if all(c in conv.dict for c in it[1])]
    if a.val_img:
        tr, va = items, [it for it in load_items(a.val_img, a.val_lbl) if all(c in conv.dict for c in it[1])]
    else:
        tr, va = split_by_plate(items, 0.1)
    if a.limit:
        tr = tr[: a.limit]
    if a.val_limit:
        va = va[: a.val_limit]
    print(f"학습 {len(tr)} / 검증 {len(va)} / 장치 {dev}", flush=True)
    r = evaluate(m, conv, va, dev); print("학습 전(원래 EasyOCR):", r, flush=True)
    opt = torch.optim.Adam(m.parameters(), lr=a.lr)
    dl = torch.utils.data.DataLoader(DS(tr, True), a.bs, shuffle=True, collate_fn=collate, drop_last=True,
                                     num_workers=a.workers)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=a.epochs * len(dl), eta_min=a.lr * 0.05)
    ctc = nn.CTCLoss(blank=0, zero_infinity=True)
    best = r["완전일치%"]; torch.save(m.state_dict(), a.out)
    for ep in range(1, a.epochs + 1):
        m.train(); t0 = time.time(); tot = 0
        for x, vs in dl:
            y, yl = conv.encode(vs)
            lp = m(x.to(dev), None).log_softmax(-1).permute(1, 0, 2)
            il = torch.full((x.shape[0],), lp.shape[0], dtype=torch.long)
            loss = ctc(lp, y.long(), il, yl.long())
            opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(m.parameters(), 5); opt.step(); sched.step()
            tot += loss.item()
        r = evaluate(m, conv, va, dev)
        print(f"epoch {ep} loss {tot / len(dl):.3f} 검증 {r} ({time.time() - t0:.0f}s)", flush=True)
        if r["완전일치%"] > best:
            best = r["완전일치%"]; torch.save(m.state_dict(), a.out)
    print(f"최고 검증 완전일치 {best}% -> {a.out}")


class PlateReader:
    """constrained=True: 번호판 형식(지역?+숫자2~3+번호판 한글+숫자4)에 맞는 답만 고름 (plate_decode.py)
    형식에 맞는 답이 없으면 그냥 읽은 값(greedy)을 돌려줌 -> 호출하는 쪽에서 valid() 로 실패 처리"""

    def __init__(self, weights, device=None, constrained=True):
        self.dev = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.m, self.conv = build(self.dev)
        self.m.load_state_dict(torch.load(weights, map_location=self.dev)); self.m.eval()
        self.constrained = constrained

    @torch.no_grad()
    def __call__(self, img):
        out = self.m(to_tensor(img)[None].to(self.dev), None).cpu()
        if self.constrained:
            from plate_decode import constrained_decode
            text, conf = constrained_decode(out[0].log_softmax(-1).numpy(), self.conv.character)
            if text:
                return text, conf
        return greedy(out, self.conv)[0]


def main():
    ap = argparse.ArgumentParser(); sp = ap.add_subparsers(dest="cmd", required=True)
    t = sp.add_parser("train")
    t.add_argument("--img", required=True); t.add_argument("--lbl", required=True)
    t.add_argument("--val_img"); t.add_argument("--val_lbl")
    t.add_argument("--out", default="plate_easyocr.pth"); t.add_argument("--epochs", type=int, default=5)
    t.add_argument("--bs", type=int, default=32); t.add_argument("--lr", type=float, default=1e-4)
    t.add_argument("--workers", type=int, default=0)
    t.add_argument("--limit", type=int, default=0); t.add_argument("--val_limit", type=int, default=0)
    t.add_argument("--init", help="이전에 학습한 가중치에서 이어서 학습")
    e = sp.add_parser("eval")
    e.add_argument("--weights", required=True); e.add_argument("--img", required=True); e.add_argument("--lbl", required=True)
    a = ap.parse_args()
    if a.cmd == "train":
        train(a)
    else:
        dev = "cuda" if torch.cuda.is_available() else "cpu"
        m, conv = build(dev); m.load_state_dict(torch.load(a.weights, map_location=dev))
        items = [it for it in load_items(a.img, a.lbl) if all(c in conv.dict for c in it[1])]
        print(evaluate(m, conv, items, dev))


if __name__ == "__main__":
    main()
