#!/usr/bin/env python3
"""
plate_ocr.py — 한국 번호판 글자 인식(OCR) 학습/평가/사용

AI Hub '자동차 차종/연식/번호판 인식용 영상'의 번호판 OCR 데이터로 학습한다.
  이미지: 번호판 주변을 잘라낸 jpg,  라벨: {"imagePath": "...jpg", "value": "경기37바5835"}

모델: CRNN + CTC
  - 기본(--rows 1): 한 줄로 읽는다. 빨리 학습된다. 두 줄 번호판(경기71 / 아1624)은 약하다
  - --rows 2: 위 줄 -> 아래 줄 순서로 읽어서 두 줄 번호판도 처리. 학습 초반 정체가 길다(GPU 권장)
  - 지역명(경기, 서울, 인천 ...)은 글자 2개가 아니라 토큰 1개로 다룬다 (작게 붙어 있어서)

사용법
  # 1) 학습 (GPU 있으면 자동 사용)
  python3 plate_ocr.py train --img <이미지폴더> --lbl <라벨폴더> [--val_img ... --val_lbl ...] --out plate_ocr.pt
  #    --val 을 안 주면 학습 데이터의 10% 를 번호판 번호 기준으로 떼어 검증에 씀
  # 2) 평가
  python3 plate_ocr.py eval --model plate_ocr.pt --img <이미지폴더> --lbl <라벨폴더>
  # 3) 코드에서 사용
  from plate_ocr import PlateOCR;  ocr = PlateOCR("plate_ocr.pt");  text, conf = ocr(numpy_bgr_or_rgb_image)
"""
import argparse, glob, json, os, random, re, time

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from PIL import Image, ImageEnhance, ImageFilter

H, W = 48, 160
REGIONS = ["서울", "부산", "대구", "인천", "광주", "대전", "울산", "세종", "경기",
           "강원", "충북", "충남", "전북", "전남", "경북", "경남", "제주"]
PAT = re.compile(rf"({'|'.join(REGIONS)})?(\d{{2,3}})([가-힣])(\d{{4}})")


def valid(text):
    """한국 번호판 형식인지 (지역명 선택 + 숫자 2~3 + 한글 1 + 숫자 4)"""
    return PAT.fullmatch(text) is not None


def tokenize(text):
    m = PAT.fullmatch(text)
    if not m:
        return None
    toks = [m.group(1)] if m.group(1) else []
    return toks + list(m.group(2)) + [m.group(3)] + list(m.group(4))


# ---------------- 데이터 ----------------
def load_items(img_dir, lbl_dir):
    items = []
    for p in glob.glob(os.path.join(lbl_dir, "**", "*.json"), recursive=True):
        try:
            j = json.load(open(p, encoding="utf-8"))
        except Exception:
            continue
        v = j.get("value", "").replace(" ", "")
        f = os.path.join(os.path.dirname(p) if not img_dir else img_dir, j.get("imagePath", ""))
        if not os.path.exists(f):
            hits = glob.glob(os.path.join(img_dir, "**", j.get("imagePath", "")), recursive=True)
            if not hits:
                continue
            f = hits[0]
        if tokenize(v):
            items.append((f, v))
    return items


def to_gray(img):
    if isinstance(img, np.ndarray):
        img = Image.fromarray(img)
    return img.convert("L")


def augment(im):
    w, h = im.size
    # 자르기 흔들기 (검출 박스가 조금 크거나 작게 잡히는 상황)
    dx1, dx2 = [int(w * random.uniform(-0.06, 0.08)) for _ in range(2)]
    dy1, dy2 = [int(h * random.uniform(-0.08, 0.10)) for _ in range(2)]
    im = im.crop((dx1, dy1, w - dx2, h - dy2))
    if random.random() < 0.5:
        im = im.rotate(random.uniform(-5, 5), resample=Image.BILINEAR, expand=False, fillcolor=128)
    im = ImageEnhance.Brightness(im).enhance(random.uniform(0.5, 1.5))
    im = ImageEnhance.Contrast(im).enhance(random.uniform(0.5, 1.6))
    if random.random() < 0.3:
        im = im.filter(ImageFilter.GaussianBlur(random.uniform(0.3, 1.5)))
    if random.random() < 0.3:  # 저해상도 (멀리서 찍은 번호판)
        s = random.uniform(0.25, 0.6)
        im = im.resize((max(8, int(im.width * s)), max(4, int(im.height * s)))).resize(im.size)
    return im


def prep(im):
    im = im.resize((W, H), Image.BILINEAR)
    a = np.asarray(im, dtype=np.float32) / 255.0
    return (a - 0.5) / 0.5


class DS(torch.utils.data.Dataset):
    def __init__(self, items, vocab, train):
        self.items, self.vocab, self.train = items, vocab, train
        self.cache = {}

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        f, v = self.items[i]
        im = self.cache.get(f)
        if im is None:
            im = to_gray(Image.open(f))
            if len(self.cache) < 200000:
                self.cache[f] = im
        if self.train:
            im = augment(im)
        x = torch.from_numpy(prep(im))[None]
        y = torch.tensor([self.vocab[t] for t in tokenize(v)], dtype=torch.long)
        return x, y, v


def collate(b):
    xs, ys, vs = zip(*b)
    return torch.stack(xs), torch.cat(ys), torch.tensor([len(y) for y in ys]), list(vs)


# ---------------- 모델 ----------------
def block(i, o):
    return nn.Sequential(nn.Conv2d(i, o, 3, 1, 1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True))


class CRNN(nn.Module):
    """가벼운 CRNN. 입력 1x48x160 -> 특징 rows줄 x 40칸.
    rows=1 (기본): 빨리 학습됨. 두 줄 번호판은 약함
    rows=2: 위 줄 40칸 + 아래 줄 40칸으로 읽어 두 줄 번호판도 처리. 학습 초반 정체가 길어 GPU 에서 오래 돌려야 함"""

    def __init__(self, n_cls, rows=1):
        super().__init__()
        self.rows = rows
        self.cnn = nn.Sequential(
            block(1, 32), nn.MaxPool2d(2),                            # 24 x 80
            block(32, 64), nn.MaxPool2d(2),                           # 12 x 40
            block(64, 128), block(128, 128), nn.MaxPool2d((2, 1)),    # 6 x 40
            block(128, 192),
        )
        self.pool = nn.AdaptiveAvgPool2d((rows, None))                # rows=1: 한 줄로 읽기 / rows=2: 위 줄 -> 아래 줄
        self.rnn = nn.LSTM(192, 128, bidirectional=True, batch_first=True)
        self.fc = nn.Linear(256, n_cls)

    def forward(self, x):
        f = self.pool(self.cnn(x))            # B, C, 2, 40
        B, C, h, w = f.shape
        f = f.permute(0, 2, 3, 1).reshape(B, h * w, C)   # 위 줄 40칸 다음 아래 줄 40칸
        f, _ = self.rnn(f)
        return self.fc(f)                     # B, T, n_cls


def decode(logits, itos):
    p = logits.softmax(-1)
    conf, idx = p.max(-1)
    outs = []
    for b in range(idx.shape[0]):
        prev, toks, cs = 0, [], []
        for t, k in enumerate(idx[b].tolist()):
            if k != 0 and k != prev:
                toks.append(itos[k]); cs.append(conf[b, t].item())
            prev = k
        outs.append(("".join(toks), float(np.prod(cs)) if cs else 0.0))
    return outs


# ---------------- 학습 / 평가 ----------------
def split_by_plate(items, ratio, seed=0):
    keys = sorted({v for _, v in items}); random.Random(seed).shuffle(keys)
    val_keys = set(keys[: int(len(keys) * ratio)])
    return [it for it in items if it[1] not in val_keys], [it for it in items if it[1] in val_keys]


def evaluate(model, items, vocab, itos, dev, bs=128):
    dl = torch.utils.data.DataLoader(DS(items, vocab, False), bs, shuffle=False, collate_fn=collate, num_workers=0)
    model.eval(); ok = okfmt = n = 0; cat = {"일반": [0, 0], "지역(노란·두줄)": [0, 0]}
    with torch.no_grad():
        for x, _, _, vs in dl:
            for (pred, c), v in zip(decode(model(x.to(dev)).cpu(), itos), vs):
                n += 1; ok += pred == v; okfmt += valid(pred)
                k = "일반" if v[0].isdigit() else "지역(노란·두줄)"
                cat[k][0] += pred == v; cat[k][1] += 1
    return {"완전일치%": round(100 * ok / max(1, n), 2), "형식맞음%": round(100 * okfmt / max(1, n), 1),
            **{k + "%": round(100 * a / max(1, b), 2) for k, (a, b) in cat.items()}, "n": n}


def train(a):
    items = load_items(a.img, a.lbl)
    if a.val_img:
        tr, va = items, load_items(a.val_img, a.val_lbl)
    else:
        tr, va = split_by_plate(items, 0.1)
    if a.limit:
        tr = tr[: a.limit]
    toks = sorted({t for _, v in tr + va for t in tokenize(v)})
    itos = ["<blank>"] + toks
    vocab = {t: i for i, t in enumerate(itos)}
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    print(f"학습 {len(tr)} / 검증 {len(va)} / 토큰 {len(toks)} / 장치 {dev}", flush=True)
    model = CRNN(len(itos), a.rows).to(dev)
    opt = torch.optim.Adam(model.parameters(), lr=a.lr)
    ds_tr = DS(tr, vocab, True)
    dl = torch.utils.data.DataLoader(ds_tr, a.bs, shuffle=True, collate_fn=collate,
                                     num_workers=0, drop_last=True)
    # 처음부터 높은 학습률 -> 뒤쪽에서 천천히 낮춤 (CTC 초반 정체를 빨리 벗어나게)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=a.epochs * len(dl), eta_min=a.lr * 0.02)
    ctc = nn.CTCLoss(blank=0, zero_infinity=True)
    best = -1
    for ep in range(1, a.epochs + 1):
        model.train(); t0 = time.time(); tot = 0
        ds_tr.train = ep > a.aug_start          # 처음 몇 epoch 은 변형 없이 (글자 읽는 법부터)
        for x, y, yl, _ in dl:
            x = x.to(dev)
            lp = model(x).log_softmax(-1).permute(1, 0, 2)   # T,B,C
            il = torch.full((x.shape[0],), lp.shape[0], dtype=torch.long)
            loss = ctc(lp, y, il, yl)
            opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(model.parameters(), 5); opt.step(); sched.step()
            tot += loss.item()
        r = evaluate(model, va, vocab, itos, dev)
        print(f"epoch {ep:2d} loss {tot / len(dl):.3f}  검증 {r}  ({time.time() - t0:.0f}s)", flush=True)
        if r["완전일치%"] > best:
            best = r["완전일치%"]
            torch.save({"state": model.state_dict(), "itos": itos, "rows": a.rows}, a.out)
    print(f"최고 검증 완전일치 {best}% -> {a.out}")


class PlateOCR:
    """학습된 모델로 번호판 이미지(잘라낸 것) 읽기"""

    def __init__(self, path, device=None):
        ck = torch.load(path, map_location="cpu")
        self.itos = ck["itos"]
        self.dev = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.m = CRNN(len(self.itos), ck.get("rows", 1)).to(self.dev).eval()
        self.m.load_state_dict(ck["state"])

    @torch.no_grad()
    def __call__(self, img):
        x = torch.from_numpy(prep(to_gray(img)))[None, None].to(self.dev)
        text, conf = decode(self.m(x).cpu(), self.itos)[0]
        return text, conf


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    t = sp.add_parser("train")
    t.add_argument("--img", required=True); t.add_argument("--lbl", required=True)
    t.add_argument("--val_img"); t.add_argument("--val_lbl")
    t.add_argument("--out", default="plate_ocr.pt"); t.add_argument("--epochs", type=int, default=30)
    t.add_argument("--bs", type=int, default=64); t.add_argument("--lr", type=float, default=3e-3)
    t.add_argument("--workers", type=int, default=4); t.add_argument("--limit", type=int, default=0)
    t.add_argument("--rows", type=int, default=1, choices=[1, 2])
    t.add_argument("--aug_start", type=int, default=2, help="이 epoch 까지는 데이터 변형 없이 학습")
    e = sp.add_parser("eval")
    e.add_argument("--model", required=True); e.add_argument("--img", required=True); e.add_argument("--lbl", required=True)
    a = ap.parse_args()
    if a.cmd == "train":
        train(a)
    else:
        ck = torch.load(a.model, map_location="cpu"); itos = ck["itos"]; vocab = {t: i for i, t in enumerate(itos)}
        m = CRNN(len(itos), ck.get("rows", 1)); m.load_state_dict(ck["state"])
        items = [it for it in load_items(a.img, a.lbl) if all(t in vocab for t in tokenize(it[1]))]
        print(evaluate(m, items, vocab, itos, "cpu"))


if __name__ == "__main__":
    main()
