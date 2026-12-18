"""알림 메일 보내기 (파이썬 기본 기능 smtplib·email 만 씀, 추가 설치 없음).

설정 파일 (기본 ~/.parking_guard_mail, 본인만 읽기 chmod 600) — 한 줄에 하나씩 '이름=값':
    host=smtp.naver.com
    port=587
    user=보내는네이버아이디@naver.com
    password=네이버 비밀번호 (2단계 인증을 쓰면 '애플리케이션 비밀번호')
    to=받는주소@gmail.com            (여러 명이면 쉼표로)
네이버는 메일 환경설정 → POP3/IMAP 설정에서 'POP3/SMTP 사용'을 켜야 보낼 수 있음.
비밀번호는 어디에도 출력하지 않음.
"""
import os
import smtplib
import ssl
from email.message import EmailMessage
from email.utils import formataddr

NEED = ("host", "user", "password", "to")


def load(path):
    """설정 읽기 → (cfg dict 또는 None, 이유). 값이 비었거나 파일이 없으면 None."""
    p = os.path.expanduser(path or "")
    if not p or not os.path.exists(p):
        return None, "설정 파일 없음"
    cfg = {}
    for line in open(p, encoding="utf-8"):
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        k, v = line.split("=", 1); cfg[k.strip().lower()] = v.strip()
    miss = [k for k in NEED if not cfg.get(k)]
    if miss:
        return None, "설정 빠짐: " + ", ".join(miss)
    cfg["port"] = int(cfg.get("port") or 587)
    if "gmail" in cfg["host"]:
        cfg["password"] = cfg["password"].replace(" ", "")      # Gmail 앱 비밀번호는 4글자씩 띄어서 보여 줌 → 붙여서 씀
    return cfg, ""


def build(cfg, subject, body, jpg_path="", html=""):
    """메일 만들기. html 을 주면 보기 좋은 표 형식(본문 안에 사진)으로, 글자만 보는 프로그램에는 body 가 보임. 사진은 첨부로도 붙음."""
    m = EmailMessage()
    m["From"] = formataddr(("주차장 순찰 로봇", cfg["user"])); m["To"] = cfg["to"]; m["Subject"] = subject
    m.set_content(body)
    jpg = None
    if jpg_path and os.path.exists(jpg_path):
        with open(jpg_path, "rb") as f:
            jpg = f.read()
    if html:
        m.add_alternative(html, subtype="html")
        if jpg:
            m.get_payload()[1].add_related(jpg, maintype="image", subtype="jpeg", cid="<photo>")
    if jpg:
        m.add_attachment(jpg, maintype="image", subtype="jpeg", filename=os.path.basename(jpg_path))
    return m


def report_html(title, rows, color="#c8102e", has_photo=False, note=""):
    """알림 메일 본문: 색 띠 제목 + 항목 표 + 사진. rows = [(항목, 값), ...]"""
    esc = lambda t: str(t).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    tr = "".join(f'<tr><td style="padding:9px 14px;border-bottom:1px solid #e6e8eb;color:#5b6470;white-space:nowrap;width:96px">{esc(k)}</td>'
                 f'<td style="padding:9px 14px;border-bottom:1px solid #e6e8eb;color:#15181d;font-weight:600">{esc(v)}</td></tr>' for k, v in rows)
    photo = ('<div style="padding:16px 20px 4px"><div style="font-size:13px;color:#5b6470;margin-bottom:8px">현장 사진 (로봇 전방 카메라)</div>'
             '<img src="cid:photo" alt="현장 사진" style="width:100%;max-width:560px;border-radius:8px;border:1px solid #e6e8eb"></div>') if has_photo else ""
    return (f'<div style="font-family:Apple SD Gothic Neo,Malgun Gothic,sans-serif;background:#f3f4f6;padding:20px">'
            f'<div style="max-width:600px;margin:0 auto;background:#fff;border-radius:12px;overflow:hidden;border:1px solid #e6e8eb">'
            f'<div style="background:{color};color:#fff;padding:16px 20px"><div style="font-size:12px;opacity:.9">주차장 순찰 알림</div>'
            f'<div style="font-size:20px;font-weight:700;margin-top:4px">{esc(title)}</div></div>'
            f'<table style="width:100%;border-collapse:collapse;font-size:14px">{tr}</table>{photo}'
            + (f'<div style="padding:12px 20px;font-size:13px;color:#15181d">{esc(note)}</div>' if note else "")
            + '<div style="padding:12px 20px 16px;font-size:12px;color:#8a929c">Go2 주차장 순찰 로봇이 자동으로 보낸 메일입니다.</div></div></div>')


def send(cfg, subject, body, jpg_path="", timeout=15.0, html=""):
    """보내기 → (성공 여부, 설명). 실패해도 예외를 밖으로 내지 않음 (순찰에 영향 없게)."""
    try:
        m = build(cfg, subject, body, jpg_path, html)
        ctx = ssl.create_default_context()
        if cfg["port"] == 465:
            s = smtplib.SMTP_SSL(cfg["host"], 465, timeout=timeout, context=ctx)
        else:
            s = smtplib.SMTP(cfg["host"], cfg["port"], timeout=timeout); s.starttls(context=ctx)
        try:
            s.login(cfg["user"], cfg["password"])
            s.send_message(m)
        finally:
            try: s.quit()
            except Exception: pass
        return True, "보냄 → " + cfg["to"]
    except smtplib.SMTPAuthenticationError:
        return False, "로그인 실패 (아이디·비밀번호, 네이버 'POP3/SMTP 사용' 설정 확인)"
    except Exception as e:
        return False, f"실패: {type(e).__name__}"
