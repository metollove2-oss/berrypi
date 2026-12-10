#!/usr/bin/env python3
"""check_color.py - 색 정지 확인 (카메라 · 모터 없이 그린 사진으로)  python3 check_color.py"""
import importlib.util
import os

import cv2
import numpy as np

import color_stop as C

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("cv_lab", os.path.join(HERE, "cv_lab", "cv_lab.py"))
lab = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lab)
S = lab.SETTINGS
C.save_params = lambda p: None

ok = fail = 0


def check(name, cond, detail=""):
    global ok, fail
    ok, fail = (ok + 1, fail) if cond else (ok, fail + 1)
    print(f"  [{'통과' if cond else '실패'}] {name}  {detail}")


PINK, SKY = (180, 60, 255), (240, 200, 90)   # BGR (하늘색)


def scene(mark=None, y=150):
    img = np.full((240, 320, 3), 235, np.uint8)
    cv2.line(img, (160, 240), (160, 0), (20, 20, 20), 12)
    if mark:
        cv2.rectangle(img, (145, y), (175, y + 25), PINK if mark == "pink" else SKY, -1)
    return img


P = dict(C.DEFAULTS)
print("1) 색 찾기")
hsv = lambda im: cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
check("핑크 찾음", C.detect(hsv(scene("pink")), P["pk_lo"], P["pk_hi"], P) is not None)
check("하늘색 찾음", C.detect(hsv(scene("sky")), P["sk_lo"], P["sk_hi"], P) is not None)
check("핑크를 하늘색으로 안 봄", C.detect(hsv(scene("pink")), P["sk_lo"], P["sk_hi"], P) is None)
check("하늘색을 핑크로 안 봄", C.detect(hsv(scene("sky")), P["pk_lo"], P["pk_hi"], P) is None)
check("검은 선 · 흰 바닥은 표지 아님", C.detect(hsv(scene()), P["pk_lo"], P["pk_hi"], P) is None
      and C.detect(hsv(scene()), P["sk_lo"], P["sk_hi"], P) is None)
for mark in ("pink", "sky"):
    mask, y0 = lab.make_mask(scene(mark, 170), S["roi_top"], S["thresh"])
    check(f"{mark} 표지는 선(검은색)으로 안 보임", mask[175 - y0:190 - y0, 147:173].mean() < 10)

print("2) 핑크 = 인정 시간 동안 보이면 정지 (아래 검사는 0.5초로 확인, 기본값은 0.1초)")
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
c.update(scene("pink"), True, 4.0, P)
check("기본값 0.1초: 한 프레임만으론 아직", c.mode == "run")
c.update(scene("pink"), True, 4.1, P)
check("기본값 0.1초: 0.1초 계속 보이면 정지", c.mode == "pink")
P = dict(P, pk_time=0.5)
def feed(c, mark, t0, t1, auto=True, p=P, dt=0.05):
    t, out = t0, False
    while t <= t1 + 1e-9:
        out = c.update(scene(mark), auto, t, p)
        t += dt
    return out
c = C.ColorStop()
check("출발 중 표지 없으면 감", not c.update(scene(), True, 0.0, P))
feed(c, "pink", 4.0, 4.3)
check("0.3초만 보이면 아직 안 멈춤", c.mode == "run")
feed(c, "pink", 4.35, 4.6)
check("0.5초 넘게 보이면 정지", c.mode == "pink")
check("핑크가 안 보여도 계속 정지", c.update(scene(), True, 10.0, P))
c.update(scene(), False, 11.0, P)
check("정지 → 1초 넘게 기다렸다 다시 출발하면 감", not c.update(scene("pink"), True, 12.5, P) and c.mode == "run")
check("출발 직후 '지나가는 시간' 동안 핑크 무시", not feed(c, "pink", 12.55, 13.4))
feed(c, "pink", 15.6, 16.2)
check("지나가는 시간이 끝난 뒤 다시 0.5초 핑크면 정지", c.mode == "pink")
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
for i in range(6):                                     # 0.2초 보이고 0.3초 안 보이고 반복
    feed(c, "pink", 4 + i * 0.5, 4.2 + i * 0.5)
    feed(c, None, 4.25 + i * 0.5, 4.45 + i * 0.5)
check("잠깐씩 스치는 핑크빛에는 안 멈춤", c.mode == "run")
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
feed(c, "pink", 4.0, 4.6)
c.update(scene("pink"), False, 4.65, P)
check("웹 신호가 잠깐(0.5초) 끊겨도 핑크 정지 유지", c.update(scene("pink"), True, 5.0, P) and c.mode == "pink")
c2 = C.ColorStop()
c2.update(scene(), True, 0.0, P)
c2.update(scene(), False, 5.0, P)
c2.update(scene(), True, 5.4, P)
feed(c2, "pink", 5.5, 6.1)
check("잠깐 끊긴 뒤에도 표지를 무시하지 않음", c2.mode == "pink")
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
feed(c, "pink", 4.0, 4.3, p=dict(P, pk_time=0.2))
check("핑크 인정 시간 값 적용 (0.2초)", c.mode == "pink")

P = dict(C.DEFAULTS)
print("3) 하늘색 = 대기 후 출발")
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
c.update(scene("sky"), True, 4.0, P)
check("하늘색 보면 대기", c.update(scene("sky"), True, 4.05, P) and c.mode == "sky")
check("대기 중 (2초 뒤)", c.update(scene("sky"), True, 6.0, P), f"남은 {c.left():.1f}초")
check("5초 지나면 출발 (하늘색이 보여도)", not c.update(scene("sky"), True, 9.1, P))
check("출발 뒤 지나가는 동안 하늘색 무시", not c.update(scene("sky"), True, 10.0, P))
c.update(scene("sky"), True, 12.5, P)
check("다음 하늘색에서 다시 대기", c.update(scene("sky"), True, 12.55, P))
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
for t in (4.0, 4.05):
    c.update(scene("sky"), True, t, dict(P, wait=2))
check("대기 시간 값 적용 (2초)", not c.update(scene(), True, 6.1, dict(P, wait=2)))

print("4) 기타")
c = C.ColorStop()
feed(c, "pink", 4.0, 4.8, auto=False)
check("정지 상태(출발 안 함)에선 반응 안 함", c.mode == "run")
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
feed(c, "pink", 4.0, 4.8, p=dict(P, on=0))
check("사용 끄면 반응 안 함", c.mode == "run")
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
t = 4.0
while t < 4.8:
    c.update(scene("pink", 30), True, t, dict(P, near=0.6)); t += 0.05
check("'가까움'을 올리면 먼 표지엔 아직 안 멈춤", c.mode == "run")
p = dict(C.DEFAULTS)
check("웹 값 범위 제한", C.apply_web(p, {"wait": 99, "near": -1, "x": 3}) and p["wait"] == 30 and p["near"] == 0)
check("패널 HTML", "색 정지" in C.panel_html(p) and "__CS__" not in C.panel_html(p))
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
for t in (4.0, 4.05):
    c.update(scene("sky"), True, t, P)
check("화면 표시 오류 없음", C.draw_color(np.zeros((240, 640, 3), np.uint8), c) is not None and "SKY" in c.note())

print(f"\n통과 {ok} / 실패 {fail}")
