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


PINK, YELLOW = (180, 60, 255), (40, 220, 245)   # BGR


def scene(mark=None, y=150):
    img = np.full((240, 320, 3), 235, np.uint8)
    cv2.line(img, (160, 240), (160, 0), (20, 20, 20), 12)
    if mark:
        cv2.rectangle(img, (145, y), (175, y + 25), PINK if mark == "pink" else YELLOW, -1)
    return img


P = dict(C.DEFAULTS)
print("1) 색 찾기")
hsv = lambda im: cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
check("핑크 찾음", C.detect(hsv(scene("pink")), P["pk_lo"], P["pk_hi"], P) is not None)
check("노란색 찾음", C.detect(hsv(scene("yellow")), P["ye_lo"], P["ye_hi"], P) is not None)
check("핑크를 노란색으로 안 봄", C.detect(hsv(scene("pink")), P["ye_lo"], P["ye_hi"], P) is None)
check("노란색을 핑크로 안 봄", C.detect(hsv(scene("yellow")), P["pk_lo"], P["pk_hi"], P) is None)
check("검은 선 · 흰 바닥은 표지 아님", C.detect(hsv(scene()), P["pk_lo"], P["pk_hi"], P) is None
      and C.detect(hsv(scene()), P["ye_lo"], P["ye_hi"], P) is None)
for mark in ("pink", "yellow"):
    mask, y0 = lab.make_mask(scene(mark, 170), S["roi_top"], S["thresh"])
    check(f"{mark} 표지는 선(검은색)으로 안 보임", mask[175 - y0:190 - y0, 147:173].mean() < 10)

print("2) 핑크 = 정지")
c = C.ColorStop()
check("출발 중 표지 없으면 감", not c.update(scene(), True, 0.0, P))
c.update(scene("pink"), True, 4.0, P)
check("한 프레임만 보이면 아직 (잡음 무시)", c.mode == "run")
check("두 프레임 보이면 정지", c.update(scene("pink"), True, 4.05, P) and c.mode == "pink")
check("핑크가 안 보여도 계속 정지", c.update(scene(), True, 10.0, P))
c.update(scene(), False, 11.0, P)
check("정지 → 다시 출발하면 감", not c.update(scene("pink"), True, 12.5, P) and c.mode == "run")
check("출발 직후 '지나가는 시간' 동안 핑크 무시", not c.update(scene("pink"), True, 13.0, P))
c.update(scene("pink"), True, 16.0, P)
check("지나가는 시간이 끝난 뒤 다시 핑크면 정지", c.update(scene("pink"), True, 16.05, P))

c = C.ColorStop()
c.update(scene(), True, 0.0, P)
for t in (4.0, 4.05):
    c.update(scene("pink"), True, t, P)
c.update(scene("pink"), False, 4.6, P)
check("웹 신호가 잠깐(0.5초) 끊겨도 핑크 정지 유지", c.update(scene("pink"), True, 5.0, P) and c.mode == "pink")
c2 = C.ColorStop()
c2.update(scene(), True, 0.0, P)
c2.update(scene(), False, 5.0, P)
c2.update(scene(), True, 5.4, P)
for t in (5.5, 5.55):
    c2.update(scene("pink"), True, t, P)
check("잠깐 끊긴 뒤에도 표지를 무시하지 않음", c2.mode == "pink")

print("3) 노란색 = 대기 후 출발")
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
c.update(scene("yellow"), True, 4.0, P)
check("노란색 보면 대기", c.update(scene("yellow"), True, 4.05, P) and c.mode == "yellow")
check("대기 중 (2초 뒤)", c.update(scene("yellow"), True, 6.0, P), f"남은 {c.left():.1f}초")
check("5초 지나면 출발 (노란색이 보여도)", not c.update(scene("yellow"), True, 9.1, P))
check("출발 뒤 지나가는 동안 노란색 무시", not c.update(scene("yellow"), True, 10.0, P))
c.update(scene("yellow"), True, 12.5, P)
check("다음 노란색에서 다시 대기", c.update(scene("yellow"), True, 12.55, P))
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
for t in (4.0, 4.05):
    c.update(scene("yellow"), True, t, dict(P, wait=2))
check("대기 시간 값 적용 (2초)", not c.update(scene(), True, 6.1, dict(P, wait=2)))

print("4) 기타")
c = C.ColorStop()
for t in (4.0, 4.05):
    c.update(scene("pink"), False, t, P)
check("정지 상태(출발 안 함)에선 반응 안 함", c.mode == "run")
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
for t in (4.0, 4.05):
    c.update(scene("pink"), True, t, dict(P, on=0))
check("사용 끄면 반응 안 함", c.mode == "run")
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
for t in (4.0, 4.05):
    c.update(scene("pink", 30), True, t, dict(P, near=0.6))
check("'가까움'을 올리면 먼 표지엔 아직 안 멈춤", c.mode == "run")
p = dict(C.DEFAULTS)
check("웹 값 범위 제한", C.apply_web(p, {"wait": 99, "near": -1, "x": 3}) and p["wait"] == 30 and p["near"] == 0)
check("패널 HTML", "색 정지" in C.panel_html(p) and "__CS__" not in C.panel_html(p))
c = C.ColorStop()
c.update(scene(), True, 0.0, P)
for t in (4.0, 4.05):
    c.update(scene("yellow"), True, t, P)
check("화면 표시 오류 없음", C.draw_color(np.zeros((240, 640, 3), np.uint8), c) is not None and "YELLOW" in c.note())

print(f"\n통과 {ok} / 실패 {fail}")
