#!/usr/bin/env python3
"""check_avoid.py - 핑크 회피 확인 (카메라 · 모터 없이 그린 갈림길 사진으로)  python3 check_avoid.py"""
import importlib.util
import os

import cv2
import numpy as np

import avoid as A

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("cv_lab", os.path.join(HERE, "cv_lab", "cv_lab.py"))
lab = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lab)
S = lab.SETTINGS
A.save_params = lambda p: None

ok = fail = 0


def check(name, cond, detail=""):
    global ok, fail
    ok, fail = (ok + 1, fail) if cond else (ok, fail + 1)
    print(f"  [{'통과' if cond else '실패'}] {name}  {detail}")


PINK = (180, 60, 255)   # BGR (핑크 테이프 비슷한 색)


def scene(kind, pink=None, fy=235):
    """320x240 흰 바닥 + 검은 선. kind: 'Y' 양쪽 갈래 · 'T' 가로선 · 'I' 직선. pink: 'left' / 'right' / 'center' / None
    fy: 갈림길이 갈라지는 높이 (240 = 차 바로 앞, 갈래가 살펴보는 띠에 들어온 상태)"""
    img = np.full((240, 320, 3), 235, np.uint8)
    if kind == "I":
        cv2.line(img, (160, 240), (160, 0), (20, 20, 20), 12)
    elif kind == "Y":
        cv2.line(img, (160, 240), (160, fy), (20, 20, 20), 12)
        cv2.line(img, (160, fy), (160 - 130, fy - 130), (20, 20, 20), 12)
        cv2.line(img, (160, fy), (160 + 130, fy - 130), (20, 20, 20), 12)
    elif kind == "R":                                   # 직진 길 + 오른쪽 갈래 (ㅏ자)
        cv2.line(img, (160, 240), (160, 0), (20, 20, 20), 12)
        cv2.line(img, (160, 187), (320, 187), (20, 20, 20), 12)
    elif kind == "T":
        cv2.line(img, (160, 240), (160, 187), (20, 20, 20), 12)
        cv2.line(img, (0, 187), (320, 187), (20, 20, 20), 12)
    if pink == "left":
        cv2.rectangle(img, (40, 200), (75, 230), PINK, -1)
    elif pink == "right":
        cv2.rectangle(img, (245, 200), (280, 230), PINK, -1)
    elif pink == "center":
        cv2.rectangle(img, (145, 140), (175, 170), PINK, -1)
    elif pink == "top":                                  # 잘라낸 위쪽에만 보이는 핑크
        cv2.rectangle(img, (148, 40), (172, 70), PINK, -1)
    elif pink == "far":                                  # 멀리 있는 (다음 갈림길) 핑크
        cv2.rectangle(img, (60, 110), (90, 128), PINK, -1)
    return img


def run(img, av, now, p):
    mask, y0 = lab.make_mask(img, S["roi_top"], S["thresh"])
    x = lab.find_line_x(mask, S["look"])
    x0 = x
    if av.update(img, x, img.shape[1], now, p, mask) and x is not None:
        mask, x = av.follow(mask, x, lab.find_line_x, S["look"])
    return x0, x


P = dict(A.DEFAULTS)
print("1) 핑크 찾기")
mask, y0 = lab.make_mask(scene("Y", "left"), S["roi_top"], S["thresh"])
check("핑크는 선(검은색)으로 안 보임", mask[200 - y0:230 - y0, 45:70].mean() < 10)
d = A.detect_pink(scene("Y", "left"), P)
check("핑크 찾음 (왼쪽)", d is not None and d["cx"] < 100, f"{d}")
check("핑크 없으면 None", A.detect_pink(scene("Y"), P) is None)
check("검은 선 · 흰 바닥은 핑크 아님", A.detect_pink(scene("T"), P) is None)

print("2) Y 갈림길")
av = A.PinkAvoid()
run(scene("Y", "left"), av, 0.0, P)
x0, x = run(scene("Y", "left"), av, 0.05, P)
check("핑크 왼쪽 → 왼쪽을 피함", av.side == "left", f"side {av.side}")
check("선 위치가 오른쪽 갈래로 옮겨짐", x > x0 + 20, f"x {x0:.0f} → {x:.0f}")
av = A.PinkAvoid()
run(scene("Y", "right"), av, 0.0, P)
x0, x = run(scene("Y", "right"), av, 0.05, P)
check("핑크 오른쪽 → 왼쪽 갈래로", av.side == "right" and x < x0 - 20, f"x {x0:.0f} → {x:.0f}")
_, xn = run(scene("Y"), A.PinkAvoid(), 0.0, P)
check("핑크 없으면 원래대로 (가운데 평균)", abs(xn - 160) < 15, f"x {xn:.0f}")

print("3) T 갈림길 (가로선)")
av = A.PinkAvoid()
run(scene("T", "left"), av, 0.0, P)
x0, x = run(scene("T", "left"), av, 0.05, P)
check("T에서 핑크 왼쪽 → 오른쪽으로", x > 175, f"x {x0:.0f} → {x:.0f}")

print("3-1) 직진 길 위 핑크 (ㅏ자: 직진 대신 옆 갈래로)")
av = A.PinkAvoid()
run(scene("R", "center"), av, 0.0, P)
x0, x = run(scene("R", "center"), av, 0.05, P)
check("직진 길 핑크 → 오른쪽 갈래로", av.center and x > 200, f"x {x0:.0f} → {x:.0f}")
_, xs = run(scene("I", "center"), A.PinkAvoid(), 0.0, P)
av = A.PinkAvoid()
for t in (0.0, 0.05):
    _, xs = run(scene("I", "center"), av, t, P)
check("갈래가 아직 안 보이면 지금 선을 계속 따라감", abs(xs - 160) < 10, f"x {xs:.0f}")
av = A.PinkAvoid()
for t in (0.0, 0.05):
    run(scene("T", "right"), av, t, P)
_, x = run(scene("T", "right"), av, 0.1, P)
check("T에서 핑크 오른쪽 → 왼쪽으로", x < 145, f"x {x:.0f}")
av = A.PinkAvoid()
for t in (0.0, 0.05):
    run(scene("T", "far"), av, t, dict(P, near=0.6))
check("'가까움'을 올리면 멀리 있는 핑크는 무시", av.side is None)
av = A.PinkAvoid()
for t in (0.0, 0.05):
    run(scene("I", "top"), av, t, P)
check("선 찾는 영역 위쪽(잘라낸 곳)에 보이는 핑크도 찾음 (카메라가 가팔라도)", av.side is not None)

print("4) 시간 · 잡음")
av = A.PinkAvoid()
run(scene("Y", "left"), av, 0.0, P)
check("1프레임만 보이면 아직 안 피함 (잡음 무시)", av.side is None)
run(scene("Y", "left"), av, 0.05, P)
x0, x = run(scene("Y"), av, 1.0, P)
check("핑크가 사라져도 유지 시간 동안 계속 피함", av.side == "left" and x > x0 + 20, f"x {x0:.0f} → {x:.0f}")
run(scene("I"), av, 1.2, P)
run(scene("I"), av, 1.2 + P["hold"] + 0.1, P)
check("꺾고 나서 (갈래가 따로 안 보임) 유지 시간이 지나면 끝", av.side is None)
av = A.PinkAvoid()
for t in (0.0, 0.05):
    run(scene("I", "center"), av, t, P)
run(scene("I"), av, 2.0, P)
check("핑크가 화면에서 사라져도 갈림길까지 방향 기억", av.side == "left" and not av.turning)
x0, x = run(scene("R"), av, 3.0, P)
check("나중에 갈림길이 나오면 그때 꺾음", av.turning and x > 200, f"x {x:.0f}")
av = A.PinkAvoid()
for t in (0.0, 0.05):
    run(scene("I", "center"), av, t, P)
run(scene("I"), av, 0.05 + P["wait"] + 0.1, P)
check("갈림길 기다림 시간 안에 갈림길이 없으면 잊음", av.side is None)
av = A.PinkAvoid()
for t in (0.0, 0.05):
    run(scene("I", "center"), av, t, P)
check("핑크가 선 바로 앞 → '가운데일 때' 오른쪽 (왼쪽을 피함)", av.side == "left")
av = A.PinkAvoid()
for t in (0.0, 0.05):
    run(scene("I", "center"), av, t, dict(P, center_right=0))
check("가운데일 때 0이면 왼쪽으로", av.side == "right")
_, x = run(scene("I"), A.PinkAvoid(), 0.0, dict(P, on=0))
av = A.PinkAvoid()
for t in (0.0, 0.05):
    run(scene("Y", "left"), av, t, dict(P, on=0))
check("사용 끄면 피하지 않음", av.side is None)

print("4-1) 꺾는 바퀴 값")
av = A.PinkAvoid()
for t in (0.0, 0.05):
    run(scene("R", "center"), av, t, P)
_, x = run(scene("R", "center"), av, 0.1, P)
pv = av.drive(x, 320, 0.35, P)
check("꺾는 중 갈래가 오른쪽 → 왼쪽 바퀴 앞, 오른쪽 바퀴 뒤", pv is not None and pv[0] > 0 > pv[1], f"{pv}")
check("갈래가 가운데로 오면 보통 주행", av.drive(160, 320, 0.35, P) is None)
check("피하는 중엔 느리게", av.speed_scale(P) == P["slow"] and A.PinkAvoid().speed_scale(P) == 1.0)
check("기다리는 중(아직 갈래 없음)엔 강하게 안 꺾음", A.PinkAvoid().drive(250, 320, 0.35, P) is None)

print("5) 웹 값")
p = dict(A.DEFAULTS)
check("범위 제한", A.apply_web(p, {"hold": 99, "kp": -1, "x": 3}) and p["hold"] == 5.0 and p["kp"] == 0.5)
check("패널 HTML", "핑크 회피" in A.panel_html(p) and "__AV__" not in A.panel_html(p))
view = np.zeros((240, 640, 3), np.uint8)
av = A.PinkAvoid()
for t in (0.0, 0.05):
    run(scene("Y", "left"), av, t, P)
check("화면 표시 오류 없음", A.draw_avoid(view, av) is view)

print(f"\n통과 {ok} / 실패 {fail}")
