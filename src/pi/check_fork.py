#!/usr/bin/env python3
"""check_fork.py - 갈림길 선택 확인 (카메라 · 모터 없이)  python3 check_fork.py"""
import cv2
import numpy as np

import fork as F

ok = fail = 0


def check(name, cond, detail=""):
    global ok, fail
    ok, fail = (ok + 1, fail) if cond else (ok, fail + 1)
    print(f"  [{'통과' if cond else '실패'}] {name}  {detail}")


def mask_with(*xs, w=320, h=132, thick=14):
    m = np.zeros((h, w), np.uint8)
    for x in xs:
        cv2.line(m, (x, 0), (x, h), 255, thick)
    return m


P = dict(F.DEFAULTS)
print("갈래 찾기 find_segments")
s1 = F.find_segments(mask_with(160), 0.6, P["fork_gap"], P["fork_min_w"])
check("한 줄 → 1갈래", len(s1) == 1, str(s1))
s2 = F.find_segments(mask_with(90, 230), 0.6, P["fork_gap"], P["fork_min_w"])
check("두 줄 → 2갈래 (왼쪽부터)", len(s2) == 2 and s2[0][0] < s2[1][0], str(s2))
s3 = F.find_segments(mask_with(150, 175), 0.6, P["fork_gap"], P["fork_min_w"])
check("가까운 두 줄(간격 < fork_gap) → 1갈래", len(s3) == 1, str(s3))
m = mask_with(160)
m[70:90, 20:22] = 255                                    # 아주 가는 잡음
check("가는 잡음은 버림", len(F.find_segments(m, 0.6, P["fork_gap"], P["fork_min_w"])) == 1)
check("빈 화면 → 0갈래", F.find_segments(np.zeros((132, 320), np.uint8), 0.6) == [])

print("\n고르기 ForkChooser")
c = F.ForkChooser()
check("갈림길 아니면 None (원래 C2 값 사용)", c.pick(s1, 320, 160, 0.0, P) is None)
x = c.pick(s2, 320, 100, 0.1, P)
check("자동: 따라가던 선(100)과 가까운 왼쪽", abs(x - 90) < 3, f"x {x}")
c.set_choice("right")
x = c.pick(s2, 320, 100, 0.2, P)
check("오른쪽 선택 → 오른쪽 갈래", abs(x - 230) < 3, f"x {x}")
c.set_choice("left")
check("왼쪽 선택 → 왼쪽 갈래", abs(c.pick(s2, 320, 230, 0.3, P) - 90) < 3)
c.pick(s1, 320, 90, 0.5, P)
check("갈림길이 막 사라짐: 아직 선택 유지", c.choice == "left")
c.pick(s1, 320, 90, 1.6, P)
check("fork_hold 지나면 '한 번만'으로 자동 복귀", c.choice == "none" and c.passed == 1)
c2 = F.ForkChooser()
c2.set_choice("right")
keep = dict(P, fork_once=0)
c2.pick(s2, 320, 160, 0.0, keep)
c2.pick(s1, 320, 160, 2.0, keep)
check("'한 번만' 끄면 선택 유지", c2.choice == "right")
c2.set_choice("up")
check("잘못된 선택은 무시", c2.choice == "right")
p = dict(F.DEFAULTS)
F.save_params = lambda q: None
check("웹 값 범위 제한", F.apply_web(p, {"fork_gap": 9, "fork_kp": -1}) and p["fork_gap"] == 0.4 and p["fork_kp"] == 0.5)
check("웹 패널에 값 들어감", '"fork_gap": 0.4' in F.panel_html(p))
print(f"\n결과: 통과 {ok} / {ok + fail}")
