#!/usr/bin/env python3
"""check_safety.py - 충돌 방지 부분 확인 (카메라, 아두이노 없이)
   python3 check_safety.py
"""
import threading
import time

import numpy as np

import cv_lab as C

ok = fail = 0


def check(name, cond, detail=""):
    global ok, fail
    if cond:
        ok += 1
        print(f"  [통과] {name}  {detail}")
    else:
        fail += 1
        print(f"  [실패] {name}  {detail}")


Ca, Da, Em, Hy = C.CAUTION_CM, C.DANGER_CM, C.EMERG_CM, C.HYST_CM
print(f"구간 safety_zone(거리cm, 이전 구간)   기준: 주의 {Ca}cm · 위험 {Da}cm · 비상 {Em}cm · 여유 {Hy}cm")
check("멀면 안전", C.safety_zone(Ca + 20, "SAFE") == "SAFE")
check("주의 구간", C.safety_zone((Ca + Da) / 2, "SAFE") == "CAUTION")
check("위험 거리 미만은 정지 구간", C.safety_zone(Da - 1, "SAFE") in ("DANGER", "EMERG"))
check("비상에서 위험 경계 +1: 계속 정지", C.safety_zone(Da + 1, "EMERG") in ("DANGER", "EMERG"))
check("비상 구간", C.safety_zone(Em - 1, "SAFE") == "EMERG")
check("센서 없음", C.safety_zone(None, "SAFE") == "NOSENSOR")
check("아두이노 E,1 이면 비상", C.safety_zone(Ca + 20, "SAFE", emerg=True) == "EMERG")
check("주의 경계 +1: 안전에서 오면 안전", C.safety_zone(Ca + 1, "SAFE") == "SAFE")
check("주의 경계 +1: 주의에서 오면 주의 유지", C.safety_zone(Ca + 1, "CAUTION") == "CAUTION")
check("위험 경계 +1: 위험에서 오면 위험 유지", C.safety_zone(Da + 1, "DANGER") == "DANGER")
check("위험 경계 + 여유 + 1: 주의로", C.safety_zone(Da + Hy + 1, "DANGER") == "CAUTION")

print("\n속도 비율 safety_scale")
check("안전 1.0", C.safety_scale(Ca + 20, "SAFE") == 1.0)
check("주의 경계 1.0", abs(C.safety_scale(Ca, "CAUTION") - 1.0) < 1e-9)
mid = (1 + C.SLOW_MIN) / 2
check(f"주의 가운데 {mid:.2f}", abs(C.safety_scale((Ca + Da) / 2, "CAUTION") - mid) < 1e-9)
check(f"위험 경계 {C.SLOW_MIN}", abs(C.safety_scale(Da, "CAUTION") - C.SLOW_MIN) < 1e-9)
check("위험 0", C.safety_scale(Da - 0.5, "DANGER") == 0.0)
check("비상 0", C.safety_scale(Em - 1, "EMERG") == 0.0)
check("센서 없음은 감속 안 함", C.safety_scale(None, "NOSENSOR") == 1.0)
check("구간 순서 (비상 <= 위험 < 주의)", 0 < Em <= Da < Ca)

print("\nMotorLink 거리 읽기 (가짜 시리얼)")


class FakeSerial:
    def __init__(self, lines):
        self.lines = [l.encode() + b"\n" for l in lines]

    def readline(self):
        if self.lines:
            return self.lines.pop(0)
        time.sleep(0.01)
        return b""


def run(lines):
    link = C.MotorLink.__new__(C.MotorLink)            # 포트 열기 건너뜀
    link.ser = FakeSerial(lines)
    link.dist_mm, link.dist_t, link.emerg = None, 0.0, False
    threading.Thread(target=link._reader, daemon=True).start()
    time.sleep(0.15)
    return link


l = run(["READY", "R,2000", "R,253"])
check("R,253 → 25.3cm", l.distance_cm() == 25.3, f"({l.distance_cm()})")
l = run(["R,253", "R,-1"])
check("R,-1 → 센서 없음", l.distance_cm() is None)
l = run(["R,500", "E,1"])
check("E,1 → 비상", l.emerg is True)
l = run(["E,1", "E,0", "PONG", "R,abc"])
check("E,0 해제 + 이상한 줄 무시", l.emerg is False and l.distance_cm() is None)
l = run(["R,400"])
time.sleep(C.SENSOR_STALE + 0.1)
check("보고 끊기면 센서 없음", l.distance_cm() is None)

print("\n화면 표시 draw_safety")
try:
    for z in C.ZONES:
        v = C.draw_safety(np.zeros((240, 640, 3), np.uint8), z, 20.0 if z != "NOSENSOR" else None, 320)
    check("모든 구간 그리기", v.shape == (240, 640, 3))
except Exception as e:
    check("모든 구간 그리기", False, repr(e))

print(f"\n결과: 통과 {ok} / {ok + fail}")
