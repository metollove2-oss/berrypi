#!/usr/bin/env python3
"""check_lcd.py - 속도계 LCD 글자 확인 (LCD 없이도 실행됨)  python3 check_lcd.py
   LCD를 연결했으면  python3 check_lcd.py --live  로 실제 화면에 시험 패턴을 띄움"""
import sys
import time

import speed_lcd as L

ok = fail = 0


def check(name, cond, detail=""):
    global ok, fail
    ok, fail = (ok + 1, fail) if cond else (ok, fail + 1)
    print(f"  [{'통과' if cond else '실패'}] {name}  {detail}")


cases = [((0.37, 0.31, "SAFE", 45), "SPD 34% ###     ", "L  94 R  79 SAFE"),
         ((0.0, 0.0, "DANGER", 7), "SPD  0%         ", "L   0 R   0 STOP"),
         ((1.0, 0.0, "CAUTION", 15), "SPD 50% ####    ", "L 255 R   0 SLOW"),
         ((1.0, 1.0, "EMERG", 5), "SPD100% ########", "L 255 R 255 EMRG"),
         ((-0.5, -0.5, None, None), "SPD 50% ####    ", "L-128 R-128     ")]
for args, l1, l2 in cases:
    a, b = L.speed_lines(*args)
    check(f"{args}", (a, b) == (l1, l2), f"[{a}] [{b}]")
a, b = L.speed_lines(0.35, 0.35, "SAFE", 50, full_cm_s=60)
check("cm/s 표시", a.startswith(" 21cm/s"), f"[{a}]")
check("항상 16글자", all(len(x) == 16 for c in cases for x in L.speed_lines(*c[0])))
print(f"\n결과: 통과 {ok} / {ok + fail}")

if "--live" in sys.argv:
    lcd = L.SpeedLcd()
    if lcd.ser:
        print("LCD에 시험 패턴 표시 (10초)")
        for i in range(21):
            v = i / 20
            lcd.update(v, v * 0.8, ["SAFE", "CAUTION", "DANGER"][i % 3], 30)
            time.sleep(0.5)
        lcd.close()
