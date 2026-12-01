#!/usr/bin/env python3
"""
check_pair.py - 미션 C: 파이썬과 아두이노가 같은 약속·같은 수식을 지키는지 확인
아두이노를 USB로 연결하고 실행합니다 (모터는 돌지 않음, D 명령 사용).

  python3 check_pair.py                  # MIN_PWM 120으로 비교
  python3 check_pair.py --min-pwm 125    # 스케치의 MIN_PWM과 같게
"""
import argparse
import importlib.util
import os

ap = argparse.ArgumentParser()
ap.add_argument("--min-pwm", type=int, default=None, help="스케치의 MIN_PWM (기본: motor_lab.py의 MIN_PWM)")
ap.add_argument("--file", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "motor_lab.py"))
ap.add_argument("--port", default=None)
ap.add_argument("--left-boost", type=int, default=None, help="스케치의 LEFT_BOOST (기본: motor_lab.py의 LEFT_BOOST)")
ap.add_argument("--right-boost", type=int, default=None, help="스케치의 RIGHT_BOOST (기본: motor_lab.py의 RIGHT_BOOST)")
args = ap.parse_args()

spec = importlib.util.spec_from_file_location("motor_lab", args.file)
lab = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lab)
min_pwm = args.min_pwm if args.min_pwm is not None else lab.MIN_PWM
left_boost = args.left_boost if args.left_boost is not None else lab.LEFT_BOOST
right_boost = args.right_boost if args.right_boost is not None else lab.RIGHT_BOOST

link = lab.MotorLink(args.port)
print(f"연결: {link.port}   (MIN_PWM {min_pwm}, BOOST L:{left_boost} / R:{right_boost})\n")

ok = True
try:
    # 1. 통신 약속
    pong = link.ask("PING\n")
    print(f"1. PING → {pong or '(응답 없음)'}")
    if pong != "PONG":
        ok = False
        print("   → 속도(115200), 줄 끝 '\\n', 아두이노 handleLine의 PING 처리를 확인하세요\n")
    else:
        print("   통신 약속 OK\n")

    # 2. 수식 약속: 파이썬 예상 PWM vs 아두이노 계산 PWM
    print("2. 같은 명령 → 같은 PWM?")
    print(f"   {'명령':<10} {'파이썬 예상':<16} {'아두이노':<16} 결과")
    for l, r in [(94, 78), (1, 255), (0, 0), (-76, 76), (128, -200), (300, -300)]:
        want = want = lab.expected_pwm(l, min_pwm, left_boost) + lab.expected_pwm(r, min_pwm, right_boost)
        reply = link.ask(f"D,{l},{r}\n")
        parts = reply.split()
        got = None
        if len(parts) == 5 and parts[0] == "D":
            got = (parts[1], int(parts[2]), parts[3], int(parts[4]))
        same = got == want
        ok &= same
        fmt = lambda t: "-" if t is None else f"{t[0]} {t[1]} / {t[2]} {t[3]}"
        print(f"   {f'{l},{r}':<10} {fmt(want):<16} {fmt(got) if got else (reply or '(응답 없음)'):<16} "
              f"{'같음' if same else '다름'}")

    print()
    if ok:
        print("모두 같음! 이제 바퀴를 띄우고  python3 motor_lab.py  로 w / a / d / s 를 시험하세요.")
    else:
        print("다른 줄이 있으면: 방향(F/B/S)이 다르면 A1 setMotor·toPwm의 부호 처리,")
        print("PWM 숫자가 다르면 toPwm의 map 범위 또는 MIN_PWM(--min-pwm),")
        print("LEFT_BOOST / RIGHT_BOOST(--left-boost, --right-boost) 설정값이 양쪽 파일에서 같은지 확인하세요.")
        print("0,0이 'S 120'처럼 나오면: toPwm(0)이 0이 아님 → 0은 map에 넣기 전에 따로 처리")
finally:
    link.close()
