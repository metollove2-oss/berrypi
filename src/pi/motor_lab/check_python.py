#!/usr/bin/env python3
"""
check_python.py - 파이썬 담당 미션(B1 mix, B2 to_command, B5 drive_for) 자동 확인
아두이노 없이 실행됩니다.

  python3 check_python.py                 # 같은 폴더의 motor_lab.py 확인
  python3 check_python.py 다른파일.py
"""
import importlib.util
import os
import sys
import time

path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "motor_lab.py")
spec = importlib.util.spec_from_file_location("motor_lab", path)
lab = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lab)

passed = failed = 0


def check(name, func):
    global passed, failed
    try:
        msg = func()
        print(f"  [통과] {name}" + (f"  {msg}" if msg else ""))
        passed += 1
    except NotImplementedError:
        print(f"  [아직] {name}  (함수를 아직 작성하지 않음)")
        failed += 1
    except AssertionError as e:
        print(f"  [실패] {name}  {e}")
        failed += 1
    except Exception as e:
        print(f"  [오류] {name}  {e.__class__.__name__}: {e}")
        failed += 1


def near(a, b, tol=0.005):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


# ---------------- B1 mix ----------------
def mix_case(speed, steer, want):
    def f():
        got = lab.mix(speed, steer)
        assert len(got) == 2, f"두 값(왼쪽, 오른쪽)을 돌려줘야 함, 받은 값 {got}"
        assert near(got, want), f"mix({speed}, {steer}) = ({got[0]:.3f}, {got[1]:.3f}), 기대 ({want[0]}, {want[1]})"
    return f


print("B1  mix(속도, 조향)")
check("직진          mix(0.35, 0)", mix_case(0.35, 0, (0.35, 0.35)))
check("오른쪽        mix(0.35, 0.5)", mix_case(0.35, 0.5, (0.525, 0.175)))
check("왼쪽          mix(0.35, -0.5)", mix_case(0.35, -0.5, (0.175, 0.525)))
check("정지          mix(0, 0.5)", mix_case(0, 0.5, (0.0, 0.0)))
check("1 넘음 → 줄이기 mix(0.8, 1.0)", mix_case(0.8, 1.0, (1.0, 0.0)))
check("1 넘음 → 줄이기 mix(0.6, 0.8)", mix_case(0.6, 0.8, (1.0, 0.111)))


# ---------------- B2 to_command ----------------
def cmd_case(left, right, want):
    def f():
        got = lab.to_command(left, right)
        assert isinstance(got, str), f"글자(str)를 돌려줘야 함, 받은 값 {got!r}"
        assert got.endswith("\n"), f"끝에 '\\n'이 있어야 함, 받은 값 {got!r}"
        assert got == want, f"to_command({left}, {right}) = {got!r}, 기대 {want!r}"
    return f


print("\nB2  to_command(왼쪽, 오른쪽)")
check("기본          (0.3678, 0.3070)", cmd_case(0.3678, 0.3070, "M,94,78\n"))
check("정지          (0, 0)", cmd_case(0, 0, "M,0,0\n"))
check("후진 · 회전    (-0.2988, 0.2988)", cmd_case(-0.2988, 0.2988, "M,-76,76\n"))
check("범위 자르기    (1.2, -2.0)", cmd_case(1.2, -2.0, "M,255,-255\n"))
check("소수 반올림    (0.0039, 0.002)", cmd_case(0.0039, 0.002, "M,1,1\n"))


# ---------------- B5 drive_for ----------------
class FakeLink:
    def __init__(self):
        self.sent = []

    def send(self, text):
        self.sent.append((time.time(), text))


def drive_case():
    link = FakeLink()
    t0 = time.time()
    lab.drive_for(link, 0.3678, 0.3070, 0.55)
    took = time.time() - t0
    s = link.sent
    assert s, "아무것도 보내지 않음"
    assert s[-1][1] == "M,0,0\n", f"마지막에 정지 명령 'M,0,0\\n'을 보내야 함, 마지막 {s[-1][1]!r}"
    moving = [x for x in s[:-1]]
    assert moving and all(x[1] == "M,94,78\n" for x in moving), "주행 중에는 같은 명령 'M,94,78\\n'을 보내야 함"
    assert len(moving) >= 4, f"0.55초 동안 0.1초마다 보내면 5번 정도, 받은 횟수 {len(moving)}"
    gaps = [b[0] - a[0] for a, b in zip(s, s[1:])]
    assert max(gaps) < 0.2, f"보내는 간격이 너무 김 (최대 {max(gaps):.2f}초, 0.5초 넘으면 아두이노가 멈춤)"
    assert 0.45 <= took <= 0.8, f"0.55초 동안 실행해야 함, 걸린 시간 {took:.2f}초"
    return f"({len(moving)}번 전송 + 정지, 최대 간격 {max(gaps):.2f}초)"


print("\nB5  drive_for(link, 왼쪽, 오른쪽, 초)")
check("0.55초 동안 반복 전송 후 정지", drive_case)

print(f"\n결과: 통과 {passed} / {passed + failed}")
if failed == 0:
    print("모두 통과! 아두이노 담당과 합쳐서 check_pair.py를 실행하세요.")
sys.exit(0 if failed == 0 else 1)
