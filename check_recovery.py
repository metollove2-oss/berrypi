#!/usr/bin/env python3
"""check_recovery.py - 탈선 복귀(후진) 판단 확인 (카메라 · 모터 없이)  python3 check_recovery.py"""
import recovery as R

ok = fail = 0


def check(name, cond, detail=""):
    global ok, fail
    ok, fail = (ok + 1, fail) if cond else (ok, fail + 1)
    print(f"  [{'통과' if cond else '실패'}] {name}  {detail}")


P = dict(R.DEFAULTS, back_time=0.6, back_tries=2, back_steer=0.5)
r = R.Recovery()
check("정지(auto 꺼짐)면 아무것도 안 함", r.update(False, None, True, False, 0.0, P) == "none")
check("선을 보면 원래 주행", r.update(True, 0.4, False, True, 0.0, P) == "none")
check("잠깐 놓침(HOLD)은 원래대로", r.update(False, None, False, True, 0.1, P) == "none")
m = r.update(False, None, True, True, 0.2, P)
check("계속 놓치면 후진 시작", m == "back" and r.tries == 1)
check("선이 오른쪽(+)이었으면 후진 조향은 −", r.steer == -0.5, f"steer {r.steer}")
check("후진 시간 동안 계속 후진", r.update(False, None, True, True, 0.7, P) == "back")
check("시간이 끝나면 멈춰서 찾기", r.update(False, None, True, True, 0.81, P) == "pause")
check("찾기가 끝나면 두 번째 후진", r.update(False, None, True, True, 1.2, P) == "back" and r.tries == 2)
r.update(False, None, True, True, 1.81, P)
check("최대 횟수 넘으면 정지(fail)", r.update(False, None, True, True, 2.2, P) == "fail")
check("선을 다시 보면 바로 원래 주행", r.update(True, -0.3, False, True, 2.3, P) == "none")
r.update(True, -0.3, False, True, 3.4, P)
check("1초 넘게 선을 보면 횟수 초기화", r.tries == 0)
r.update(False, None, True, True, 3.5, P)
check("선이 왼쪽(−)이었으면 후진 조향은 +", r.steer == 0.5, f"steer {r.steer}")
r2 = R.Recovery()
r2.update(True, 0.4, False, True, 0.0, P)
r2.update(False, None, True, True, 0.1, P)
check("후진 중 선이 보이면 즉시 멈추고 앞으로", r2.update(True, 0.1, False, True, 0.2, P) == "none" and not r2.active)
off = dict(P, back_on=0)
check("사용 끄면 원래처럼 정지", R.Recovery().update(False, None, True, True, 0.0, off) == "fail")
p = dict(R.DEFAULTS)
R.save_params = lambda q: None
check("웹 값 범위 제한", R.apply_web(p, {"back_time": 99, "back_steer": -5, "x": 1}) and p["back_time"] == 3.0 and p["back_steer"] == -1.0)
check("웹 패널에 값 들어감", '"back_time": 3.0' in R.panel_html(p))
print(f"\n결과: 통과 {ok} / {ok + fail}")
