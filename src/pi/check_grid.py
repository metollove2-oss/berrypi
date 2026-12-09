#!/usr/bin/env python3
"""check_grid.py - 격자 경로 확인 (카메라 · 모터 없이)  python3 check_grid.py
   경로 계산 · 회귀 · 교차로 인식 · 주행 상태기계를 가짜 화면으로 확인 (저장 파일은 건드리지 않음)"""
import os
import tempfile

import cv2
import numpy as np

import grid_nav as G

tmp = tempfile.mkdtemp()
G.GRID_FILE, G.RUNS_FILE = os.path.join(tmp, "grid.json"), os.path.join(tmp, "runs.json")
ok = fail = 0


def check(name, cond, detail=""):
    global ok, fail
    ok, fail = (ok + 1, fail) if cond else (ok, fail + 1)
    print(f"  [{'통과' if cond else '실패'}] {name}  {detail}")


C = {"a": 5.0, "b": 1.5, "c": 0.0}                       # 1m당 5초, 회전당 1.5초
m = G.GridMap(3, 4)                                      # 40cm 간격 정사각 격자
print("경로 계산 (40cm 격자 3 × 4)")
r = G.plan_route(m, (0, 0), "N", (2, 3), C)
check("(0,0)↑ → (2,3): 5칸(2m), 회전 1번", r and r["moves"] == 5 and r["turns"] == 1 and r["length"] == 2.0, f"{r and r['actions']}")
check("예상 시간 = 5×2m + 1×1.5 = 11.5", r and r["time"] == 11.5)
r = G.plan_route(m, (0, 0), "S", (0, 3), C)
check("반대 방향 출발 → 출발점에서 뒤로 돌기(U)", r and r["actions"][0] == "U" and r["turns"] == 2, f"{r and r['actions']}")
r = G.plan_route(m, (1, 1), "E", (1, 1), C)
check("출발 = 도착 → 0칸", r and r["moves"] == 0)
m2 = G.GridMap(3, 4, [G.edge_key((0, 1), (0, 2))])
r = G.plan_route(m2, (0, 0), "N", (0, 3), C)
check("막힌 선 (0,1)-(0,2) → 돌아감", r and [0, 2] not in r["nodes"][:3] and r["moves"] == 5, f"{r and r['nodes']}")
m3 = G.GridMap(3, 4, [G.edge_key((0, 0), (0, 1)), G.edge_key((0, 0), (1, 0))])
check("갈 수 없으면 None", G.plan_route(m3, (0, 0), "N", (2, 3), C) is None)
r = G.plan_route(m, (0, 0), "E", (2, 2), dict(C, b=10))
check("회전이 비싸면 회전 적은 길", r and r["turns"] == 1, f"{r and r['actions']}")

print("\n회귀: 시간 = a×거리(m) + b×회전 + c")
rng = np.random.default_rng(0)
runs = [{"done": True, "length": L, "turns": tn, "time": 4.5 * L + 1.2 * tn + 0.5 + rng.normal(0, 0.05)}
        for L, tn in [(1.2, 0), (2.0, 1), (1.6, 2), (0.8, 1), (2.0, 3), (1.2, 1)]]
cost, why = G.fit_cost(runs)
check("a≈4.5, b≈1.2, c≈0.5 복원", abs(cost["a"] - 4.5) < 0.3 and abs(cost["b"] - 1.2) < 0.15 and abs(cost["c"] - 0.5) < 0.3,
      f"{ {k: round(v, 2) for k, v in cost.items()} } {why}")
cost, why = G.fit_cost([{"done": True, "length": 0.8, "turns": 0, "time": 4,
                         "steps": [{"kind": "move", "t": 1.9, "len": 0.4}, {"kind": "turn", "t": 1.1, "len": 0}]}])
check("기록이 적으면 구간 평균 (1m당 초)", abs(cost["a"] - 4.75) < 1e-6 and abs(cost["b"] - 1.1) < 1e-6, why)
check("기록이 없으면 기본값", G.fit_cost([])[0] == G.DEFAULT_COST)

print("\n교차로 인식 detect_cross")
P = dict(G.DEFAULT_PARAMS)


def mask(vertical=True, left=False, right=False, fwd=True, y=0.8, w=320, h=132):
    mk = np.zeros((h, w), np.uint8)
    yy = int(h * y)
    if vertical:
        cv2.line(mk, (w // 2, h), (w // 2, yy if not fwd else 0), 255, 14)
    if left:
        cv2.line(mk, (0, yy), (w // 2, yy), 255, 14)
    if right:
        cv2.line(mk, (w // 2, yy), (w, yy), 255, 14)
    return mk


d = G.detect_cross(mask(), P)
check("세로선만 → 교차로 아님", not d["cross"])
d = G.detect_cross(mask(left=True, right=True), P)
check("십자(+) → 왼쪽 · 오른쪽 · 앞", d["cross"] and d["left"] and d["right"] and d["fwd"], str(d))
d = G.detect_cross(mask(left=True, right=True, fwd=False), P)
check("T자 → 앞 없음", d["cross"] and not d["fwd"], str(d))
d = G.detect_cross(mask(right=True, fwd=False), P)
check("ㄱ자 모서리(오른쪽) → 오른쪽만", d["cross"] and d["right"] and not d["left"], str(d))
d = G.detect_cross(mask(left=True, right=True, y=0.3), P)
check("가로선이 아직 멀리 있으면 교차로 아님", not d["cross"])

print("\n시연 트랙 (세로 위치 4 × 가로선 3, 없는 세로 구간 2개)")
dm = G.GridMap(**{k: G.DEMO_TRACK[k] for k in ("cols", "rows", "missing", "xs", "ys")})
check("위 가운데 (2,2)는 곧게 지나가는 곳 → 세지 않음", not dm.visible((2, 2)))
check("아래 (1,0)도 곧게 지나가는 곳", not dm.visible((1, 0)))
check("모서리 · T자는 교차로", all(dm.visible(n) for n in [(0, 0), (3, 2), (1, 2), (1, 1), (2, 1), (2, 0), (0, 1)]))
r = G.plan_route(dm, (3, 2), "W", (0, 0), C)
check("핑크(3,2)← → 하늘(0,0): 회전 1번 길", r and r["turns"] == 1, f"{r and r['nodes']} {r and r['actions']} {r and r['length']}m")
check("곧게 지나가는 곳은 도착점 불가", G.plan_route(dm, (3, 2), "W", (2, 2), C) is None)
r = G.plan_route(dm, (3, 2), "S", (0, 0), C)
check("핑크(3,2)↓ 출발이면 오른쪽 세로선으로 내려가는 길", r and r["nodes"][1] == [3, 1], f"{r and r['nodes']} {r and r['actions']}")

print("\n주행 상태기계 (가짜 화면 순서, 40cm 격자)")
G.save_grid(G.GridMap(3, 4), dict(G.DEFAULT_PARAMS))
nav = G.GridNav()
nav.command({"op": "start", "node": [0, 0], "heading": "N"})
nav.command({"op": "goal", "node": [1, 1]})
nav.command({"op": "plan"})
check("경로 (0,0)↑ → (1,1): 직진, 오른쪽", nav.route and nav.route["actions"] == ["S", "R"], str(nav.route and nav.route["actions"]))
nav.command({"op": "go"})
t = [0.0]


def step(mk, x=160):
    t[0] += 0.05
    return nav.step(mk, 320, x, 0.0, t[0], True, 0.35, 0.6)


plain, cross = mask(), mask(left=True, right=True)
for _ in range(5):
    out = step(plain)
check("출발 후 선 따라가기 (None = 원래 주행)", out is None and nav.mode == "follow")
out = step(cross)
check("교차로 → (0,1) 도착, 오른쪽 회전 준비(진입)", nav.node == (0, 1) and nav.mode == "creep" and out.get("hold"), nav.mode)
for _ in range(3):
    out = step(cross)                                    # 가로선이 아직 보이는 동안 계속 앞으로
check("가로선이 화면 아래로 사라질 때까지 앞으로", nav.mode == "creep" and out.get("hold"))
for _ in range(20):
    out = step(plain)                                    # 가로선이 차 밑으로 → creep_time 더 감
check("진입 후 제자리 오른쪽 회전 (왼쪽 +, 오른쪽 −)", nav.mode == "turn" and out["left"] > 0 > out["right"], str(out))
for _ in range(8):
    out = step(np.zeros_like(plain), None)                # 원래 선이 화면에서 사라짐
for _ in range(2):
    out = step(plain)                                    # 새 선이 가운데
check("새 선이 가운데 오면 회전 끝 → 동쪽", nav.mode == "follow" and nav.cur_heading == "E", f"{nav.mode} {nav.cur_heading}")
for _ in range(2):
    out = step(cross)
check("방금 돈 교차로의 가로선은 세지 않음", nav.node == (0, 1))
for _ in range(5):
    step(plain)
step(cross)
for _ in range(3):
    step(cross)
for _ in range(20):
    out = step(plain)
check("다음 교차로 (1,1) = 도착 → 정지", nav.mode == "arrived" and nav.node == (1, 1) and out["left"] == 0, nav.note)
check("주행 기록 저장 (회귀용)", len(nav.runs) == 1 and nav.runs[0]["length"] == 0.8 and nav.runs[0]["turns"] == 1)
print("\n색 마커 (핑크 = 출발, 하늘색 = 도착)")


def floor(*patches, h=132, w=320):
    img = np.full((h, w, 3), 210, np.uint8)               # 흰 바닥
    cv2.line(img, (w // 2, 0), (w // 2, h), (20, 20, 20), 14)   # 검은 선
    for (bgr, x, y, size) in patches:
        cv2.rectangle(img, (x, y), (x + size, y + size), bgr, -1)
    return img


PINK, SKY = (180, 50, 255), (235, 206, 135)               # BGR: 형광 핑크, 하늘색
d = G.detect_marker(floor((PINK, 40, 90, 24)), P["pink_h_lo"], P["pink_h_hi"], P)
check("핑크 찾음", d is not None and d["cy"] > 0.6, str(d))
check("핑크를 하늘색으로 보지 않음", G.detect_marker(floor((PINK, 40, 90, 24)), P["blue_h_lo"], P["blue_h_hi"], P) is None)
d = G.detect_marker(floor((SKY, 230, 20, 24)), P["blue_h_lo"], P["blue_h_hi"], P)
check("하늘색 찾음 (멀리 = 화면 위쪽)", d is not None and d["cy"] < 0.5, str(d))
check("흰 바닥 · 검은 선은 마커 아님", G.detect_marker(floor(), P["blue_h_lo"], P["blue_h_hi"], P) is None
      and G.detect_marker(floor(), P["pink_h_lo"], P["pink_h_hi"], P) is None)
check("아주 작은 점은 무시", G.detect_marker(floor((SKY, 40, 90, 4)), P["blue_h_lo"], P["blue_h_hi"], P) is None)
gray = cv2.cvtColor(np.uint8([[PINK, SKY]]), cv2.COLOR_BGR2GRAY)[0]
check("두 색 모두 흑백으로 밝아서 선(thresh 80)으로 잡히지 않음", all(v > 80 for v in gray), str(gray.tolist()))

nav2 = G.GridNav()
nav2.command({"op": "start", "node": [0, 0], "heading": "N"})
nav2.command({"op": "goal", "node": [0, 3]})
nav2.command({"op": "go"})
t2 = [0.0]


def step2(mk, img):
    t2[0] += 0.05
    nav2.see_markers(img)
    return nav2.step(mk, 320, 160, 0.0, t2[0], True, 0.35, 0.6)


img_p, img_b, img_n = floor((PINK, 40, 90, 24)), floor((SKY, 40, 90, 24)), floor()
step2(plain, img_p)
check("출발할 때 핑크가 보이면 '출발점 확인됨'", nav2.start_seen)
for _ in range(5):
    step2(plain, img_n)
step2(cross, img_n)                                      # (0,1) 교차로는 셌지만
for _ in range(4):
    step2(cross, img_n)
for _ in range(20):
    step2(plain, img_n)
check("(0,1) 직진 통과", nav2.node == (0, 1) and nav2.mode == "follow", f"{nav2.node} {nav2.mode}")
for _ in range(4):
    step2(plain, img_b)                                  # (0,2) 교차로를 놓친 채 하늘색이 가까이 보임
check("하늘색 마커 → 다음 교차로를 도착으로 바로잡음", nav2.idx == len(nav2.route["nodes"]) - 2, nav2.note)
step2(cross, img_b)
for _ in range(4):
    step2(cross, img_n)
for _ in range(20):
    out = step2(plain, img_n)
check("도착 (0,3) 정지", nav2.mode == "arrived" and nav2.node == (0, 3) and out["left"] == 0, nav2.note)
check("화면 표시 함수 동작", G.draw_grid_status(np.zeros((240, 640, 3), np.uint8), nav2, 108).shape == (240, 640, 3))

nav.command({"op": "stop"})
check("경로 중지 → 원래 주행", nav.step(plain, 320, 160, 0, 99, True, 0.35) is None)
nav.command({"op": "edge", "a": [0, 0], "b": [0, 1]})
check("선 없애기 저장", G.edge_key((0, 0), (0, 1)) in G.load_grid()[0].missing)
check("웹 패널에 격자 들어감", '"cols": 3' in G.panel_html(nav) and '"rows": 4' in G.panel_html(nav))

print("\n시연 트랙에서 곧게 지나가는 곳 건너뛰기")
G.save_grid(dm, dict(G.DEFAULT_PARAMS))
nav3 = G.GridNav()
nav3.command({"op": "start", "node": [3, 2], "heading": "W"})
nav3.command({"op": "goal", "node": [0, 2]})
nav3.command({"op": "go"})
t3 = [0.0]


def step3(mk):
    t3[0] += 0.05
    return nav3.step(mk, 320, 160, 0.0, t3[0], True, 0.35, 0.6)


for _ in range(5):
    step3(plain)
step3(cross)
check("첫 교차로 = (1,2) (곧게 지나가는 (2,2)는 건너뜀)", nav3.node == (1, 2), str(nav3.node))
check("구간 길이 기록 = (3,2)→(1,2) 0.73m", abs(nav3.steps[-1]["len"] - 0.73) < 1e-6, str(nav3.steps[-1]))
nav3.command({"op": "goal", "node": [2, 2]})
nav3.command({"op": "plan"})
check("도착을 곧게 지나가는 곳으로 고르면 안내", nav3.route is None and "교차로" in nav3.plan_error, nav3.plan_error)
nav3.command({"op": "start", "node": [1, 1], "heading": "W"})
nav3.command({"op": "goal", "node": [2, 0]})
nav3.cost = {"a": 5.0, "b": 5.0, "c": 0.0}                  # 회전이 느린 차라고 가정
nav3.command({"op": "by", "value": "time"})
nav3.command({"op": "plan"})
rt = nav3.route
nav3.command({"op": "by", "value": "dist"})
nav3.command({"op": "plan"})
rd = nav3.route
check("최단 시간: 조금 돌아가도 회전 2번 길", rt and rt["turns"] == 2 and rt["length"] == 1.64, f"{rt and rt['nodes']}")
check("최단 거리: 회전 3번이어도 짧은 길 (1.06m)", rd and rd["length"] == 1.06 and rd["turns"] == 3 and rd["by"] == "거리", f"{rd and rd['nodes']}")
check("최단 거리 경로도 예상 시간은 시간 모델로", rd and rd["time"] == round(5 * 1.06 + 5 * 3, 2), str(rd and rd["time"]))
check("경로 기준 저장", G.load_grid()[1]["by_dist"] == 1.0)
nav3.command({"op": "by", "value": "time"})
nav3.command({"op": "demo"})
check("시연 트랙으로 되돌리기", nav3.start == (3, 2) and nav3.goal == (0, 0) and nav3.gmap.cols == 4)
print(f"\n결과: 통과 {ok} / {ok + fail}")
