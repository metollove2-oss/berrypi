"""grid_nav.py - 격자 트랙 최단 시간 경로 주행 (cv_lab.py가 불러 씀, src/pi에 둠)

  트랙: 세로 위치 COLS곳 × 가로 위치 ROWS곳의 격자 위에, 테이프가 있는 구간만 이어진 모양 (기본 = 시연 트랙 4 × 3)
        좌표 (x, y): x = 왼쪽부터 0, 1, 2, … · y = 아래부터 0, 1, 2, … · 방향 N(위) E(오른쪽) S(아래) W(왼쪽)
        구간 길이는 달라도 됨 (grid.json의 xs · ys = 각 위치 cm). 테이프가 없는 구간은 웹 격자에서 눌러 '없음'으로
        선이 곧게 지나가기만 하는 지점은 화면에 교차로가 안 보이므로 세지 않고 건너뜀

  원리
    1) 위치: 출발 교차로 + 바라보는 방향을 웹에서 정함 → 교차로를 하나 지날 때마다 지도에서 다음 교차로로
       (교차로마다 마커가 필요 없음. 모든 교차로는 화면에서 '가로선'으로 확실히 보이기 때문)
    2) 교차로 인식: 선 찾는 띠보다 아래(cross_y)에서, 화면 가장자리까지 이어지는 가로 흰 줄이 보이면 교차로
    3) 경로: 상태 = (좌표, 방향). 이동 비용 a × 거리(m), 90도 회전 비용 b → 다익스트라로 가장 빠른 길
             거리가 같으면 회전이 적은 길을 고름
    4) 회전: 교차로가 보이면 creep_time만큼 더 가서 바퀴를 교차로 위에 올림 → 제자리 회전 →
             원래 선이 화면에서 벗어났다가 새 선이 가운데 오면 멈춤 (시간이 아니라 화면으로 판단)
    5) 회귀: 주행이 끝날 때마다 (거리, 회전 수, 걸린 시간)을 grid_runs.json에 쌓고
             걸린 시간 ≈ a × 거리(m) + b × 회전 수 + c 를 최소제곱법으로 다시 구함 → 다음 경로 계산에 사용
    6) 색 마커 (선 옆에 붙임): 핑크 = 출발점, 하늘색 = 도착점
       - 하늘색이 차 가까이(화면 아래쪽) 보이면 도착 교차로에 온 것 → 교차로를 덜 셌어도 바로잡고 도착 처리
       - 핑크는 출발할 때 카메라에 보이면 '출발점 확인됨' 표시 (차를 핑크 마커 바로 뒤 교차로에 놓았는지 확인)
       - 색 범위(HSV)는 웹에서 조절. 마커가 카메라에 보여야 하므로 교차로 바로 앞 선 옆에 붙임
"""
import json
import os
import threading
import time

import numpy as np

ROOT = os.path.dirname(os.path.abspath(__file__))
GRID_FILE = os.path.join(ROOT, "grid.json")          # 트랙 모양 + 매개변수
RUNS_FILE = os.path.join(ROOT, "grid_runs.json")     # 주행 기록 (회귀용)

HEADINGS = "NESW"
DIRS = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}
LEFT = {"N": "W", "W": "S", "S": "E", "E": "N"}
RIGHT = {v: k for k, v in LEFT.items()}

DEFAULT_PARAMS = {
    "cross_y": 0.80,      # 교차로를 보는 높이 (잘라낸 영역 기준 0 위 ~ 1 아래). 아래일수록 교차로에 가까울 때 인식
    "cross_frac": 0.35,   # 그 줄에서 흰 부분이 화면 폭의 이 비율 이상 + 가장자리까지 이어지면 교차로
    "creep_time": 0.6,    # 가로선이 화면 아래로 사라진 뒤 더 가는 시간(초): 바퀴를 교차로 위에 올리기
                          #   (카메라가 보는 가장 가까운 곳 ~ 바퀴 축 거리 ÷ 속도. 차마다 맞춰야 함)
    "turn_speed": 0.4,    # 제자리 회전 세기 (너무 빠르면 새 선을 지나칠 수 있음)
    "turn_min": 0.25,     # 회전 최소 시간(초): 이 전에는 새 선을 찾지 않음
    "turn_max": 4.0,      # 이 시간 안에 새 선을 못 찾으면 정지 (회전 실패)
    "turn_tol": 0.2,      # 회전 끝 판정: 새 선의 위 · 아래 위치 차이가 화면 폭의 (이 값 ÷ 2) 안이면 '나란함' 
    "arrive_extra": 0.6,  # 도착 교차로의 가로선이 화면 아래로 사라진 뒤 더 가는 시간(초)
    "pass_hold": 0.25,    # 직진 통과 때 가로선이 사라진 뒤에도 하던 조향 유지 시간(초)
    "by_dist": 0,         # 경로 기준: 0 = 최단 시간 (거리 + 회전 시간), 1 = 최단 거리 (거리만, 같으면 회전 적은 길)
    # 색 마커 (OpenCV HSV: 색상 0~179). 형광 핑크 ≈ 140~175, 하늘색 ≈ 85~110
    "pink_h_lo": 140, "pink_h_hi": 175,
    "blue_h_lo": 85, "blue_h_hi": 110,
    "mk_s_min": 70,       # 채도 최소 (이보다 흐린 색은 무시: 흰 바닥 · 회색 그림자)
    "mk_v_min": 110,      # 밝기 최소
    "mk_area": 0.004,     # 마커로 볼 최소 크기 (잘라낸 화면 넓이 비율)
    "mk_near": 0.5,       # 마커 가운데가 이 높이(0 위 ~ 1 아래)보다 아래면 '가까이 옴'
}
PARAM_RANGES = {"cross_y": (0.4, 0.98), "cross_frac": (0.2, 0.9), "creep_time": (0.0, 1.5),
                "turn_speed": (0.2, 0.8), "turn_min": (0.0, 1.5), "turn_max": (1.0, 8.0),
                "turn_tol": (0.05, 0.5), "arrive_extra": (0.0, 1.5), "pass_hold": (0.0, 1.0), "by_dist": (0, 1),
                "pink_h_lo": (0, 179), "pink_h_hi": (0, 179), "blue_h_lo": (0, 179), "blue_h_hi": (0, 179),
                "mk_s_min": (0, 255), "mk_v_min": (0, 255), "mk_area": (0.0005, 0.05), "mk_near": (0.0, 0.95)}
DEFAULT_COST = {"a": 5.0, "b": 1.5, "c": 0.0}       # 기록이 없을 때: 1m당 5초, 회전당 1.5초


# ---------------------------------------------------------------------
# 저장 · 불러오기
# ---------------------------------------------------------------------
def _read(path, default):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return default


def _write(path, data):
    try:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=1)
    except OSError as e:
        print(os.path.basename(path), "저장 실패:", e)


def edge_key(a, b):
    """두 교차로 사이 선의 이름 (순서 무관): "0,0-1,0" """
    a, b = sorted([tuple(a), tuple(b)])
    return f"{a[0]},{a[1]}-{b[0]},{b[1]}"


# 시연 트랙 (그림 기준): 세로 위치 4곳 × 가로선 3개, 테이프가 없는 세로 구간 2개
#   위쪽 절반: 왼쪽 2번째 세로선 (x=1) · 아래쪽 절반: 오른쪽 2번째 세로선 (x=2)
#   xs · ys = 각 세로 · 가로 위치(cm). 실제로 붙인 길이를 재서 grid.json에서 고치면 경로 · 시간 계산이 더 정확해짐
DEMO_TRACK = {"cols": 4, "rows": 3, "xs": [0, 29, 77, 102], "ys": [0, 58, 105],
              "missing": ["1,0-1,1", "2,1-2,2"], "start": [3, 2], "heading": "W", "goal": [0, 0]}


class GridMap:
    def __init__(self, cols=3, rows=4, missing=(), xs=None, ys=None):
        self.cols, self.rows, self.missing = int(cols), int(rows), set(missing)
        self.xs = [float(v) for v in xs] if xs and len(xs) == self.cols else [40.0 * i for i in range(self.cols)]
        self.ys = [float(v) for v in ys] if ys and len(ys) == self.rows else [40.0 * j for j in range(self.rows)]

    def length(self, a, b):
        """두 교차로 사이 길이 (cm)"""
        return abs(self.xs[a[0]] - self.xs[b[0]]) + abs(self.ys[a[1]] - self.ys[b[1]])

    def arms(self, n):
        return {d for d, (dx, dy) in DIRS.items() if self.has_edge(n, (n[0] + dx, n[1] + dy))}

    def visible(self, n):
        """카메라가 '교차로'로 알아보는 지점인가: 선이 꺾이거나 갈라지는 곳.
        한 줄로 곧게 지나가기만 하는 곳(왼쪽 · 오른쪽만, 또는 위 · 아래만)은 화면에 가로선이 없어서 세지 않음"""
        a = self.arms(n)
        return not (a == {"E", "W"} or a == {"N", "S"})

    def inside(self, n):
        return 0 <= n[0] < self.cols and 0 <= n[1] < self.rows

    def has_edge(self, a, b):
        return self.inside(a) and self.inside(b) and abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1 \
            and edge_key(a, b) not in self.missing

    def toggle(self, a, b):
        k = edge_key(a, b)
        if k in self.missing:
            self.missing.discard(k)
        elif self.inside(a) and self.inside(b) and abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1:
            self.missing.add(k)

    def to_json(self):
        return {"cols": self.cols, "rows": self.rows, "xs": self.xs, "ys": self.ys, "missing": sorted(self.missing)}


def load_grid():
    d = _read(GRID_FILE, None) or dict(DEMO_TRACK)       # 처음에는 시연 트랙
    params = dict(DEFAULT_PARAMS)
    for k, v in (d.get("params") or {}).items():
        if k in params:
            params[k] = float(v)
    return GridMap(d.get("cols", 3), d.get("rows", 4), d.get("missing", []), d.get("xs"), d.get("ys")), params


def save_grid(gmap, params):
    _write(GRID_FILE, {**gmap.to_json(), "params": {k: round(v, 3) for k, v in params.items()}})


# ---------------------------------------------------------------------
# 경로 계산 (다익스트라) - 상태 = (좌표, 방향)
# ---------------------------------------------------------------------
def turn(h, action):
    return {"S": h, "L": LEFT[h], "R": RIGHT[h], "U": LEFT[LEFT[h]]}[action]


def plan_route(gmap, start, heading, goal, cost):
    """가장 빠른 길. 돌려줌: {"nodes": [...], "actions": [...], "moves", "turns", "time"} 또는 None
    actions[i] = nodes[i]에서 할 일 (S 직진 · L 왼쪽 · R 오른쪽 · U 뒤로 돌기는 출발점에서만)"""
    import heapq
    start, goal = tuple(start), tuple(goal)
    if not (gmap.inside(start) and gmap.inside(goal)) or heading not in DIRS:
        return None
    if not gmap.visible(goal):
        return None                                       # 도착은 카메라가 알아보는 교차로 · 모서리여야 함
    a, b = cost["a"], cost["b"]
    best = {(start, heading): 0.0}
    prev = {}
    pq = [(0.0, start, heading)]
    end_state = None
    while pq:
        t, n, h = heapq.heappop(pq)
        if t > best.get((n, h), 1e9) + 1e-9:
            continue
        if n == goal:
            end_state = (n, h)
            break
        options = ("S", "L", "R", "U") if n == start and (n, h) == (start, heading) else ("S", "L", "R")
        for act in options:
            h2 = turn(h, act)
            d = DIRS[h2]
            n2 = (n[0] + d[0], n[1] + d[1])
            if not gmap.has_edge(n, n2):
                continue
            t2 = t + a * gmap.length(n, n2) / 100 + {"S": 0, "L": b, "R": b, "U": 2 * b}[act]
            if t2 < best.get((n2, h2), 1e9) - 1e-9:
                best[(n2, h2)] = t2
                prev[(n2, h2)] = ((n, h), act)
                heapq.heappush(pq, (t2, n2, h2))
    if end_state is None:
        return None
    nodes, actions, s = [end_state[0]], [], end_state
    while s in prev:
        s, act = prev[s]
        nodes.append(s[0])
        actions.append(act)
    nodes.reverse()
    actions.reverse()
    turns = sum(1 for x in actions if x in "LR") + 2 * actions.count("U")
    moves = len(nodes) - 1
    length = sum(gmap.length(nodes[i], nodes[i + 1]) for i in range(moves)) / 100
    return {"nodes": [list(n) for n in nodes], "actions": actions, "moves": moves, "turns": turns,
            "length": round(length, 2),
            "time": round(best[end_state] + cost["c"], 2), "start_heading": heading}


# ---------------------------------------------------------------------
# 회귀: 걸린 시간 ≈ a × 거리(m) + b × 회전 수 + c
# ---------------------------------------------------------------------
def load_runs():
    return _read(RUNS_FILE, [])


def fit_cost(runs):
    """기록으로 a, b, c 구하기: 걸린 시간 ≈ a × 거리(m) + b × 회전 수 + c. 돌려줌: (cost, 설명 문자열)"""
    ok = [r for r in runs if r.get("done") and r.get("length", 0) > 0]
    if len(ok) >= 3 and len({(round(r["length"], 2), r["turns"]) for r in ok}) >= 2:
        X = np.array([[r["length"], r["turns"], 1.0] for r in ok])
        y = np.array([r["time"] for r in ok])
        use = [0, 1, 2]                                   # 시간은 음수가 될 수 없으므로 음수가 나온 항은 빼고 다시 맞춤
        for _ in range(3):
            coef, *_ = np.linalg.lstsq(X[:, use], y, rcond=None)
            neg = [use[i] for i, v in enumerate(coef) if v < 0 and use[i] != 0]
            if not neg:
                break
            use = [u for u in use if u not in neg]
        full = np.zeros(3)
        full[use] = coef
        a, b, c = max(0.2, float(full[0])), float(full[1]), float(full[2])
        pred = X @ np.array([a, b, c])
        ss = float(((y - y.mean()) ** 2).sum())
        r2 = 1 - float(((y - pred) ** 2).sum()) / ss if ss > 1e-9 else 1.0
        return {"a": a, "b": b, "c": c}, f"회귀 (주행 {len(ok)}번, R² {r2:.2f})"
    steps = [s for r in runs for s in r.get("steps", [])]
    mv = [s for s in steps if s["kind"] == "move" and s.get("len", 0) > 0]
    tn = [s["t"] for s in steps if s["kind"] == "turn"]
    if mv:
        a = sum(s["t"] for s in mv) / sum(s["len"] for s in mv)        # 1m당 초
        b = float(np.mean(tn)) if tn else DEFAULT_COST["b"]
        return {"a": a, "b": b, "c": 0.0}, f"구간 평균 (구간 {len(mv)}개, 회전 {len(tn)}번)"
    return dict(DEFAULT_COST), "기본값 (기록 없음)"


# ---------------------------------------------------------------------
# 교차로 인식 (비전)
# ---------------------------------------------------------------------
def _arms(mask, y_top, y_bot, p, edge=0.15):
    """y_top ~ y_bot(높이 비율) 사이의 가로 흰 줄. 차가 조금 비스듬해도 되도록 '열마다 흰 점이 있나'로 판단
    돌려줌: (가로줄 있음, 왼쪽 팔, 오른쪽 팔)"""
    h, w = mask.shape[:2]
    rows = mask[max(0, int(h * y_top)):min(h, int(h * y_bot) + 1)] > 0
    if rows.size == 0:
        return False, False, False
    cov = rows.any(axis=0)                                # 열마다 흰 점이 하나라도 있나
    e = max(1, int(w * edge))
    left, right = cov[:e].mean() > 0.8, cov[-e:].mean() > 0.8
    wide = cov.mean() >= p["cross_frac"]
    return bool(wide and (left or right)), bool(wide and left), bool(wide and right)


def horizontal_between(mask, y_top, y_bot, p):
    """교차로에 다가가는 중인가 (그 높이 사이에 가장자리까지 이어지는 가로 흰 줄)"""
    return _arms(mask, y_top, y_bot, p)[0]


def line_x_at(mask, y, band=0.12, max_w=0.2):
    """높이 y(비율)의 띠에서 '한 줄짜리' 선 위치. 없거나 여러 줄 · 넓은 덩어리(대각선 두 갈래, 가로선)면 None"""
    h, w = mask.shape[:2]
    b0, b1 = max(0, int(h * (y - band / 2))), min(h, int(h * (y + band / 2)) + 1)
    if b1 <= b0:
        return None
    cols = np.where((mask[b0:b1] > 0).sum(axis=0) >= (b1 - b0) / 4)[0]
    if len(cols) == 0 or cols[-1] - cols[0] > w * max_w:
        return None
    return float(cols.mean())


def detect_cross(mask, p, band=0.16):
    """cross_y 높이의 띠에서 가로 흰 줄 찾기 → 교차로
    돌려줌: {"cross": bool, "left": 왼쪽 팔, "right": 오른쪽 팔, "fwd": 앞쪽 선}"""
    h, w = mask.shape[:2]
    cross, left, right = _arms(mask, p["cross_y"] - band / 2, p["cross_y"] + band / 2, p)
    top = mask[: max(1, int(h * 0.25))] > 0               # 위쪽(먼 곳)에 앞으로 이어지는 선이 있나
    cols = np.where(top.mean(axis=0) > 0.25)[0]
    fwd = bool(len(cols) and abs(cols.mean() - w / 2) < w * 0.25)
    return {"cross": cross, "left": left, "right": right, "fwd": fwd}


# ---------------------------------------------------------------------
# 색 마커 인식 (핑크 = 출발, 하늘색 = 도착)
# ---------------------------------------------------------------------
def detect_marker(bgr, h_lo, h_hi, p):
    """잘라낸 카메라 화면(BGR)에서 그 색 범위의 가장 큰 덩어리
    돌려줌: None 또는 {"area": 넓이 비율, "box": (x, y, w, h), "cy": 가운데 높이 비율}"""
    import cv2
    if bgr is None or bgr.size == 0:
        return None
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    lo, hi = int(h_lo), int(h_hi)
    s_min, v_min = int(p["mk_s_min"]), int(p["mk_v_min"])
    if lo <= hi:
        m = cv2.inRange(hsv, (lo, s_min, v_min), (hi, 255, 255))
    else:                                                 # 빨강처럼 179 → 0을 넘어가는 범위
        m = cv2.inRange(hsv, (lo, s_min, v_min), (179, 255, 255)) | cv2.inRange(hsv, (0, s_min, v_min), (hi, 255, 255))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _, stats, cents = cv2.connectedComponentsWithStats(m)
    if n <= 1:
        return None
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = stats[i, cv2.CC_STAT_AREA] / float(m.shape[0] * m.shape[1])
    if area < p["mk_area"]:
        return None
    x, y, w, h = (int(v) for v in stats[i, :4])
    return {"area": round(area, 4), "box": (x, y, w, h), "cy": cents[i][1] / m.shape[0]}


# ---------------------------------------------------------------------
# 경로 주행 상태기계
# ---------------------------------------------------------------------
def _locked(fn):
    def wrap(self, *a, **k):
        with self.lock:
            return fn(self, *a, **k)
    return wrap


class GridNav:
    """step()이 매 프레임 바퀴 명령을 결정. 경로 주행 중이 아니면 None을 돌려 원래 주행에 맡김
    mode: idle · start_turn · follow · pass · creep · turn · arrived · error"""

    def __init__(self):
        self.mk = {"pink": None, "blue": None}           # 이번 프레임에 본 색 마커
        self.lock = threading.RLock()                    # 웹(조작)과 주행 반복이 동시에 건드리므로
        self.gmap, self.params = load_grid()
        self.runs = load_runs()
        self.cost, self.cost_note = fit_cost(self.runs)
        d = _read(GRID_FILE, None) or DEMO_TRACK
        self.start = tuple(d.get("start", (0, 0)))
        self.heading = d.get("heading", "N")
        self.goal = tuple(d.get("goal", (self.gmap.cols - 1, self.gmap.rows - 1)))
        self.plan_error = ""
        self.route = None
        self.reset()

    # ---- 웹에서 오는 조작 ----
    def reset(self):
        self.mode, self.note = "idle", ""
        self.idx, self.cur_heading, self.node = 0, self.heading, self.start
        self.t_mode = self.t_run = self.t_step = 0.0
        self.armed, self.clear_frames, self.turns_left, self.left_line = False, 0, 0, False
        self.turn_dir, self.after, self.hold_until, self.steps = None, None, 0.0, []
        self.started, self.good_steer = False, 0.0
        self.mk_hits = {"pink": 0, "blue": 0}
        self.start_seen, self.blue_used = False, False

    @_locked
    def command(self, cmd):
        op = (cmd or {}).get("op")
        if op == "start":
            self.start, self.heading = tuple(cmd["node"]), cmd.get("heading", self.heading)
            self.route = None
        elif op == "heading" and cmd.get("heading") in DIRS:
            self.heading, self.route = cmd["heading"], None
        elif op == "goal":
            self.goal, self.route = tuple(cmd["node"]), None
        elif op == "edge":
            self.gmap.toggle(cmd["a"], cmd["b"])
            save_grid(self.gmap, self.params)
            self.route = None
        elif op == "plan":
            self._plan()
        elif op == "by":                                 # 경로 기준 바꾸기: 시간 / 거리
            self.params["by_dist"] = 1.0 if cmd.get("value") == "dist" else 0.0
            save_grid(self.gmap, self.params)
            self.route = None
        elif op == "demo":                               # 시연 트랙으로 되돌리기
            self.gmap = GridMap(DEMO_TRACK["cols"], DEMO_TRACK["rows"], DEMO_TRACK["missing"], DEMO_TRACK["xs"], DEMO_TRACK["ys"])
            self.start, self.heading, self.goal = tuple(DEMO_TRACK["start"]), DEMO_TRACK["heading"], tuple(DEMO_TRACK["goal"])
            save_grid(self.gmap, self.params)
            self.route = None
        elif op == "go":
            if self.route is None:
                self._plan()
            if self.route:
                self.reset()
                self.mode, self.t_run = "start_turn", time.time()
                self.t_mode = self.t_step = self.t_run
        elif op == "stop":
            self.reset()
        elif op == "clear_runs":
            self.runs = []
            _write(RUNS_FILE, self.runs)
            self.cost, self.cost_note = fit_cost(self.runs)

    @_locked
    def _plan(self):
        if self.params.get("by_dist", 0) >= 0.5:
            # 최단 거리: 1m = 1점, 회전은 아주 작은 점수(거리가 같을 때만 회전 적은 길을 고르게)
            r = plan_route(self.gmap, self.start, self.heading, self.goal, {"a": 100.0, "b": 0.01, "c": 0.0})
            if r:                                        # 예상 시간은 시간 모델로 따로 계산
                r["time"] = round(self.cost["a"] * r["length"] + self.cost["b"] * r["turns"] + self.cost["c"], 2)
                r["by"] = "거리"
        else:
            r = plan_route(self.gmap, self.start, self.heading, self.goal, self.cost)
            if r:
                r["by"] = "시간"
        self.route = r
        if self.route:
            self.plan_error = ""
        elif not self.gmap.visible(self.goal):
            self.plan_error = "도착은 선이 꺾이거나 갈라지는 교차로 · 모서리만 됨 (곧게 지나가는 곳은 카메라가 못 알아봄)"
        else:
            self.plan_error = "갈 수 있는 길이 없음 (없앤 선 확인)"

    def set_params(self, incoming):
        changed = False
        for k, v in (incoming or {}).items():
            if k in self.params:
                try:
                    lo, hi = PARAM_RANGES[k]
                    v = max(lo, min(hi, float(v)))
                except (TypeError, ValueError):
                    continue
                if v != self.params[k]:
                    self.params[k], changed = v, True
        if changed:
            save_grid(self.gmap, self.params)

    @property
    def active(self):
        return self.mode not in ("idle", "arrived", "error")

    # ---- 내부 ----
    def _set(self, mode, now):
        self.mode, self.t_mode = mode, now
        self.t_seen = now
        if mode == "creep":
            self.under = False

    def _start_turn(self, action, now):
        """회전 방향과 '몇 번째 선에서 멈출지' 정하기: 돌면서 지나가는 선(지도에 있는 선)을 세고, 목표 방향의 선에서 멈춤
        (뒤로 돌기는 지나가는 선이 적은 쪽으로)"""
        h0, target = self.cur_heading, turn(self.cur_heading, action)
        arms = {d for d, (dx, dy) in DIRS.items()
                if self.gmap.has_edge(self.node, (self.node[0] + dx, self.node[1] + dy))}
        best = None
        for dname, nxt in (("R", RIGHT), ("L", LEFT)):
            if action in "LR" and dname != action:
                continue
            seq, h = [], h0
            while True:
                h = nxt[h]
                seq.append(h)
                if h == target:
                    break
            count = sum(1 for d in seq if d in arms) or 1
            if best is None or count < best[1]:
                best = (dname, count)
        self.turn_e = None
        self.turn_dir, self.turns_left = best
        self.left_line = False
        self.cur_heading = target
        self._set("turn", now)

    def _log_step(self, kind, now, length=0.0):
        self.steps.append({"kind": kind, "t": round(now - self.t_step, 3), "len": round(length, 3)})
        self.t_step = now

    def _finish(self, now, done, why=""):
        r = self.route or {}
        rec = {"time": round(now - self.t_run, 2), "moves": r.get("moves", 0), "turns": r.get("turns", 0),
               "length": r.get("length", 0),
               "pred": r.get("time"), "done": done, "steps": self.steps,
               "when": time.strftime("%Y-%m-%d %H:%M:%S")}
        if done:
            self.runs.append(rec)
            _write(RUNS_FILE, self.runs)
            self.cost, self.cost_note = fit_cost(self.runs)
        self.last_result = rec
        mk = ("" if self.blue_used else "  · 하늘색 마커는 못 봄 (교차로 수로 도착)") if done else ""
        self.note = why or (f"도착 {rec['time']:.1f}초 (예상 {rec['pred']}초)" + mk if done else "")
        self._set("arrived" if done else "error", now)

    def _node_reached(self, now):
        """교차로 하나 지남 → 다음 좌표로, 그 교차로에서 할 일 결정"""
        nodes, last = self.route["nodes"], len(self.route["nodes"]) - 1
        i0 = self.idx
        self.idx += 1
        while self.idx < last and not self.gmap.visible(tuple(nodes[self.idx])):
            self.idx += 1                                # 곧게 지나가는 지점은 화면에 안 보이므로 건너뜀
        seg = sum(self.gmap.length(tuple(nodes[i]), tuple(nodes[i + 1])) for i in range(i0, self.idx)) / 100
        self._log_step("move", now, seg)
        self.node = tuple(nodes[self.idx])
        if self.idx >= len(self.route["nodes"]) - 1:                  # 도착 교차로
            self.after = "arrive"
            self._set("creep", now)
            return
        act = self.route["actions"][self.idx]
        if act == "S":
            self._set("pass", now)
        else:
            self.after = act
            self._set("creep", now)

    @_locked
    def see_markers(self, bgr_roi):
        """매 프레임 색 마커 확인 (경로 주행 중이 아니어도 화면 · 웹 표시용으로 봄). 3프레임 연속이면 '확실히 봄'"""
        p = self.params
        for name, lo, hi in (("pink", p["pink_h_lo"], p["pink_h_hi"]), ("blue", p["blue_h_lo"], p["blue_h_hi"])):
            d = detect_marker(bgr_roi, lo, hi, p)
            self.mk[name] = d
            near = d is not None and d["cy"] >= p["mk_near"]
            self.mk_hits[name] = self.mk_hits[name] + 1 if near else 0

    def marker_near(self, name):
        return self.mk_hits.get(name, 0) >= 3

    @_locked
    def step(self, mask, width, x, follow_steer, now, auto, speed, look=0.6):
        """돌려줌: None(원래 주행) 또는 {"left", "right", "hold": bool, "note"}"""
        if self.mode == "idle":
            return None
        if self.mode in ("arrived", "error"):             # 도착 · 실패 후에는 '경로 중지'를 누를 때까지 정지
            return {"left": 0.0, "right": 0.0, "note": self.note + "  ('경로 중지' = 일반 주행)"}
        if not auto:                                     # 출발 버튼이 꺼져 있으면 기다림
            self.note = "출발(Space)을 눌러야 경로 주행"
            return {"left": 0.0, "right": 0.0, "note": self.note}
        if not self.started:                             # 실제로 움직이기 시작한 시각부터 잼
            self.started, self.note = True, ""
            self.t_run = self.t_mode = self.t_step = now
            self.start_seen = self.mk["pink"] is not None   # 출발할 때 핑크가 보였나 (출발점 확인)
        p = self.params
        cr = detect_cross(mask, p) if mask is not None else {"cross": False}
        err = None if x is None else (x - width / 2) / (width / 2)

        if self.mode == "start_turn":                    # 출발 교차로에서 첫 방향으로 돌기
            act = self.route["actions"][0] if self.route["actions"] else "S"
            if act == "S":
                self._set("follow", now)
            else:
                self._start_turn(act, now)
                self.after = "follow"
        if self.mode == "follow":
            if x is None:                                # 선을 계속 못 보면 위치를 잃은 것 → 정지
                if now - self.t_seen > 1.5:
                    self._finish(now, False, "선을 1.5초 넘게 못 찾아 정지 (위치를 잃음 · 차를 교차로에 다시 놓고 시작)")
                    return {"left": 0.0, "right": 0.0, "note": self.note}
            else:
                self.t_seen = now
            # 하늘색(도착) 마커가 가까이 보이면: 도착 교차로 앞 → 교차로 수가 어긋났어도 바로잡고 도착 처리
            if self.marker_near("blue") and not self.blue_used and self.idx < len(self.route["nodes"]) - 1:
                self.blue_used = True
                if self.idx != len(self.route["nodes"]) - 2:
                    self.note = f"하늘색 마커로 위치 바로잡음: ({self.node[0]},{self.node[1]})에서 도착 교차로로"
                self.idx = len(self.route["nodes"]) - 2      # 다음 교차로 = 도착
                self.armed = True
            self.clear_frames = 0 if cr["cross"] else self.clear_frames + 1
            if self.clear_frames >= 3:
                self.armed = True                        # 지난 교차로의 가로선이 다 지나감 → 다음 교차로 셀 준비
            if self.armed and cr["cross"]:
                self.armed = False
                self._node_reached(now)
            elif mask is not None and horizontal_between(mask, look - 0.15, p["cross_y"], p):
                # 가로선이 선 찾는 띠(look) ~ 교차로 높이 사이에 있음: C2 평균이 가로선 쪽으로 쏠리므로
                # 가로선이 보이기 전의 조향을 유지
                return {"hold": True, "steer": self.good_steer, "note": f"교차로 접근 ({self.node[0]},{self.node[1]}) → 다음"}
            else:
                if follow_steer is not None:
                    self.good_steer = follow_steer           # 가로선 없이 본 조향 (교차로에서 유지할 값)
                return None                              # 평소처럼 선 따라가기
        if self.mode == "pass":                          # 직진 통과: 가로선이 보이는 동안 하던 조향 유지
            if cr["cross"]:
                self.hold_until = now + p["pass_hold"]
            elif now > self.hold_until:
                self.clear_frames, self.armed = 0, False
                self._set("follow", now)
                return None
            return {"hold": True, "steer": self.good_steer, "note": f"직진 통과 {self.node}"}
        if self.mode == "creep":                         # 교차로 위로 가기: ① 가로선이 화면 아래로 사라질 때까지 ② 정해진 시간 더
            if not self.under:
                if mask is not None and horizontal_between(mask, p["cross_y"] - 0.1, 1.0, p):
                    self.t_mode = now                    # 아직 가로선이 보임
                elif now - self.t_mode > 0.1:
                    self.under, self.t_mode = True, now  # 가로선이 차 앞 바퀴 아래로 들어감
                return {"hold": True, "steer": self.good_steer, "note": f"교차로 {self.node} 진입"}
            limit = p["arrive_extra"] if self.after == "arrive" else p["creep_time"]
            if now - self.t_mode < limit:
                return {"hold": True, "steer": self.good_steer, "note": f"교차로 {self.node} 진입"}
            if self.after == "arrive":
                self._finish(now, True)
                return {"left": 0.0, "right": 0.0, "note": self.note}
            self._start_turn(self.after, now)
            self.after = "follow"
        if self.mode == "turn":
            t = now - self.t_mode
            if t > p["turn_max"]:
                self._finish(now, False, f"회전 실패: {p['turn_max']:.0f}초 안에 새 선을 못 찾음 → 정지")
                return {"left": 0.0, "right": 0.0, "note": self.note}
            # 새 선이 화면에 '세로로' 서면(위 · 아래 두 높이의 선 위치가 거의 같음) = 차가 새 선과 나란해짐 → 끝
            # 차가 교차로 한가운데서 조금 비켜 있어도 되도록 좌우 위치는 넉넉하게(화면 절반 안) 봄. 좌우는 선 따라가기가 바로잡음
            #   기울기(위 위치 − 아래 위치)가 0 근처이거나, 한 프레임 사이에 부호가 바뀌면(0을 건너뜀) 나란해진 것
            centered, tilt = False, None
            if mask is not None:
                xt, xb = line_x_at(mask, 0.75), line_x_at(mask, 0.97)   # 다음 교차로가 안 걸리게 차 가까운 두 높이
                if xt is not None and xb is not None:
                    tilt, e_now = xt - xb, ((xt + xb) / 2 - width / 2) / (width / 2)
                    crossed = self.turn_e is not None and tilt * self.turn_e < 0 and abs(tilt - self.turn_e) < width * 0.25
                    centered = abs(e_now) < 0.5 and (abs(tilt) < p["turn_tol"] * width / 12 or crossed)
            self.turn_e = tilt
            if not self.left_line:
                if t >= p["turn_min"] and not centered:
                    self.left_line = True                # 원래 선이 가운데에서 벗어남
            elif t >= p["turn_min"] and centered:        # 새 선이 가운데 들어옴
                self.turns_left -= 1
                if self.turns_left <= 0:
                    self._log_step("turn", now)
                    self.clear_frames, self.armed, self.good_steer = 0, False, 0.0
                    self._set("follow", now)
                    return None
                self.left_line, self.t_mode, self.turn_e = False, now, None  # 뒤로 돌기: 한 번 더
            v = p["turn_speed"]
            l, r = (-v, v) if self.turn_dir == "L" else (v, -v)
            return {"left": l, "right": r, "note": f"{'왼쪽' if self.turn_dir == 'L' else '오른쪽'} 회전 {self.node}"}
        return None

    def status(self):
        r = self.route
        nxt = None
        if r and self.active and self.idx + 1 < len(r["nodes"]):
            j = self.idx + 1                             # 다음에 '보이는' 교차로에서 할 일
            while j < len(r["nodes"]) - 1 and not self.gmap.visible(tuple(r["nodes"][j])):
                j += 1
            nxt = r["actions"][j] if j < len(r["actions"]) else "도착"
        return {"g_mode": self.mode, "g_node": list(self.node), "g_heading": self.cur_heading,
                "g_pink": self.mk["pink"] is not None, "g_blue": self.mk["blue"] is not None,
                "g_start_ok": self.start_seen,
                "g_note": self.note, "g_next": nxt, "g_idx": self.idx,
                "g_elapsed": round(time.time() - self.t_run, 1) if self.active else None}

    @_locked
    def view(self):
        """웹 격자 그림에 필요한 전체 상태"""
        return {"cols": self.gmap.cols, "rows": self.gmap.rows, "missing": sorted(self.gmap.missing),
                "start": list(self.start), "heading": self.heading, "goal": list(self.goal),
                "route": self.route, "cost": {k: round(v, 2) for k, v in self.cost.items()},
                "xs": self.gmap.xs, "ys": self.gmap.ys, "plan_error": self.plan_error,
                "visible": [[x, y] for x in range(self.gmap.cols) for y in range(self.gmap.rows)
                            if self.gmap.visible((x, y))],
                "cost_note": self.cost_note, "runs": len(self.runs),
                "last": getattr(self, "last_result", None), "params": self.params, **self.status()}


def draw_grid_status(view, nav, y0=0):
    """카메라 화면: 색 마커 상자(핑크 · 하늘) + 아래쪽에 경로 주행 상태 한 줄"""
    import cv2
    for name, col, label in (("pink", (180, 80, 255), "START"), ("blue", (255, 200, 80), "GOAL")):
        d = nav.mk.get(name)
        if d:
            x, y, w, h = d["box"]
            cv2.rectangle(view, (x, y0 + y), (x + w, y0 + y + h), col, 2)
            cv2.putText(view, label, (x, max(12, y0 + y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 2)
    if nav.mode == "idle":
        return view
    text = f"GRID {nav.mode.upper()} ({nav.node[0]},{nav.node[1]}) {nav.cur_heading}"
    cam_w = view.shape[1] // 2
    cv2.rectangle(view, (0, view.shape[0] - 46), (cam_w - 1, view.shape[0] - 24), (90, 0, 90), -1)
    cv2.putText(view, text, (6, view.shape[0] - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return view


# ---------------------------------------------------------------------
# 웹 화면: '트랙 경로' 칸 (도구의 PAGE에 <!--GRID--> 자리에 들어감)
# ---------------------------------------------------------------------
PANEL = r"""
<style>
 #gridpanel{max-width:640px;box-sizing:border-box;margin:14px 0;padding:10px 14px;border:1px solid #444;border-radius:10px;background:#1a1d24}
 #gridpanel h4{margin:0 0 8px;font-size:16px}
 #gridpanel .row{display:flex;gap:6px;flex-wrap:wrap;align-items:center;margin:6px 0;font-size:14px}
 #gridpanel button{padding:8px 12px;border-radius:6px;border:1px solid #555;background:#2a2a2a;color:#ddd;cursor:pointer;font-size:14px}
 #gridpanel button.sel{background:#1565c0;border-color:#90caf9;color:#fff}
 #gridpanel button.go{background:#2e7d32;color:#fff;font-weight:bold}
 #gridpanel button.stop{background:#c62828;color:#fff;font-weight:bold}
 #gsvg{width:100%;max-width:420px;display:block;margin:6px auto;background:#111;border-radius:8px;touch-action:manipulation}
 #ginfo{font-family:monospace;font-size:14px;color:#9cf;white-space:pre-wrap}
 #ginfo.on{color:#ffb74d;font-weight:bold}
 #gridpanel .gsl{display:grid;grid-template-columns:170px 1fr 50px;gap:6px;align-items:center;font-size:13px}
 #gridpanel details{margin-top:6px} #gridpanel p{color:#999;font-size:12px;margin:6px 0 0}
</style>
<div id="gridpanel">
 <h4>트랙 경로 (최단 시간)</h4>
 <div class="row">누르면: <button id="gm_start" class="sel">출발</button><button id="gm_goal">도착</button><button id="gm_edge">선 없애기/살리기</button>
   &nbsp;출발 방향: <button id="gh_N">↑</button><button id="gh_E">→</button><button id="gh_S">↓</button><button id="gh_W">←</button></div>
 <svg id="gsvg"></svg>
 <div class="row">경로 기준: <button id="gb_time">최단 시간</button><button id="gb_dist">최단 거리</button></div>
 <div class="row"><button id="g_plan">경로 계산</button><button id="g_go" class="go">경로 주행 시작</button><button id="g_stop" class="stop">경로 중지</button></div>
 <div id="ginfo">-</div>
 <details><summary>교차로 · 회전 · 색 마커 매개변수</summary><div id="gsliders"></div>
  <div class="row"><button id="g_clear">주행 기록 지우기</button><button id="g_demo">시연 트랙으로 되돌리기</button></div></details>
 <p>차를 출발 교차로 위에 놓고 방향을 맞춘 뒤 '경로 주행 시작' (출발 버튼도 같이 켜짐) · 교차로마다 마커 필요 없음<br>
 경로 = 1m당 a초 × 거리 + 회전당 b초가 가장 작은 길 · 도착할 때마다 기록해서 a · b · c를 회귀로 다시 구함<br>
 큰 원 = 카메라가 알아보는 교차로 · 모서리, 작은 빈 원 = 선이 곧게 지나가는 곳(세지 않음, 도착점 불가)<br>
 색 마커: 핑크 = 출발점, 하늘색 = 도착점 (교차로 바로 앞 선 옆). 하늘색이 가까이 보이면 도착 교차로로 바로잡음 · 카메라 화면에 START/GOAL 상자<br>
 트랙 모양 · 매개변수: grid.json, 주행 기록: grid_runs.json (src/pi)</p>
</div>
<script>
 let G = __G__, GM = 'start', GCMD = [];
 const GR = {cross_y:[0.4,0.98,0.02,'교차로 보는 높이'], cross_frac:[0.2,0.9,0.05,'가로선 최소 폭'],
   creep_time:[0,1.5,0.05,'교차로 진입 더 가기(초)'], turn_speed:[0.2,0.8,0.05,'회전 세기'],
   turn_min:[0,1.5,0.05,'회전 최소 시간(초)'], turn_max:[1,8,0.5,'회전 실패 판정(초)'],
   turn_tol:[0.05,0.5,0.05,'회전 끝 판정 오차'], arrive_extra:[0,1.5,0.05,'도착 후 더 가기(초)'],
   pass_hold:[0,1,0.05,'직진 통과 유지(초)'],
   pink_h_lo:[0,179,1,'핑크 색상 아래'], pink_h_hi:[0,179,1,'핑크 색상 위'],
   blue_h_lo:[0,179,1,'하늘 색상 아래'], blue_h_hi:[0,179,1,'하늘 색상 위'],
   mk_s_min:[0,255,5,'마커 채도 최소'], mk_v_min:[0,255,5,'마커 밝기 최소'],
   mk_area:[0.0005,0.05,0.0005,'마커 최소 크기'], mk_near:[0,0.95,0.05,'마커 가까움 높이']};
 const GP = Object.assign({}, G.params);
 (function(){
   const g=id=>document.getElementById(id), send=c=>GCMD.push(c);
   const M=30, svg=g('gsvg');
   const SC=()=>360/Math.max(1, G.xs[G.cols-1]-G.xs[0], G.ys[G.rows-1]-G.ys[0]);   // 실제 길이(cm) 비율대로 그림
   const px=(x)=>M+(G.xs[x]-G.xs[0])*SC(), py=(y)=>M+(G.ys[G.rows-1]-G.ys[y])*SC();
   const key=(a,b)=>{const [p,q]=[a,b].sort((u,v)=>u[0]-v[0]||u[1]-v[1]); return `${p[0]},${p[1]}-${q[0]},${q[1]}`;};
   function draw(){
     svg.setAttribute('viewBox',`0 0 ${2*M+(G.xs[G.cols-1]-G.xs[0])*SC()} ${2*M+(G.ys[G.rows-1]-G.ys[0])*SC()}`);
     const vis=new Set((G.visible||[]).map(v=>v[0]+','+v[1]));
     const miss=new Set(G.missing), onRoute=new Set();
     if(G.route){for(let i=0;i+1<G.route.nodes.length;i++) onRoute.add(key(G.route.nodes[i],G.route.nodes[i+1]));}
     let h='';
     for(let x=0;x<G.cols;x++)for(let y=0;y<G.rows;y++){
       for(const [dx,dy] of [[1,0],[0,1]]){const x2=x+dx,y2=y+dy; if(x2>=G.cols||y2>=G.rows) continue;
         const k=key([x,y],[x2,y2]), m=miss.has(k), r=onRoute.has(k);
         h+=`<line x1="${px(x)}" y1="${py(y)}" x2="${px(x2)}" y2="${py(y2)}" stroke="${m?'#333':r?'#ce93d8':'#ddd'}" stroke-width="${r?9:6}" stroke-dasharray="${m?'4 6':''}"/>`;
         h+=`<line data-e="${x},${y},${x2},${y2}" x1="${px(x)}" y1="${py(y)}" x2="${px(x2)}" y2="${py(y2)}" stroke="transparent" stroke-width="22" style="cursor:pointer"/>`;}}
     for(let x=0;x<G.cols;x++)for(let y=0;y<G.rows;y++){
       const st=G.start[0]==x&&G.start[1]==y, go=G.goal[0]==x&&G.goal[1]==y, car=G.g_mode!=='idle'&&G.g_node[0]==x&&G.g_node[1]==y;
       const v=vis.has(x+','+y);                        // 곧게 지나가는 지점은 작은 빈 원 (교차로로 세지 않음)
       h+=`<circle data-n="${x},${y}" cx="${px(x)}" cy="${py(y)}" r="${car?13:v?10:6}" fill="${car?'#ffb74d':st?'#ff4fd8':go?'#29b6f6':v?'#555':'#222'}" stroke="${v?'#fff':'#777'}" stroke-width="${car?3:1}" style="cursor:pointer"/>`;
       h+=`<text x="${px(x)+12}" y="${py(y)-12}" fill="#888" font-size="10" pointer-events="none">${x},${y}</text>`;}
     const hd=G.g_mode!=='idle'?G.g_heading:G.heading, n=G.g_mode!=='idle'?G.g_node:G.start, d={N:[0,-1],E:[1,0],S:[0,1],W:[-1,0]}[hd];
     h+=`<line x1="${px(n[0])}" y1="${py(n[1])}" x2="${px(n[0])+d[0]*24}" y2="${py(n[1])+d[1]*24}" stroke="#ffeb3b" stroke-width="4" marker-end="url(#ar)" pointer-events="none"/>`;
     svg.innerHTML=`<defs><marker id="ar" markerUnits="userSpaceOnUse" markerWidth="12" markerHeight="12" refX="6" refY="6" orient="auto"><path d="M0,0 L12,6 L0,12 z" fill="#ffeb3b"/></marker></defs>`+h;
     ['N','E','S','W'].forEach(k=>g('gh_'+k).classList.toggle('sel',k===G.heading));
     g('gb_time').classList.toggle('sel', !(G.params.by_dist>=0.5)); g('gb_dist').classList.toggle('sel', G.params.by_dist>=0.5);
     const A={S:'직진',L:'왼쪽',R:'오른쪽',U:'뒤로'}, M2={idle:'대기',start_turn:'출발 회전',follow:'선 따라가기',pass:'직진 통과',creep:'교차로 진입',turn:'회전',arrived:'도착',error:'정지'};
     let t='';
     if(G.route){t+=`경로: ${G.route.nodes.map(v=>'('+v+')').join('→')}\n할 일: ${G.route.actions.map(a=>A[a]).join(', ')} → 도착\n거리 ${G.route.length}m · 회전 ${G.route.turns} · 예상 ${G.route.time}초  (최단 ${G.route.by||'시간'} 기준)\n`;}
     else t+=(G.plan_error?`경로 없음: ${G.plan_error}`:'경로 없음: 출발 · 도착을 고르고 \'경로 계산\'')+'\n';
     t+=`시간 모델: ${G.cost.a}×거리(m) + ${G.cost.b}×회전 + ${G.cost.c}  (${G.cost_note})`;
     t+=`\n마커: 핑크(출발) ${G.g_pink?'보임':'-'} · 하늘(도착) ${G.g_blue?'보임':'-'}` + (G.g_mode!=='idle'&&G.g_start_ok?'  · 출발점 확인됨':'');
     if(G.g_mode!=='idle') t+=`\n상태: ${M2[G.g_mode]||G.g_mode}  (${G.g_node}) ${G.g_heading}` + (G.g_next?`  다음: ${A[G.g_next]||G.g_next}`:'') + (G.g_elapsed!=null?`  ${G.g_elapsed}초`:'') + (G.g_note?`\n${G.g_note}`:'');
     g('ginfo').textContent=t; g('ginfo').className=(G.g_mode&&!['idle','arrived'].includes(G.g_mode))?'on':'';
   }
   svg.onclick=e=>{const n=e.target.dataset.n, ed=e.target.dataset.e;
     if(n&&GM!=='edge'){const v=n.split(',').map(Number); if(GM==='start'){G.start=v; send({op:'start',node:v,heading:G.heading});} else {G.goal=v; send({op:'goal',node:v});} G.route=null; draw();}
     else if(ed&&GM==='edge'){const v=ed.split(',').map(Number); send({op:'edge',a:[v[0],v[1]],b:[v[2],v[3]]});}};
   ['start','goal','edge'].forEach(k=>g('gm_'+k).onclick=()=>{GM=k;['start','goal','edge'].forEach(j=>g('gm_'+j).classList.toggle('sel',j===k));});
   ['N','E','S','W'].forEach(k=>g('gh_'+k).onclick=()=>{G.heading=k; G.route=null; send({op:'heading',heading:k}); draw();});
   g('g_plan').onclick=()=>send({op:'plan'});
   g('gb_time').onclick=()=>{G.params.by_dist=0; GP.by_dist=0; G.route=null; send({op:'by',value:'time'}); draw();};
   g('gb_dist').onclick=()=>{G.params.by_dist=1; GP.by_dist=1; G.route=null; send({op:'by',value:'dist'}); draw();};
   g('g_go').onclick=()=>{send({op:'go'}); if(typeof auto!=='undefined'){auto=true; if(typeof render==='function') render();}};
   g('g_stop').onclick=()=>send({op:'stop'});
   g('g_demo').onclick=()=>{if(confirm('트랙 모양을 시연 트랙으로 되돌릴까요?')) send({op:'demo'});};
   g('g_clear').onclick=()=>{if(confirm('주행 기록을 지울까요? (회귀가 기본값으로 돌아감)')) send({op:'clear_runs'});};
   g('gsliders').innerHTML=Object.keys(GR).map(k=>`<div class="gsl"><span>${GR[k][3]}</span><input id="g_${k}" type="range" min="${GR[k][0]}" max="${GR[k][1]}" step="${GR[k][2]}" value="${GP[k]}"><b id="g_${k}v">${GP[k]}</b></div>`).join('');
   Object.keys(GR).forEach(k=>g('g_'+k).oninput=()=>{GP[k]=Number(g('g_'+k).value); g('g_'+k+'v').textContent=GP[k];});
   window.takeGrid=()=>{const c=GCMD; GCMD=[]; return {cmds:c, params:GP};};
   let last='';                                            // 바뀐 게 있을 때만 다시 그림 (누르는 도중에 그림이 바뀌지 않게)
   window.showGrid=r=>{if(r&&r.grid&&GCMD.length===0){const j=JSON.stringify(r.grid); if(j!==last){last=j; G=Object.assign(G,r.grid); draw();}}};
   draw();
 })();
</script>
"""


def panel_html(nav):
    return PANEL.replace("__G__", json.dumps(nav.view()))
