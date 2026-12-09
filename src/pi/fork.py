"""fork.py - 갈림길 선택 (웹에서 왼쪽 / 오른쪽을 골라 두면 갈림길에서 그쪽 선을 따라감)

  cv_lab.py · dl_lab.py가 불러 쓴다 (src/pi에 둠).

  원리
    선을 찾는 띠(C2와 같은 위치)에서 흰 열을 '덩어리'로 나눈다. 덩어리가 2개 이상이면 갈림길.
    - 왼쪽 선택   → 가장 왼쪽 덩어리의 가운데를 선 위치로 사용
    - 오른쪽 선택 → 가장 오른쪽 덩어리
    - 자동        → 직전에 따라가던 위치와 가장 가까운 덩어리 (원래 C2는 두 갈래의 '평균'을 잡아서
                    가운데 빈 바닥으로 가 버림)
    갈림길이 화면에서 사라지고 fork_hold초가 지나면 '지나감'으로 보고, '한 번만'이 켜져 있으면 자동으로 돌아간다.
  cv_lab: 고른 선 위치로 원래 PD 조향을 계산 (라벨 · 녹화도 그 값)
  dl_lab: 모델은 갈림길에서 어느 쪽인지 모르므로, 갈림길 + 왼쪽/오른쪽 선택일 때만 고른 선 위치로 조향을 덮어씀

  매개변수 (웹 화면 '갈림길' 칸에서 따로 조절, fork.json에 자동 저장 → 두 도구가 같은 값)
    fork_once   한 번만: 갈림길을 지나면 선택을 '자동'으로 되돌림
    fork_gap    두 덩어리 사이 최소 간격 (화면 폭 비율). 이보다 가까우면 한 선으로 봄 (선 끊김 · 잡음 무시)
    fork_min_w  덩어리 최소 폭 (화면 폭 비율). 이보다 좁으면 잡음으로 버림
    fork_hold   갈림길이 안 보인 뒤 '지나감'으로 볼 때까지 시간 (초)
    fork_kp     dl_lab에서 갈림길일 때 조향 세기 (조향 = fork_kp × 오차)
"""
import json
import os

import numpy as np

ROOT = os.path.dirname(os.path.abspath(__file__))
PARAM_FILE = os.path.join(ROOT, "fork.json")
DEFAULTS = {"fork_once": 1.0, "fork_gap": 0.08, "fork_min_w": 0.02, "fork_hold": 1.0, "fork_kp": 1.5}
RANGES = {"fork_once": (0, 1), "fork_gap": (0.02, 0.4), "fork_min_w": (0.005, 0.15),
          "fork_hold": (0.2, 3.0), "fork_kp": (0.5, 3.0)}
CHOICES = ("left", "none", "right")


def load_params():
    p = dict(DEFAULTS)
    try:
        with open(PARAM_FILE, encoding="utf-8") as f:
            for k, v in json.load(f).items():
                if k in p:
                    p[k] = float(v)
    except Exception:
        pass
    return p


def save_params(p):
    try:
        with open(PARAM_FILE, "w", encoding="utf-8") as f:
            json.dump({k: round(p[k], 3) for k in DEFAULTS}, f)
    except OSError as e:
        print("fork.json 저장 실패:", e)


def apply_web(params, incoming):
    """웹에서 온 값 반영 (범위 제한). 바뀐 게 있으면 저장하고 True"""
    changed = False
    for k, v in (incoming or {}).items():
        if k in params:
            try:
                lo, hi = RANGES[k]
                v = max(lo, min(hi, float(v)))
            except (TypeError, ValueError):
                continue
            if v != params[k]:
                params[k] = v
                changed = True
    if changed:
        save_params(params)
    return changed


def find_segments(mask, look, gap_frac=0.08, min_w_frac=0.02, band=0.16):
    """C2와 같은 띠에서 흰 열 덩어리들 [(x0, x1), ...] (왼쪽부터). 갈림길이면 2개 이상"""
    h, w = mask.shape[:2]
    b0 = max(0, int(h * look - h * band / 2))
    b1 = min(h, int(h * look + h * band / 2))
    if b1 <= b0:
        return []
    on = (mask[b0:b1] > 0).sum(axis=0) >= (b1 - b0) / 4          # C2와 같은 기준: 띠 높이의 1/4 이상
    xs = np.where(on)[0]
    if len(xs) == 0:
        return []
    gap, min_w = max(1, int(w * gap_frac)), max(1, int(w * min_w_frac))
    segs, start, prev = [], xs[0], xs[0]
    for x in xs[1:]:
        if x - prev > gap:                                        # 간격이 넓으면 새 덩어리
            segs.append((int(start), int(prev)))
            start = x
        prev = x
    segs.append((int(start), int(prev)))
    return [s for s in segs if s[1] - s[0] + 1 >= min_w]


class ForkChooser:
    """choice: "left" / "none"(자동) / "right". pick()이 갈림길일 때 쓸 선 위치(x)를 돌려줌 (아니면 None)"""

    def __init__(self):
        self.choice, self.in_fork, self.last_fork_t, self.passed = "none", False, 0.0, 0
        self.segs, self.x = [], None

    def set_choice(self, c):
        if c in CHOICES:
            self.choice = c

    def pick(self, segs, width, prev_x, now, p):
        self.segs = segs
        fork = len(segs) >= 2
        if fork:
            self.in_fork, self.last_fork_t = True, now
        elif self.in_fork and now - self.last_fork_t > p["fork_hold"]:
            self.in_fork = False                                  # 갈림길 지나감
            self.passed += 1
            if p.get("fork_once", 1) >= 0.5:
                self.choice = "none"
        if not fork:
            self.x = None
            return None
        centers = [(a + b) / 2 for a, b in segs]
        if self.choice == "left":
            x = centers[0]
        elif self.choice == "right":
            x = centers[-1]
        else:
            ref = prev_x if prev_x is not None else width / 2
            x = min(centers, key=lambda c: abs(c - ref))          # 따라가던 선과 가까운 쪽
        self.x = x
        return x

    def status(self):
        return {"fork": len(self.segs) >= 2, "fork_n": len(self.segs), "fork_choice": self.choice,
                "fork_passed": self.passed}


def draw_fork(view, y0, mask_h, look, chooser, band=0.16):
    """카메라 화면에 덩어리(노랑)와 고른 선(보라), 선택 표시"""
    import cv2
    yb = y0 + int(mask_h * look)
    if len(chooser.segs) >= 2:
        for a, b in chooser.segs:
            cv2.line(view, (a, yb + 12), (b, yb + 12), (0, 255, 255), 3)
        if chooser.x is not None:
            cv2.circle(view, (int(chooser.x), yb + 12), 7, (255, 0, 255), -1)
    label = {"left": "<< LEFT", "right": "RIGHT >>", "none": ""}[chooser.choice]
    if label or len(chooser.segs) >= 2:
        text = ("FORK " if len(chooser.segs) >= 2 else "") + label
        cam_w = view.shape[1] // 2
        cv2.putText(view, text, (cam_w - 8 - 9 * len(text), 64), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)
    return view


# ---------------------------------------------------------------------
# 웹 화면: 주행 설정과 따로 떨어진 '갈림길' 칸 (도구의 PAGE에 <!--FORK--> 자리에 들어감)
# ---------------------------------------------------------------------
PANEL = r"""
<style>
 #forkpanel{max-width:640px;box-sizing:border-box;margin:14px 0;padding:10px 14px;border:1px solid #444;border-radius:10px;background:#1b221d}
 #forkpanel h4{margin:0 0 8px;font-size:16px;display:flex;justify-content:space-between;align-items:center}
 #forkpanel label{font-size:14px;font-weight:normal}
 #forkbtns{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;margin-bottom:8px}
 #forkbtns button{padding:14px 0;font-size:18px;font-weight:bold;border-radius:8px;border:2px solid #555;background:#2a2a2a;color:#ddd;cursor:pointer}
 #forkbtns button.sel{background:#8e24aa;border-color:#ce93d8;color:#fff}
 #forkpanel .fsl{display:grid;grid-template-columns:170px 1fr 50px;gap:6px;align-items:center;font-size:14px}
 #finfo{font-family:monospace;font-size:14px;margin-top:6px;color:#9d9}
 #finfo.on{color:#ff8a65;font-weight:bold}
 #forkpanel p{color:#999;font-size:12px;margin:6px 0 0}
</style>
<div id="forkpanel">
 <h4>갈림길 <label><input type="checkbox" id="fork_once"> 한 번만 (지나면 자동으로)</label></h4>
 <div id="forkbtns"><button id="fk_left">◀ 왼쪽</button><button id="fk_none">자동</button><button id="fk_right">오른쪽 ▶</button></div>
 <div id="fsliders"></div>
 <div id="finfo">자동</div>
 <p>갈림길 전에 방향을 골라 두면, 선이 두 갈래로 보일 때 그쪽 선을 따라감 · 키보드 ← → (↓ = 자동)<br>
 자동 = 따라가던 선과 가까운 쪽 · 노란 막대 = 찾은 갈래, 보라 점 = 고른 선<br>
 값은 자동 저장 (fork.json, cv_lab · dl_lab 공통) · 방향 선택은 프로그램을 켤 때마다 '자동'</p>
</div>
<script>
 const F = __F__;
 let FC = null;                                            // 버튼을 누른 순간에만 서버로 보냄
 const FR = {fork_gap:[0.02,0.4,0.01,'갈래 사이 최소 간격'], fork_min_w:[0.005,0.15,0.005,'갈래 최소 폭'],
             fork_hold:[0.2,3,0.1,'지나감 판단 시간(초)'], fork_kp:[0.5,3,0.1,'조향 세기 (dl_lab)']};
 (function(){
   const g=id=>document.getElementById(id);
   g('fsliders').innerHTML = Object.keys(FR).map(k=>`<div class="fsl"><span>${FR[k][3]}</span><input id="${k}" type="range" min="${FR[k][0]}" max="${FR[k][1]}" step="${FR[k][2]}" value="${F[k]}"><b id="${k}v">${F[k]}</b></div>`).join('');
   Object.keys(FR).forEach(k=>g(k).oninput=()=>{F[k]=Number(g(k).value); g(k+'v').textContent=F[k];});
   g('fork_once').checked = F.fork_once >= 0.5;
   g('fork_once').onchange=()=>{F.fork_once = g('fork_once').checked ? 1 : 0;};
   const choose=c=>{FC=c; mark(c);};
   const mark=c=>['left','none','right'].forEach(k=>g('fk_'+k).classList.toggle('sel', k===c));
   ['left','none','right'].forEach(k=>g('fk_'+k).onclick=()=>choose(k));
   document.addEventListener('keydown', e=>{
     const m={ArrowLeft:'left', ArrowRight:'right', ArrowDown:'none'}[e.key];
     if(m){e.preventDefault(); choose(m);}
   });
   window.takeFC = ()=>{const c=FC; FC=null; return c;};
   window.showFork = r=>{
     if(!r) return;
     if(FC===null && r.fork_choice) mark(r.fork_choice);    // '한 번만'으로 서버가 자동으로 되돌린 것도 반영
     const T={left:'왼쪽', none:'자동', right:'오른쪽'}, el=g('finfo');
     el.textContent = `선택: ${T[r.fork_choice]||'-'}` + (r.fork ? `  ·  갈림길 감지 (${r.fork_n}갈래)` : '') + `  ·  지난 갈림길 ${r.fork_passed||0}`;
     el.className = r.fork ? 'on' : '';
   };
   mark('none');
 })();
</script>
"""


def panel_html(params):
    return PANEL.replace("__F__", json.dumps(params))
