"""recovery.py
탈선 복귀 (cv_lab, dl_lab에서 사용)

선을 LOST_STOP 프레임 연속으로 놓치면
1. back_time초 동안 back_steer 방향으로 후진
2. PAUSE초 멈춰서 선 찾기
3. 못 찾으면 back_tries번까지 반복, 그래도 없으면 정지
후진 중에 선이 보이면 바로 멈추고 다시 주행한다.

back_steer가 +면 마지막으로 선을 본 쪽으로 머리를 돌리면서 후진.
초음파는 앞만 보기 때문에 back_time은 짧게 두는 게 안전하다.
설정값은 웹 '탈선 복귀' 칸에서 바꾸고 recovery.json에 저장됨
"""
import json
import os

ROOT = os.path.dirname(os.path.abspath(__file__))
PARAM_FILE = os.path.join(ROOT, "recovery.json")
DEFAULTS = {"back_on": 1.0, "back_speed": 0.3, "back_time": 0.6, "back_steer": 0.5, "back_tries": 2.0}
RANGES = {"back_speed": (0.1, 0.6), "back_time": (0.2, 3.0), "back_steer": (-1.0, 1.0), "back_tries": (1, 5), "back_on": (0, 1)}
PAUSE = 0.3                 # 후진이 끝나고 멈춰서 선을 찾는 시간 (초)
RESET_AFTER = 1.0           # 선을 이 시간(초) 이상 계속 보면 시도 횟수 초기화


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


def clean(k, v):
    lo, hi = RANGES[k]
    return max(lo, min(hi, float(v)))


def save_params(p):
    try:
        with open(PARAM_FILE, "w", encoding="utf-8") as f:
            json.dump({k: round(p[k], 3) for k in DEFAULTS}, f)
    except OSError as e:
        print("recovery.json 저장 실패:", e)


def apply_web(params, incoming):
    """웹에서 온 값 반영. 바뀐 게 있으면 저장하고 True"""
    changed = False
    for k, v in (incoming or {}).items():
        if k in params:
            try:
                v = clean(k, v)
            except (TypeError, ValueError):
                continue
            if v != params[k]:
                params[k] = v
                changed = True
    if changed:
        save_params(params)
    return changed


class Recovery:
    """매 프레임 update() -> "none"(원래 주행) / "back"(후진: self.steer 사용) / "pause"(정지하고 찾기) / "fail"(정지)"""

    def __init__(self):
        self.reset()
        self.side = 0               # 선을 마지막으로 본 쪽: +1 오른쪽, -1 왼쪽, 0 모름

    def reset(self):
        self.active, self.until, self.pause_until = False, 0.0, 0.0
        self.tries, self.seen_since, self.steer = 0, None, 0.0

    def update(self, seen, seen_steer, give_up, auto, now, p):
        """seen: 이번 프레임에 선을 봤나, seen_steer: 그때의 조향, give_up: 원래라면 정지할 상황인가"""
        if not auto:
            self.reset()
            return "none"
        if seen:
            if seen_steer is not None and abs(seen_steer) > 0.05:
                self.side = 1 if seen_steer > 0 else -1
            if self.seen_since is None:
                self.seen_since = now
            if now - self.seen_since >= RESET_AFTER:
                self.tries = 0
            self.active, self.pause_until = False, 0.0          # 후진 중에 선을 찾으면 바로 앞으로
            return "none"
        self.seen_since = None
        if not give_up:
            return "none"                                         # 잠깐 놓침(HOLD)은 원래대로
        if self.active:
            if now < self.until:
                return "back"
            self.active, self.pause_until = False, now + PAUSE
        if now < self.pause_until:
            return "pause"
        if p.get("back_on", 0) >= 0.5 and self.tries < int(round(p.get("back_tries", 0))):
            self.tries += 1
            self.active, self.until = True, now + p["back_time"]
            # 후진에서 조향이 -면 차 머리가 오른쪽으로 돈다 -> 선이 오른쪽(+)에 있었으면 -로 후진
            self.steer = -self.side * p["back_steer"]
            return "back"
        return "fail"

    def note(self, mode, p):
        if mode == "back":
            return f"BACK {self.tries}/{int(round(p['back_tries']))}  steer {self.steer:+.2f}"
        if mode == "pause":
            return f"SEARCH {self.tries}/{int(round(p['back_tries']))}"
        if mode == "fail":
            return "LOST  복귀 실패 → 정지 (차를 선 위에 두면 다시 출발)"
        return ""


# ---------------------------------------------------------------------
# 웹 화면: 주행 설정과 따로 떨어진 '탈선 복귀' 칸 (도구의 PAGE에 <!--RECOVERY--> 자리에 들어감)
# ---------------------------------------------------------------------
PANEL = r"""
<style>
 #backpanel{max-width:640px;box-sizing:border-box;margin:14px 0;padding:10px 14px;border:1px solid #444;border-radius:10px;background:#1b1b22}
 #backpanel h4{margin:0 0 8px;font-size:16px;display:flex;justify-content:space-between;align-items:center}
 #backpanel label{font-size:14px;font-weight:normal}
 #backpanel .bsl{display:grid;grid-template-columns:150px 1fr 50px;gap:6px;align-items:center;font-size:14px}
 #binfo{font-family:monospace;font-size:14px;margin-top:6px;color:#9ad}
 #binfo.on{color:#ff8a65;font-weight:bold}
 #backpanel p{color:#999;font-size:12px;margin:6px 0 0}
</style>
<div id="backpanel">
 <h4>탈선 복귀 (후진) <label><input type="checkbox" id="back_on"> 사용</label></h4>
 <div id="bsliders"></div>
 <div id="binfo">대기</div>
 <p>선을 계속 놓치면 정지하는 대신 '각도'로 '시간'만큼 후진 → 잠깐 멈춰 선 찾기 → 없으면 다시 (최대 시도 횟수)<br>
 각도 + = 차 머리를 선을 마지막으로 본 쪽으로 돌리며 후진 · 반대로 돌면 − · 0 = 똑바로 후진 · 뒤쪽 장애물은 못 보니 시간은 짧게 시작<br>
 값은 자동 저장 (recovery.json, cv_lab · dl_lab 공통)</p>
</div>
<script>
 const B = __B__;
 const BR = {back_speed:[0.1,0.6,0.05,'후진 속도'], back_time:[0.2,3,0.1,'후진 시간(초) · 길이'],
             back_steer:[-1,1,0.05,'후진 각도'], back_tries:[1,5,1,'최대 시도 횟수']};
 (function(){
   const g=id=>document.getElementById(id);
   g('bsliders').innerHTML = Object.keys(BR).map(k=>`<div class="bsl"><span>${BR[k][3]}</span><input id="${k}" type="range" min="${BR[k][0]}" max="${BR[k][1]}" step="${BR[k][2]}" value="${B[k]}"><b id="${k}v">${B[k]}</b></div>`).join('');
   Object.keys(BR).forEach(k=>g(k).oninput=()=>{B[k]=Number(g(k).value); g(k+'v').textContent=B[k];});
   g('back_on').checked = B.back_on >= 0.5;
   g('back_on').onchange=()=>{B.back_on = g('back_on').checked ? 1 : 0;};
   window.showBack = r=>{
     const m = r && r.back || 'none', el = g('binfo');
     const T = {none:'대기', back:'후진 중', pause:'멈춰서 선 찾는 중', fail:'복귀 실패 → 정지'};
     el.textContent = `${T[m]||m}` + (r && r.tries ? `  (${r.tries}/${Math.round(B.back_tries)})` : '') + (B.back_on>=0.5 ? '' : '  · 꺼짐');
     el.className = (m==='back'||m==='pause'||m==='fail') ? 'on' : '';
   };
 })();
</script>
"""


def panel_html(params):
    return PANEL.replace("__B__", json.dumps(params))
