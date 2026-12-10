"""color_stop.py - 색 표지 정지 (cv_lab.py · dl_lab.py가 불러 씀, src/pi에 둠)

  핑크 표지를 보면 → 정지 (도착). 웹에서 '정지'를 눌렀다가 다시 '출발'하면 다시 감 (출발 직후 잠깐은 핑크 무시)
  핑크는 '핑크 인정 시간'(처음 0.1초) 동안 계속 보여야 멈춤 (잠깐 스친 핑크빛에는 안 멈춤)
  하늘색 표지를 보면 → 5초 멈췄다가 다시 출발 (출발 뒤 잠깐은 같은 하늘색 표지를 무시해서 지나감)

  선 따라가기는 그대로. 정지 판단만 더함 (바퀴 0 명령)
  매개변수: 웹 화면 '색 정지' 칸 (colorstop.json에 자동 저장 → 두 도구가 같은 값)
"""
import json
import os

import numpy as np

ROOT = os.path.dirname(os.path.abspath(__file__))
PARAM_FILE = os.path.join(ROOT, "colorstop.json")
DEFAULTS = {
    "on": 1.0,              # 사용
    "wait": 5.0,            # 하늘색을 보면 멈추는 시간(초)
    "pk_time": 0.1,         # 핑크가 이 시간(초) 동안 계속 보여야 정지
    "pass": 3.0,            # 다시 출발한 뒤 이 시간(초) 동안은 표지를 무시 (표지를 지나가도록)
    "pk_lo": 140, "pk_hi": 175,   # 핑크 색상 범위 (OpenCV HSV 0~179)
    "sk_lo": 85, "sk_hi": 105,    # 하늘색 색상 범위
    "s_min": 60, "v_min": 90,     # 채도 · 밝기 최소 (흰 바닥 · 검은 선 · 그림자 무시)
    "area": 0.003,          # 표지로 볼 최소 크기 (화면 넓이 비율)
    "near": 0.0,            # 표지 아래끝이 화면 위에서 이 비율보다 아래로 와야 멈춤 (0 = 보이자마자, 클수록 가까이 와서 멈춤)
}
RANGES = {"on": (0, 1), "wait": (0.5, 30), "pass": (0.5, 10), "pk_lo": (0, 179), "pk_hi": (0, 179),
          "sk_lo": (0, 179), "sk_hi": (0, 179), "pk_time": (0.05, 3.0), "s_min": (0, 255), "v_min": (0, 255),
          "area": (0.0005, 0.05), "near": (0, 0.95)}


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
            json.dump({k: round(p[k], 4) for k in DEFAULTS}, f)
    except OSError as e:
        print("colorstop.json 저장 실패:", e)


def apply_web(params, incoming):
    changed = False
    for k, v in (incoming or {}).items():
        if k in params:
            try:
                lo, hi = RANGES[k]
                v = max(lo, min(hi, float(v)))
            except (TypeError, ValueError):
                continue
            if v != params[k]:
                params[k], changed = v, True
    if changed:
        save_params(params)
    return changed


def detect(hsv, lo, hi, p):
    """HSV 화면에서 색상 lo~hi인 가장 큰 덩어리. 없으면 None, 있으면 {"box", "area", "near"}"""
    import cv2
    lo, hi, s_min, v_min = int(lo), int(hi), int(p["s_min"]), int(p["v_min"])
    if lo <= hi:
        m = cv2.inRange(hsv, (lo, s_min, v_min), (hi, 255, 255))
    else:
        m = cv2.inRange(hsv, (lo, s_min, v_min), (179, 255, 255)) | cv2.inRange(hsv, (0, s_min, v_min), (hi, 255, 255))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _, stats, _ = cv2.connectedComponentsWithStats(m)
    if n <= 1:
        return None
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = stats[i, cv2.CC_STAT_AREA] / float(m.shape[0] * m.shape[1])
    if area < p["area"]:
        return None
    x, y, w, h = (int(v) for v in stats[i, :4])
    return {"box": (x, y, w, h), "area": round(float(area), 4), "near": (y + h) >= p["near"] * m.shape[0]}


PK_GAP = 0.2          # 핑크가 이 시간(초)보다 짧게 안 보이는 건 계속 보인 걸로 침 (흔들림)
RESTART_OFF = 1.0     # 출발이 이 시간(초) 넘게 꺼져 있다가 켜져야 '다시 출발' (핑크 정지 풀림)


class ColorStop:
    """매 프레임 update() → True면 바퀴를 멈춤"""

    def __init__(self):
        self.mode = "run"          # run · pink(정지) · sky(대기)
        self.until = 0.0           # 하늘색 대기 끝나는 시각
        self.ignore_until = 0.0    # 이 시각까지 표지 무시
        self.pk = self.sk = None
        self.hits = {"pk": 0, "sk": 0}
        self.pk_since = None       # 핑크가 계속 보이기 시작한 시각
        self.pk_last = -9.0        # 핑크를 마지막으로 본 시각
        self.was_auto = False
        self.off_t = None          # 출발이 꺼진 시각 (웹 신호가 잠깐 끊긴 것과 진짜 '정지'를 구분)
        self.now = 0.0

    def update(self, bgr, auto, now, p):
        import cv2
        self.now = now
        if not auto and self.off_t is None:
            self.off_t = now
        if auto and not self.was_auto:
            # 웹 신호가 잠깐 끊겨도(0.5초) 출발이 꺼졌다 켜진 것처럼 보임 → 1초 넘게 꺼져 있었을 때만 '다시 출발'로 봄
            if self.off_t is not None and now - self.off_t >= RESTART_OFF:
                self.mode = "run"                         # 핑크 정지 풀고 잠깐 표지 무시
                self.ignore_until = now + p["pass"]
        if auto:
            self.off_t = None
        self.was_auto = auto
        if p.get("on", 1) < 0.5:
            self.mode, self.pk, self.sk, self.pk_since = "run", None, None, None
            return False
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        self.pk = detect(hsv, p["pk_lo"], p["pk_hi"], p)
        self.sk = detect(hsv, p["sk_lo"], p["sk_hi"], p)
        for k, d in (("pk", self.pk), ("sk", self.sk)):
            self.hits[k] = self.hits[k] + 1 if (d and d["near"]) else max(0, self.hits[k] - 1)
        if self.pk and self.pk["near"]:                   # 핑크가 계속 보인 시간 재기 (한 프레임 놓침은 봐줌)
            if self.pk_since is None or now - self.pk_last > PK_GAP:
                self.pk_since = now
            self.pk_last = now
        elif now - self.pk_last > PK_GAP:
            self.pk_since = None
        if self.mode == "sky" and now >= self.until:      # 5초 끝 → 출발, 잠깐 하늘색 무시
            self.mode, self.ignore_until = "run", now + p["pass"]
        if self.mode == "run" and auto and now >= self.ignore_until:
            if self.pk_since is not None and now - self.pk_since >= p["pk_time"] - 1e-6:
                self.mode = "pink"
                print(f"[색 정지] 핑크 {p['pk_time']:.1f}초 → 정지 (웹에서 정지 후 다시 출발하면 재출발)")
            elif self.hits["sk"] >= 2:                    # 2프레임 연속 보이면 인정
                self.mode, self.until = "sky", now + p["wait"]
                print(f"[색 정지] 하늘색 → {p['wait']:.0f}초 대기")
        return self.mode != "run"

    def left(self):
        return max(0.0, self.until - self.now)

    def note(self):
        if self.mode == "pink":
            return "PINK STOP (press start again)"
        if self.mode == "sky":
            return f"SKY WAIT {self.left():.1f}s"
        return ""

    def status(self):
        return {"cs_mode": self.mode, "cs_left": round(self.left(), 1),
                "cs_ign": round(max(0.0, self.ignore_until - self.now), 1),
                "cs_pk": self.pk is not None, "cs_sk": self.sk is not None,
                "cs_pkt": round(self.now - self.pk_since, 1) if self.pk_since is not None else 0}


def draw_color(view, cs):
    """카메라 화면에 표지 상자 + 상태 글자"""
    import cv2
    for d, color in ((cs.pk, (180, 80, 255)), (cs.sk, (255, 200, 60))):
        if d:
            x, y, w, h = d["box"]
            cv2.rectangle(view, (x, y), (x + w, y + h), color if d["near"] else (150, 150, 150), 2)
    text = cs.note()
    if text:
        cam_w = view.shape[1] // 2
        color = (180, 80, 255) if cs.mode == "pink" else (255, 200, 60)
        cv2.putText(view, text, (cam_w - 10 - 9 * len(text), 64), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
    return view


# ---------------------------------------------------------------------
# 웹 화면: 주행 설정과 따로 떨어진 '색 정지' 칸 (도구의 PAGE에 <!--COLOR--> 자리에 들어감)
# ---------------------------------------------------------------------
PANEL = r"""
<style>
 #cspanel{max-width:640px;box-sizing:border-box;margin:14px 0;padding:10px 14px;border:1px solid #444;border-radius:10px;background:#22201a}
 #cspanel h4{margin:0 0 8px;font-size:16px;display:flex;justify-content:space-between;align-items:center}
 #cspanel label{font-size:14px;font-weight:normal}
 #cspanel .csl{display:grid;grid-template-columns:170px 1fr 60px;gap:6px;align-items:center;font-size:14px}
 #csinfo{font-family:monospace;font-size:14px;margin-top:6px;color:#ddd}
 #csinfo.pink{color:#ff4fd8;font-weight:bold}
 #csinfo.sky{color:#4fd2ff;font-weight:bold}
 #cspanel p{color:#999;font-size:12px;margin:6px 0 0}
</style>
<div id="cspanel">
 <h4>색 정지 (핑크 정지 · 하늘색 대기) <label><input type="checkbox" id="cs_on"> 사용</label></h4>
 <div id="csliders"></div>
 <div id="csinfo">대기</div>
 <p>핑크 = '핑크 인정 시간' 동안 계속 보이면 정지 (다시 가려면 '정지' 누르고 1초 뒤 '출발') · 하늘색 = 대기 시간만큼 멈췄다가 출발<br>
 출발한 뒤 '지나가는 시간' 동안은 표지를 무시 (표지를 지나가도록) · 너무 일찍 멈추면 '가까움' ↑<br>
 표지를 못 찾으면 색상 범위 · 채도 · 밝기 · 최소 크기 조절 · 값은 자동 저장 (colorstop.json)</p>
</div>
<script>
 const CS = __CS__;
 const CR = {pk_time:[0.05,3,0.05,'핑크 인정 시간(초)'], wait:[0.5,30,0.5,'하늘색 대기(초)'], pass:[0.5,10,0.5,'지나가는 시간(초)'],
             pk_lo:[0,179,1,'핑크 색상 아래'], pk_hi:[0,179,1,'핑크 색상 위'],
             sk_lo:[0,179,1,'하늘색 색상 아래'], sk_hi:[0,179,1,'하늘색 색상 위'],
             s_min:[0,255,5,'채도 최소'], v_min:[0,255,5,'밝기 최소'],
             area:[0.0005,0.05,0.0005,'최소 크기'], near:[0,0.95,0.05,'가까움 (클수록 가까이서)']};
 (function(){
   const g=id=>document.getElementById(id);
   g('csliders').innerHTML = Object.keys(CR).map(k=>`<div class="csl"><span>${CR[k][3]}</span><input id="cs_${k}" type="range" min="${CR[k][0]}" max="${CR[k][1]}" step="${CR[k][2]}" value="${CS[k]}"><b id="cs_${k}v">${CS[k]}</b></div>`).join('');
   Object.keys(CR).forEach(k=>g('cs_'+k).oninput=()=>{CS[k]=Number(g('cs_'+k).value); g('cs_'+k+'v').textContent=CS[k];});
   g('cs_on').checked = CS.on >= 0.5;
   g('cs_on').onchange=()=>{CS.on = g('cs_on').checked ? 1 : 0;};
   window.showColor = r=>{
     if(!r || !r.cs_mode) return;
     const el=g('csinfo');
     const seen = (r.cs_pk ? '  · 핑크 보임 ' + r.cs_pkt + '초' : '') + (r.cs_sk ? '  · 하늘색 보임' : '');
     el.textContent = (r.cs_mode=='pink' ? '핑크 → 정지 (정지 누르고 다시 출발하면 감)' :
                       r.cs_mode=='sky' ? '하늘색 → 대기 ' + r.cs_left + '초 남음' :
                       r.cs_ign > 0 ? '출발 직후 표지 무시 ' + r.cs_ign + '초' :
                       (CS.on>=0.5 ? '대기' : '꺼짐')) + seen;
     el.className = r.cs_mode=='run' ? '' : r.cs_mode;
   };
 })();
</script>
"""


def panel_html(params):
    return PANEL.replace("__CS__", json.dumps(params))
