"""avoid.py - 핑크 회피 (갈림길에서 핑크 마커가 있는 쪽은 피하고 반대쪽 갈래로)

  cv_lab.py · dl_lab.py가 불러 쓴다 (src/pi에 둠).

  쓰는 법: 갈림길(T자 · Y자 · 십자) 바로 앞, 막고 싶은 갈래 쪽 선 옆에 핑크 마커를 붙인다. 신호등의 빨간불처럼
           "이쪽은 가지 마"라는 뜻 → 차는 반대쪽 갈래로 간다.
    핑크가 선의 왼쪽에 보이면 → 오른쪽 갈래로 · 오른쪽에 보이면 → 왼쪽 갈래로
    핑크가 선 바로 앞(가운데, 직진 길 위)에 보이면 → 직진하지 않고 '가운데일 때' 설정 방향으로 (처음 값: 오른쪽)
    가까운 핑크만 본다 (멀리 보이는 다음 갈림길의 핑크는 무시, '가까움' 값)

  원리: 선을 찾을 때(C2) 핑크 쪽 화면을 가린다. 지금 따라가는 선보다 핑크 쪽에 있는 흰 점을 지우고 선 위치를 구하면
        남은 갈래 쪽으로 선 위치가 옮겨져 그쪽으로 꺾는다. 핑크가 안 보인 뒤에도 '유지 시간'만큼 계속 가려서
        갈림길을 다 지날 때까지 반대쪽 갈래를 따라간다.
  cv_lab: 가린 화면으로 원래 PD 조향 · dl_lab: 모델은 핑크를 모르므로 가리는 동안만 가린 화면의 선 위치로 조향을 덮어씀

  매개변수 (웹 화면 '핑크 회피' 칸, avoid.json에 자동 저장 → 두 도구가 같은 값)
"""
import json
import os

import numpy as np

ROOT = os.path.dirname(os.path.abspath(__file__))
PARAM_FILE = os.path.join(ROOT, "avoid.json")
DEFAULTS = {
    "on": 1.0,            # 사용
    "wait": 4.0,          # 핑크를 본 뒤 갈림길(갈 쪽 갈래)이 나올 때까지 기다리는 최대 시간(초). 핑크가 화면에서 사라져도 계속 기억
    "hold": 1.0,          # 갈래로 꺾기 시작한 뒤, 갈래가 따로 안 보이게 된 다음에도 더 피하는 시간(초)
    "center_right": 1.0,  # 핑크가 선 바로 앞(가운데)에 있으면: 1 = 오른쪽으로, 0 = 왼쪽으로
    "h_lo": 140, "h_hi": 175,   # 핑크 색상 범위 (OpenCV HSV 0~179)
    "s_min": 60, "v_min": 90,   # 채도 · 밝기 최소 (흰 바닥 · 그림자 무시)
    "area": 0.003,        # 핑크로 볼 최소 크기 (전체 화면 넓이 비율)
    "near": 0.0,          # 가까운 핑크만: 핑크 아래끝이 화면 위에서 이 비율보다 아래일 때만 (0 = 보이면 다 씀. 다음 갈림길 핑크에 미리 반응하면 ↑)
    "kp": 1.5,            # dl_lab에서 피하는 동안 조향 세기 (조향 = kp × 오차)
    "slow": 0.6,          # 핑크를 본 뒤 갈림길을 다 지날 때까지 속도 비율 (느리게 가야 꺾을 시간이 생김)
    "pivot": 0.5,         # 꺾는 중 안쪽 바퀴를 거꾸로 돌리는 비율 (0 = 안쪽 바퀴 정지, 1 = 제자리 회전)
    "aim": 0.25,          # 갈래가 화면 가운데에서 이 오차 안으로 들어오면 제자리 꺾기를 멈추고 보통 주행
}
RANGES = {"on": (0, 1), "wait": (1.0, 10.0), "hold": (0.2, 5.0), "center_right": (0, 1), "h_lo": (0, 179), "h_hi": (0, 179),
          "s_min": (0, 255), "v_min": (0, 255), "area": (0.0005, 0.05), "near": (0, 0.9), "kp": (0.5, 3.0),
          "slow": (0.3, 1.0), "pivot": (0.0, 1.0), "aim": (0.1, 0.6)}
CENTER = 0.08             # 핑크와 선의 가로 차이가 화면 폭의 이 비율 안이면 '가운데'
KEEP = 0.05               # 가릴 때 지금 따라가는 선은 남기도록 선 위치에서 이만큼(화면 폭 비율) 떨어진 곳부터 가림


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
        print("avoid.json 저장 실패:", e)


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


def detect_pink(bgr, p):
    """카메라 화면 전체(BGR)에서 가장 큰 핑크 덩어리 (선 찾기용으로 잘라낸 위쪽도 봄 → 카메라가 가팔라도 일찍 보임). 없으면 None, 있으면 {"cx", "cy", "box", "area"}"""
    import cv2
    if bgr is None or bgr.size == 0:
        return None
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    lo, hi, s_min, v_min = int(p["h_lo"]), int(p["h_hi"]), int(p["s_min"]), int(p["v_min"])
    if lo <= hi:
        m = cv2.inRange(hsv, (lo, s_min, v_min), (hi, 255, 255))
    else:
        m = cv2.inRange(hsv, (lo, s_min, v_min), (179, 255, 255)) | cv2.inRange(hsv, (0, s_min, v_min), (hi, 255, 255))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _, stats, cents = cv2.connectedComponentsWithStats(m)
    if n <= 1:
        return None
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = stats[i, cv2.CC_STAT_AREA] / float(m.shape[0] * m.shape[1])
    if area < p["area"]:
        return None
    x, y, w, h = (int(v) for v in stats[i, :4])
    return {"cx": float(cents[i][0]), "cy": float(cents[i][1]), "box": (x, y, w, h), "area": round(float(area), 4),
            "near": (y + h) >= p.get("near", 0) * m.shape[0]}   # False = 멀리 있음 (화면에 회색 상자, 판단에 안 씀)


def blind(mask, side, ref_x, through=False):
    """핑크 쪽 가리기: side "left"면 선(ref_x)보다 왼쪽을, "right"면 오른쪽을 지운 마스크
    through=True (핑크가 직진 길 위): 지금 선(직진 길)까지 같이 지워서 옆 갈래만 남김"""
    out = mask.copy()
    w = mask.shape[1]
    keep = int(w * KEEP) * (-1 if through else 1)
    if side == "left":
        out[:, :max(0, int(ref_x) - keep)] = 0
    elif side == "right":
        out[:, min(w, int(ref_x) + keep):] = 0
    return out


def trunk_x(mask):
    """차 바로 앞(마스크 맨 아래 15%)의 선 위치 = 지금 달리는 선. 갈래가 섞이지 않아 핑크 좌우 판단에 씀"""
    if mask is None:
        return None
    band = mask[int(mask.shape[0] * 0.85):]
    cols = np.where((band > 0).sum(axis=0) >= max(1, band.shape[0] // 4))[0]
    return float(cols.mean()) if len(cols) else None


class PinkAvoid:
    """매 프레임 update() → 피할 쪽("left" / "right") 또는 None"""

    def __init__(self):
        self.side, self.hits, self.pink, self.center = None, 0, None, False
        self.seen_t = self.branch_t = self.now = 0.0
        self.turning = False      # 갈 쪽 갈래를 찾아서 꺾는 중
        self.width = 320

    def update(self, bgr, line_x, width, now, p, mask=None):
        if p.get("on", 1) < 0.5:
            self.side, self.pink = None, None
            return None
        self.now, self.width = now, width
        self.pink = detect_pink(bgr, p)
        near = bool(self.pink and self.pink["near"])
        self.hits = self.hits + 1 if near else max(0, self.hits - 1)   # 한 프레임 놓쳐도 바로 0이 되지 않게
        if self.side:                                     # 이미 피하는 중: 방향은 그대로 기억 (화면에서 핑크가 사라져도)
            if near:
                self.seen_t = now
            if self.turning and now - self.branch_t > p["hold"]:
                self.side = None                          # 갈래로 꺾었고 다 지남
            elif not self.turning and now - self.seen_t > p["wait"]:
                self.side = None                          # 갈림길이 안 나옴 → 잊음
            if self.side is None:
                self.turning = False
            return self.side
        if self.hits >= 2 and near:                       # 가까이 2번 보이면 인정 → 방향 정하고 기억
            ref = trunk_x(mask)
            ref = ref if ref is not None else (line_x if line_x is not None else width / 2)
            dx = self.pink["cx"] - ref
            if abs(dx) < width * CENTER:                  # 선 바로 앞 = 가운데 (직진 길 막힘)
                self.side = "left" if p.get("center_right", 1) >= 0.5 else "right"
                self.center = True
            else:
                self.side = "left" if dx < 0 else "right"
                self.center = False
            self.seen_t, self.turning = now, False
            print(f"[핑크 회피] {self.note()}  (핑크 x {self.pink['cx']:.0f}, 선 x {ref:.0f})")
        return self.side

    def blind(self, mask, line_x):
        """피하는 중이면 핑크 쪽과 지금 달리는 선(직진 길)을 가린 마스크 → 갈 쪽 갈래만 남음"""
        return blind(mask, self.side, line_x, True) if self.side else mask

    def follow(self, mask, line_x, find, look):
        """피하는 중: 가린 마스크에서 갈 쪽 갈래 위치. 살펴보는 띠를 지나간 갈래도 아래 띠에서 계속 찾아서
        90도 갈림길에서도 끝까지 꺾음. 갈래가 아직 안 보이면 지금 선(line_x)을 그대로 따라감
        반환: (가린 마스크, 따라갈 x)"""
        m = self.blind(mask, line_x)
        for lk in (look, (look + 1) / 2, 0.92):
            x = find(m, lk)
            if x is not None:
                if line_x is None or abs(x - line_x) > self.width * CENTER:
                    self.turning, self.branch_t = True, self.now   # 갈래가 따로 보임 = 꺾는 중
                return m, x
        return m, line_x

    def speed_scale(self, p):
        """피하는 중이면 느리게"""
        return p["slow"] if self.side else 1.0

    def drive(self, x, width, speed, p):
        """꺾는 중이고 갈래가 아직 한쪽에 있으면 강하게 꺾는 바퀴 값 (left, right). 아니면 None (보통 주행)
        바깥 바퀴 = 속도, 안쪽 바퀴 = −속도 × pivot → 90도 갈림길도 늦지 않게 돔"""
        if not (self.side and self.turning) or x is None:
            return None
        err = (x - width / 2) / (width / 2)
        if abs(err) < p["aim"]:
            return None                                   # 갈래가 앞에 옴 → 보통 선 따라가기
        sp = speed * p["slow"]
        return (sp, -sp * p["pivot"]) if err > 0 else (-sp * p["pivot"], sp)

    def note(self):
        if not self.side:
            return ""
        where = "C" if self.center else ("L" if self.side == "left" else "R")
        return f"{'TURN' if self.turning else 'WAIT'} PINK {where} -> GO {'RIGHT' if self.side == 'left' else 'LEFT'}"

    def status(self):
        return {"pk_seen": self.pink is not None, "pk_near": bool(self.pink and self.pink["near"]),
                "pk_area": self.pink["area"] if self.pink else 0, "pk_side": self.side, "pk_center": self.center, "pk_turn": self.turning}


def draw_avoid(view, av, y0=0):
    """카메라 화면에 핑크 상자 + 피하는 방향"""
    import cv2
    if av.pink:
        x, y, w, h = av.pink["box"]
        color = (180, 80, 255) if av.pink["near"] else (150, 150, 150)   # 회색 = 멀어서 아직 무시
        cv2.rectangle(view, (x, y0 + y), (x + w, y0 + y + h), color, 2)
    if av.side:
        cam_w = view.shape[1] // 2
        text = "AVOID PINK >> RIGHT" if av.side == "left" else "LEFT << AVOID PINK"
        cv2.putText(view, text, (cam_w - 10 - 9 * len(text), 64), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 80, 255), 2)
    return view


# ---------------------------------------------------------------------
# 웹 화면: 주행 설정과 따로 떨어진 '핑크 회피' 칸 (도구의 PAGE에 <!--AVOID--> 자리에 들어감)
# ---------------------------------------------------------------------
PANEL = r"""
<style>
 #avpanel{max-width:640px;box-sizing:border-box;margin:14px 0;padding:10px 14px;border:1px solid #444;border-radius:10px;background:#221a22}
 #avpanel h4{margin:0 0 8px;font-size:16px;display:flex;justify-content:space-between;align-items:center}
 #avpanel label{font-size:14px;font-weight:normal}
 #avpanel .asl{display:grid;grid-template-columns:170px 1fr 60px;gap:6px;align-items:center;font-size:14px}
 #avinfo{font-family:monospace;font-size:14px;margin-top:6px;color:#f8bbd0}
 #avinfo.on{color:#ff4fd8;font-weight:bold}
 #avpanel p{color:#999;font-size:12px;margin:6px 0 0}
</style>
<div id="avpanel">
 <h4>핑크 회피 (갈림길) <label><input type="checkbox" id="av_on"> 사용</label></h4>
 <div id="asliders"></div>
 <div id="avinfo">대기</div>
 <p>갈림길 바로 앞, 막고 싶은 갈래 쪽 선 옆에 핑크 → 반대쪽 갈래로 감 (신호등 빨간불처럼)<br>
 핑크가 선 왼쪽 = 오른쪽으로 · 선 오른쪽 = 왼쪽으로 · 직진 길 위 = 직진 안 하고 '가운데일 때' 방향 (1 오른쪽, 0 왼쪽)<br>
 멀리 있는 다음 갈림길 핑크에 미리 반응하면 '가까움' ↑, 핑크를 너무 늦게 보면 ↓<br>
 핑크를 한 번 보면 방향을 기억 (화면에서 사라져도) → 갈림길이 나오면 꺾음 · '갈림길 기다림' 안에 갈림길이 안 나오면 잊음<br>
 갈림길을 다 못 돌고 돌아오면 '꺾은 뒤 유지' ↑ · 꺾는 게 늦으면 '피할 때 속도 비율' ↓ 또는 '안쪽 바퀴 거꾸로' ↑<br>
 너무 많이 돌아서 선을 지나치면 '안쪽 바퀴 거꾸로' ↓ 또는 '꺾기 끝' ↑ · 값은 자동 저장 (avoid.json)</p>
</div>
<script>
 const AV = __AV__;
 const AR = {wait:[1,10,0.5,'갈림길 기다림(초)'], hold:[0.2,5,0.1,'꺾은 뒤 유지(초)'], center_right:[0,1,1,'가운데일 때 (1 오른쪽)'],
             h_lo:[0,179,1,'핑크 색상 아래'], h_hi:[0,179,1,'핑크 색상 위'], s_min:[0,255,5,'채도 최소'],
             v_min:[0,255,5,'밝기 최소'], area:[0.0005,0.05,0.0005,'최소 크기'], near:[0,0.9,0.05,'가까움 (클수록 가까운 것만)'], kp:[0.5,3,0.1,'조향 세기 (dl_lab)'],
             slow:[0.3,1,0.05,'피할 때 속도 비율'], pivot:[0,1,0.05,'꺾을 때 안쪽 바퀴 거꾸로'], aim:[0.1,0.6,0.05,'꺾기 끝 (가운데 오차)']};
 (function(){
   const g=id=>document.getElementById(id);
   g('asliders').innerHTML = Object.keys(AR).map(k=>`<div class="asl"><span>${AR[k][3]}</span><input id="av_${k}" type="range" min="${AR[k][0]}" max="${AR[k][1]}" step="${AR[k][2]}" value="${AV[k]}"><b id="av_${k}v">${AV[k]}</b></div>`).join('');
   Object.keys(AR).forEach(k=>g('av_'+k).oninput=()=>{AV[k]=Number(g('av_'+k).value); g('av_'+k+'v').textContent=AV[k];});
   g('av_on').checked = AV.on >= 0.5;
   g('av_on').onchange=()=>{AV.on = g('av_on').checked ? 1 : 0;};
   window.showAvoid = r=>{
     if(!r) return;
     const el=g('avinfo'), T={left:'핑크가 왼쪽 → 오른쪽 갈래로', right:'핑크가 오른쪽 → 왼쪽 갈래로'};
     el.textContent = (r.pk_side ? (r.pk_center ? '직진 길에 핑크 → ' + (r.pk_side=='left'?'오른쪽':'왼쪽') + '으로' : T[r.pk_side]) : (AV.on>=0.5 ? '대기' : '꺼짐'))
       + (r.pk_seen ? (r.pk_near ? '  · 핑크 보임' : '  · 핑크 멀어서 무시') + ' (크기 ' + r.pk_area + ')' : '');
     if(r.pk_side) el.textContent = (r.pk_turn ? '[꺾는 중] ' : '[갈림길 기다리는 중] ') + el.textContent;
     el.className = r.pk_side ? 'on' : '';
   };
 })();
</script>
"""


def panel_html(params):
    return PANEL.replace("__AV__", json.dumps(params))
