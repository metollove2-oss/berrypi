# =====================================================================
# cv_lab.py 에 붙여 넣을 C1 ~ C5 (강의 자료 ES-cv-lab-v0.1 기준)
#
# 사용법: cv_lab.py 에서 각 함수의 'def 줄부터 함수 끝까지'를 아래 코드로 통째로 교체
#         (raise NotImplementedError 줄은 지워짐). 들여쓰기는 공백 4칸.
#         cv_lab.py 맨 위에 import cv2, numpy as np, os, csv, time 이 있는지 확인하고
#         없으면 추가.
# =====================================================================
import csv
import os
import time

import cv2
import numpy as np

BAND = 0.16   # C2 띠 높이 (mask 높이의 16 %) — cv_lab.py 에 이미 있으면 이 줄은 생략


# [C1] 사진 → 선만 흰색인 mask
def make_mask(bgr, roi_top, thresh):
    h = bgr.shape[0]
    y0 = int(h * roi_top)                                   # ① 위쪽(벽, 먼 곳) 자르기
    roi = bgr[y0:]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)            # ② 흑백
    gray = cv2.GaussianBlur(gray, (5, 5), 0)                # ③ 흐리게 (작은 얼룩 약하게)
    _, mask = cv2.threshold(gray, thresh, 255,
                            cv2.THRESH_BINARY_INV)          # ④ 어두운 선 → 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                            np.ones((3, 3), np.uint8))      # ⑤ 3×3보다 작은 잡티 제거
    return mask, y0


# [C2] mask → 띠 하나에서 선의 x (없으면 None)
def find_line_x(mask, look):
    h = mask.shape[0]
    band = BAND
    b0 = int(np.clip(h * look - h * band / 2, 0, h - 2))   # 띠 위 줄
    b1 = int(np.clip(b0 + h * band, b0 + 2, h))             # 띠 아래 줄
    counts = (mask[b0:b1] > 0).sum(axis=0)                  # 열마다 흰 점 수 (세로로 더하기)
    cols = np.where(counts >= max(2, (b1 - b0) // 4))[0]    # 띠 높이 1/4 이상인 열 = 선
    return None if len(cols) == 0 else float(cols.mean())


# [C3] 선 위치 → 오차 −1 ~ +1 (선이 왼쪽이면 음수)
def line_error(x, width):
    return (x - width / 2) / (width / 2)


# [C4] 오차 → 조향 (PD 제어), −1 ~ +1
def pd_steer(error, prev_error, dt, kp, kd):
    change = (error - prev_error) / dt * 0.1 if dt > 0 else 0.0   # 0.1초 동안의 변화
    steer = kp * error + kd * change
    return max(-1.0, min(1.0, steer))


# [C5] 사진 한 장 저장 + labels.csv 한 줄 추가
def save_sample(folder, index, frame, steering, throttle):
    os.makedirs(os.path.join(folder, 'images'), exist_ok=True)
    name = f'images/{index:06d}.jpg'
    cv2.imwrite(os.path.join(folder, name), frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
    csv_path = os.path.join(folder, 'labels.csv')
    new = not os.path.exists(csv_path)
    with open(csv_path, 'a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(['image', 'steering', 'throttle', 'time'])   # 머리줄은 처음 한 번만
        w.writerow([name, steering, throttle, time.time()])
    return name
