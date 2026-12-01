#!/usr/bin/env python3
"""
check_cv.py - C1 ~ C5 자동 확인 (카메라 · 아두이노 없이)

  python3 check_cv.py              # 같은 폴더의 cv_lab.py 확인
  python3 check_cv.py 다른파일.py

합성 사진(밝은 바닥 320 × 240 + 검은 선)으로 각 함수를 시험한다.
"""
import csv
import importlib.util
import os
import shutil
import sys
import tempfile

import cv2
import numpy as np

path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "cv_lab.py")
spec = importlib.util.spec_from_file_location("cv_lab", path)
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


def floor(w=320, h=240, value=200):
    img = np.full((h, w, 3), value, np.uint8)
    img[: int(h * 0.3)] = (150, 160, 170)          # 위쪽 = 벽 (어두운 편)
    return img


def line_img(x, top=100, width=12):
    img = floor()
    cv2.rectangle(img, (x - width // 2, top), (x + width // 2, 239), (25, 25, 25), -1)
    return img


# ---------------- C1 ----------------
def c1_shape():
    mask, y0 = lab.make_mask(line_img(200), 0.45, 80)
    assert y0 == int(240 * 0.45), f"y0 = {y0}, 기대 {int(240 * 0.45)} (세로 × roi_top)"
    assert mask.shape == (240 - y0, 320), f"mask 크기 {mask.shape}, 기대 {(240 - y0, 320)} (흑백 2차원)"


def c1_values():
    mask, y0 = lab.make_mask(line_img(200), 0.45, 80)
    on, off = mask[60, 200], mask[60, 50]
    assert on == 255, f"선 위치(x 200)의 값 {on}, 기대 255 (어두운 곳 → 흰색: THRESH_BINARY_INV)"
    assert off == 0, f"바닥(x 50)의 값 {off}, 기대 0"
    assert set(np.unique(mask)) <= {0, 255}, "값은 0 또는 255만"


def c1_thresh():
    img = floor(value=100)                          # 어두운 바닥
    mask, _ = lab.make_mask(img, 0.45, 80)
    assert mask.max() == 0, "바닥 밝기 100, 문턱 80 → 선이 아님(0)이어야 함"
    mask, _ = lab.make_mask(img, 0.45, 120)
    assert mask.min() == 255, "바닥 밝기 100, 문턱 120 → 모두 선(255)이어야 함 (thresh 인자를 썼는지)"


def c1_noise():
    img = line_img(200)
    img[180, 60] = (0, 0, 0)                        # 점 하나 (잡티)
    mask, y0 = lab.make_mask(img, 0.45, 80)
    assert mask[180 - y0, 60] == 0, "작은 점(1픽셀)은 지워져야 함 (흐리게 + 열림 연산)"


print("C1  make_mask(bgr, roi_top, thresh)")
check("반환 (mask, y0) · 크기", c1_shape)
check("선 = 255, 바닥 = 0", c1_values)
check("문턱 thresh 적용", c1_thresh)
check("작은 잡티 제거", c1_noise)


# ---------------- C2 ----------------
def c2_case(img, look, want, tol=3):
    def f():
        mask, _ = lab.make_mask(img, 0.45, 80) if img is not None else (np.zeros((132, 320), np.uint8), 0)
        got = lab.find_line_x(mask, look)
        if want is None:
            assert got is None, f"선이 없으면 None, 받은 값 {got}"
        else:
            assert got is not None, "선이 있는데 None"
            assert abs(got - want) <= tol, f"x = {got:.1f}, 기대 약 {want}"
    return f


bent = floor()
cv2.line(bent, (160, 239), (250, 110), (25, 25, 25), 12)     # 오른쪽으로 기운 선
print("\nC2  find_line_x(mask, look)")
check("선 x 200", c2_case(line_img(200), 0.6, 200))
check("선 x 60", c2_case(line_img(60), 0.6, 60))
check("선 없음 → None", c2_case(None, 0.6, None))
check("띠 위치 look: 기운 선", c2_case(bent, 0.2, 228, tol=8))
check("띠 위치 look: 기운 선 (아래)", c2_case(bent, 0.9, 170, tol=8))
short = line_img(200, top=200)                                 # 아래쪽에만 있는 짧은 선
check("띠 밖의 선은 무시 → None", c2_case(short, 0.3, None))


# ---------------- C3 ----------------
def c3_case(x, want):
    def f():
        got = lab.line_error(x, 320)
        assert abs(got - want) < 1e-6, f"line_error({x}, 320) = {got}, 기대 {want}"
    return f


print("\nC3  line_error(x, width)")
check("가운데 x 160 → 0", c3_case(160, 0.0))
check("오른쪽 x 240 → +0.5", c3_case(240, 0.5))
check("왼쪽 끝 x 0 → −1", c3_case(0, -1.0))
check("오른쪽 끝 x 320 → +1", c3_case(320, 1.0))


# ---------------- C4 ----------------
def c4_case(args, want):
    def f():
        got = lab.pd_steer(*args)
        assert abs(got - want) < 1e-6, f"pd_steer{args} = {got:.4f}, 기대 {want}"
    return f


print("\nC4  pd_steer(error, prev_error, dt, kp, kd)")
check("변화 없음          (0.5, 0.5, 0.05, 1, 0.5)", c4_case((0.5, 0.5, 0.05, 1.0, 0.5), 0.5))
check("오차 커짐          (0.5, 0.4, 0.1, 1, 0.5)", c4_case((0.5, 0.4, 0.1, 1.0, 0.5), 0.55))
check("0.1초 기준 변화     (0.5, 0.4, 0.05, 1, 0.5)", c4_case((0.5, 0.4, 0.05, 1.0, 0.5), 0.6))
check("왼쪽               (-0.3, -0.3, 0.05, 2, 0.5)", c4_case((-0.3, -0.3, 0.05, 2.0, 0.5), -0.6))
check("1 넘으면 자르기     (0.8, 0.0, 0.05, 2, 0.5)", c4_case((0.8, 0.0, 0.05, 2.0, 0.5), 1.0))
check("dt 0 → 변화 0       (0.5, 0.0, 0, 1, 0.5)", c4_case((0.5, 0.0, 0.0, 1.0, 0.5), 0.5))


# ---------------- C5 ----------------
def c5_case():
    folder = tempfile.mkdtemp()
    try:
        frame = line_img(200)
        n1 = lab.save_sample(folder, 1, frame, 0.25, 0.35)
        n2 = lab.save_sample(folder, 2, frame, -0.5, 0.35)
        assert n1 == "images/000001.jpg", f"반환 {n1!r}, 기대 'images/000001.jpg'"
        assert os.path.isfile(os.path.join(folder, n2)), f"사진 파일이 없음: {n2}"
        img = cv2.imread(os.path.join(folder, n1))
        assert img is not None and img.shape == frame.shape, "저장한 사진을 읽을 수 없거나 크기가 다름"
        rows = list(csv.reader(open(os.path.join(folder, "labels.csv"))))
        assert rows[0] == ["image", "steering", "throttle", "time"], f"머리줄 {rows[0]}"
        assert len(rows) == 3, f"머리줄 1 + 데이터 2줄이어야 함, 받은 줄 수 {len(rows)} (덮어쓰지 말고 추가)"
        assert rows[1][0] == "images/000001.jpg" and abs(float(rows[1][1]) - 0.25) < 1e-6, f"첫 줄 {rows[1]}"
        assert abs(float(rows[2][1]) + 0.5) < 1e-6, f"둘째 줄 조향 {rows[2][1]}, 기대 -0.5"
        return "(사진 2장, labels.csv 3줄)"
    finally:
        shutil.rmtree(folder, ignore_errors=True)


print("\nC5  save_sample(folder, index, frame, steering, throttle)")
check("사진 저장 + labels.csv 추가", c5_case)

print(f"\n결과: 통과 {passed} / {passed + failed}")
if failed == 0:
    print("모두 통과! 바퀴를 띄우고  python3 cv_lab.py  로 화면을 확인한 뒤, 트랙 위에서 출발하세요.")
sys.exit(0 if failed == 0 else 1)
