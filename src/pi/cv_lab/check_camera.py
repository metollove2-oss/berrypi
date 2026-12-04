#!/usr/bin/env python3
"""check_camera.py - 카메라 · 전원 · 온도만 따로 확인 (웹 · 모터 없이)

  python3 check_camera.py            # 90초 동안 5초마다 상태 출력
  python3 check_camera.py 300        # 300초

  보는 것
    fps        카메라가 1초에 준 사진 수. 0이 되면 카메라가 멈춘 것
    최대 간격   사진과 사진 사이 가장 긴 시간. 1초 넘게 튀면 카메라가 잠깐씩 멈춘 것
    온도        CPU 온도. 80도 넘으면 느려짐 (방열판 · 팬 필요)
    throttled  0x0 이 정상. 0x50005 · 0x50000처럼 0이 아니면 전원 부족 또는 과열 이력
  모터를 같이 돌리면서 멈추는지 보려면, 이 프로그램을 켠 채로 다른 터미널에서 test_motor 등을 실행
"""
import subprocess
import sys
import threading
import time

SECONDS = int(sys.argv[1]) if len(sys.argv) > 1 else 90


def sh(cmd):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=3).stdout.strip()
    except Exception:
        return "?"


def throttled():
    out = sh("vcgencmd get_throttled")                    # throttled=0x0
    return out.split("=")[-1] if "=" in out else (out or "?")


def temp():
    out = sh("vcgencmd measure_temp")                     # temp=52.1'C
    return out.split("=")[-1] if "=" in out else (out or "?")


from picamera2 import Picamera2                           # noqa: E402

cam = Picamera2()
cam.configure(cam.create_video_configuration(main={"size": (320, 240), "format": "RGB888"}))
cam.start()
time.sleep(1)

st = {"n": 0, "last": time.time(), "gap": 0.0, "stop": False, "err": None}


def grab():
    while not st["stop"]:
        try:
            cam.capture_array("main")
        except Exception as e:
            st["err"] = repr(e)
            time.sleep(0.5)
            continue
        now = time.time()
        st["gap"] = max(st["gap"], now - st["last"])
        st["last"] = now
        st["n"] += 1


threading.Thread(target=grab, daemon=True).start()
print(f"시작 throttled={throttled()}  온도 {temp()}   ({SECONDS}초, Ctrl + C로 중단)")
print(" 시간   fps  최대간격  온도      throttled  비고")
start = time.time()
bad = False
try:
    while time.time() - start < SECONDS:
        n0 = st["n"]
        st["gap"] = 0.0
        time.sleep(5)
        fps = (st["n"] - n0) / 5
        since = time.time() - st["last"]
        note = ""
        if since > 2:
            note = f"카메라 멈춤 {since:.0f}초째"
            bad = True
        elif st["gap"] > 1:
            note = "잠깐 멈췄다 돌아옴"
            bad = True
        if st["err"]:
            note += f"  오류 {st['err']}"
            st["err"] = None
            bad = True
        th = throttled()
        if th not in ("0x0", "?"):
            note += "  ← 전원 · 과열 이력"
        print(f"{time.time() - start:4.0f}s  {fps:4.1f}  {st['gap']:6.2f}s   {temp():8s}  {th:9s}  {note}", flush=True)
except KeyboardInterrupt:
    pass
st["stop"] = True
time.sleep(0.2)
cam.stop()
print("\n결과:", "카메라 문제 있음 (위 비고 참고)" if bad else "카메라는 정상 (멈춤 없음)")
print("dmesg 마지막 줄 (카메라 · 전압 관련):")
print(sh("dmesg | grep -iE 'under-?voltage|rp1-cfe|cfe|unicam|imx[0-9]+|ov5647|camera|frontend' | tail -8") or "  (없음)")
