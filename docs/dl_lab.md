# 딥러닝 학습·주행

[dl_lab_train.ipynb](../src/pi/dl_lab/dl_lab_train.ipynb)에서 만든 ONNX 분류 모델을 [dl_lab.py](../src/pi/dl_lab/dl_lab.py)가 OpenCV DNN으로 실행합니다. 별도 rc-car의 PilotNet/TFLite 학습은 사용하지 않습니다.

## Colab 학습

1. 노트북을 Colab에 업로드하고 GPU 런타임을 선택합니다.
2. 실제 데이터는 [데이터 정리 도구](data_tools.md)로 ZIP을 내보냅니다. DATA_OPTION='zip', ZIP_FROM='upload' 또는 'drive'를 선택합니다.
3. 합성 데이터는 DATA_OPTION='generate'로 생성합니다. 실제 데이터로 바꿀 때 이전 합성 데이터가 섞이지 않도록 입력 폴더를 확인합니다.
4. D1~D4와 확인 셀을 점검하고 위에서부터 실행합니다. crop 0.4, 크기 200×66, INTER_AREA가 파이와 일치하는지 확인합니다.
5. 학습 후 line_model.onnx와 model_config.json을 함께 받습니다.

info.json이 없는 예전 데이터는 노트북에서 180도 회전할 수 있으므로 영상 방향을 확인하세요. 합성 모델은 흐름 확인용이며 실제 트랙용 모델은 직접 수집한 데이터로 학습합니다.

## 모델 배치·실행

[공통 준비](README.md)와 [스케치 선택](arduino.md)을 완료한 뒤, 모델 두 파일을 `src/pi/dl_lab/models/`에 넣습니다. 폴더가 없다면 생성하세요.

```bash
cd ~/berrypi/src/pi/dl_lab
source ~/berrypi/.venv/bin/activate
mkdir -p models
python3 check_dl.py
python3 dl_lab.py --model models_synth/line_model.onnx  # 합성 모델
# 위 프로그램을 종료한 뒤 학습한 모델로 실행
python3 dl_lab.py
```

브라우저에서 http://<Pi IP>:8000에 접속합니다. 처음에는 바퀴를 띄워 예측·조향 방향을 확인한 뒤 낮은 속도로 트랙에서 시험합니다. 파이 추론에 PyTorch·onnxruntime은 필요하지 않습니다.

## 검사·문제 해결

- check_dl.py: 전처리·예측과 합성 모델 검사. make_synth.py: 합성 데이터 생성.
- check_safety.py: 충돌 방지 검사.
- 모델 없음: models/의 두 파일 또는 --model 경로 확인.
- 입력 오류: (1, 3, 66, 200) float32 결과 확인.
- 반대로 조향: model_config.json의 class_steering 순서·부호 확인.
- 계속 STOP: 선 검출과 thresh·roi_top·look, 센서 상태 확인.

연결 오류는 [공통 안내](README.md)를 참고하세요.
