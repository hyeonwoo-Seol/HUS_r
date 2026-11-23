# 모델 출처와 호환성

아래 모델은 모두 [OpenCV 공식 모델 다운로드 목록](https://github.com/opencv/opencv_extra/blob/c9cdf09e4d4e5e73effeabce97ef52a5c2789afc/testdata/dnn/download_models.py)에 명시되어 있으며 SHA-1 체크섬도 목록과 일치합니다. `signatures.json`에는 파일을 수정하지 않고 확인한 SHA-256 해시와 실제 ONNX GraphProto 입출력 선언이 기록되어 있습니다. `../tools/download_models.py`는 모델을 다운로드하고 SHA-256을 검증하며 모델 변환은 수행하지 않습니다. ONNX 바이너리는 저장소의 `.gitignore`에서 제외합니다.

| 모델 | 내보낸 모델의 출처 | OpenCV 다운로드 목록의 SHA-1 |
|---|---|---|
| ALIKED n16rot top1k 640 | [YangGuanyuhan/lightglue_opencv_project](https://github.com/YangGuanyuhan/lightglue_opencv_project/tree/main/model) | `41faa7bf5d7eb68a2851471ba03aa20c9db30e4c` |
| ALIKED LightGlue | 같은 저장소 | `02723aa521990e57fe33d90b67977590c460e351` |
| DISK | [LightGlue-ONNX v0.1.0](https://github.com/fabio-sim/LightGlue-ONNX/releases/tag/v0.1.0) | `5f6a9069aed0af7302b67dcfb6d24b0d46707aec` |
| DISK LightGlue | 같은 릴리스 | `9c885c13df94a0cadd5fb577c278471b78cc7058` |

## 인터페이스 검증

주요 참고 자료는 OpenCV 5.1.0 태그의 [features 헤더](https://github.com/opencv/opencv/blob/5.1.0/modules/features/include/opencv2/features.hpp), [ALIKED 구현](https://github.com/opencv/opencv/blob/5.1.0/modules/features/src/feature2d_aliked.cpp), [DISK 구현](https://github.com/opencv/opencv/blob/5.1.0/modules/features/src/disk.cpp), [LightGlue 구현](https://github.com/opencv/opencv/blob/5.1.0/modules/features/src/matchers_lightglue.cpp)입니다.

- ALIKED: 입력은 float `image [1,3,640,640]`이며 RGB 값 범위는 [0,1]입니다. 출력은 [-1,1]로 정규화된 float `keypoints [1000,2]`, `descriptors [N,128]`, `scores [1000]`입니다. 그래프의 디스크립터 차원은 기호로 표현되어 있으며 실제 추론에서 열 128개를 확인했습니다. 이 모델의 특징점 수는 1,000개로 고정됩니다.
- DISK: 입력은 float `image [1,3,H,W]`, RGB 값 범위는 [0,1]이며 H와 W는 16의 배수입니다. 출력은 입력 이미지 픽셀 좌표의 int64 `keypoints [1,N,2]`, float `scores [1,N]`, `descriptors [1,N,128]`입니다. 그래프의 디스크립터 차원 일부는 기호로 표현되어 있습니다. OpenCV의 DISK 구현은 이 배치 출력의 형태를 변환합니다.
- 두 매처의 입력: float `kpts0 [1,N,2]`, `kpts1 [1,M,2]`, `desc0 [1,N,128]`, `desc1 [1,M,128]`.
- ALIKED LightGlue: 출력은 int64 `matches0 [K,2]` 인덱스 쌍과 float `mscores0 [K]`입니다. `LG_ALIKED`를 사용하며 기본 좌표 정규화 범위는 [-1,1]입니다.
- DISK LightGlue: 출력은 int64 `matches0 [1,N]`, `matches1 [1,M]` 인덱스 벡터와 float `mscores0 [1,N]`, `mscores1 [1,M]`입니다. 음수 인덱스는 매칭되지 않은 점을 뜻합니다. `LG_DISK`를 사용하며 기본 좌표 정규화 범위는 [0,1]입니다. 두 LightGlue 모델의 출력 구조는 서로 다르므로 교환해서 사용할 수 없습니다.

두 학습 기반 추출기에 640×640으로 레터박스 패딩한 BGR 이미지를 전달하면 OpenCV API가 RGB로 변환합니다. 패딩은 이미지 비율을 유지합니다. 패딩 영역의 특징점은 제거하고 나머지는 원본 이미지 좌표로 변환하여 저장하고 시각화합니다. LightGlue에는 패딩된 이미지의 크기와 해당 이미지 기준 좌표를 전달하여 모델의 실제 입력에 맞게 정규화합니다. 모델은 ONNX Runtime으로 전환하지 않고 OpenCV 기본 CPU DNN 엔진에서 실행합니다. 설치된 엔진은 백엔드와 타깃 설정이 무시된다는 경고를 출력하며 GPU 실행은 확인하지 않았습니다.

## 라이선스 확인

- 원본 [ALIKED](https://github.com/Shiaoming/ALIKED/blob/main/LICENSE): BSD-3-Clause. `LICENSE-ALIKED.txt`에 보관했습니다.
- 원본 [LightGlue](https://github.com/cvg/LightGlue/blob/main/LICENSE): Apache-2.0. `LICENSE-LightGlue.txt`에 보관했습니다.
- [DISK](https://github.com/cvlab-epfl/disk): Apache-2.0. 저장소 라이선스를 `LICENSE-DISK.txt`에 보관했습니다.
- [LightGlue-ONNX v0.1.0](https://github.com/fabio-sim/LightGlue-ONNX/blob/v0.1.0/LICENSE): Apache-2.0. `LICENSE-LightGlue-ONNX.txt`에 보관했습니다. 원본 DISK와 LightGlue 저장소도 Apache-2.0입니다.
- OpenCV가 사용하는 ALIKED 내보내기 저장소에는 확인 당시 **명시적인 저장소 라이선스 파일이 없었습니다**. 원본 프로젝트들의 라이선스는 확인했지만 내보낸 모델 파일에 대한 별도의 라이선스 부여는 확인하지 못했습니다. OpenCV에서 해당 파일을 참조한다는 사실만으로 이 불확실성이 해소되지는 않으므로 재배포가 포괄적으로 허용된다고 단정하지 않습니다.

실제 로컬 추론 결과는 `validation.csv`와 `validation.md`를 참고하세요.
