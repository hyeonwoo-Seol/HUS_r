# OpenCV 테스트에서 사용하는 모델을 다운로드하고 SHA-256으로 무결성을 확인합니다.
"""Download exactly the exports referenced by OpenCV's model test list, checking SHA-256."""
import hashlib
import pathlib
import urllib.request

ROOT = pathlib.Path(__file__).resolve().parents[1] / 'models'
MODELS = [
    ('aliked-n16rot-top1k-640.onnx', 'https://raw.githubusercontent.com/YangGuanyuhan/lightglue_opencv_project/main/model/aliked-n16rot-top1k-640.onnx', 'b46868de0794ea0f2d878985d99dc17d3639dfab85d852994254a4cdf0cdc0ea'),
    ('aliked_lightglue.onnx', 'https://raw.githubusercontent.com/YangGuanyuhan/lightglue_opencv_project/main/model/aliked_lightglue.onnx', 'a1bd99d294c4c6c08ca978af3128c85f8c0e603b04a03e4391428455d9624439'),
    ('disk.onnx', 'https://github.com/fabio-sim/LightGlue-ONNX/releases/download/v0.1.0/disk.onnx', 'b204e36d77538dfd938645e88bad03fb2790e3baef43fb3cfbc34da0c98150ad'),
    ('disk_lightglue.onnx', 'https://github.com/fabio-sim/LightGlue-ONNX/releases/download/v0.1.0/disk_lightglue.onnx', '025c36dddb245d70cf80674b75eebbbac7e20479a82b3ef3897c36b36d095406'),
]
ROOT.mkdir(exist_ok=True)
for name, url, sha in MODELS:
    dest = ROOT / name
    if dest.exists() and hashlib.sha256(dest.read_bytes()).hexdigest() == sha:
        print(name, 'already verified'); continue
    temp = dest.with_suffix('.onnx.part')
    try:
        urllib.request.urlretrieve(url, temp)
        if hashlib.sha256(temp.read_bytes()).hexdigest() != sha:
            raise RuntimeError(f'Checksum mismatch: {url}')
        temp.replace(dest)
        print(name, 'downloaded and verified')
    finally:
        temp.unlink(missing_ok=True)
