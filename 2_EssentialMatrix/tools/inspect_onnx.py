# 추가 라이브러리 없이 ONNX 그래프의 입력과 출력 선언을 확인합니다.
"""Inspect ONNX graph inputs/outputs without installing an inference runtime.
Reads only the standard protobuf ModelProto/GraphProto/ValueInfoProto fields.
"""
import hashlib
import json
import pathlib
import sys


def varint(data, pos):
    result = shift = 0
    while True:
        b = data[pos]; pos += 1
        result |= (b & 127) << shift
        if not b & 128:
            return result, pos
        shift += 7


def fields(data):
    pos = 0
    while pos < len(data):
        tag, pos = varint(data, pos)
        wire = tag & 7
        if wire == 0:
            value, pos = varint(data, pos)
        elif wire == 2:
            size, pos = varint(data, pos)
            value = data[pos:pos + size]; pos += size
        elif wire in (1, 5):
            size = 8 if wire == 1 else 4
            value = data[pos:pos + size]; pos += size
        else:
            raise ValueError(f'Unsupported protobuf wire type: {wire}')
        yield tag >> 3, value


def tensor_info(value):
    v = dict(fields(value))
    tensor = dict(fields(dict(fields(v[2]))[1]))
    shape = []
    for _, dim in fields(tensor[2]):
        d = dict(fields(dim))
        shape.append(d.get(1, d.get(2, b'?').decode() if isinstance(d.get(2, b'?'), bytes) else '?'))
    return {'name': v[1].decode(), 'onnx_element_type': tensor[1], 'shape': shape}


result = {}
for name in sys.argv[1:]:
    path = pathlib.Path(name); data = path.read_bytes()
    graph = next(v for k, v in fields(data) if k == 7)
    result[path.name] = {'sha256': hashlib.sha256(data).hexdigest(),
                         'inputs': [], 'outputs': []}
    for k, v in fields(graph):
        if k in (11, 12): result[path.name]['inputs' if k == 11 else 'outputs'].append(tensor_info(v))
print(json.dumps(result, indent=2))
