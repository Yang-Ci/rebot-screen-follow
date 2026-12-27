#!/usr/bin/env python3
"""Copy verified face models from the checkout, without network access."""
from argparse import ArgumentParser
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from tempfile import NamedTemporaryFile

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'config'
BUNDLED = ROOT / 'assets/face-models'


@dataclass(frozen=True)
class Model:
    name: str
    digest: str
    size: int


MODELS = {
    'yunet': Model('face_detection_yunet_2023mar.onnx',
        '8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4', 232589),
    'browser': Model('face_detection_full_range_sparse.tflite',
        '2c3728e6da56f21e21a320433396fb06d40d9088f2247c05e5635a688d45dfe1', 676746),
}


def install(model, directory, source=None):
    destination = directory / model.name
    if destination.exists():
        if sha256(destination.read_bytes()).hexdigest() == model.digest:
            return
        raise ValueError(f'已有不同文件，未覆盖 {destination}')
    source = BUNDLED / model.name if source is None else source
    with source.open('rb') as stream:
        payload = stream.read(model.size + 1)
    if len(payload) != model.size or sha256(payload).hexdigest() != model.digest:
        raise ValueError(f'{model.name} 长度或校验和不符，未安装。请检查是否下载了 Git LFS 指针')
    with NamedTemporaryFile(dir=directory, delete=False) as temp:
        temp.write(payload)
    try:
        Path(temp.name).replace(destination)
    finally:
        Path(temp.name).unlink(missing_ok=True)


if __name__ == '__main__':
    parser = ArgumentParser(description='从项目内离线复制模型到 config。安装 YuNet 会改变控制端默认检测器。')
    parser.add_argument('--only', choices=MODELS, help='只安装控制端或浏览器模型')
    parser.add_argument('--from-dir', type=Path, help='改用包含同名文件的本地目录，默认读取 assets/face-models')
    args = parser.parse_args()
    for name in ([args.only] if args.only else MODELS):
        model = MODELS[name]
        try:
            install(model, CONFIG, args.from_dir / model.name if args.from_dir else None)
        except (OSError, ValueError) as exc:
            parser.exit(1, f'安装失败：{exc}\n')
        print(f'已验证 {name}，路径 {CONFIG / model.name}')
