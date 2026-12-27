"""Validate project-local screen resources without a venv, Git or hardware."""
from hashlib import sha256
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import urlsplit
import xml.etree.ElementTree as ET

from tools.install_models import MODELS, Model


SHORT = Model('face_detection_short_range.tflite',
              'bbff11cebd1eb27a1e004cae0b0e63ec8c551cbf34a4451148b4908b8db3eca8', 229714)
VISUAL = Path('assets/robot/description/urdf/ReBot_Arm_RS_visual.urdf')
BRACKET = Path('models/wrist_camera/vesa75-d435i/B601_RS_VESA75_D435i_5mm.stl')


def screen_mesh_names(root):
    tree = ET.parse(Path(root)/VISUAL)
    links = {'base_link', *(f'link{i}' for i in range(1,7))}
    names = set()
    for link in tree.findall('link'):
        if link.get('name') in links:
            links.remove(link.get('name'))
            for mesh in link.findall('visual/geometry/mesh'):
                names.add(Path(mesh.attrib['filename']).name)
    if links or not names:
        raise ValueError(f'{VISUAL} 没有完整的六轴装配')
    return sorted(names)


class _PageResources(HTMLParser):
    def __init__(self):
        super().__init__()
        self.files = set()

    def handle_starttag(self, tag, attrs):
        attr = dict(attrs)
        if tag == 'script' and 'src' in attr:
            self.files.add(attr['src'])
        if tag == 'link' and attr.get('rel') == 'stylesheet':
            self.files.add(attr['href'])


def check_assets(root):
    """Follow the URDF and HTML references rather than assuming the checkout layout."""
    root = Path(root).resolve()
    checked = set()

    def local(name):
        path = (root/name).resolve()
        if not path.is_relative_to(root) or not path.is_file():
            raise ValueError(f'缺少仓库内文件 {name}')
        if path not in checked:
            with path.open('rb') as source:
                head = source.read(128)
            if not head or head.startswith(b'version https://git-lfs.github.com/spec/'):
                raise ValueError(f'{name} 是空文件或 Git LFS 指针')
            if path.suffix == '.wasm' and not head.startswith(b'\x00asm'):
                raise ValueError(f'{name} 缺少 WASM 文件头')
            checked.add(path)
        return path

    for model in (*MODELS.values(), SHORT):
        path = local(Path('assets/face-models')/model.name)
        if path.stat().st_size != model.size or sha256(path.read_bytes()).hexdigest() != model.digest:
            raise ValueError(f'检测模型校验失败 {model.name}')
    for name in (VISUAL, VISUAL.with_name('ReBot_Arm_RS.urdf')):
        tree = ET.parse(local(name))
        for mesh in tree.findall('.//mesh'):
            local(Path('assets/robot/description/meshes_rs')/Path(mesh.attrib['filename']).name)
    meshes = screen_mesh_names(root)
    for name in meshes:
        local(Path('web/screen-meshes')/name)
    for name in (BRACKET, 'web/screen-replay.json', 'web/lib/mediapipe/vision_bundle.mjs',
                 'web/face-worker.js', 'config/screen_payload.json','config/screen_geometry.json'):
        local(name)
    for suffix in ('', '_nosimd', '_module'):
        for ext in ('js','wasm'):
            local(f'web/lib/mediapipe/wasm/vision_wasm{suffix}_internal.{ext}')
    parser = _PageResources()
    for page in ('index','screen','screen-live','replay'):
        parser.feed(local(f'web/{page}.html').read_text(encoding='utf-8'))
    parser.close()
    for name in sorted(parser.files):
        url = urlsplit(name)
        if url.scheme or url.netloc:
            raise ValueError(f'页面包含外部脚本或样式 {name}')
        local(Path('web')/url.path.lstrip('/'))
    return f'{len(checked)} 个项目资源，含 {len(meshes)} 个六轴显示网格、转接板和 3 个检测模型'
