#!/usr/bin/env python3
"""Pack the public kinematic replay into one offline HTML file. Standard library only."""
from base64 import b64encode
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from tools.project_assets import BRACKET, VISUAL, screen_mesh_names
WEB = ROOT / 'web'


def uri(path, mime='application/octet-stream'):
    return f'data:{mime};base64,' + b64encode(path.read_bytes()).decode('ascii')


def build():
    html = (WEB/'replay.html').read_text(encoding='utf-8')

    def inline_style(match):
        return '<style>' + (WEB/match.group(1)).read_text(encoding='utf-8') + '</style>'

    html = re.sub(r'<link rel="stylesheet" href="([^"]+)">', inline_style, html)
    html = html.replace('data-page="replay"', 'data-page="offline"')
    files = {'/screen-meshes/'+name: uri(WEB/'screen-meshes'/name) for name in screen_mesh_names(ROOT)}
    files['/model/vesa75-d435i/'+BRACKET.name] = uri(ROOT/BRACKET)
    files['/assets/description/urdf/'+VISUAL.name] = uri(ROOT/VISUAL, 'application/xml')

    def inline(match):
        name = match.group(1)
        code = (WEB/name).read_text(encoding='utf-8')
        if name == 'replay.js':
            code = code.replace("'screen-replay.json'", json.dumps(uri(WEB/'screen-replay.json', 'application/json')))
            code = ('const meshes=' + json.dumps(files) + ';\n'
                    'THREE.DefaultLoadingManager.setURLModifier(url=>meshes[url]||url);\n' + code)
        return '<script>' + code.replace('</script', r'<\/script') + '</script>'

    html = re.sub(r'<script src="([^"]+)"></script>', inline, html)
    notices = [(WEB/'lib/THREE-LICENSE.txt').read_text(encoding='utf-8'),
               (ROOT/'assets/README.md').read_text(encoding='utf-8')]
    return html + '\n<!--\n' + '\n'.join(notices).replace('--', '—') + '\n-->\n'


if __name__ == '__main__':
    path = ROOT/'output/screen-follow.html'
    path.parent.mkdir(exist_ok=True)
    path.write_text(build(), encoding='utf-8')
    print(path)
