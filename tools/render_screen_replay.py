#!/usr/bin/env python3
"""Export the README WebP from the offline three.js player with Chromium and FFmpeg."""
from argparse import ArgumentParser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Thread

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from web.server import Handler


class Static(SimpleHTTPRequestHandler):
    # No API routes. Only use the project's public static asset mapping.
    translate_path = Handler.translate_path

    def log_message(self, *args):
        pass


def capture(folder, preview):
    with ThreadingHTTPServer(('127.0.0.1', 0), Static) as server, sync_playwright() as driver:
        Thread(target=server.serve_forever, daemon=True).start()
        try:
            browser = driver.chromium.launch(args=['--enable-unsafe-swiftshader'])
            page = browser.new_page(viewport={'width': 1000, 'height': 840})
            page.on('pageerror', lambda error: print(error, file=sys.stderr))
            page.on('response', lambda r: print(r.status, r.url) if r.status>=400 else None)
            page.goto(f'http://127.0.0.1:{server.server_port}/replay.html', wait_until='networkidle')
            movie = page.locator('#movie[data-ready="1"]')
            movie.wait_for(timeout=15000)
            box = movie.bounding_box()
            duration = float(page.locator('#seek').get_attribute('max'))
            # Full sequence at 4x. The timeline and gallery use the same samples.
            times = [0, 2.5, 7, 12.8, 17.5, 32] if preview else [i/4 for i in range(round(duration*4))]
            for index, seconds in enumerate(times):
                page.locator('#seek').evaluate("""(slider, t) => {
                    slider.value=t;
                    slider.dispatchEvent(new Event('input'));
                }""", seconds)
                page.screenshot(path=folder/f'{index:03d}.png', clip=box)
            browser.close()
        finally:
            server.shutdown()


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--preview', type=Path, help='save six still frames only')
    args = parser.parse_args()
    if args.preview:
        args.preview.mkdir(exist_ok=True, parents=True)
        capture(args.preview, True)
    else:
        with TemporaryDirectory() as temp:
            capture(Path(temp), False)
            subprocess.run(['ffmpeg', '-v', 'error', '-y', '-framerate', '16', '-i',
                            str(Path(temp)/'%03d.png'), '-c:v', 'libwebp_anim',
                            '-quality', '85', '-loop', '0', str(ROOT/'docs/replay.webp')], check=True)
