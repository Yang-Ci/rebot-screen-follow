#!/usr/bin/env python3
"""Exercise the live dashboard against fake telemetry in Playwright Chromium.

Only the asset server is started. It has no camera, telemetry or control routes.
"""
from base64 import b64decode
from http.server import ThreadingHTTPServer
from itertools import count
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from threading import Thread
from urllib.parse import urlsplit

from playwright.sync_api import expect, sync_playwright

from render_screen_replay import Static
from pack_replay import build, ROOT


class BundledStatic(Static):
    """Disallow config overrides and installed Python packages in this test."""
    def translate_path(self, path):
        if urlsplit(path).path == '/assets/face_detection_full_range_sparse.tflite':
            return str(ROOT/'assets/face-models/face_detection_full_range_sparse.tflite')
        return super().translate_path(path)


def capture(page, name):
    if '--snapshots' in sys.argv:
        path = Path('output/validation') / (name+'.png')
        path.parent.mkdir(parents=True, exist_ok=True)
        page.screenshot(path=path, full_page=True, animations='disabled')


def capture_readme(page, name):
    """Capture the running UI in both palettes. Only use synthetic or static pages."""
    if '--snapshots' not in sys.argv:
        return
    page.mouse.move(1, 1)
    page.evaluate('window.scrollTo(0, 0)')
    page.evaluate('document.fonts.ready')
    for theme in ('dark', 'light'):
        page.emulate_media(color_scheme=theme)
        expect(page.locator('html')).to_have_attribute('data-theme', theme)
        # Give the WebGL floor and the canvas overlay time to repaint as well.
        page.evaluate('new Promise(done => requestAnimationFrame(() => requestAnimationFrame(done)))')
        capture(page, f'readme/{name}-{theme}')


def check(page, url):
    geometry = json.loads((Path(__file__).resolve().parents[1]/'config/screen_geometry.json').read_text())
    controller = dict(running=False, preview_running=False, screen_payload=dict(mount_roll_deg=0),
                      zero_model_joints=[0]*6, screen_geometry=geometry)
    pose = [.1, .45, .50, .1, 0, 0]
    sample = dict(online=True, source='actual', age_s=.01, feedback_age_ms=10, following=False,
                  model_joints=pose, joints=pose, hand_mode='face', visible=True, hand_source='nearest_face',
                  depth_status='2 张脸 · 6.1° · 0.76 m · 近60帧有效目标 98%', face_id=4, face_lock=0,
                  fresh_fps=27, detection_fps=28, obs_age_ms=44, frame_expirations=3, feedback_rate_hz='100',
                  table_gap_mm=146, lowest_part='屏幕', mos_c=[42,56,51,45,40,37],
                  torque_nm=[0.1,1.45,1.48,-.47,.09,.04], velocity=[0]*6, q_fb_cmd=pose)
    home = dict(id='one', name='屏幕跟随起点', model_joints=pose, degrees=[5, 11, 17, 5, 0, 0], revision='a'*64)
    data = {'controller': controller, 'state': sample,
            'home': dict(profiles=[home, dict(home, id='two', name='桌面', revision='b'*64)], j6_limits_deg=[-90, 90]),
            'cameras': dict(cameras=[dict(model='d435i', serial='示例')])}
    frame = b64decode(page.evaluate("""() => {
        const el = document.createElement('canvas');
        el.width = 1280; el.height = 480;
        const ctx=el.getContext('2d');
        ctx.fillStyle='#1d2732';ctx.fillRect(0,0,1280,480);
        for(const [x,color] of [[160,'#4cafff'],[480,'#bbb']]){
          ctx.strokeStyle=color;ctx.lineWidth=4;
          ctx.strokeRect(x-80,144,160,192);
        }
        return el.toDataURL('image/jpeg').split(',')[1];
    }"""))
    ids, commands, errors = count(), [], []

    def mock(route):
        request = route.request
        path = urlsplit(request.url).path.removeprefix('/api/')
        if path == 'home/travel':
            assert request.post_data_json['home_profile'] in ('one','two')
            first = request.post_data_json['home_profile']=='one'
            assert request.post_data_json['home_revision']==('a' if first else 'b')*64
            return route.fulfill(json=dict(measured=False,path_gap_mm=96, y_per_100mm=-42.6 if first else -1.3,
                roll=dict(available=True,degrees=90,gap_mm=184),
                directions={key:dict(mm=mm,reason=reason) for key,mm,reason in
                    [('forward',68 if first else 233,'Y下限' if first else 'X上限'),('back',82,'J2关节限位'),
                     ('up',212,'Z上限'),('down',109,'J3关节限位')]}))
        if request.method == 'POST':
            commands.append((path, request.post_data_json))
            return route.fulfill(json={'ok': True})
        if path == 'camera.jpg':
            if not frame:
                return route.fulfill(status=204)
            return route.fulfill(body=frame, content_type='image/jpeg', headers={'X-Frame-Id': str(next(ids)),
                'X-Face-Boxes':json.dumps(dict(boxes=[[4,.25,.5,.25,.4],[9,.75,.5,.25,.4]],turns=0))})
        return route.fulfill(json=data[path])

    page.on('pageerror', lambda e: errors.append(str(e)))
    page.route('**/api/**', mock)
    page.route('**/face-worker.js', lambda r: r.fulfill(body='self.onmessage=()=>{}', content_type='text/javascript'))
    page.goto(url + '/screen-live.html')
    find = page.locator
    find('#confirm').check()
    find('#home').select_option('two')
    expect(find('#confirm')).not_to_be_checked()
    page.reload()
    expect(find('#home')).to_have_value('two')
    expect(find('#strokes')).to_contain_text('23.3 cm')
    page.wait_for_function('arm.ready()')
    capture(page, 'setup')
    find('#compareHomes summary').click()
    expect(find('#compareProgress')).to_have_text('2 / 2')
    expect(find('#homeRows')).to_contain_text('Y下限')
    capture(page, 'compare')
    capture_readme(page, 'screen-start')
    find('#confirm').check()
    find('#homeRows button').first.click()
    expect(find('#home')).to_have_value('one')
    expect(find('#confirm')).not_to_be_checked()
    expect(find('#strokes')).to_contain_text('6.8 cm')
    find('#homeRows button').last.click()
    expect(find('#strokes')).to_contain_text('23.3 cm')
    find('#compareHomes summary').click()
    assert not commands
    page.evaluate('scrollTo(0,0)')
    expect(find('#start')).to_be_disabled()
    start_y = find('#start').bounding_box()['y']
    find('#preview').click()
    expect(find('#preview')).to_have_attribute('aria-busy', 'true')
    controller.update(preview_running=True)
    expect(find('#empty')).to_be_hidden()
    assert abs(find('#start').bounding_box()['y'] - start_y) < 1
    find('#swap').click()
    expect(find('.left-stack #view')).to_be_visible()
    find('#swap').click()
    expect(find('.right-stack #view')).to_be_visible()
    assert [key for key, _ in commands] == ['camera/start']

    find('#confirm').check()
    find('#aimCenter').check()
    expect(find('#confirm')).not_to_be_checked()
    find('#confirm').check()
    find('#start').click()
    expect(find('#start')).to_be_disabled()
    expect(find('#start')).to_have_attribute('aria-busy', 'true')
    controller.update(running=True, ready=True, started_at=10, process_mode='follow', screen_follow=True,
                      preview_running=False, face_trigger_deg=8, jog_speed_cm_s=8, vertical_jog_enabled=True,
                      camera_model='d435i', screen_center=True)
    find('#follow').click()
    assert commands[1][0] == 'robot/start' and commands[1][1]['home_profile'] == 'two'
    assert commands[1][1]['home_revision'] == 'b'*64
    assert commands[1][1]['screen_center']
    expect(find('#pause')).to_be_enabled()
    sample.update(following=True)
    expect(find('#subject')).to_be_enabled()
    expect(find('#subject option').nth(1)).to_have_text('左起第1张 · #9')
    expect(find('#healthStatus')).to_contain_text('56.0°C')
    rect = find('#view canvas').bounding_box()
    fit = min(rect['width']/640, rect['height']/480)
    page.mouse.click(rect['x']+rect['width']/2-160*fit, rect['y']+rect['height']/2)
    expect(find('#selectHint')).to_contain_text('正在选择')
    assert commands[-1][0]=='robot/screen-face' and commands[-1][1]['face_id']==9
    sample.update(face_lock=9, face_id=9, hand_source='locked_face')
    find('#viewDistance').select_option('70')
    expect(find('#matchDistance')).to_be_enabled()
    page.evaluate('scrollTo(0,0)')
    capture(page,'locked')
    find('[data-set-theme=dark]').click()
    expect(find('html')).to_have_attribute('data-theme', 'dark')
    capture(page,'locked-dark')
    find('[data-set-theme=light]').click()
    find('#matchDistance').hover()
    page.mouse.down()
    page.wait_for_function("document.querySelector('#matchDistance').classList.contains('pressed')")
    page.mouse.up()
    expect(find('#matchDistance')).not_to_have_class('pressed')
    page.wait_for_timeout(100)
    assert any(key=='robot/screen-distance' and body['target_cm']==70 and body['begin'] for key,body in commands)
    assert commands[-1][1]['direction']==0
    find('#autoFace').click()
    expect(find('#selectHint')).to_contain_text('正在选择')
    assert commands[-1][1]['face_id']==0
    sample.update(face_lock=0,face_id=4,hand_source='nearest_face')
    expect(find('#assist')).to_be_hidden()
    find('#motorDetails summary').click()
    expect(find('#motorRows')).to_contain_text('1.45')
    find('#motorDetails summary').click()
    find('#key1').click()
    expect(find('#rollLabel')).to_have_text('中止旋转')
    find('#key1').click()
    expect(find('#rollLabel')).to_have_text('转 90° / 返回')
    page.wait_for_function('arm.ready() && arm.pose[0] === .1')
    sample.update(age_s=1)
    expect(find('#source')).to_contain_text('已冻结')
    expect(find('#keyW')).to_be_disabled()
    assert page.evaluate('arm.pose[0]') == .1
    assert commands[-1][0] == 'robot/screen-jog' and commands[-1][1]['direction'] == 0
    sample.update(age_s=.01)
    expect(find('#keyW')).to_be_enabled()
    frame = None
    expect(find('#keyW')).to_be_disabled()
    page.keyboard.press('Space')
    expect(find('#pause')).to_have_attribute('aria-busy', 'true')
    sample.update(following=False)
    expect(find('#pause')).to_have_attribute('aria-busy', 'false')
    assert commands[-1][0] == 'robot/follow' and commands[-1][1]['enabled'] is False
    for width in (320, 390, 811, 1024, 1366):
        page.set_viewport_size({'width': width, 'height': 780})
        expect(find('#stop')).to_be_in_viewport(ratio=1)
        assert page.evaluate('document.documentElement.scrollWidth <= innerWidth')
        if width in (390, 1366):
            capture(page, 'feedback-'+str(width))
    find('#stop').click()
    controller.update(stopping=True)
    expect(find('#stopLabel')).to_have_text('正在回零')
    controller.update(running=False, stopping=False, ready=False)
    expect(find('#confirm')).to_be_enabled()
    expect(find('#confirm')).not_to_be_checked()
    assert commands[-1][0] == 'robot/shutdown' and not errors, errors


def check_console(browser, url):
    """Verify the clean checkout and failure isolation without touching devices."""
    page = browser.new_page(reduced_motion='reduce')
    paths, errors = [], []
    unavailable = set()
    data = {'/api/controller': dict(running=False, screen_payload=dict(mass_g=550,
            mount_roll_deg=180, com_from_flange_mm=[35, 0, 12])),
            '/api/state': dict(online=False), '/api/cameras': dict(cameras=[]),
            '/api/robot/presets': dict(presets={}), '/api/home': dict(profiles=[])}

    def route_request(route):
        path = urlsplit(route.request.url).path
        assert route.request.method == 'GET' and route.request.url.startswith(url + '/')
        if path.startswith('/api/'):
            return route.fulfill(json=data[path])
        paths.append(path)
        if path in unavailable:
            return route.abort()
        return route.continue_()

    page.route('**/*', route_request)
    page.on('pageerror', lambda e: errors.append(str(e)))
    status = page.locator('#modelStatus')
    page.goto(url + '/index.html')
    expect(status).to_have_text('六轴机械臂与屏幕已加载')
    expect(page.locator('#source')).to_contain_text('装配示意')
    assert len(set(p for p in paths if p.startswith('/screen-meshes/'))) == 18
    assert not any('motor_7' in p or 'gemini' in p or 'gripper' in p for p in paths)
    unavailable.update(['/screen-meshes/link1.STL', '/assets/description/meshes_rs/motor_7.STL'])
    page.reload()
    expect(status).to_have_text('六轴机械臂与屏幕已加载')
    assert '/assets/description/meshes_rs/link1.STL' in paths
    page.locator('#robotTarget').select_option('hand')
    expect(status).to_contain_text('motor_7.STL')
    page.locator('#robotTarget').select_option('screen')
    expect(status).to_have_text('六轴机械臂与屏幕已加载')
    unavailable.add('/assets/description/meshes_rs/link1.STL')
    page.reload()
    expect(status).to_contain_text('机械臂加载失败 · link1.STL')
    assert not errors, errors
    page.close()


def check_replay(browser, url):
    page = browser.new_page(viewport={'width': 1280, 'height': 850}, color_scheme='dark')
    errors, requests = [], []
    page.on('pageerror', lambda e: errors.append(str(e)))
    page.on('request', lambda r: requests.append((r.url, r.method)))
    page.goto(url+'/replay.html', wait_until='networkidle')
    find = page.locator
    expect(find('#movie')).to_have_attribute('data-ready', '1')
    find('#play').click()
    rows = []
    for i in range(180):
        val = 20*((180-i)/180)**2
        mode = '回零途中' if i < 150 else '准备失能'
        fb = 'None' if i == 40 else f'[0.5, 0.6, {val+.4+i*.002:.2f}]'
        rows.append(f'[回零诊断] t={i/50:.3f}s {mode} J2/J3/J4 指令°=[0, 1, {val:.2f}] 反馈°={fb}')
    requests.clear()
    log_input = find('#logFile')
    log_input.set_input_files(dict(name='control.log', mimeType='text/plain', buffer='\n'.join(rows).encode()))
    expect(find('#logReview')).to_be_visible()
    expect(find('#play')).to_have_attribute('data-playing', 'false')
    expect(find('#logAxis')).to_have_value('4')
    expect(find('#logActual')).to_have_text('20.40°')
    find('#logNext').click()
    expect(find('#logActual')).to_have_text('—')
    find('#peak').click()
    expect(find('#logPhase')).to_have_text('准备失能')
    capture(page,'replay-dark')
    find('#logAxis').select_option('2')
    expect(find('#logActual')).to_have_text('0.50°')
    find('#logWindow').select_option('1')
    find('#logSeek').press('Home')
    find('#logPlay').click()
    expect(find('#logPlay')).to_have_text('暂停')
    find('#logPlay').click()
    expect(find('#logPlay')).to_have_text('播放')
    find('[data-set-theme=light]').click()
    for width in (390,320,811):
        page.set_viewport_size({'width':width,'height':800})
        assert page.evaluate('document.documentElement.scrollWidth <= innerWidth')
        if width == 390:
            capture(page,'replay-light-390')
    find('#restoreDemo').click()
    expect(find('#movie')).to_be_visible()
    log_input.set_input_files(dict(name='wrong.csv', mimeType='text/csv', buffer=b'oops'))
    expect(find('#logStatus')).to_contain_text('未找到有效轨迹')
    assert not requests and not errors, (requests, errors)
    page.close()


def check_offline_assets(browser, url):
    """Run the real web detector with synthetic pixels. No camera or API calls."""
    page = browser.new_page(viewport={'width': 1280, 'height': 845}, reduced_motion='reduce')
    errors = []
    page.on('pageerror', lambda error: errors.append(str(error)))
    page.on('response', lambda response: errors.append(response.url) if response.status >= 400 else None)
    page.goto(url+'/screen.html',wait_until='networkidle')
    page.wait_for_function('arm.ready()')
    expect(page.locator('#joints b')).to_have_count(6)
    expect(page.locator('#status')).to_have_text('屏幕稳定')
    capture_readme(page, 'screen-lab')
    result = page.evaluate("""async () => {
      return new Promise((resolve,reject) => {
        const worker=new Worker('face-worker.js',{type:'module'});
        const timeout=setTimeout(()=>{worker.terminate();reject(Error('worker timeout'));},12000);
        worker.onerror=err=>{clearTimeout(timeout);worker.terminate();reject(Error(err.message));};
        worker.onmessage=async ({data})=>{
          if(data.type==='ready'){
            const canvas=document.createElement('canvas');
            canvas.width=640;canvas.height=480;
            const bitmap=await createImageBitmap(canvas);
            worker.postMessage({bitmap,time:100},[bitmap]);
          }else{
            clearTimeout(timeout);worker.terminate();resolve(data);
          }
        };
        worker.postMessage({type:'init'});
      });
    }""")
    assert result.get('type') == 'frame' and result.get('count') == 0, result
    page.close()
    with TemporaryDirectory() as directory:
        bundle = Path(directory)/'offline.html'
        bundle.write_text(build(),encoding='utf-8')
        page = browser.new_page(offline=True)
        page.on('pageerror', lambda error: errors.append(str(error)))
        page.on('request', lambda req: errors.append(req.url) if req.url.startswith('http') else None)
        page.goto(bundle.as_uri())
        expect(page.locator('#movie')).to_have_attribute('data-ready','1',timeout=10000)
        expect(page.locator('#chapters button')).to_have_count(8)
        page.locator('#chapters button').nth(6).click()
        expect(page.locator('#heading')).to_have_text('切到竖屏')
        page.close()
    assert not errors, errors


if __name__ == '__main__':
    with ThreadingHTTPServer(('127.0.0.1', 0), BundledStatic) as server, sync_playwright() as driver:
        Thread(target=server.serve_forever, daemon=True).start()
        try:
            browser = driver.chromium.launch(args=['--enable-unsafe-swiftshader'])
            page = browser.new_page(viewport={'width': 1440, 'height': 940}, reduced_motion='reduce')
            page.set_default_timeout(6000)
            url = f'http://127.0.0.1:{server.server_port}'
            check(page, url)
            page.close()
            check_console(browser, url)
            check_replay(browser, url)
            check_offline_assets(browser, url)
            browser.close()
            print('Screen dashboard interactions passed (simulated hardware).')
        finally:
            server.shutdown()
