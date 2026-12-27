(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const CAMERA_NAMES = Object.freeze({gemini2:'Orbbec Gemini 2', gemini305:'Orbbec Gemini 305', gemini336:'Orbbec Gemini 336', d435i:'RealSense D435i'});
  $('joints').innerHTML = Array.from({length: 6}, (_, i) => `<div class="joint"><span>J${i+1}</span><div class="bar"><i id="bar${i}"></i></div><b id="joint${i}">—</b></div>`).join('');
  const host = $('scene'), scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(38, 1, .01, 100);
  const renderer = new THREE.WebGLRenderer({antialias:true, alpha:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2)); renderer.outputEncoding = THREE.sRGBEncoding; host.appendChild(renderer.domElement);
  scene.add(new THREE.HemisphereLight(0xe8f1ff,0x555c68,.78));
  const light = new THREE.DirectionalLight(0xffffff,.65); light.position.set(3,5,4); scene.add(light);
  const robotFrame = new THREE.Group(); robotFrame.rotation.x = -Math.PI / 2; scene.add(robotFrame);
  addStageFloor(robotFrame);
  let mode = 'monitor';
  let controllerState = {running:false, ready:false, stopping:false}, robotActionPending = false, currentFollowing = false, telemetryOnline = false;
  let controllerConnected = false, speedPresets = null, servoFault = false;
  let homeProfiles = [], defaultHome = null, homesLoaded = false, homeSavePending = false, latestActualJoints = null, latestActualAt = 0;
  let gravityState = '', gravityHomeReady = false;
  let initialHomeSelection = null;
  try { initialHomeSelection = localStorage.getItem('rebot_home_profile') || ''; } catch (_) {}
  const initialView = {angle:1.10, elevation:.32, distance:1.07};
  let {angle,elevation,distance} = initialView;
  let robot = null, pointer = null;
  const target = new THREE.Vector3(.06,.245,0);
  function view(){camera.position.set(target.x+distance*Math.cos(elevation)*Math.sin(angle),target.y+distance*Math.sin(elevation),target.z+distance*Math.cos(elevation)*Math.cos(angle));camera.lookAt(target);}
  function resize(){const w=host.clientWidth,h=host.clientHeight; if (!w||!h)return;camera.aspect=w/h;camera.fov=2*Math.atan(Math.tan(THREE.MathUtils.degToRad(19))*Math.max(1,1.1/camera.aspect))*180/Math.PI;camera.updateProjectionMatrix();renderer.setSize(w,h);}
  view(); resize(); new ResizeObserver(resize).observe(host);
  host.addEventListener('pointerdown', e=>{pointer={x:e.clientX,y:e.clientY};host.setPointerCapture(e.pointerId)});
  host.addEventListener('pointermove',e=>{if(!pointer)return;angle-=(e.clientX-pointer.x)*.008;elevation=Math.max(-.15,Math.min(1.35,elevation+(e.clientY-pointer.y)*.006));pointer={x:e.clientX,y:e.clientY};view()});
  host.addEventListener('pointerup',()=>pointer=null);host.addEventListener('pointercancel',()=>pointer=null);
  host.addEventListener('wheel',e=>{e.preventDefault();distance=Math.max(.7,Math.min(3.5,distance*Math.exp(e.deltaY*.001)));view()},{passive:false});
  $('resetView').addEventListener('click',()=>{({angle,elevation,distance}=initialView);view()});
  // Each assembly has its own load status. A failed or late request for a
  // hidden wrist accessory must not affect the six-axis screen model.
  const screenMode = () => mode === 'monitor' && $('robotTarget').value === 'screen';
  let wristCameraModel = null, wristFiles = null, selectedCamera = 'gemini336';
  let gemini305Visual = null, screenModel = null;
  const armFiles = assembly('机械臂'), screenFiles = assembly('屏幕转接板'), gripperFiles = assembly('夹爪');
  const gripperQueue = [];

  function modelStatus() {
    const visible = screenMode() ? [armFiles,screenFiles] : [armFiles,gripperFiles,wristFiles].filter(Boolean);
    const failed = visible.find(part => part.failed);
    const waiting = visible.find(part => part.loading);
    const status = $('modelStatus');
    status.textContent = failed ? failed.label+'加载失败 · '+failed.failed.split('/').pop() :
      waiting ? '正在加载'+waiting.label+'…' : screenMode() ? '六轴机械臂与屏幕已加载' : '机械臂与夹爪已加载';
    status.title = failed?.failed || '';
    status.dataset.error = String(!!failed);
  }
  function assembly(label) {
    const manager = new THREE.LoadingManager();
    const part = {label, manager, loading:false, failed:''};
    manager.onStart = () => { part.loading=true; modelStatus(); };
    manager.onLoad = () => { part.loading=false; modelStatus(); };
    manager.onError = path => {
      // loadArmMesh retries these files using their bundled originals.
      if (path.startsWith('/screen-meshes/')) return;
      part.failed ||= path;
      modelStatus();
    };
    return part;
  }
  function loadAccessory(url, manager, done) {
    new THREE.STLLoader(manager).load(url, geometry =>
      done(new THREE.Mesh(geometry,new THREE.MeshPhongMaterial())), undefined, error => done(null,error));
  }
  const armLoader = new URDFLoader(armFiles.manager);
  armLoader.packages = {rebotarm_bringup:'/assets'};
  armLoader.loadMeshCb = (url, manager, done) => {
    if (isGripperMesh(url)) gripperQueue.push(() => loadAccessory(url,gripperFiles.manager,done));
    else loadArmMesh(url,manager,done);
  };
  function updateTarget() {
    const screen = screenMode();
    document.querySelector('.robot-shortcuts').textContent = screen ?
      'R 开始跟随　·　空格 开始或暂停　·　Q / Esc 退出并回零' :
      'R 开始跟随　·　空格 暂停　·　Q / Esc 退出并回零';
    $('onScreenOption').hidden = $('faceOptions').hidden = $('jogSpeedOptions').hidden = $('faceInfo').hidden = !screen;
    for (const node of document.querySelectorAll('.hand-only')) node.hidden = screen;
    $('gripperCard').hidden = screen;
    $('screenTeachInfo').hidden = !screen;
    $('gravityStart').textContent = screen ? '启动六轴重力示教' : '启动重力示教';
    $('gravitySave').textContent = screen ? '保存跟随起点并回零' : '保存姿态并回零';
    if(['我的 HOME','屏幕跟随起点'].includes($('homeName').value)) $('homeName').value = screen ? '屏幕跟随起点' : '我的 HOME';
    $('detectionLabel').textContent = screen ? '人脸检测' : '手掌检测';
    if(mode === 'monitor') $('modeNote').textContent = screen ?
      '屏幕尺寸为示意，示教采用配置的负载和估计重心。偏离持续 0.25 秒启动，回到启动偏角的四分之一内减速保持。' :
      '手掌模式需要连接 J7。夹爪模型显示目标指令，非实测。';
    if(robot) {
      robot.links.gripper_end.visible = !screen;
      if (screen) {
        if (!screenModel) screenModel=attachScreen(robot.links.link6,undefined,screenFiles.manager);
        screenModel.rotation.z=((controllerState.screen_payload?.mount_roll_deg ?? 0)-90)*Math.PI/180;
        screenModel.setGeometry(controllerState.screen_geometry);
      } else {
        for (const load of gripperQueue.splice(0)) load();
        showWristCamera(selectedCamera);
      }
      if (screenModel) screenModel.visible=screen;
      modelStatus();
    }
  }
  $('robotTarget').onchange = () => {
    $('robotSafetyConfirm').checked = $('gravityConfirm').checked = false;
    updateTarget(); updateRobotButtons();
  };
  $('aimCenter').oninput = $('jogSpeed').oninput = $('faceTrigger').oninput = () => { $('robotSafetyConfirm').checked=false;updateRobotButtons(); };
  updateTarget();
  function showWristCamera(model) {
    selectedCamera = model;
    const wrist = robot && robot.getObjectByName('gripper_end');
    if (!wrist || screenMode() || (wristFiles?.model === model && !wristFiles.failed)) return;
    const request = wristFiles = assembly(CAMERA_NAMES[model]+' 腕部相机');
    request.model = model;
    const camLoader = new URDFLoader(request.manager);
    camLoader.loadMeshCb = loadAccessory;
    camLoader.packages = {rebot_mount:'/model', twin_camera:'/assets/camera'};
    const paths = {gemini305:'/model/gemini305_centered.urdf', gemini336:'/model/gemini336_level.urdf', gemini2:'/model/gemini2_level.urdf', d435i:'/model/d435i_level.urdf'};
    camLoader.load(paths[model], c => {
      if (request !== wristFiles) return;
      if (model === 'gemini305') {
        const opticalFrame = c.links.camera_color_optical_frame;
        if (opticalFrame) {
          opticalFrame.children.filter(child => child.isURDFVisual).forEach(child => { child.visible = false; });
          if (!gemini305Visual) gemini305Visual = createGemini305Visual(THREE);
          opticalFrame.add(gemini305Visual);
        }
      }
      if (wristCameraModel) wrist.remove(wristCameraModel);
      wristCameraModel = c; wrist.add(c);
    });
  }
  armLoader.load('/assets/description/urdf/ReBot_Arm_RS_visual.urdf',r=>{
    robot=r;
    robotFrame.add(r);
    updateTarget();
  });
  let simulationJoints = WebcamControl.middle.slice(), simulationTarget = simulationJoints.slice();
  const motionSmoother = new WebcamControl.MotionSmoother(simulationJoints);
  let grip = .035, gripTarget = .035, renderAt = performance.now();
  let monitorTarget = null, monitorJoints = null;
  let hasLivePose = false;
  let monitorGrip = null, monitorGripTarget = null;
  function render(now){
    requestAnimationFrame(render);
    const dt = Math.min(.1, Math.max(0, (now - renderAt) / 1000)); renderAt = now;
    if (mode === 'camera' && robot) {
      simulationJoints = motionSmoother.update(simulationTarget, dt);
      simulationJoints.forEach((v, i) => {
        robot.setJointValue('joint' + (i + 1), v);
        $('joint' + i).textContent = (v * 180 / Math.PI).toFixed(1) + '°';
        $('bar' + i).style.width = Math.min(100, Math.abs(v) / Math.PI * 100) + '%';
      });
      grip += Math.max(-.08 * dt, Math.min(.08 * dt, gripTarget - grip));
      const [leftTravel, rightTravel] = WebcamControl.gripperJointValues(grip);
      robot.setJointValue('gripper_joint1', leftTravel);
      robot.setJointValue('gripper_joint2', rightTravel);
    }
    // A bare URDF at q=0 points the remounted camera down. Wait until
    // both the mounting transform and a calibrated pose are available.
    robotFrame.visible = !screenMode() || (controllerConnected &&
      Number.isFinite(controllerState.screen_payload?.mount_roll_deg) && !!monitorJoints);
    if (mode === 'monitor' && robot && monitorTarget && monitorJoints) {
      const alpha = 1 - Math.exp(-dt / .035);
      monitorJoints = monitorJoints.map((value, i) => value + (monitorTarget[i] - value) * alpha);
      monitorJoints.forEach((value, i) => robot.setJointValue('joint' + (i + 1), displayJointAngle(value,i)));
    }
    if (mode === 'monitor' && robot && monitorGripTarget !== null) {
      if (monitorGrip === null) monitorGrip = monitorGripTarget;
      monitorGrip += Math.max(-.08 * dt, Math.min(.08 * dt, monitorGripTarget - monitorGrip));
      const [left, right] = WebcamControl.gripperJointValues(monitorGrip);
      robot.setJointValue('gripper_joint1', left);
      robot.setJointValue('gripper_joint2', right);
    }
    renderer.render(scene,camera);
  }
  requestAnimationFrame(render);

  const video = $('cameraVideo'), controls = $('cameraControls');
  let stream = null, worker = null, epoch = 0, enabled = false, busy = false, starting = false;
  let frameId = 0, lastSent = 0, lastSeen = 0, anchor = null, anchorType = null;
  let fpsWindow = performance.now(), fpsFrames = 0, lastPreviewFrame = null, captureRate = null, videoFrameCallback = null;
  let jogFrameAt=0, jogStateAt=0, jogState=null;
  function resetFps() { jogFrameAt=0; fpsWindow = performance.now(); fpsFrames = 0; lastPreviewFrame = null; captureRate = null; $('previewFps').textContent = '采集 — · 预览 — FPS'; }
  function countPreviewFrame(id, rate) {
    if (Number.isFinite(rate)) captureRate = rate;
    if (id != null && id === lastPreviewFrame) return;
    lastPreviewFrame = id; jogFrameAt=performance.now();
    fpsFrames++;
    const now = performance.now(), seconds = (now - fpsWindow) / 1000;
    if (seconds >= 1) {
      const preview = (fpsFrames / seconds).toFixed(1);
      $('previewFps').textContent = mode === 'camera' ? `预览 ${preview} FPS` : `采集 ${captureRate === null ? '—' : captureRate.toFixed(1)} · 预览 ${preview} FPS`;
      fpsWindow = now; fpsFrames = 0;
    }
  }
  function countVideoFrame(_now, metadata) {
    if (mode !== 'camera' || !stream) return;
    countPreviewFrame(metadata.presentedFrames, null);
    videoFrameCallback = video.requestVideoFrameCallback(countVideoFrame);
  }

  let pinch = new RebotHandPolicy.PinchGripper();
  const inputFilter = new WebcamControl.InputFilter();
  function message(value, error = false) { $('cameraMessage').textContent = value; $('cameraMessage').classList.toggle('error', error); }
  function stopCamera(reason = '摄像头已关闭。') {
    if (videoFrameCallback !== null && video.cancelVideoFrameCallback) video.cancelVideoFrameCallback(videoFrameCallback); videoFrameCallback = null; resetFps();
    epoch++; enabled = false; busy = false; starting = false; anchor = null; anchorType = null; inputFilter.reset();
    cancelAnimationFrame(frameId); frameId = 0;
    if (worker) { worker.terminate(); worker = null; }
    if (stream) { stream.getTracks().forEach(track => track.stop()); stream = null; }
    video.srcObject = null; video.parentElement.classList.remove('active'); if (mode === 'camera') { $('cameraPlaceholder').textContent = '摄像头未开启'; $('previewStatus').textContent = '未开启'; }
    $('cameraToggle').disabled = false; $('cameraToggle').textContent = '开启摄像头';
    $('cameraDevice').disabled = false; $('recenter').disabled = true; pinch.reset();
    if (mode === 'camera') { $('connection').textContent = '模拟已暂停'; $('dot').classList.remove('online'); $('palm').textContent = '—'; $('hold').textContent = '已保持'; }
    message(reason);
  }
  function chooseMode(next) {
    if (next === mode) return;
    if (next === 'camera' && controllerState.preview_running) { cameraPreviewAction('stop').then(ok => { if (ok) chooseMode(next); }); return; }
    if (next === 'camera' && controllerState.running) { robotMessage('请先退出真机程序，再切换网页模拟。', true); return; }
    if (next === 'monitor') stopCamera();
    mode = next;
    hasLivePose = false;
    monitorTarget = null; monitorJoints = null; monitorGrip = null; monitorGripTarget = null;
    resetRealPreview();
    video.hidden = mode !== 'camera';
    $('realCameraImage').hidden = true;
    $('previewTitle').textContent = mode === 'camera' ? '电脑摄像头' : CAMERA_NAMES[selectedCamera];
    $('cameraPlaceholder').textContent = mode === 'camera' ? '摄像头未开启' : '等待真机启动';
    $('previewStatus').textContent = mode === 'camera' ? '未开启' : '等待真机启动';
    $('modeMonitor').setAttribute('aria-pressed', String(mode === 'monitor'));
    $('modeCamera').setAttribute('aria-pressed', String(mode === 'camera'));
    controls.hidden = mode !== 'camera';
    $('robotControls').hidden = mode !== 'monitor';
    $('modeLabel').textContent = mode === 'camera' ? '网页模拟' : '真机控制';
    $('modeNote').textContent = mode === 'camera' ? '模拟动作仅作用于网页模型，不发送运动命令。普通摄像头仅支持平面跟随。' : '真机按钮只控制本网页启动的程序。关节反馈可用时显示实际位置，否则显示指令位置；夹爪模型显示目标指令，非实测。';
    if (mode === 'camera') {
      simulationTarget = WebcamControl.middle.slice(); simulationJoints = simulationTarget.slice(); motionSmoother.reset(simulationJoints);
      $('source').textContent = '电脑摄像头 · 网页模拟'; $('connection').textContent = '模拟已暂停'; $('dot').classList.remove('online');
      $('follow').textContent = '等待摄像头'; $('palm').textContent = '—'; $('hold').textContent = '已保持'; $('gripperStatus').textContent = '模拟模式';
    } else update();
    updateTarget();
  }
  $('modeMonitor').addEventListener('click', () => chooseMode('monitor'));
  $('modeCamera').addEventListener('click', () => chooseMode('camera'));
  $('recenter').addEventListener('click', () => { anchor = null; anchorType = null; inputFilter.reset(); message('请保持手掌在画面中，正在重新定位。'); });
  async function updateDevices() {
    if (!navigator.mediaDevices?.enumerateDevices) return;
    const devices = await navigator.mediaDevices.enumerateDevices();
    const selected = $('cameraDevice').value;
    $('cameraDevice').replaceChildren(new Option('默认摄像头', ''));
    devices.filter(d => d.kind === 'videoinput').forEach((d, i) => $('cameraDevice').add(new Option(d.label || `摄像头 ${i + 1}`, d.deviceId)));
    if ([...$('cameraDevice').options].some(option => option.value === selected)) $('cameraDevice').value = selected;
  }
  async function startCamera() {
    if (!navigator.mediaDevices?.getUserMedia) { message('浏览器无法访问摄像头，请使用支持摄像头的浏览器并通过 localhost 打开。', true); return; }
    const token = ++epoch;
    starting = true; $('cameraToggle').disabled = false; $('cameraToggle').textContent = '取消启动'; $('cameraDevice').disabled = true; message('正在请求摄像头权限…');
    try {
      const deviceId = $('cameraDevice').value;
      const captured = await navigator.mediaDevices.getUserMedia({video: deviceId ? {deviceId: {exact: deviceId}} : {facingMode:'user'}, audio:false});
      if (token !== epoch || mode !== 'camera') { captured.getTracks().forEach(t => t.stop()); return; }
      stream = captured; video.srcObject = stream; await video.play();
      if (token !== epoch || mode !== 'camera') return;
      video.parentElement.classList.add('active'); $('previewStatus').textContent = '实时画面';
      if (video.requestVideoFrameCallback) videoFrameCallback = video.requestVideoFrameCallback(countVideoFrame);
      stream.getVideoTracks()[0]?.addEventListener('ended', () => { if (token === epoch) stopCamera('摄像头连接已结束。'); });
      await updateDevices().catch(() => {});
      if (token !== epoch || mode !== 'camera') return;
      worker = new Worker('hand-follow-worker.js', {type:'module'});
      worker.onmessage = event => {
        if (token !== epoch || mode !== 'camera') return;
        const data = event.data;
        if (data.type === 'ready') {
          enabled = true; starting = false; busy = false; $('cameraToggle').disabled = false; $('cameraToggle').textContent = '关闭摄像头';
          $('recenter').disabled = false; $('cameraDevice').disabled = false; $('connection').textContent = '摄像头模拟'; $('dot').classList.add('online');
          $('follow').textContent = '等待手掌'; message('摄像头已开启，展示手掌开始模拟。'); frameId = requestAnimationFrame(captureFrame);
        } else if (data.type === 'error') stopCamera('手势识别失败：' + (data.message || '请检查模型资源。'));
        else if (data.type === 'result') {
          busy = false;
          const now = performance.now();
          if (now - data.timestamp > 400) return;
          const sample = RebotHandPolicy.measureHand(data.landmarks, video.videoWidth / video.videoHeight || 4 / 3);
          if (!sample) { anchor = null; anchorType = null; inputFilter.reset(); $('palm').textContent = '未检测'; $('follow').textContent = '手掌丢失，保持'; $('hold').textContent = '已保持'; return; }
          lastSeen = now;
          if (anchor && anchorType !== sample.anchor) { anchor = null; inputFilter.reset(); }
          const point = inputFilter.hand(sample, data.timestamp);
          if (!anchor) {
            anchor = point; anchorType = sample.anchor;
            // Reanchor around current pose to avoid a jump after hand loss.
            controlBase = simulationTarget.slice();
          }
          const goal = WebcamControl.target(point, anchor);
          if (goal) simulationTarget = WebcamControl.boundedFromAnchor(goal, controlBase);
          const nextGrip = pinch.observe(sample.pinchWidthRatio);
          if (nextGrip !== null) gripTarget = inputFilter.gripper(nextGrip, data.timestamp);
          $('palm').textContent = '已检测'; $('follow').textContent = '网页模型跟随中'; $('hold').textContent = '跟随中';
          message('移动手掌控制模型，捏合控制夹爪。');
        }
      };
      worker.onerror = () => { if (token === epoch) stopCamera('手势识别加载失败，请检查数字孪生资源路径。'); };
      worker.postMessage({type:'init', wasmUrl:new URL('/assets/mediapipe/wasm', location.href).href, modelUrl:new URL('/assets/hand_landmarker.task', location.href).href});
      message('正在加载手势识别模型…');
    } catch (error) {
      if (token === epoch) { stopCamera(); message(error.name === 'NotAllowedError' ? '摄像头权限被拒绝，请在浏览器中允许访问。' : '无法启动摄像头：' + error.message, true); }
    }
  }
  let controlBase = simulationTarget.slice();
  async function captureFrame(now) {
    if (!enabled || mode !== 'camera') return;
    frameId = requestAnimationFrame(captureFrame);
    if (lastSeen && now - lastSeen > 400) { anchor = null; anchorType = null; inputFilter.reset(); $('follow').textContent = '等待画面，保持'; $('hold').textContent = '已保持'; }
    if (busy || now - lastSent < 45 || video.readyState < 2) return;
    busy = true; lastSent = now; const token = epoch;
    try {
      const bitmap = await createImageBitmap(video);
      if (token !== epoch || !worker || !enabled) { bitmap.close(); return; }
      worker.postMessage({type:'frame', bitmap, timestamp:now}, [bitmap]);
    } catch (error) { busy = false; if (token === epoch) stopCamera('无法读取摄像头画面：' + error.message); }
  }
  $('cameraDevice').addEventListener('change', () => { if (stream) { stopCamera('正在切换摄像头…'); startCamera(); } });
  $('cameraToggle').addEventListener('click', () => { if (stream || starting) stopCamera(); else startCamera(); });
  document.addEventListener('visibilitychange', () => { if (document.hidden && mode === 'camera' && (stream || starting)) stopCamera('页面已切到后台，摄像头已关闭。'); });
  window.addEventListener('pagehide', () => stopCamera());

  const homeJointInputs = Array.from({length:6}, (_, i) => $('homeJ' + (i + 1)));
  function setHomeMessage(message, error=false) { $('homeMessage').textContent=message; $('homeMessage').style.color=error ? 'var(--danger)' : ''; }
  async function loadHomes(selected=null) {
    try {
      const response=await fetch('/api/home',{cache:'no-store'}), data=await response.json();
      if(!response.ok) throw Error(data.error || 'HOME 列表读取失败');
      const prior=selected===null ? (initialHomeSelection ?? $('homeProfile').value) : selected;
      initialHomeSelection=null;
      if(!Array.isArray(data.profiles)) throw Error('HOME 列表无效');
      showHomeReference(data.j6_limits_deg);
      homeProfiles=data.profiles; defaultHome=data.default || null; homesLoaded=true;
      $('homeProfile').replaceChildren(new Option('项目默认 HOME',''));
      for(const item of homeProfiles) $('homeProfile').add(new Option(item.name,item.id));
      $('homeProfile').value=homeProfiles.some(item=>item.id===prior) ? prior : '';
      $('homeSelectionMessage').textContent=prior && !$('homeProfile').value ? '之前选择的 HOME 已不存在，请重新选择并检查默认 HOME。' : '';
      if(prior && !$('homeProfile').value){try { localStorage.removeItem('rebot_home_profile'); } catch (_) {}}
      updateRobotButtons(); return true;
    } catch(error) { homesLoaded=false; $('homeSelectionMessage').textContent=error.message; updateRobotButtons(); return false; }
  }
  $('homeProfile').addEventListener('change',()=>{
    try { localStorage.setItem('rebot_home_profile', $('homeProfile').value); } catch (_) {}
    const profile=homeProfiles.find(item=>item.id===$('homeProfile').value);
    if(profile){$('homeName').value=profile.name;homeJointInputs.forEach((input,i)=>input.value=profile.degrees[i].toFixed(2));}
    $('homeSelectionMessage').textContent='';
    $('robotSafetyConfirm').checked=false;updateRobotButtons();
    if (!controllerState.running) update();
  });
  $('homeCapture').addEventListener('click',()=>{
    if(!controllerState.running || !latestActualJoints || performance.now()-latestActualAt>300){setHomeMessage('没有新鲜的实际关节反馈，无法填入。',true);return;}
    homeJointInputs.forEach((input,i)=>input.value=(latestActualJoints[i]*180/Math.PI).toFixed(2));
    setHomeMessage('已填入实际角度；退出真机程序后可保存。');
  });
  $('homeSave').addEventListener('click',async()=>{
    const name=$('homeName').value.trim(), degrees=homeJointInputs.map(input=>input.value.trim()==='' ? NaN : Number(input.value));
    if(!name || degrees.some(value=>!Number.isFinite(value))){setHomeMessage('请输入名称和六个有效角度。',true);return;}
    if(homeProfiles.some(item=>item.name===name) && !window.confirm('同名 HOME 已存在，确认替换？')) return;
    homeSavePending=true;updateRobotButtons();
    try{
      const response=await fetch('/api/home/save',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({name,degrees})});
      const data=await response.json();if(!response.ok)throw Error(data.error || '保存失败');
      const loaded=await loadHomes(data.id);$('robotSafetyConfirm').checked=false;
      if(loaded){try { localStorage.setItem('rebot_home_profile', data.id); } catch (_) {}
        setHomeMessage('已保存并选择该 HOME，下次初始化使用。');}
    }catch(error){setHomeMessage(error.message,true);}finally{homeSavePending=false;updateRobotButtons();}
  });
  function robotMessage(value, error = false) { $('robotMessage').textContent = value; $('robotMessage').classList.toggle('error', error); }
  const motionFields = {gain:'robotGain', gain_x:'robotGainX', max_vel:'robotMaxVel'};
  function showMotion(settings) {
    for (const [key, id] of Object.entries(motionFields)) $(id).value = settings?.[key] ?? '';
  }
  function selectSpeedPreset() {
    if (speedPresets) showMotion(speedPresets[$('robotSpeed').value]);
    $('robotSafetyConfirm').checked = false;
    $('robotParameterHint').textContent = '切换档位加载预设；修改在下次初始化时生效。普通 HOME 速度上限约 28.65°/s，近限位恢复为 4°/s。';
    updateRobotButtons();
  }
  $('robotSpeed').addEventListener('change', selectSpeedPreset);
  for (const id of Object.values(motionFields)) $(id).addEventListener('input', () => {
    $('robotSafetyConfirm').checked = false;
    $('robotParameterHint').textContent = '参数已调整；仅在下次初始化时生效。';
    updateRobotButtons();
  });
  for (const id of ['robotGripper', 'robotCameraDevice', 'robotCameraFps', 'robotStationaryHold', 'robotCompliant']) $(id).addEventListener('change', () => {
    $('robotSafetyConfirm').checked = false;
    updateRobotButtons();
  });
  async function loadSpeedPresets() {
    try {
      const response = await fetch('/api/robot/presets', {cache:'no-store'}), data = await response.json();
      if (!response.ok) throw Error(data.error || '读取速度配置失败');
      speedPresets = data.presets;
      if (!controllerState.running) selectSpeedPreset();
      updateRobotButtons();
    } catch (error) { speedPresets = null; robotMessage(error.message, true); updateRobotButtons(); }
  }
  function selectedScreenHome(){
    const id=$('homeProfile').value;
    return id?homeProfiles.find(item=>item.id===id):defaultHome;
  }
  function updateRobotButtons() {
    const active = controllerState.running, ready = active && controllerState.ready && !controllerState.stopping;
    const gravityMode = active && controllerState.process_mode === 'gravity';
    const savingPose = controllerState.home_save?.state === 'returning';
    const unavailable = !controllerConnected || robotActionPending || homeSavePending || savingPose;
    const session = !active ? 'idle' : gravityMode ? 'gravity' : 'tracking';
    if ($('robotControls').dataset.session !== session) $('robotControls').dataset.session = session;
    $('screenLab').hidden = active || robotActionPending;
    $('robotTarget').disabled = $('faceTrigger').disabled = $('jogSpeed').disabled = unavailable || active;
    const supported=$('robotCameraDevice').selectedOptions[0]?.dataset.model==='d435i';
    $('aimCenter').disabled=unavailable || active || !supported || !controllerState.screen_geometry;
    if(active)$('aimCenter').checked=!!controllerState.screen_center;
    else if(!supported)$('aimCenter').checked=false;
    $('jogSpeedValue').textContent = active && controllerState.jog_speed_cm_s == null
      ? '—' : $('jogSpeed').value+' cm/s';
    const geometryError=screenMode() && controllerState.screen_geometry_error;
    $('robotStart').disabled = !!geometryError || unavailable || !speedPresets || !homesLoaded || active || !$('robotCameraDevice').value || !$('robotSafetyConfirm').checked;
    $('robotStartReason').textContent = !controllerConnected ? '网页服务未连接' : savingPose ? '正在回零并保存姿态' : robotActionPending || homeSavePending ? '正在处理请求' : active ? '机械臂程序正在运行' : !speedPresets ? '速度配置尚未就绪' : !homesLoaded ? 'HOME 列表尚未就绪' : !$('robotCameraDevice').value ? '请选择已连接的相机' : !$('robotSafetyConfirm').checked ? '请先确认 HOME 路径和硬件急停' : '';
    if(geometryError && !active)$('robotStartReason').textContent = geometryError;
    if(!active && screenMode() && homesLoaded && !selectedScreenHome()?.revision){
      $('robotStart').disabled=true;
      $('robotStartReason').textContent='请选择已保存的 HOME，或先通过重力示教保存起点。';
    }
    $('robotSpeed').disabled = unavailable || !speedPresets || active;
    $('robotGripper').disabled = unavailable || active;
    $('robotCompliant').disabled = unavailable || active;
    $('robotStationaryHold').disabled = unavailable || active || $('robotCompliant').checked;
    $('homeProfile').disabled = unavailable || active;
    $('homeSave').disabled = unavailable || active;
    $('homeName').disabled = unavailable || (active && !gravityMode);
    homeJointInputs.forEach(input=>input.disabled=unavailable || active);
    $('homeCapture').disabled = unavailable || !active || !telemetryOnline || !latestActualJoints || performance.now()-latestActualAt>300;
    $('robotSafetyConfirm').disabled = unavailable || active;
    for (const id of Object.values(motionFields)) $(id).disabled = unavailable || !speedPresets || active;
    $('gravitySave').disabled = unavailable || !gravityMode || !ready || servoFault || controllerState.gravity_fault || !gravityHomeReady || !latestActualJoints || performance.now()-latestActualAt>300;
    $('gravityConfirm').disabled = unavailable || active;
    $('gravityStart').disabled = unavailable || active || !$('gravityConfirm').checked;
    $('gravityStatus').textContent = gravityMode ? ((servoFault || controllerState.gravity_fault) ? '反馈异常：请支撑机械臂并检查硬件急停' : controllerState.stopping ? '正在回零' : !ready ? '正在启动' : ({STARTUP:'正在过渡', FOLLOW:'正在手推', LOCKED:gravityHomeReady?'已锁定，可保存姿态':'等待关节稳定'}[gravityState] || '等待反馈')) : '示教未启动';
    if(gravityMode && !gravityHomeReady) $('homeCapture').disabled = true;
    $('robotFollow').disabled = unavailable || gravityMode || !ready || !telemetryOnline || currentFollowing || servoFault ||
      (controllerState.screen_follow && (!latestActualJoints || performance.now()-latestActualAt>300));
    $('robotPause').disabled = unavailable || gravityMode || !ready;
    $('robotStop').textContent = gravityMode ? '结束示教并回零' : '退出并回零';
    $('robotStop').disabled = !controllerConnected || robotActionPending || savingPose || !active || controllerState.stopping;
    $('modeCamera').disabled = active || robotActionPending;
    $('robotCameraDevice').disabled = unavailable || active || controllerState.preview_running;
    $('robotCameraFps').disabled = unavailable || active;
    $('robotCameraRefresh').disabled = unavailable || active || controllerState.preview_running;
    $('robotCameraToggle').disabled = unavailable || active;
    $('robotCameraToggle').textContent = controllerState.preview_running ? '关闭摄像头' : '打开摄像头';
  }
  async function robotAction(action, body = {}) {
    if (mode !== 'monitor' || robotActionPending) return;
    if (action === 'follow' || action === 'shutdown') {
      body = {...body, started_at:controllerState.started_at, stamp:Date.now()};
    }
    if(action==='start')$('robotSafetyConfirm').checked=false;
    stopJog(); robotActionPending = true; updateRobotButtons();
    try {
      const response = await fetch('/api/robot/' + action, {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)});
      const result = await response.json();
      if (!response.ok) throw new Error(result.error || '请求失败');
      robotMessage(result.message);
      await updateController();
    } catch (error) { robotMessage(error.message, true); }
    finally { robotActionPending = false; updateRobotButtons(); }
  }
  $('robotStart').addEventListener('click', () => {
    if (screenMode()) {
      if (!$('faceTrigger').reportValidity()) return;
      const camera=$('robotCameraDevice').selectedOptions[0]?.dataset.model || 'gemini336';
      return robotAction('start', {screen_follow:true, face_trigger_deg:Number($('faceTrigger').value),
        jog_speed_cm_s:Number($('jogSpeed').value),screen_center:$('aimCenter').checked,
        camera, serial:$('robotCameraDevice').value, gripper:false, home_profile:$('homeProfile').value,
        home_revision:selectedScreenHome()?.revision,
        fps:camera==='gemini305'?Number($('robotCameraFps').value):undefined,
        confirm_home:$('robotSafetyConfirm').checked});
    }
    for (const id of Object.values(motionFields)) if (!$(id).reportValidity()) return;
    const motion = Object.fromEntries(Object.entries(motionFields).map(([key, id]) => [key, Number($(id).value)]));
    const model = $('robotCameraDevice').selectedOptions[0]?.dataset.model || 'gemini336';
    const fps = model === 'gemini305' ? Number($('robotCameraFps').value) : undefined;
    robotAction('start', {speed:$('robotSpeed').value, gripper:$('robotGripper').value === 'gesture', serial:$('robotCameraDevice').value || null, camera:model, fps, motion, home_profile:$('homeProfile').value, compliant_follow:$('robotCompliant').checked, stationary_joint_hold:!$('robotCompliant').checked && $('robotStationaryHold').checked, confirm_home:$('robotSafetyConfirm').checked});
  });
  $('robotSafetyConfirm').addEventListener('change', updateRobotButtons);
  $('gravityConfirm').addEventListener('change', updateRobotButtons);
  $('gravityStart').addEventListener('click', () => robotAction('gravity/start', {confirm_workspace:$('gravityConfirm').checked,screen_follow:screenMode()}));
  $('gravitySave').addEventListener('click', async () => {
    const name = $('homeName').value.trim();
    if (!name) { setHomeMessage('请输入 HOME 名称。', true); return; }
    const replace = homeProfiles.some(item => item.name === name);
    if (replace && !window.confirm('同名 HOME 已存在，回零后替换？')) return;
    homeSavePending = true; updateRobotButtons();
    setHomeMessage('正在校验起点和最新实测姿态，请保持扶持。通过后将自动回零。');
    try {
      const response = await fetch('/api/home/gravity-save', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({name, replace, started_at:controllerState.started_at})});
      const result = await response.json();
      if (!response.ok) throw Error(result.error || '无法记录姿态');
      setHomeMessage(result.message); await updateController();
    } catch (error) { setHomeMessage(error.message, true); }
    finally { homeSavePending = false; updateRobotButtons(); }
  });
  $('robotFollow').addEventListener('click', () => robotAction('follow', {enabled:true}));
  $('robotPause').addEventListener('click', () => robotAction('follow', {enabled:false}));
  $('robotStop').addEventListener('click', () => robotAction('shutdown'));
  document.addEventListener('keydown', event => {
    if (event.defaultPrevented || event.isComposing || mode !== 'monitor' || event.repeat || event.ctrlKey || event.metaKey || event.altKey) return;
    const tag = event.target?.tagName;
    if ((tag === 'INPUT' || tag === 'TEXTAREA' || event.target?.isContentEditable) && event.key !== 'Escape') return;
    if ((event.key === 'q' || event.key === 'Q' || event.key === 'Escape') && controllerState.running && !controllerState.stopping) {
      event.preventDefault(); if (!$('robotStop').disabled) $('robotStop').click();
    } else if ((event.key === 'r' || event.key === 'R') && tag !== 'SELECT') {
      event.preventDefault(); if (!$('robotFollow').disabled) $('robotFollow').click();
    } else if ((event.code === 'Space' || event.key === ' ') && tag !== 'SELECT') {
      event.preventDefault();
      if (!$('robotPause').disabled) $('robotPause').click();
    }
  });
  async function refreshRobotCameras() {
    try {
      const response = await fetch('/api/cameras', {cache:'no-store'}), data = await response.json();
      if (!response.ok) throw Error(data.error || '无法查找相机');
      const select = $('robotCameraDevice'), selected = select.value;
      select.replaceChildren();
      if (!data.cameras.length) select.add(new Option('未找到支持的相机', ''));
      data.cameras.forEach(camera => { const option = new Option(`${CAMERA_NAMES[camera.model] || camera.name} · ${camera.serial}`, camera.serial); option.dataset.model = camera.model; select.add(option); });
      if ([...select.options].some(option => option.value === selected)) select.value = selected;
      else if(screenMode() && data.cameras.some(c=>c.model==='d435i'))select.value=data.cameras.find(c=>c.model==='d435i').serial;
      $('robotCameraMessage').textContent = data.cameras.length ? '预览不连接机械臂，可在初始化前检查画面。' : '请连接受支持的相机后刷新。';
      updateSelectedCamera(); updateRobotButtons();
    } catch (error) { $('robotCameraMessage').textContent = '相机列表不可用：' + error.message; }
  }
  async function cameraPreviewAction(action) {
    if (robotActionPending) return;
    stopJog(); robotActionPending = true; updateRobotButtons();
    try {
      const response = await fetch('/api/camera/' + action, {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({serial:$('robotCameraDevice').value})});
      const result = await response.json();
      if (!response.ok) throw Error(result.error || '相机操作失败');
      $('robotCameraMessage').textContent = result.message;
      await updateController();
      return true;
    } catch (error) { $('robotCameraMessage').textContent = error.message; return false; }
    finally { robotActionPending = false; updateRobotButtons(); }
  }
  let holdDefaultModel = null;
  function updateSelectedCamera() {
    const model = $('robotCameraDevice').selectedOptions[0]?.dataset.model;
    if (!model) return;
    const name = CAMERA_NAMES[model];
    if (!name) return;
    if (model !== holdDefaultModel) {
      holdDefaultModel = model;
      $('robotStationaryHold').checked = controllerState.running && typeof controllerState.stationary_joint_hold === 'boolean'
        ? controllerState.stationary_joint_hold : (model === 'gemini305' || model === 'gemini336');
    }
    if (mode === 'monitor') $('previewTitle').textContent = name;
    $('realCameraImage').alt = name + ' 实时画面';
    $('robotCameraFpsLabel').hidden = model !== 'gemini305';
    $('cameraName').textContent = name;
    $('cameraMount').textContent = 'CAD 名义位姿 · 跟随前请核对安装';
    showWristCamera(model);
  }
  $('robotCameraDevice').addEventListener('change', updateSelectedCamera);
  $('robotCameraRefresh').addEventListener('click', refreshRobotCameras);
  $('robotCameraToggle').addEventListener('click', () => cameraPreviewAction(controllerState.preview_running ? 'stop' : 'start'));
  refreshRobotCameras();

  let controllerRequest = 0, controllerApplied = 0;
  async function updateController() {
    const request = ++controllerRequest;
    try {
      const response = await fetch('/api/controller', {cache:'no-store', signal:AbortSignal.timeout(2500)});
      if (!response.ok) throw Error('service');
      const state = await response.json(), old = controllerState;
      if (request < controllerApplied) return;
      controllerApplied = request;
      controllerConnected = true;
      controllerState = state;
      if(!state.running && JSON.stringify([state.screen_geometry,state.zero_model_joints,state.screen_payload])!==
          JSON.stringify([old.screen_geometry,old.zero_model_joints,old.screen_payload])){
        $('robotSafetyConfirm').checked=$('gravityConfirm').checked=$('aimCenter').checked=false;
      }
      showThermalAlert(state.thermal_event);
      showZeroStatus(state);
      if(state.screen_payload){
        if(screenModel){
          screenModel.rotation.z=(state.screen_payload.mount_roll_deg-90)*Math.PI/180;
          screenModel.setGeometry(state.screen_geometry);
        }
        const {mass_g,com_from_flange_mm}=state.screen_payload;
        $('screenTeachInfo').textContent='仅 J1–J6 · 总负载 '+mass_g+' g，估计重心相对法兰（上、左、前）'+com_from_flange_mm.join(' / ')+' mm。轻推到起点，静止锁定后保存，回零完成会自动选中该 HOME。';
      }
      if (state.started_at !== old.started_at || !state.running) hasLivePose = false;
      if (state.started_at !== old.started_at) {
        resetRealPreview();
        telemetryOnline = false;
        latestActualJoints = null;
      }
      if (state.running && (!old.running || state.started_at !== old.started_at)) {
        $('gravityConfirm').checked = false;
        $('robotSafetyConfirm').checked = false;
        $('robotTarget').value = state.screen_follow ? 'screen' : 'hand';
        if(state.process_mode==='gravity') $('homeEditor').open=true;
        if(state.screen_follow && state.face_trigger_deg!=null) $('faceTrigger').value = state.face_trigger_deg;
        if(state.screen_follow && Number.isFinite(state.jog_speed_cm_s)){
          $('jogSpeed').value = String(state.jog_speed_cm_s);
          RebotUI.paintRange($('jogSpeed'));
        }
        updateTarget();
        $('robotCompliant').checked = Boolean(state.compliant_follow);
        if (!state.screen_follow && state.speed_mode) $('robotSpeed').value = state.speed_mode;
        if (state.camera_fps) $('robotCameraFps').value = String(state.camera_fps);
        if (typeof state.stationary_joint_hold === 'boolean') $('robotStationaryHold').checked = state.stationary_joint_hold;
        if(state.process_mode !== 'gravity' && !state.screen_follow) {
          showMotion(state.motion_settings);
          if (!state.motion_settings) $('robotParameterHint').textContent = '当前运行的参数不可用；请查看程序日志。';
        }
      }
      if (state.home_save?.state === 'saved' && old.home_save?.state !== 'saved') {
        const loaded = await loadHomes(state.home_save.id);
        if (request < controllerApplied) return;
        if (loaded) {
          try { localStorage.setItem('rebot_home_profile', state.home_save.id); } catch (_) {}
          $('robotSafetyConfirm').checked = false;
          setHomeMessage('姿态已保存并选中；初始化前请确认路径和相机。');
        }
      } else if (state.home_save?.state === 'failed' && old.home_save?.state !== 'failed') {
        setHomeMessage(state.home_save.error || '保存失败', true);
      }
      if (state.preview_failed && !old.preview_failed) $('robotCameraMessage').textContent = '相机打开失败，请检查连接或其他程序占用后重试。';
      if (state.running && !old.running) robotMessage(state.process_mode === 'gravity' ? '正在启动重力示教，请扶持机械臂。' : '程序启动中：机械臂将移动到 HOME。');
      if (state.ready && !old.ready) robotMessage(state.process_mode === 'gravity' ? '重力示教已就绪，请轻推并保持扶持。' : '跟随控制器已初始化。');
      if (state.gravity_fault && !old.gravity_fault) robotMessage('示教反馈异常，请支撑机械臂并检查硬件急停。', true);
      if (state.stopping && !old.stopping) robotMessage('正在退出：机械臂将回零并失能。');
      if (!state.running && (old.running || state.error_summary)) robotMessage(state.exit_code === 0 ? '真机程序已退出。' : (state.error_summary || '真机程序已退出，请检查程序信息。'), state.exit_code !== 0);
      $('robotError').hidden = !state.error_log; $('robotErrorText').textContent = state.error_log || '';
      if (state.running && mode === 'camera') chooseMode('monitor');
      updateRobotButtons();
    } catch (_) {
      if (request < controllerApplied) return;
      controllerApplied = request;
      controllerConnected = false;
      controllerState = {running:false, ready:false, stopping:false};
      updateRobotButtons();
      robotMessage('网页服务未连接，无法操作真机。', true);
    }
  }
  if (location.hash === '#homeEditor') $('homeEditor').open = true;
  updateController(); loadSpeedPresets(); loadHomes(); setInterval(updateController, 500);

  let previewURL = null, previewPending = false, previewEpoch = 0;
  function resetRealPreview() {
    previewEpoch++;
    resetFps();
    if (previewURL) URL.revokeObjectURL(previewURL);
    previewURL = null;
    $('realCameraImage').removeAttribute('src');
    $('realCameraImage').hidden = true;
    $('liveCameraFrame').classList.remove('active');
  }
  async function updateRealPreview() {
    if (mode !== 'monitor' || document.hidden || controllerState.process_mode==='gravity' || !(controllerState.running || controllerState.preview_running)) {
      if (mode === 'monitor') {
        resetRealPreview();
        const teaching=controllerState.process_mode==='gravity';
        $('previewTitle').textContent=teaching ? '重力示教' : $('robotCameraDevice').value ? CAMERA_NAMES[selectedCamera] : '相机预览';
        $('cameraPlaceholder').textContent = teaching ? '示教期间不采集相机画面' : '请打开摄像头';
        $('previewStatus').textContent = '未开启';
      }
      return;
    }
    if (previewPending) return;
    previewPending = true;
    const requestEpoch = previewEpoch;
    try {
      const response = await fetch('/api/camera.jpg', {cache:'no-store', signal:AbortSignal.timeout(1200)});
      if (!response.ok || response.status === 204) throw Error('no frame');
      const frameKey = response.headers.get('X-Frame-Id');
      const rawCaptureFps = response.headers.get('X-Capture-Fps');
      const captureFps = rawCaptureFps === null ? null : Number(rawCaptureFps);
      const blob = await response.blob();
      if (requestEpoch !== previewEpoch || mode !== 'monitor' || !(controllerState.running || controllerState.preview_running)) return;
      const nextURL = URL.createObjectURL(blob), oldURL = previewURL;
      previewURL = nextURL;
      $('realCameraImage').onload = () => { if (requestEpoch === previewEpoch && mode === 'monitor') countPreviewFrame(frameKey, captureFps); };
      $('realCameraImage').src = nextURL;
      $('realCameraImage').hidden = false;
      $('liveCameraFrame').classList.add('active');
      $('previewStatus').textContent = '实时画面';
      if (oldURL) URL.revokeObjectURL(oldURL);
    } catch (_) {
      if (requestEpoch !== previewEpoch || mode !== 'monitor') return;
      resetRealPreview();
      $('cameraPlaceholder').textContent = '等待相机画面';
      $('previewStatus').textContent = '等待画面';
    } finally { previewPending = false; }
  }
  setInterval(updateRealPreview, 100);

  function showUnavailablePose() {
    monitorTarget = null;
    if (!screenMode()) return;
    for (let i=0; i<6; i++) {
      $('joint'+i).textContent='—';
      $('bar'+i).style.width='0%';
    }
    if (hasLivePose && monitorJoints) {
      $('source').textContent='反馈中断 · 已冻结上次姿态';
      return;
    }
    const zero=controllerState.zero_model_joints;
    if (Array.isArray(zero) && zero.length===6 && zero.every(Number.isFinite)) {
      monitorTarget=zero.slice();
      monitorJoints=zero.slice();
      $('source').textContent='电机零位示意 · 无实时姿态';
    } else if (controllerConnected && !controllerState.running &&
               Number.isFinite(controllerState.screen_payload?.mount_roll_deg)) {
      monitorJoints=assemblyExample(controllerState.screen_payload.mount_roll_deg);
      $('source').textContent='装配示意 · 缺少本机零点配置';
    } else {
      monitorJoints=null;
      $('source').textContent='等待有效姿态';
    }
  }

  function showHomePreview() {
    if (!controllerConnected || controllerState.running) return false;
    const profile = $('homeProfile').value ? homeProfiles.find(item => item.id === $('homeProfile').value) : defaultHome;
    if (!profile || !Array.isArray(profile.model_joints) || profile.model_joints.length !== 6 ||
        !profile.model_joints.every(Number.isFinite) || !Array.isArray(profile.degrees) || profile.degrees.length !== 6 || !profile.degrees.every(Number.isFinite)) return false;
    monitorTarget = profile.model_joints.slice();
    if (!monitorJoints) monitorJoints = monitorTarget.slice();
    profile.degrees.forEach((degrees, i) => {
      $('joint'+i).textContent = degrees.toFixed(1)+'°';
      $('bar'+i).style.width = Math.min(100, Math.abs(degrees)/180*100)+'%';
    });
    $('source').textContent = 'HOME 姿态预览（非实际位置）';
    $('follow').textContent = 'HOME 模型预览';
    return true;
  }

  let stateRequestPending = false;
  const motionLabels = {rolling:'J6 旋转中',roll_limit:'J6 旋转受限',roll_done:'J6 旋转完成',jog_forward:'W · 手动前进',jog_back:'S · 手动后退',jog_up:'↑ · 手动上升',jog_down:'↓ · 手动下降',jog_limit:'运动受限',turn_limit:'转向受限',braking:'减速中',confirming:'确认偏移',compliant:'柔顺跟随', full:'完整跟随', planar:'平面跟随', prediction:'短时预测', waiting:'等待重识别', hold:'保持位置', following:'正在跟随'};
  function palmStatus(state) {
    if (state.hand_mode==='face') return [state.depth_status,state.depth_source].filter(Boolean).join(' / ') || '等待人脸';
    if (!state.hand_mode) return state.visible ? '已检测' : '未检测';
    const source = {rgb:'RGB 已识别', lk:'光流估计', none:'未识别'}[state.hand_source];
    const sample = state.depth_source === 'palm_interior' ? '掌内多点' : '';
    return [source, sample, state.depth_status].filter(Boolean).join(' · ');
  }
  function followStatus(state) {
    if (!state.online) return '等待数据';
    if (state.phase === 'return') return '正在回零';
    if (state.phase === 'gravity') return state.servo_failed ? '示教反馈异常' : '重力示教';
    if (state.phase === 'home') return '正在前往 HOME';
    if (state.following) return motionLabels[state.motion_mode] || '正在跟随';
    if (state.error?.startsWith('边界返回 HOME 已暂停')) return '边界回 HOME 已暂停';
    if (state.error?.startsWith('已返回 HOME')) return '已到 HOME，等待重新跟随';
    return '等待跟随';
  }
  function acceptTelemetry(state, requestedAt) {
    telemetryOnline = !!state.online;
    jogStateAt = requestedAt - Number(state.age_s)*1000;
    jogState = state;
    gravityState = state.gravity_state || '';
    gravityHomeReady = !!state.home_ready;
    latestActualAt = actualFeedbackAt(state, requestedAt);
    latestActualJoints = latestActualAt === null ? null : state.joints.slice();
    currentFollowing = !!state.following;
    servoFault = !!state.servo_failed;
    updateRobotButtons();
  }

  function renderTelemetry(state) {
    const {online, source, error=''} = state;
    const grip = state.gripper_open_fraction;
    monitorGripTarget = online && Number.isFinite(grip) ? Math.max(0, Math.min(1, grip)) * .0715 : null;
    $('gripperStatus').textContent = monitorGripTarget === null ? '暂无数据' : '目标 ' + Math.round(grip * 100) + '%';
    $('dot').classList.toggle('online', online && !servoFault);
    $('connection').textContent = servoFault ? '控制异常' : online ? '数据更新中' : '未连接';
    let label = '暂无实时数据';
    if (online) {
      if (source === 'actual') {
        label = state.estimated_model_joints
          ? '模型估算 · 数值为实际反馈（目标 ' + (state.feedback_rate_hz || '—') + ' Hz）' : '实际反馈';
      } else label = source === 'command' ? '关节指令（非实测）' : '等待有效关节数据';
      if (!state.model_joints && state.joints) label += ' · 缺少零位修正，模型未更新';
    }
    $('source').textContent = label;
    $('follow').textContent = followStatus(state);
    const safetyNotice = (!state.following && /暂停|丢失|反馈|错误|无效|异常|超时/.test(error)) ||
      /深度估算|低速恢复|深度跳变/.test(error);
    $('robotSafetyStatus').textContent = online && safetyNotice ? error : '';
    $('palm').textContent = online ? palmStatus(state) : '—';
    $('hold').textContent = online ? state.hold ? '已保持' : '未保持' : '—';
  }

  function renderJoints(state) {
    if (!state.online || !Array.isArray(state.joints)) {
      if (!showHomePreview()) showUnavailablePose();
      return;
    }
    state.joints.forEach((angle, i) => {
      const degrees = angle * 180 / Math.PI;
      $('joint'+i).textContent = degrees.toFixed(1)+'°';
      $('bar'+i).style.width = Math.min(100, Math.abs(degrees)/180*100)+'%';
    });
    const next = state.estimated_model_joints || state.model_joints;
    if (Array.isArray(next) && next.length === 6 && next.every(Number.isFinite)) {
      monitorTarget = next.slice();
      if (!monitorJoints || !hasLivePose) monitorJoints = monitorTarget.slice();
      hasLivePose = true;
    } else {
      monitorTarget = monitorJoints = null;
      hasLivePose = false;
    }
  }

  async function update() {
    if (mode !== 'monitor' || stateRequestPending) return;
    stateRequestPending = true;
    const requestedAt = performance.now(), session = controllerState.started_at;
    try {
      const res = await fetch('/api/state', {cache:'no-store', signal:AbortSignal.timeout(1200)});
      if (!res.ok) throw Error('network');
      const state = await res.json();
      if (mode !== 'monitor' || session !== controllerState.started_at) return;
      acceptTelemetry(state, requestedAt);
      renderTelemetry(state);
      renderJoints(state);
    } catch (_) {
      if (mode !== 'monitor' || session !== controllerState.started_at) return;
      const offline = {online:false};
      acceptTelemetry(offline, requestedAt);
      renderTelemetry(offline);
      showUnavailablePose();
      $('connection').textContent = '服务未连接';
    } finally {
      stateRequestPending = false;
    }
  }
  const stopJog=bindScreenJog(()=>({
    show:mode==='monitor' && (controllerState.running?controllerState.screen_follow:screenMode()),
    controller:controllerState,online:controllerConnected,busy:robotActionPending,
    fresh:telemetryOnline && performance.now()-jogStateAt<250,frameAt:jogFrameAt,
    following:currentFollowing,fault:servoFault || !latestActualJoints || performance.now()-latestActualAt>300,
    mode:jogState?.motion_mode,detail:jogState?.depth_source,telemetry:jogState
  }), {follow:$('robotFollow'), pause:$('robotPause')});
  update();setInterval(update,33);
})();
