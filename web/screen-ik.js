// Visual simulation only. All transforms below use the URDF's Z-up base frame.
function createScreenArm(host, initialAzimuth=-.51, viewSettings={}) {
  const brightness=viewSettings.light??.69;
  const T = THREE, V = T.Vector3, rad = Math.PI / 180;
  const scene = new T.Scene(), camera = new T.PerspectiveCamera(36,1,.01,10);
  camera.up.set(0,0,1);
  const renderer = new T.WebGLRenderer({alpha:true,antialias:true});
  renderer.outputEncoding = T.sRGBEncoding;
  host.appendChild(renderer.domElement);
  let az,el,distance,transition,arm,joints,homeRotation;
  const reducedMotion=window.matchMedia('(prefers-reduced-motion: reduce)');
  let dirty=true, display;
  addStageFloor(scene,()=>{dirty=true;});
  scene.add(new T.HemisphereLight(0xe2ebff,0x646a7a,.96*brightness));
  const light = new T.DirectionalLight(0xfffbf6,.88*brightness);
  light.position.set(.8,-.4,1);
  const rim = new T.DirectionalLight(0xbfdfff,.54*brightness);
  rim.position.set(-.8,.7,.5);
  scene.add(light,rim);
  renderer.domElement.addEventListener('webglcontextrestored',()=>{dirty=true;});
  function draw(){
    if (transition) advanceView();
    if (!dirty) return;
    renderer.render(scene,camera);
    dirty=false;
  }
  const home = [-.431305,.357576,.377139,.057931,-.036682,-.001537];
  const pose = home.slice();
  function view() {
    const r = distance*Math.cos(el);
    camera.position.set(.08+r*Math.cos(az),r*Math.sin(az),.23+distance*Math.sin(el));
    camera.lookAt(.08,0,.23);
    dirty=true;
  }
  // Only interpolate the scene camera. Robot telemetry always uses the latest sample.
  function advanceView() {
    const t=transition;
    const fraction=reducedMotion.matches?1:Math.min(1,(performance.now()-t.start)/t.duration);
    const ease=1-(1-fraction)**3;
    az=t.az+t.turn*ease;
    el=T.MathUtils.lerp(t.el,t.elevation,ease);
    distance=T.MathUtils.lerp(t.distance,t.radius,ease);
    if (fraction===1) transition=null;
    view();
  }
  function moveView(yaw,elevation,radius,duration) {
    if (az===undefined || reducedMotion.matches) {
      transition=null;
      az=yaw;el=elevation;distance=radius;view();
      return;
    }
    // Follow the shortest arc, even after several complete turns.
    const turn=Math.atan2(Math.sin(yaw-az),Math.cos(yaw-az));
    transition={az,el,distance,turn,elevation,radius,start:performance.now(),duration};
  }
  function resetView() {
    moveView(initialAzimuth,.275,viewSettings.distance??.98,220);
  }
  function zoom(factor) {
    // Trackpads may deliver multiple wheel events between rendered frames.
    if (transition) advanceView();
    const radius=transition?.radius??distance;
    moveView(az,el,T.MathUtils.clamp(radius*factor,.55,2),140);
  }
  // View controls never write a pose or send a robot command.
  document.getElementById('zoomIn')?.addEventListener('click',()=>zoom(.88));
  document.getElementById('zoomOut')?.addEventListener('click',()=>zoom(1/.88));
  document.getElementById('resetView')?.addEventListener('click',resetView);
  function reset() {
    resetView();
    pose.splice(0,6,...home);
    if (arm) apply();
  }
  reset();
  new ResizeObserver(() => {
    const w=host.clientWidth,h=host.clientHeight;
    if (!w || !h) return;
    camera.aspect=w/h;
    camera.updateProjectionMatrix();
    // Limit the number of shaded pixels on high-DPI displays. MSAA still
    // smooths the edges, while CSS keeps the canvas at its original size.
    const ratio=Math.min(devicePixelRatio,Math.max(.8,Math.sqrt(400000/(w*h))));
    renderer.setSize(Math.round(w*ratio),Math.round(h*ratio),false);
    dirty=true;
  }).observe(host);
  const pointers=new Map();
  function span() {
    const [a,b]=pointers.values();
    return Math.hypot(a.clientX-b.clientX,a.clientY-b.clientY);
  }
  host.onpointerdown=e=>{
    if (e.button!==0 || pointers.size>=2) return;
    host.setPointerCapture(e.pointerId);
    pointers.set(e.pointerId,e);
    transition=null;
  };
  host.onpointermove=e=>{
    const prev=pointers.get(e.pointerId);
    if (!prev) return;
    transition=null;
    if (pointers.size===2) {
      const before=span();
      pointers.set(e.pointerId,e);
      const after=span();
      if (before<4 || after<4) return;
      distance=T.MathUtils.clamp(distance*before/after,.55,2);
    } else {
      pointers.set(e.pointerId,e);
      az-=(e.clientX-prev.clientX)*.009;
      el=T.MathUtils.clamp(el+(e.clientY-prev.clientY)*.009,.04,1.5);
    }
    view();
  };
  host.onpointerup=host.onpointercancel=host.onlostpointercapture=e=>pointers.delete(e.pointerId);
  window.addEventListener('blur',()=>pointers.clear());
  host.onwheel=e=>{
    if (e.deltaY===0 || pointers.size) return;
    const radius=transition?.radius??distance;
    if (!e.ctrlKey && (radius<=.55 && e.deltaY<0 || radius>=2 && e.deltaY>0)) return;
    e.preventDefault();
    const unit=e.deltaMode===1?16:e.deltaMode===2?host.clientHeight:1;
    zoom(Math.exp(e.deltaY*unit*(e.ctrlKey ? .01 : .001)));
  };
  function apply() {
    pose.forEach((q,i)=>joints[i].setJointValue(q));
    arm.updateMatrixWorld(true);
    dirty=true;
  }
  const loader=new URDFLoader();
  loader.packages={rebotarm_bringup:'/assets'};
  loader.loadMeshCb=(url,manager,done)=>{
    if(isGripperMesh(url))return done(null);
    loadArmMesh(url,manager,(mesh,error)=>{done(mesh,error);dirty=true;});
  };
  loader.load('/assets/description/urdf/ReBot_Arm_RS_visual.urdf',robot=>{
    arm=robot;
    scene.add(arm);
    joints=pose.map((_,i)=>arm.joints['joint'+(i+1)]);
    arm.links.gripper_end.visible=false;
    const wrist=arm.links.link6;
    display=attachScreen(wrist,()=>{dirty=true;});
    apply();
    homeRotation=wrist.getWorldQuaternion(new T.Quaternion());
    document.getElementById('loading').hidden=true;
  },undefined,()=>document.getElementById('loading').textContent='无法加载机械臂模型');
  const wristRotation=()=>arm.links.link6.getWorldQuaternion(new T.Quaternion());
  function normal() {
    return homeRotation ? new V(0,0,1).applyQuaternion(wristRotation()).applyQuaternion(homeRotation.clone().invert()) : new V(0,0,1);
  }
  function move(axis,dt) {
    if (!homeRotation || axis.lengthSq()===0) return;
    const center=arm.links.link6.getWorldPosition(new V());
    // Each column contains the linear and angular velocity at the pivot.
    const columns=joints.map(j=>{
      const a=j.axis.clone().transformDirection(j.matrixWorld);
      const v=a.clone().cross(center.clone().sub(j.getWorldPosition(new V())));
      return [...v.toArray(),...a.toArray()];
    });
    const omega=axis.clone().applyQuaternion(homeRotation);
    // Solve (JᵀJ + λ²I)dq = Jᵀ[0,ω]. Positive damping makes pivots positive.
    const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
    const rhs=[0,0,0,...omega.toArray()];
    const A=columns.map((c,i)=>[...columns.map((d,j)=>dot(c,d)+(i===j?.0001:0)),dot(c,rhs)]);
    for (let k=0;k<6;k++) {
      const pivot=A[k][k];
      for(let j=k;j<=6;j++) A[k][j]/=pivot;
      for(let i=0;i<6;i++) if(i!==k) {
        const scale=A[i][k];
        for(let j=k;j<=6;j++) A[i][j]-=scale*A[k][j];
      }
    }
    const scale=Math.max(1,...A.map(row=>Math.abs(row[6])/(15*rad)));
    joints.forEach((j,i)=>pose[i]=T.MathUtils.clamp(pose[i]+dt*A[i][6]/scale,j.limit.lower+.17,j.limit.upper-.17));
    apply();
  }
  function showPose(angles,roll) {
    if(!homeRotation || angles.length!==6 || !angles.every(Number.isFinite))return;
    pose.splice(0,6,...angles.map(displayJointAngle));
    display.rotation.z=(roll-90)*rad;
    apply();
  }
  return {reset,normal,move,pose,draw,showPose,ready:()=>!!homeRotation,
    setGeometry:settings=>display?.setGeometry(settings)};
}
