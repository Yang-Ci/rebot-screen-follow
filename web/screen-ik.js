// Visual simulation only. All transforms below use the URDF's Z-up base frame.
function createScreenArm(host, initialAzimuth=-.51) {
  const T = THREE, V = T.Vector3, rad = Math.PI / 180;
  const scene = new T.Scene(), camera = new T.PerspectiveCamera(36,1,.01,10);
  camera.up.set(0,0,1);
  const renderer = new T.WebGLRenderer({alpha:true,antialias:true});
  renderer.outputEncoding = T.sRGBEncoding;
  host.appendChild(renderer.domElement);
  const grid = new T.GridHelper(2,40,0x72867e,0x465551);
  grid.rotation.x = Math.PI/2;
  scene.add(grid, new T.HemisphereLight(0xf1fff8,0x8d9998,1.35));
  const light = new T.DirectionalLight(0xfffbee,1.1);
  light.position.set(.8,-.4,1);
  scene.add(light);
  let az,el,distance,drag,arm,joints,homeRotation;
  // Leave the static 3D frame in place while the webcam continues detecting.
  let dirty=true, display;
  renderer.domElement.addEventListener('webglcontextrestored',()=>{dirty=true;});
  function draw(){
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
  function reset() {
    az=initialAzimuth; el=.31; distance=1.02; view();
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
  host.onpointerdown=e=>{host.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY];};
  host.onpointermove=e=>{
    if (!drag) return;
    az-=(e.clientX-drag[0])*.009;
    el=T.MathUtils.clamp(el+(e.clientY-drag[1])*.009,.04,1.5);
    drag=[e.clientX,e.clientY];view();
  };
  host.onlostpointercapture=()=>drag=null;
  host.onwheel=e=>{e.preventDefault();distance=T.MathUtils.clamp(distance*Math.exp(e.deltaY*.001),.6,2);view();};
  function apply() {
    pose.forEach((q,i)=>joints[i].setJointValue(q));
    arm.updateMatrixWorld(true);
    dirty=true;
  }
  const loader=new URDFLoader();
  loader.packages={rebotarm_bringup:'/assets'};
  loader.loadMeshCb=(url,m,done)=>{
    const name=url.split('/').pop();
    if (/^(?:cnc7|motor_7|pla7_green|soft_gripper_.*|cnc_left|cnc_right)\.STL$/i.test(name)){
      done(null);
      return;
    }
    const stl=new T.STLLoader(m);
    const attach=g=>{done(new T.Mesh(g,new T.MeshPhongMaterial()));dirty=true;};
    stl.load('/screen-meshes/'+name,attach,undefined,()=>stl.load(url,attach,undefined,e=>done(null,e)));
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
  return {reset,normal,move,pose,draw,showPose,ready:()=>!!homeRotation};
}
