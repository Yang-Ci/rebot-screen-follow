// Wrap only the rendered angle, after interpolation. The URDF viewer
// otherwise clips the calibrated flange orientation at +/- pi.
function displayJointAngle(value, index) {
  return index===5 ? Math.atan2(Math.sin(value),Math.cos(value)) : value;
}

// A clean checkout has no machine calibration. These angles are only a
// display example. Never use them as measurements or an initialization target.
function assemblyExample(roll) {
  return [0,.42,.42,0,0,roll*Math.PI/180];
}

// The console can switch back to the gripper. The screen viewer never needs
// this subtree. Both use the same list of meshes from the visual URDF.
function isGripperMesh(url) {
  return /^(?:cnc7|motor_7|pla7_green|soft_gripper_.*|cnc_left|cnc_right)\.STL$/i.test(url.split('/').pop());
}

function loadArmMesh(url, manager, done) {
  const stl=new THREE.STLLoader(manager);
  const attach=geometry=>done(new THREE.Mesh(geometry,new THREE.MeshPhongMaterial()));
  stl.load('/screen-meshes/'+url.split('/').pop(),attach,undefined,()=>{
    // The full-resolution original is also bundled in assets/robot.
    stl.load(url,attach,undefined,error=>done(null,error));
  });
}

function showHomeReference(limits) {
  const label=document.getElementById('homeReference');
  const input=document.getElementById('homeJ6');
  const valid=Array.isArray(limits) && limits.length===2 && limits.every(Number.isFinite);
  label.textContent='HOME 角度相对当前电机零点。'+(valid ?
    'J6 软限位 '+Number(limits[0].toFixed(2))+'° 至 '+Number(limits[1].toFixed(2))+'°。' :
    '无法读取 J6 软限位，请核对零点配置。');
  if(input && valid) {
    input.min=limits[0];
    input.max=limits[1];
  }
}

// A single transparent texture supplies both the fading floor and the contact
// shadow. Keep lighting and scale independent of the physical robot model.
function addStageFloor(parent,invalidate=()=>{}){
  const T=THREE, surface=document.createElement('canvas');
  surface.width=surface.height=1024;
  const c=surface.getContext('2d'),texture=new T.CanvasTexture(surface);
  texture.encoding=T.sRGBEncoding;
  texture.anisotropy=4;
  const floor=new T.Mesh(new T.PlaneGeometry(2,2),
    new T.MeshBasicMaterial({map:texture,transparent:true,depthWrite:false}));
  floor.position.z=-.002;parent.add(floor);
  function paint(){
    const dark=document.documentElement.dataset.theme==='dark';
    c.clearRect(0,0,1024,1024);
    c.save();c.translate(512,512);
    c.strokeStyle=dark?'rgba(166,189,229,.25)':'rgba(82,115,165,.24)';
    c.lineWidth=1.25;
    c.beginPath();
    for(let i=-16;i<=16;i++){
      const step=i*32;
      c.moveTo(step,-512);c.lineTo(step,512);
      c.moveTo(-512,step);c.lineTo(512,step);
    }
    c.stroke();
    const fade=c.createRadialGradient(0,0,45,0,0,490);
    fade.addColorStop(0,'#000');fade.addColorStop(.65,'#0007');fade.addColorStop(1,'#0000');
    c.globalCompositeOperation='destination-in';
    c.fillStyle=fade;c.fillRect(-512,-512,1024,1024);
    c.globalCompositeOperation='source-over';
    c.scale(1.15,.9);
    const shadow=c.createRadialGradient(-4,0,16,0,0,133);
    shadow.addColorStop(0,dark?'#000c':'#19294766');
    shadow.addColorStop(.43,dark?'#0008':'#23396036');
    shadow.addColorStop(1,'#10193300');
    c.fillStyle=shadow;c.fillRect(-140,-140,280,280);
    c.restore();texture.needsUpdate=true;invalidate();
  }
  paint();
  window.addEventListener('rebot-theme',paint);
}

// Original blue glass wallpaper. This is part of the 3D model only.
function displayGlass(geometry){
  const canvas=document.createElement('canvas');
  canvas.width=1024;canvas.height=608;
  const c=canvas.getContext('2d');
  function wave(path,axis,stops){
    const gradient=c.createLinearGradient(...axis);
    for(const [offset,color] of stops)gradient.addColorStop(offset,color);
    c.fillStyle=gradient;c.fill(new Path2D(path));
  }
  wave('M0 0H1024V608H0Z',[180,0,780,560],[[0,'#102b95'],[.42,'#386afa'],[.65,'#63bfff'],[1,'#b9ebff']]);
  wave('M0 0H875C610 146 617 412 247 410S40 530 0 530Z',[350,0,545,280],
       [[0,'#0c1550'],[.55,'#102ba4'],[.85,'#1d6bff'],[1,'#77d9ff']]);
  wave('M0 0H592C351 23 387 310 0 369Z',[170,0,270,277],
       [[0,'#3782ff'],[.42,'#134de4'],[.85,'#112185'],[1,'#030f4b']]);
  wave('M-10 307C339 544 605 6 1034 55V615H-10Z',[390,220,508,530],
       [[0,'#e9fcff'],[.08,'#9cdfff'],[.25,'#4a9aff'],[.61,'#1554f8'],[1,'#0a298d']]);
  wave('M0 369C320 559 701 260 771 0H1024V609H0Z',[490,360,550,620],
       [[0,'#70bdff'],[.12,'#3680ff'],[.52,'#2044db'],[1,'#14217e']]);
  wave('M350 609C738 530 638 108 1024 79V609Z',[707,240,1040,535],
       [[0,'#d2f6ff'],[.08,'#7ec9ff'],[.31,'#357fff'],[.52,'#2342c8'],[.87,'#070d53'],[1,'#010731']]);
  wave('M0 456C230 640 781 611 1024 218V609H0Z',[712,418,800,630],
       [[0,'#162ab9'],[.34,'#2b5ff3'],[.73,'#5999ff'],[1,'#8acbff']]);
  const {position,uv}=geometry.attributes;
  for(let i=0;i<position.count;i++)uv.setXY(i,position.getX(i)/320+.5,position.getY(i)/190+.5);
  const map=new THREE.CanvasTexture(canvas);
  map.encoding=THREE.sRGBEncoding;map.anisotropy=4;
  return new THREE.MeshBasicMaterial({map});
}

// Millimetres in the drawing: X right, Y up, Z out of the screen.
// The J6 frame has +X up and +Y left. Its flange face is at Z = 9 mm.
function attachScreen(wrist, redraw=()=>{}, manager) {
  const T=THREE, display=new T.Group();
  display.name='VESA75 + D435i';
  display.rotation.z=-Math.PI/2;
  display.scale.setScalar(.001);
  display.position.z=.009;
  wrist.add(display);
  const finish=color=>new T.MeshPhongMaterial({color,shininess:24});
  const flat=color=>new T.MeshBasicMaterial({color});
  function add(parent,geometry,material,x,y,z) {
    const mesh=new T.Mesh(geometry,material);
    mesh.position.set(x,y,z);parent.add(mesh);return mesh;
  }
  function rounded(w,h,r,depth){
    const s=new T.Shape(),x=w/2,y=h/2;
    s.moveTo(-x+r,-y);s.lineTo(x-r,-y);s.quadraticCurveTo(x,-y,x,-y+r);
    s.lineTo(x,y-r);s.quadraticCurveTo(x,y,x-r,y);
    s.lineTo(-x+r,y);s.quadraticCurveTo(-x,y,-x,y-r);
    s.lineTo(-x,-y+r);s.quadraticCurveTo(-x,-y,-x+r,-y);
    return new T.ExtrudeGeometry(s,{depth,bevelEnabled:false,curveSegments:8});
  }
  new T.STLLoader(manager).load('/model/vesa75-d435i/B601_RS_VESA75_D435i_5mm.stl',geometry=>{
    add(display,geometry,finish(0x233650),0,0,0).name='VESA75 adapter';
    redraw();
  },undefined,()=>{
    // The console reports the failing file through its own loading manager.
    const note=document.getElementById('note') || document.getElementById('hint');
    if(!manager && note)note.textContent='转接板模型未加载，请检查 B601_RS_VESA75_D435i_5mm.stl。';
  });

  // Only the upper edge is constrained by the J5 motor height at HOME.
  // Width, thickness, bezel and lower edge are illustrative.
  const panel=new T.Group();panel.name='Display';display.add(panel);
  add(panel,rounded(336,206,7,16),finish(0x3c4655),0,0,5);
  add(panel,rounded(333,203,6,1),flat(0x020306),0,0,21);
  const glass=rounded(320,190,3,.5);
  add(panel,glass,displayGlass(glass),0,0,22);

  // The body envelope is 90 x 25 x 25.05. Lenses are for display only.
  const camera=new T.Group();camera.name='D435i';display.add(camera);
  camera.position.set(0,130,5);
  add(camera,rounded(90,25,12.4,24.55),finish(0x8a929c),0,0,0);
  add(camera,rounded(88,23,11.4,.5),finish(0x07090c),0,0,24.55);
  for(const x of [-32.5,-17.5,0,32.5]){
    add(camera,new T.CircleGeometry(4.3,24),finish(0x44525b),x,0,25.1);
    add(camera,new T.CircleGeometry(3.2,24),flat(0x0d1622),x,0,25.2);
    add(camera,new T.CircleGeometry(1,12),flat(0x8ca7b4),x-.9,1,25.3);
  }
  for(const x of [-22.5,22.5]){
    const screw=new T.CylinderGeometry(3,3,3,24);
    screw.rotateX(Math.PI/2);
    add(camera,screw,finish(0x50555a),x,0,-6.5);
  }
  // Keep the CAD origin fixed while the measured enclosure and optical
  // mounting change. This only affects rendering, never FK or calibration.
  let signature='';
  display.setGeometry=data=>{
    if(!data)return;
    const key=JSON.stringify(data);
    if(key===signature)return;
    signature=key;
    const [width,height,depth]=data.panel_size_mm;
    const [x,y,z]=data.panel_center_mm;
    panel.scale.set(width/336,height/206,depth/17.5);
    panel.position.set(x,y,z-13.75*panel.scale.z);
    const [rx,ry,rz]=data.camera_rpy_deg.map(v=>v*Math.PI/180);
    camera.rotation.set(-rx,-ry,rz,'ZYX');
    camera.position.fromArray(data.camera_body_center_mm);
    camera.position.sub(new T.Vector3(0,0,12.525).applyQuaternion(camera.quaternion));
    redraw();
  };
  return display;
}
