// Wrap only the rendered angle, after interpolation. The URDF viewer
// otherwise clips the calibrated flange orientation at +/- pi.
function displayJointAngle(value, index) {
  return index===5 ? Math.atan2(Math.sin(value),Math.cos(value)) : value;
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

// Millimetres in the drawing: X right, Y up, Z out of the screen.
// The J6 frame has +X up and +Y left. Its flange face is at Z = 9 mm.
function attachScreen(wrist, redraw=()=>{}) {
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
  new T.STLLoader().load('/model/vesa75-d435i/B601_RS_VESA75_D435i_5mm.stl',geometry=>{
    add(display,geometry,finish(0x227877),0,0,0).name='VESA75 adapter';
    redraw();
  },undefined,()=>{(document.getElementById('note')||document.getElementById('modeNote')).textContent='转接板模型未加载，请检查本地 STL 文件。';});

  // Only the upper edge is constrained by the J5 motor height at HOME.
  // Width, thickness, bezel and lower edge are illustrative.
  const panel=new T.Group();panel.name='Display';display.add(panel);
  add(panel,rounded(336,206,6,16),finish(0x394443),0,0,5);
  add(panel,rounded(320,190,3,.5),flat(0x123b40),0,0,21);
  add(panel,new T.RingGeometry(37,38,64),flat(0x94e7d8),0,0,21.6);
  add(panel,new T.CircleGeometry(9,32),flat(0xc3e963),0,0,21.7);

  // The body envelope is 90 x 25 x 25.05. Lenses are for display only.
  const camera=new T.Group();camera.name='D435i';display.add(camera);
  camera.position.set(0,130,5);
  add(camera,rounded(90,25,12.4,24.55),finish(0xa5acad),0,0,0);
  add(camera,rounded(88,23,11.4,.5),finish(0x10161a),0,0,24.55);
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
  return display;
}
