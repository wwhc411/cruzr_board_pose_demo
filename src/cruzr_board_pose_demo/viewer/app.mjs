const byId = id => document.getElementById(id);
const { result, assets, images, marker, feedback } = JSON.parse(byId('board-data').textContent);
const pose = result.pose;
const canPlace = pose?.frame_id === 'base_link';
const hasRobot = assets.objects.some(item => item.group === 'robot');
const requestId = result.request_id || '未知';
const status = byId('status');
status.textContent = `${pose ? '定位成功' : '定位未完成'} · ${requestId}`;
status.classList.toggle('error', !pose);
byId('axes-label').textContent = canPlace ? '标定板 TF' : '标定板 TF 暂无';
byId('focus').disabled = !canPlace;
byId('robot-state').hidden = !hasRobot;
if (hasRobot) byId('scene-title').textContent = '机器人与桌面';
byId('robot-state').textContent = feedback.stamp_ns
  ? `机器人姿态：同期关节反馈 · ${feedback.count} 个模型关节 · 与采图相差 ${feedback.skew_ms.toFixed(1)} ms`
  : '机器人姿态：项目参考姿态';

function addDetail(label, value) {
  const key = document.createElement('dt');
  const data = document.createElement('dd');
  key.textContent = label;
  data.textContent = value;
  byId('details').append(key, data);
}
const fmt = (values, places) => values.map(value => value.toFixed(places)).join(', ');
addDetail('坐标系', pose?.frame_id || '—');
if (pose) {
  addDetail('XYZ (m)', fmt(pose.position_m, 4));
  addDetail('四元数 (xyzw)', fmt(pose.quaternion_xyzw, 5));
  addDetail('重投影 RMS', `${pose.reprojection_rms_px.toFixed(3)} px`);
  addDetail('左右图时差', `${pose.pair_skew_ms.toFixed(3)} ms`);
}
if (assets.table_top_world_m != null) {
  addDetail('仿真桌面高度', `${assets.table_top_world_m.toFixed(3)} m`);
}
if (result.reason) {
  byId('error').hidden = false;
  byId('error').textContent = result.reason;
}

function chooseImages(preferOverlay) {
  byId('overlay').setAttribute('aria-pressed', String(preferOverlay));
  byId('rectified').setAttribute('aria-pressed', String(!preferOverlay));
  for (const [side, label] of [['left', '左目'], ['right', '右目']]) {
    const useOverlay = preferOverlay && Boolean(images[side]?.overlay);
    const src = useOverlay ? images[side].overlay : images[side]?.rectified;
    byId(`open-${side}`).disabled = !src;
    if (src) byId(side).src = src;
    byId(`${side}-note`).textContent = `${label} · ${src ? (useOverlay ? '角点叠加' : '校正图') : '暂无图像'}`;
  }
}
byId('overlay').addEventListener('click', () => chooseImages(true));
byId('rectified').addEventListener('click', () => chooseImages(false));
for (const side of ['left', 'right']) {
  byId(`open-${side}`).addEventListener('click', () => {
    const large = byId('large-image');
    large.src = byId(side).src;
    large.alt = byId(side).alt;
    byId('fullscreen').showModal();
  });
}
chooseImages(true);

async function loadMeshes() {
  const encoded = byId('board-meshes').textContent.trim();
  if (!encoded) return new Map();
  const bytes = Uint8Array.from(atob(encoded), char => char.charCodeAt(0));
  const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'));
  const buffer = await new Response(stream).arrayBuffer();
  const view = new DataView(buffer);
  const count = view.getUint32(0, true);
  let offset = 4;
  const meshes = new Map();
  for (let index = 0; index < count; index++) {
    const id = view.getUint32(offset, true);
    const vertexCount = view.getUint32(offset + 4, true);
    const indexCount = view.getUint32(offset + 8, true);
    offset += 12;
    const vertices = new Float32Array(buffer, offset, vertexCount);
    offset += vertexCount * 4;
    const faces = new Uint32Array(buffer, offset, indexCount);
    offset += indexCount * 4;
    meshes.set(id, [vertices, faces]);
  }
  return meshes;
}

async function showScene() {
  const meshData = await loadMeshes();
  const viewport = byId('viewport');
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x202e40);
  scene.fog = new THREE.Fog(0x202e40, 4, 12);
  const camera = new THREE.PerspectiveCamera(42, 1, 0.02, 25);
  camera.up.set(0, 0, 1);
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.domElement.setAttribute('aria-label', hasRobot ? '机器人、桌子与标定板三维场景' : '标定板三维坐标场景');
  viewport.prepend(renderer.domElement);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.minDistance = 0.23;
  controls.maxDistance = 7;
  const draw = () => renderer.render(scene, camera);

  const floor = new THREE.Mesh(new THREE.PlaneGeometry(30, 30),
    new THREE.MeshStandardMaterial({ color: 0x233447, roughness: 0.95 }));
  floor.position.z = -0.004;
  const grid = new THREE.GridHelper(14, 70, 0x46687a, 0x32495b);
  grid.rotation.x = Math.PI / 2;
  scene.add(floor, grid, new THREE.HemisphereLight(0xc4d9fb, 0x536277, 1.9));
  for (const [x, y, z, intensity] of [[2, -3, 5, 2], [-2, 2, 2, 0.8]]) {
    const light = new THREE.DirectionalLight(0xf8faff, intensity);
    light.position.set(x, y, z);
    scene.add(light);
  }

  const geometries = new Map();
  function geometry(item) {
    if (item.size) return new THREE.BoxGeometry(...item.size);
    if (!geometries.has(item.mesh)) {
      const [vertices, faces] = meshData.get(item.mesh);
      const mesh = new THREE.BufferGeometry();
      mesh.setAttribute('position', new THREE.BufferAttribute(vertices, 3));
      mesh.setIndex(new THREE.BufferAttribute(faces, 1));
      mesh.computeVertexNormals();
      geometries.set(item.mesh, mesh);
    }
    return geometries.get(item.mesh);
  }
  assets.objects.forEach((item, index) => {
    const [r, g, b, opacity] = item.color;
    const mesh = new THREE.Mesh(geometry(item), new THREE.MeshStandardMaterial({
      color: new THREE.Color(r, g, b, THREE.SRGBColorSpace), roughness: 0.63,
      transparent: opacity < 0.99, opacity,
    }));
    mesh.name = item.name;
    mesh.matrixAutoUpdate = false;
    mesh.matrix.set(...assets.matrices[index]);
    scene.add(mesh);
  });

  const base = new THREE.Vector3(...assets.base_origin_world_m);
  let boardCenter = null;
  if (canPlace) {
    boardCenter = new THREE.Vector3(...pose.position_m).add(base);
    const board = new THREE.Group();
    board.name = 'calibration_board';
    board.position.copy(boardCenter);
    board.quaternion.set(...pose.quaternion_xyzw).normalize();
    const size = pose.expected_edge_m;
    const markerMaterial = new THREE.MeshBasicMaterial({ color: 0xffffff, side: THREE.DoubleSide,
      depthTest: false, depthWrite: false });
    if (marker) new THREE.TextureLoader().load(marker, texture => {
      texture.colorSpace = THREE.SRGBColorSpace;
      markerMaterial.map = texture;
      markerMaterial.needsUpdate = true;
      draw();
    });
    const card = new THREE.Mesh(new THREE.PlaneGeometry(size * 1.25, size * 1.25),
      new THREE.MeshBasicMaterial({ color: 0xe7e3d5, side: THREE.DoubleSide, depthTest: false, depthWrite: false }));
    const surface = new THREE.Mesh(new THREE.PlaneGeometry(size, size), markerMaterial);
    surface.position.z = 0.0004;
    card.renderOrder = 3;
    surface.renderOrder = 4;
    board.add(card, surface);
    for (const [direction, color] of [[[1, 0, 0], 0xff655b], [[0, 1, 0], 0x72e482], [[0, 0, 1], 0x71aaff]]) {
      const arrow = new THREE.ArrowHelper(new THREE.Vector3(...direction), new THREE.Vector3(), 0.17, color, 0.035, 0.018);
      arrow.line.material.depthTest = false;
      arrow.cone.material.depthTest = false;
      arrow.line.renderOrder = arrow.cone.renderOrder = 5;
      board.add(arrow);
    }
    scene.add(board);
  }

  function view(position, target) {
    camera.position.copy(position);
    controls.target.copy(target);
    controls.update();
    draw();
  }
  const overview = () => view(new THREE.Vector3(2.42, -2.95, 2.15), new THREE.Vector3(0.38, 0, 0.92));
  byId('reset').addEventListener('click', overview);
  byId('top').addEventListener('click', () => view(new THREE.Vector3(0.44, -0.02, 3.1), new THREE.Vector3(0.44, 0, 0.72)));
  if (boardCenter) byId('focus').addEventListener('click', () => view(boardCenter.clone().add(new THREE.Vector3(0.42, -0.57, 0.5)), boardCenter));
  const resize = () => {
    const { clientWidth, clientHeight } = viewport;
    if (!clientWidth || !clientHeight) return;
    renderer.setSize(clientWidth, clientHeight, false);
    camera.aspect = clientWidth / clientHeight;
    camera.updateProjectionMatrix();
    draw();
  };
  controls.addEventListener('change', draw);
  new ResizeObserver(resize).observe(viewport);
  overview();
  resize();
  byId('scene-message').hidden = true;
  document.documentElement.dataset.viewer = 'ready';
}

showScene().catch(error => {
  console.error(error);
  byId('scene-message').textContent = '无法显示 3D 场景。可继续查看定位数值和双目图像。';
  document.documentElement.dataset.viewer = 'error';
});
