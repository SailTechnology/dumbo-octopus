import * as T from './vendor/r66-three.js';
import {joints} from './fin-mapping.js';

const vector = a => new T.Vector3(...a);
const views = {iso: [1, -.42, .52], front: [1, 0, 0], top: [.0001, 0, 1], rear: [-1, 0, 0]};
const colors = {frame: 0x58727b, shell: 0xb6cdd2, eye: 0x182936, servo: 0x354955, hub: 0x8fabb3};

async function asset(name) {
  const response = await fetch('/assets/r66.' + name);
  if (!response.ok) throw Error('R66 网格读取失败');
  return name === 'json' ? response.json() : response.arrayBuffer();
}

export async function mountScene(canvas, labels, compass) {
  const [meta, buffer] = await Promise.all([asset('json'), asset('bin')]);
  if (!canvas.isConnected) return null;
  const renderer = new T.WebGLRenderer({canvas, antialias: true, alpha: true, preserveDrawingBuffer: true});
  const scene = new T.Scene();
  const camera = new T.OrthographicCamera(-150, 150, 90, -90, 1, 1600);
  camera.up.set(0, 0, 1);
  const controls = new T.OrbitControls(camera, canvas);
  controls.enablePan = false;
  controls.minZoom = .6;
  controls.maxZoom = 3.8;
  controls.zoomSpeed = .65;

  const grid = new T.GridHelper(850, 34, 0x86acb2, 0xc8dade);
  grid.material.transparent = true;
  grid.material.opacity = .45;
  grid.rotation.x = Math.PI / 2;
  grid.position.z = -51;
  scene.add(grid, new T.HemisphereLight(0xffffff, 0xd6e4ee, 1.9));
  const light = new T.DirectionalLight(0xfffaf2, 2.3);
  light.position.set(2, -1, 3);
  scene.add(light);
  const rimLight = new T.DirectionalLight(0xccefff, 1.35);
  rimLight.position.set(-1, 1, .4);
  scene.add(rimLight);

  const materials = new Set(), geometries = new Set();
  function material(color, opacity = 1) {
    const m = new T.MeshStandardMaterial({color, side: T.DoubleSide, roughness: .57, metalness: .13,
      transparent: opacity < 1, opacity, depthWrite: opacity === 1});
    materials.add(m);
    return m;
  }
  const body = Object.fromEntries(Object.entries(colors).map(([k, c]) => [k, material(c)]));
  const neutral = material(0xa7b8bf);
  const teal = material(0x009eaa);
  const amber = material(0xf48a25, .68);
  const line = new T.LineBasicMaterial({color: 0xe27813, transparent: true, depthTest: false, depthWrite: false});
  materials.add(line);

  function skeleton() {
    const nodes = {base: new T.Group()};
    scene.add(nodes.base);
    for (const key of joints) {
      const joint = meta.joints[key], node = new T.Group();
      node.position.copy(vector(joint.origin));
      if (joint.parent !== 'base') node.position.sub(vector(meta.joints[joint.parent].origin));
      nodes[joint.parent].add(node);
      nodes[key] = node;
    }
    return nodes;
  }
  const ref = skeleton(), preview = skeleton(), blades = [], hardware = [];
  for (const {kind, joint, offset, count} of meta.groups) {
    const geom = new T.BufferGeometry();
    geom.setAttribute('position', new T.BufferAttribute(new Float32Array(buffer, offset, 3 * count), 3));
    // Mesh points are already at geometric neutral, in absolute body coordinates.
    if (joint !== 'base') geom.translate(...meta.joints[joint].origin.map(x => -x));
    geometries.add(geom);
    if (kind === 'rim') {
      const outline = new T.LineLoop(geom, line);
      outline.renderOrder = 3;
      preview[joint].add(outline);
      blades.find(b => b.joint === joint).outline = outline;
      continue;
    }
    geom.computeVertexNormals();
    if (kind === 'fin') {
      const first = new T.Mesh(geom, teal), second = new T.Mesh(geom, amber);
      second.renderOrder = 2;
      ref[joint].add(first);
      preview[joint].add(second);
      blades.push({first, second, joint});
    } else {
      const part = new T.Mesh(geom, body[kind]);
      ref[joint].add(part);
      if (joint !== 'base') hardware.push({joint, part});
    }
  }

  function draw() {
    renderer.render(scene, camera);
    // Attach side labels to the chassis, independent of flap motion and camera heading.
    for (let i = 0; i < 2; i++) {
      const p = new T.Vector3(0, i ? 87 : -87, 60).project(camera);
      const label = labels[i];
      label.style.left = (1 + p.x) * 50 + '%';
      label.style.top = (1 - p.y) * 50 + '%';
      label.hidden = Math.abs(p.x) > .83 || Math.abs(p.y) > .85 ||
        Math.abs(camera.position.y) / camera.position.length() > .86;
    }
    const ctx = compass.getContext('2d');
    ctx.setTransform(2, 0, 0, 2, 80, 80);
    ctx.clearRect(-40, -40, 80, 80);
    ctx.font = 'bold 11px system-ui';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    for (const [i, color] of ['#bb4329', '#128067', '#2f6bab'].entries()) {
      const v = new T.Vector3().setComponent(i, 1).transformDirection(camera.matrixWorldInverse);
      if (Math.hypot(v.x, v.y) < .22) continue;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(23 * v.x, -23 * v.y);
      ctx.strokeStyle = ctx.fillStyle = color;
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.fillText('XYZ'[i], 32 * v.x, -32 * v.y);
    }
  }

  function resize() {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    const width = Math.max(310, 166 * w / h);
    camera.left = -width / 2;
    camera.right = width / 2;
    camera.top = width * h / w / 2;
    camera.bottom = -camera.top;
    camera.updateProjectionMatrix();
    renderer.setPixelRatio(Math.min(2, devicePixelRatio));
    renderer.setSize(w, h, false);
    draw();
  }
  function view(key) {
    camera.position.copy(vector(views[key]).normalize().multiplyScalar(600));
    camera.zoom = 1;
    camera.updateProjectionMatrix();
    controls.update();
    draw();
  }
  const observer = new ResizeObserver(resize);
  observer.observe(canvas);
  view('iso');
  resize();
  controls.addEventListener('change', draw);
  return {
    view,
    zoom(f) {
      camera.zoom = Math.max(controls.minZoom, Math.min(controls.maxZoom, camera.zoom * f));
      camera.updateProjectionMatrix();
      draw();
    },
    update(reference, candidate, layer) {
      for (const [i, key] of joints.entries()) {
        const axis = vector(meta.joints[key].axis);
        ref[key].quaternion.setFromAxisAngle(axis, (reference[i] ?? 0) * Math.PI / 180);
        preview[key].quaternion.setFromAxisAngle(axis, (candidate[i] ?? 0) * Math.PI / 180);
      }
      for (const {joint, part} of hardware) {
        const parent = layer === 'preview' || (!reference.length && layer === 'both') ? preview[joint] : ref[joint];
        if (part.parent !== parent) parent.add(part);
      }
      blades.forEach(({first, second, outline}, i) => {
        const hasRef = reference.slice(i*2, i*2+2).some(Number.isFinite);
        const hasPreview = candidate.slice(i*2, i*2+2).some(Number.isFinite);
        first.material = hasRef && layer !== 'preview' ? teal : neutral;
        first.visible = layer !== 'preview' || !hasPreview;
        outline.visible = layer !== 'reference' && hasPreview;
        // Avoid coplanar speckling within rounding tolerance. The outline
        // always follows the exact PWM pose, including sub-degree errors.
        const aligned = hasRef && [2*i, 2*i+1].every(j =>
          Number.isFinite(candidate[j]) && Math.abs(candidate[j] - reference[j]) <= .1);
        second.visible = outline.visible && (layer === 'preview' || !aligned);
      });
      draw();
    },
    dispose() {
      observer.disconnect();
      controls.dispose();
      for (const obj of [...geometries, ...materials, grid.geometry, grid.material]) obj.dispose();
      renderer.dispose();
      renderer.forceContextLoss();
    }
  };
}
