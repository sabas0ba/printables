// Assembly guide pages. The step list is plain HTML; this script turns it into a stepper
// and drives a three.js view from the JSON data that build_site.py embeds in the page
// (see scripts/assembly_guide.py for the format). Coordinates are millimetres with Z up.

const root = document.querySelector('[data-assembly]');
const dataElement = document.getElementById('assembly-data');

if (root && dataElement) {
  const data = JSON.parse(dataElement.textContent);
  const items = [...root.querySelectorAll('.asm-step')];
  const nav = root.querySelector('.asm-nav');
  const count = root.querySelector('[data-count]');
  const prev = root.querySelector('[data-prev]');
  const next = root.querySelector('[data-next]');
  const status = root.querySelector('.asm-status');
  const reduceMotion = window.matchMedia('(prefers-reduced-motion: reduce)');
  const state = { step: 0, viewer: null };

  const instances = listInstances(data);
  const byId = new Map(instances.map((item) => [item.id, item]));
  const stepStates = data.steps.map((_, index) => stateFor(data, instances, index));

  for (const [index, item] of items.entries()) item.append(chips(data, byId, stepStates[index]));
  root.classList.add('asm-ready');
  nav.hidden = false;

  const go = (index) => {
    state.step = Math.max(0, Math.min(items.length - 1, index));
    for (const [k, item] of items.entries()) item.classList.toggle('asm-current', k === state.step);
    count.textContent = `Step ${state.step + 1} of ${items.length}`;
    prev.disabled = state.step === 0;
    next.disabled = state.step === items.length - 1;
    const step = data.steps[state.step];
    for (const box of root.querySelectorAll('[data-joint]')) {
      box.hidden = !step.joints.includes(box.dataset.joint);
    }
    try {
      history.replaceState(null, '', `#${state.step + 1}`);
    } catch {
      // A sandboxed frame may refuse history changes; the step still changes.
    }
    state.viewer?.show(state.step);
  };

  prev.addEventListener('click', () => go(state.step - 1));
  next.addEventListener('click', () => go(state.step + 1));
  for (const [index, item] of items.entries()) {
    item.querySelector('h3').addEventListener('click', () => go(index));
  }
  document.addEventListener('keydown', (event) => {
    if (event.target.closest?.('input, textarea, select')) return;
    if (event.key === 'ArrowRight') go(state.step + 1);
    if (event.key === 'ArrowLeft') go(state.step - 1);
  });

  go((parseInt(location.hash.slice(1), 10) || 1) - 1);

  status.textContent = 'Loading the 3D view…';
  createViewer(root, data, instances, stepStates, reduceMotion)
    .then((viewer) => {
      state.viewer = viewer;
      status.hidden = true;
      viewer.show(state.step, true);
      // ?<joint id>=<degrees> opens the page with that joint angle on a step that shows it.
      const params = new URLSearchParams(location.search);
      for (const joint of data.joints) {
        const angle = parseFloat(params.get(joint.id));
        if (Number.isFinite(angle) && data.steps[state.step].joints.includes(joint.id)) {
          viewer.setJoint(joint.id, angle);
        }
      }
    })
    .catch((error) => {
      status.textContent = `Could not show the 3D view (${error.message}). The steps remain readable.`;
      console.error(error);
    });
}

// Every part of the guide, including those of each copy, with the copy it belongs to.
function listInstances(data) {
  const parts = new Map(data.parts.map((part) => [part.id, part]));
  const list = data.parts.map((part) => ({ id: part.id, part, copy: null }));
  for (const copy of data.copies) {
    for (const id of copy.parts) list.push({ id: `${copy.id}/${id}`, part: parts.get(id), copy });
  }
  return list;
}

// What step `index` shows: { id: { from, to, fresh } }. build_site.py resolves the steps;
// parts marked `always` (reference geometry) are added here in every step.
function stateFor(data, instances, index) {
  const shown = { ...data.steps[index].shown };
  for (const item of instances) {
    if (item.part.always) shown[item.id] = { from: [0, 0, 0], to: [0, 0, 0], fresh: true, always: true };
  }
  return shown;
}

// The legend under a step: the parts this step adds or moves, then the parts already fitted.
function chips(data, byId, shown) {
  const groups = [new Map(), new Map()];
  for (const [id, value] of Object.entries(shown)) {
    if (value.always) continue;
    const { part } = byId.get(id);
    const group = groups[value.fresh ? 0 : 1];
    // Count identical meshes (pins); tubes such as cable runs are not separate pieces.
    const entry = group.get(part.label) ?? { kind: part.kind, mesh: Boolean(part.mesh), n: 0 };
    entry.n += 1;
    group.set(part.label, entry);
  }
  const box = document.createElement('p');
  box.className = 'asm-chips';
  for (const [index, group] of groups.entries()) {
    for (const [label, entry] of group) {
      if (index === 1 && groups[0].has(label)) continue;
      const chip = document.createElement('span');
      chip.className = index === 0 ? 'asm-chip' : 'asm-chip asm-chip-done';
      const swatch = document.createElement('i');
      swatch.style.setProperty('--light', data.kinds[entry.kind].color);
      swatch.style.setProperty('--dark', data.kinds[entry.kind].dark ?? data.kinds[entry.kind].color);
      chip.append(swatch, entry.n > 1 && entry.mesh ? `${label} ×${entry.n}` : label);
      box.append(chip);
    }
  }
  return box;
}

async function createViewer(root, data, instances, stepStates, reduceMotion) {
  const THREE = await import('three');
  const { STLLoader } = await import('three/addons/loaders/STLLoader.js');
  const { OrbitControls } = await import('three/addons/controls/OrbitControls.js');

  const loader = new STLLoader();
  const geometries = Object.fromEntries(await Promise.all(Object.entries(data.meshes).map(
    async ([name, url]) => {
      const geometry = await loader.loadAsync(url);
      if (!geometry.hasAttribute('normal')) geometry.computeVertexNormals();
      return [name, geometry];
    })));

  const stage = root.querySelector('.asm-stage');
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  stage.prepend(renderer.domElement);
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(35, 1, 1, 5000);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  scene.add(new THREE.HemisphereLight(0xffffff, 0x8890a0, 1.7));
  const sun = new THREE.DirectionalLight(0xffffff, 1.9);
  sun.position.set(120, 160, 260);
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xffffff, 0.7);
  fill.position.set(-150, -80, 60);
  scene.add(fill);

  const dark = window.matchMedia('(prefers-color-scheme: dark)');
  const grey = new THREE.Color('#8f969e');
  const joints = new Map(data.joints.map((joint) => [joint.id, joint]));

  // One group per copy (the base parts use scale 1), scaled about the copy's origin. Inside it,
  // each joint has a pivot at its origin, and each part sits in its own holder group, which is
  // what the steps slide.
  const units = new Map();
  const unitFor = (copy) => {
    const key = copy?.id ?? '';
    if (units.has(key)) return units.get(key);
    const group = new THREE.Group();
    if (copy) {
      group.scale.set(...copy.scale);
      group.position.set(...copy.origin.map((o, i) => o - copy.scale[i] * o));
    }
    const pivots = new Map();
    for (const joint of data.joints) {
      const pivot = new THREE.Group();
      pivot.position.set(...joint.origin);
      const inner = new THREE.Group();
      inner.position.set(...joint.origin.map((v) => -v));
      pivot.add(inner);
      group.add(pivot);
      pivots.set(joint.id, { pivot, inner });
    }
    scene.add(group);
    const unit = { group, pivots };
    units.set(key, unit);
    return unit;
  };

  const tubeGeometry = (tube) => {
    const points = tube.points.map((p) => new THREE.Vector3(...p));
    let curve;
    if (tube.smooth) {
      curve = new THREE.CatmullRomCurve3(points, tube.closed, 'catmullrom', 0.2);
    } else {
      curve = new THREE.CurvePath();
      const ring = tube.closed ? [...points, points[0]] : points;
      for (let i = 1; i < ring.length; i += 1) curve.add(new THREE.LineCurve3(ring[i - 1], ring[i]));
    }
    return new THREE.TubeGeometry(curve, tube.smooth ? 64 : 16 * points.length, tube.radius, 10, tube.closed);
  };

  const objects = new Map();
  for (const item of instances) {
    const { part } = item;
    const kind = data.kinds[part.kind];
    const material = new THREE.MeshStandardMaterial({
      roughness: 0.62, metalness: 0.05, side: THREE.DoubleSide, flatShading: !part.tube,
      transparent: kind.opacity < 1, opacity: kind.opacity, depthWrite: kind.opacity === 1,
    });
    const geometry = part.mesh ? geometries[part.mesh] : tubeGeometry(part.tube);
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.set(...part.position);
    mesh.rotation.set(...part.rotation.map((deg) => THREE.MathUtils.degToRad(deg)));
    const holder = new THREE.Group();
    holder.add(mesh);
    const unit = unitFor(item.copy);
    (part.joint ? unit.pivots.get(part.joint).inner : unit.group).add(holder);
    objects.set(item.id, { holder, material, kind, from: new THREE.Vector3(), to: new THREE.Vector3() });
  }

  const recolor = () => {
    const shown = stepStates[current];
    for (const [id, object] of objects) {
      const base = new THREE.Color(dark.matches && object.kind.dark ? object.kind.dark : object.kind.color);
      object.material.color.copy(shown[id]?.fresh ? base : base.lerp(grey, 0.72));
    }
  };
  dark.addEventListener('change', recolor);

  // Portrait screens get the camera further from the target so the parts still fit.
  const cameraPosition = (view) => {
    const target = new THREE.Vector3(...view.target);
    const k = Math.max(1, (1.15 / camera.aspect) ** 0.7);
    return new THREE.Vector3(...view.position).sub(target).multiplyScalar(k).add(target);
  };
  let cameraMove = null;
  const flyTo = (view, immediate) => {
    const position = cameraPosition(view);
    const target = new THREE.Vector3(...view.target);
    if (immediate || reduceMotion.matches) {
      camera.position.copy(position);
      controls.target.copy(target);
      controls.update();
      cameraMove = null;
      return;
    }
    cameraMove = { t0: performance.now(), p0: camera.position.clone(), q0: controls.target.clone(),
                   p1: position, q1: target };
  };

  const angles = new Map(data.joints.map((joint) => [joint.id, 0]));
  const setJoint = (id, degrees) => {
    const joint = joints.get(id);
    const value = Math.max(joint.min, Math.min(joint.max, degrees));
    angles.set(id, value);
    const axis = new THREE.Vector3(...joint.axis).normalize();
    for (const unit of units.values()) {
      unit.pivots.get(id).pivot.quaternion.setFromAxisAngle(axis, THREE.MathUtils.degToRad(value));
    }
    const box = root.querySelector(`[data-joint="${id}"]`);
    box.querySelector('input').value = value;
    box.querySelector('output').textContent = `${value >= 0 ? '+' : ''}${value.toFixed(1)}°`;
  };
  const sweeps = new Map();
  for (const box of root.querySelectorAll('[data-joint]')) {
    const id = box.dataset.joint;
    const button = box.querySelector('[data-sweep]');
    box.querySelector('input').addEventListener('input', (event) => {
      sweeps.delete(id);
      button.textContent = 'Sweep';
      setJoint(id, parseFloat(event.target.value));
    });
    button.addEventListener('click', () => {
      if (sweeps.has(id)) {
        sweeps.delete(id);
        button.textContent = 'Sweep';
        return;
      }
      const joint = joints.get(id);
      const amplitude = Math.min(-joint.min, joint.max);
      const phase = Math.asin(Math.max(-1, Math.min(1, angles.get(id) / amplitude)));
      sweeps.set(id, { amplitude, t0: performance.now() - (phase / (2 * Math.PI)) * 4000 });
      button.textContent = 'Stop';
    });
  }

  let current = 0;
  let slide = null;
  const show = (index, immediate = false) => {
    current = index;
    const step = data.steps[index];
    const shown = stepStates[index];
    for (const [id, object] of objects) {
      const value = shown[id];
      object.holder.visible = Boolean(value);
      object.from.set(...(value?.from ?? [0, 0, 0]));
      object.to.set(...(value?.to ?? [0, 0, 0]));
      object.holder.position.copy(immediate ? object.to : object.from);
    }
    for (const joint of data.joints) {
      if (!step.joints.includes(joint.id)) {
        sweeps.delete(joint.id);
        setJoint(joint.id, 0);
      }
    }
    recolor();
    flyTo(step.camera, immediate);
    slide = immediate ? null : { t0: performance.now(), delay: reduceMotion.matches ? 0 : 350,
                                  duration: reduceMotion.matches ? 0 : 1100 };
  };

  root.querySelector('[data-reset]').addEventListener('click', () => flyTo(data.steps[current].camera));

  const ease = (t) => (t < 0.5 ? 4 * t * t * t : 1 - (-2 * t + 2) ** 3 / 2);
  renderer.setAnimationLoop(() => {
    const now = performance.now();
    if (slide) {
      const k = slide.duration
        ? ease(Math.min(1, Math.max(0, (now - slide.t0 - slide.delay) / slide.duration))) : 1;
      for (const object of objects.values()) object.holder.position.lerpVectors(object.from, object.to, k);
      if (k >= 1) slide = null;
    }
    if (cameraMove) {
      const k = ease(Math.min(1, (now - cameraMove.t0) / 900));
      camera.position.lerpVectors(cameraMove.p0, cameraMove.p1, k);
      controls.target.lerpVectors(cameraMove.q0, cameraMove.q1, k);
      if (k >= 1) cameraMove = null;
    }
    if (!reduceMotion.matches) {
      for (const [id, sweep] of sweeps) {
        const t = (now - sweep.t0) / 4000;
        setJoint(id, Math.round(sweep.amplitude * Math.sin(t * 2 * Math.PI) * 10) / 10);
      }
    }
    controls.update();
    renderer.render(scene, camera);
  });

  const resize = () => {
    const { clientWidth: width, clientHeight: height } = stage;
    if (width === 0 || height === 0) return;
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
  };
  new ResizeObserver(resize).observe(stage);
  resize();

  return { show, setJoint };
}
