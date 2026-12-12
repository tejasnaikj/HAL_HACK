import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

// --- Flow Materials (Aerospace Fluid Telemetry Palette) ---
function createFlowMaterial(
  baseHex,
  pulseHex,
  { frequency = 10.0, direction = 1.0, side = THREE.DoubleSide } = {}
) {
  return new THREE.ShaderMaterial({
    uniforms: {
      time: { value: 0.0 },
      flowSpeed: { value: 1.0 },
      baseColor: { value: new THREE.Color(baseHex) },
      pulseColor: { value: new THREE.Color(pulseHex) },
      frequency: { value: frequency },
      direction: { value: direction },
    },
    vertexShader: `
      attribute float aFlowDist;
      varying float vFlowDist;
      void main() {
        vFlowDist = aFlowDist;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }
    `,
    fragmentShader: `
      uniform float time;
      uniform float flowSpeed;
      uniform vec3 baseColor;
      uniform vec3 pulseColor;
      uniform float frequency;
      uniform float direction;
      varying float vFlowDist;
      void main() {
        float phase = vFlowDist * frequency - direction * time * 6.0 * flowSpeed;
        float wave = sin(phase) * 0.5 + 0.5;
        float band = smoothstep(0.28, 0.88, wave);
        vec3 color = mix(baseColor, pulseColor, band);
        gl_FragColor = vec4(color, 1.0);
      }
    `,
    side,
    transparent: false,
  });
}

// Compute along-pipe distance using BFS ring centerline arc-length (eliminates bend twist)
// with bridged Dijkstra fallback for multi-segment meshes.
function computePipeFlowDistances(mesh, seedWorldPos) {
  mesh.updateWorldMatrix(true, false);
  const geom = mesh.geometry;
  const posAttr = geom.attributes.position;
  const vertCount = posAttr.count;
  const mat = mesh.matrixWorld;

  const posKeyToNode = new Map();
  const vertToNode = new Int32Array(vertCount);
  const nodePositions = [];
  const tmp = new THREE.Vector3();

  for (let i = 0; i < vertCount; i++) {
    tmp.fromBufferAttribute(posAttr, i).applyMatrix4(mat);
    const wp = tmp.clone();
    const key = `${Math.round(wp.x * 1000)},${Math.round(wp.y * 1000)},${Math.round(wp.z * 1000)}`;
    let nodeId = posKeyToNode.get(key);
    if (nodeId === undefined) {
      nodeId = nodePositions.length;
      posKeyToNode.set(key, nodeId);
      nodePositions.push(wp);
    }
    vertToNode[i] = nodeId;
  }

  const nodeCount = nodePositions.length;
  const adjSet = Array.from({ length: nodeCount }, () => new Set());
  const edgeCount = new Map();

  const recordTri = (a, b, c) => {
    const na = vertToNode[a];
    const nb = vertToNode[b];
    const nc = vertToNode[c];
    for (const [u, v] of [[na, nb], [nb, nc], [nc, na]]) {
      if (u === v) continue;
      adjSet[u].add(v);
      adjSet[v].add(u);
      const ek = u < v ? `${u}:${v}` : `${v}:${u}`;
      edgeCount.set(ek, (edgeCount.get(ek) || 0) + 1);
    }
  };

  if (geom.index) {
    const idx = geom.index;
    for (let i = 0; i < idx.count; i += 3) {
      recordTri(idx.getX(i), idx.getX(i + 1), idx.getX(i + 2));
    }
  } else {
    for (let i = 0; i < vertCount; i += 3) {
      recordTri(i, i + 1, i + 2);
    }
  }

  // Identify open boundary vertices (if the pipe has open ends)
  const boundaryNodes = new Set();
  for (const [ek, count] of edgeCount.entries()) {
    if (count === 1) {
      const [u, v] = ek.split(':').map(Number);
      boundaryNodes.add(u);
      boundaryNodes.add(v);
    }
  }

  const seedVec = new THREE.Vector3(...seedWorldPos);
  const seedPool =
    boundaryNodes.size > 0
      ? [...boundaryNodes]
      : Array.from({ length: nodeCount }, (_, i) => i);

  let closest = seedPool[0];
  let minD = Infinity;
  for (const u of seedPool) {
    const d = nodePositions[u].distanceTo(seedVec);
    if (d < minD) {
      minD = d;
      closest = u;
    }
  }

  // Seed hop 0 from either the connected boundary loop or symmetric end cap
  const hop = new Int32Array(nodeCount).fill(-1);
  const queue = [];

  if (boundaryNodes.size > 0) {
    const bq = [closest];
    hop[closest] = 0;
    queue.push(closest);
    while (bq.length > 0) {
      const u = bq.shift();
      for (const v of adjSet[u]) {
        const ek = u < v ? `${u}:${v}` : `${v}:${u}`;
        if (edgeCount.get(ek) === 1 && hop[v] === -1) {
          hop[v] = 0;
          bq.push(v);
          queue.push(v);
        }
      }
    }
  } else {
    const capRadius = minD + 0.08;
    for (let u = 0; u < nodeCount; u++) {
      if (nodePositions[u].distanceTo(seedVec) <= capRadius) {
        hop[u] = 0;
        queue.push(u);
      }
    }
  }

  let head = 0;
  let maxHop = 0;
  while (head < queue.length) {
    const u = queue[head++];
    if (hop[u] > maxHop) maxHop = hop[u];
    for (const v of adjSet[u]) {
      if (hop[v] === -1) {
        hop[v] = hop[u] + 1;
        queue.push(v);
      }
    }
  }

  const outDist = new Float64Array(nodeCount);

  if (queue.length >= nodeCount * 0.85) {
    // Single-tube mesh: compute ring centroids and exact centerline arc length
    const rings = Array.from({ length: maxHop + 1 }, () => []);
    for (let u = 0; u < nodeCount; u++) {
      if (hop[u] >= 0) rings[hop[u]].push(nodePositions[u]);
    }

    const centroids = rings.map((pts) => {
      const c = new THREE.Vector3();
      for (const p of pts) c.add(p);
      if (pts.length > 0) c.divideScalar(pts.length);
      return c;
    });

    const arcLen = new Float64Array(maxHop + 1);
    for (let k = 1; k <= maxHop; k++) {
      arcLen[k] = arcLen[k - 1] + centroids[k].distanceTo(centroids[k - 1]);
    }

    for (let u = 0; u < nodeCount; u++) {
      if (hop[u] >= 0) {
        outDist[u] = arcLen[hop[u]];
      } else {
        // Assign small unvisited branch/cap vertices from nearest visited node
        let bestDist = arcLen[maxHop];
        let bestGap = Infinity;
        for (const v of queue) {
          const g = nodePositions[u].distanceTo(nodePositions[v]);
          if (g < bestGap) {
            bestGap = g;
            bestDist = arcLen[hop[v]] + g;
          }
        }
        outDist[u] = bestDist;
      }
    }
  } else {
    // Multi-island segmented mesh: bridge components and run weighted Dijkstra
    const adjWeighted = Array.from({ length: nodeCount }, (_, u) =>
      [...adjSet[u]].map((v) => [v, nodePositions[u].distanceTo(nodePositions[v])])
    );

    const visitedComp = new Uint8Array(nodeCount);
    const markComponent = (start) => {
      const stack = [start];
      visitedComp[start] = 1;
      while (stack.length > 0) {
        const u = stack.pop();
        for (const [v] of adjWeighted[u]) {
          if (!visitedComp[v]) {
            visitedComp[v] = 1;
            stack.push(v);
          }
        }
      }
    };
    markComponent(closest);

    while (true) {
      let bestU = -1;
      let bestV = -1;
      let bestGap = Infinity;
      for (let u = 0; u < nodeCount; u++) {
        if (!visitedComp[u]) continue;
        for (let v = 0; v < nodeCount; v++) {
          if (visitedComp[v]) continue;
          const g = nodePositions[u].distanceTo(nodePositions[v]);
          if (g < bestGap) {
            bestGap = g;
            bestU = u;
            bestV = v;
          }
        }
      }
      if (bestU === -1) break;
      adjWeighted[bestU].push([bestV, bestGap]);
      adjWeighted[bestV].push([bestU, bestGap]);
      markComponent(bestV);
    }

    outDist.fill(Infinity);
    const heap = [];
    const pushHeap = (node, d) => {
      heap.push([d, node]);
      let idx = heap.length - 1;
      while (idx > 0) {
        const p = (idx - 1) >> 1;
        if (heap[p][0] <= heap[idx][0]) break;
        [heap[p], heap[idx]] = [heap[idx], heap[p]];
        idx = p;
      }
    };
    const popHeap = () => {
      const top = heap[0];
      const last = heap.pop();
      if (heap.length > 0) {
        heap[0] = last;
        let idx = 0;
        const n = heap.length;
        while (true) {
          let s = idx;
          const l = 2 * idx + 1;
          const r = 2 * idx + 2;
          if (l < n && heap[l][0] < heap[s][0]) s = l;
          if (r < n && heap[r][0] < heap[s][0]) s = r;
          if (s === idx) break;
          [heap[idx], heap[s]] = [heap[s], heap[idx]];
          idx = s;
        }
      }
      return top;
    };

    for (let u = 0; u < nodeCount; u++) {
      if (hop[u] === 0) {
        outDist[u] = 0;
        pushHeap(u, 0);
      }
    }

    while (heap.length > 0) {
      const [d, u] = popHeap();
      if (d > outDist[u]) continue;
      for (const [v, w] of adjWeighted[u]) {
        const nd = d + w;
        if (nd < outDist[v]) {
          outDist[v] = nd;
          pushHeap(v, nd);
        }
      }
    }
  }

  const flowDistAttr = new Float32Array(vertCount);
  for (let i = 0; i < vertCount; i++) {
    flowDistAttr[i] = outDist[vertToNode[i]];
  }
  geom.setAttribute('aFlowDist', new THREE.BufferAttribute(flowDistAttr, 1));
}

const flowMaterial = createFlowMaterial(0x7c1d2e, 0xfb923c, {
  frequency: 10.0,
  direction: 1.0,
  side: THREE.FrontSide,
});
const flowMaterial1 = createFlowMaterial(0x0c4a6e, 0x38bdf8, {
  frequency: 10.0,
  direction: 1.0,
});
const flowMaterial2 = createFlowMaterial(0x881337, 0xfb7185, {
  frequency: 10.0,
  direction: 1.0,
});
const flowMaterial3 = createFlowMaterial(0x312e81, 0xa78bfa, {
  frequency: 10.0,
  direction: 1.0,
});
const flowMaterial4 = createFlowMaterial(0x134e4a, 0x2dd4bf, {
  frequency: 10.0,
  direction: 1.0,
});

// --- Scene Setup (Deep Aerospace Slate) ---
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b111e);

const camera = new THREE.PerspectiveCamera(60, window.innerWidth / window.innerHeight, 0.1, 1000);
camera.position.set(5, 5, 10);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.08;
document.body.appendChild(renderer.domElement);

const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentIntensity = 0.72;

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;

// --- Studio Three-Point Lights ---
const hemiLight = new THREE.HemisphereLight(0xdbeafe, 0x0f172a, 0.85);
scene.add(hemiLight);

const keyLight = new THREE.DirectionalLight(0xfff4e6, 1.35);
keyLight.position.set(12, 16, 10);
scene.add(keyLight);

const rimLight = new THREE.DirectionalLight(0x38bdf8, 0.85);
rimLight.position.set(-14, 8, -14);
scene.add(rimLight);

const fillLight = new THREE.DirectionalLight(0xc7d2fe, 0.55);
fillLight.position.set(-6, -8, 12);
scene.add(fillLight);

// --- Variables ---
const raycaster = new THREE.Raycaster();
const mouse = new THREE.Vector2();
let meshList = [], selectedMesh = null, originalMaterial = null;

let throttleMesh = null, l2Mesh = null, l1Mesh = null, c_lever = null;
let ballLeverMesh = null, airDiaphragmMesh = null;
let initialBallLeverPosition = new THREE.Vector3();
let initialAirDiaphragmPosition = new THREE.Vector3();
let outletPipeMesh = null, pipe1Mesh = null, pipe3Mesh = null;
let pipe3Mesh_1 = null, pipe1Mesh_1 = null, inletMesh = null, pipe2Mesh = null, pipe4Mesh = null;

let throttleValue = 0, mixtureValue = 0;
let initialL2RotationY = 0, initialCLRotationY = 0, initialL1RotationZ = 0;
let currentTime = 0;

let engineOn = false;
let targetThrottleValue = 0;
let targetMixtureValue = 0;

// Flight variables
let height = 0;
const maxHeight = 5000;
const baseTakeoffVelocity = 50;
let velocity = 0;

let startTime = null;
let elapsedTime = 0;
let totalFuelConsumed = 0;
let lastUpdateTime = 0;
let lastFuelFlowRate = 0;

// --- GLTF Loading ---
const loader = new GLTFLoader();
loader.load('/Main_model.glb', (gltf) => {
  gltf.scene.traverse((child) => {
    if (child.isMesh) {
      child.material = child.material.clone();
      const matName = child.material.name || '';
      if (matName === 'outer') {
        child.material.color.setHex(0x64748b);
        child.material.metalness = 0.68;
        child.material.roughness = 0.34;
      } else if (matName === 'lever') {
        child.material.color.setHex(0xf59e0b);
        child.material.metalness = 0.72;
        child.material.roughness = 0.28;
      } else if (matName === 'cham') {
        child.material.color.setHex(0xd97706);
        child.material.metalness = 0.35;
        child.material.roughness = 0.42;
      } else if (matName === 'Material.002') {
        child.material.color.setHex(0x3b82f6);
        child.material.metalness = 0.35;
        child.material.roughness = 0.35;
      } else if (matName === 'Material.003') {
        child.material.color.setHex(0x10b981);
        child.material.metalness = 0.4;
        child.material.roughness = 0.35;
      } else if (matName === 'Material.004') {
        child.material.color.setHex(0xe2e8f0);
        child.material.metalness = 0.85;
        child.material.roughness = 0.2;
      }

      child.material.side = THREE.DoubleSide;
      child.castShadow = true;
      child.receiveShadow = true;
      child.material.needsUpdate = true;
      meshList.push(child);

      // Identify components
      if (child.name === 't_lever') throttleMesh = child;
      if (child.name === 'l2') { l2Mesh = child; initialL2RotationY = child.rotation.y; }
      if (child.name === 'l1') { l1Mesh = child; initialL1RotationZ = child.rotation.z; }
      if (child.name === 'connecting_lever') { c_lever = child; initialCLRotationY = child.rotation.y; }
      if (child.name === 'ball_lever') { ballLeverMesh = child; initialBallLeverPosition.copy(child.position); }
      if (child.name === 'air_diaphragm') { airDiaphragmMesh = child; initialAirDiaphragmPosition.copy(child.position); }
      if (child.name === 'outlet_pipe') outletPipeMesh = child;
      if (child.name === 'pipe1') pipe1Mesh = child;
      if (child.name === 'pipe3') pipe3Mesh = child;
      if (child.name === 'pipe3_1') pipe3Mesh_1 = child;
      if (child.name === 'pipe1_1') pipe1Mesh_1 = child;
      if (child.name === 'inlet') inletMesh = child;
      if (child.name === 'pipe2') pipe2Mesh = child;
      if (child.name === 'pipe4') pipe4Mesh = child;
    }
  });

  // Apply geodesic flow distances & flow materials along each pipe path
  if (outletPipeMesh) {
    computePipeFlowDistances(outletPipeMesh, [-3.20, 1.77, -32.02]);
    outletPipeMesh.material = flowMaterial.clone();
  }
  if (pipe1Mesh) {
    computePipeFlowDistances(pipe1Mesh, [2.06, 2.50, -34.37]);
    pipe1Mesh.material = flowMaterial1.clone();
  }
  if (pipe1Mesh_1) {
    computePipeFlowDistances(pipe1Mesh_1, [1.98, 2.70, -34.76]);
    pipe1Mesh_1.material = flowMaterial1.clone();
  }
  if (pipe3Mesh) {
    computePipeFlowDistances(pipe3Mesh, [2.37, 2.70, -34.03]);
    pipe3Mesh.material = flowMaterial2.clone();
  }
  if (pipe3Mesh_1) {
    computePipeFlowDistances(pipe3Mesh_1, [2.37, 2.64, -33.69]);
    pipe3Mesh_1.material = flowMaterial2.clone();
  }
  if (inletMesh) {
    computePipeFlowDistances(inletMesh, [2.56, 9.15, -41.37]);
    inletMesh.material = flowMaterial3.clone();
  }
  if (pipe2Mesh) {
    computePipeFlowDistances(pipe2Mesh, [-0.67, 3.35, -31.77]);
    pipe2Mesh.material = flowMaterial4.clone();
  }
  if (pipe4Mesh) {
    computePipeFlowDistances(pipe4Mesh, [-1.22, 0.02, -31.92]);
    pipe4Mesh.material = flowMaterial4.clone();
  }

  scene.add(gltf.scene);

  const box = new THREE.Box3().setFromObject(gltf.scene);
  const size = box.getSize(new THREE.Vector3()).length();
  const center = box.getCenter(new THREE.Vector3());
  controls.target.copy(center);
  camera.near = size / 100;
  camera.far = size * 10;
  camera.updateProjectionMatrix();
  camera.position.copy(center).add(new THREE.Vector3(size, size * 0.5, size));
  controls.update();
}, undefined, (err) => {
  console.error('Error loading model:', err);
});

// --- Shared Glass HUD Style ---
const hudGlassStyle = {
  background: 'rgba(13, 19, 34, 0.78)',
  backdropFilter: 'blur(14px)',
  WebkitBackdropFilter: 'blur(14px)',
  border: '1px solid rgba(148, 163, 184, 0.22)',
  boxShadow: '0 20px 50px -15px rgba(0, 0, 0, 0.75)',
  borderRadius: '16px',
  color: '#e2e8f0',
  fontFamily: 'ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace',
};

// --- Responsive HUD helper styles ---
const hudStyleTag = document.createElement('style');
hudStyleTag.textContent = `
  .hal-header {
    box-sizing: border-box;
    position: fixed;
    top: 20px;
    left: 430px;
    right: 36px;
    z-index: 20;
    padding: 14px 18px;
    font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
  }
  .hal-graph {
    box-sizing: border-box;
    position: fixed;
    left: 20px;
    top: 20px;
    width: 390px;
    z-index: 15;
  }
  @media (max-width: 1024px) {
    .hal-header {
      left: 20px;
      right: 20px;
    }
    .hal-graph {
      top: 174px;
    }
  }
`;
document.head.appendChild(hudStyleTag);

// --- Top Header / Project Overview Card ---
const headerPanel = document.createElement('header');
headerPanel.className = 'hal-header';
Object.assign(headerPanel.style, hudGlassStyle, {
  fontFamily: 'system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif',
});
headerPanel.innerHTML = `
  <div style="display:flex; align-items:flex-start; justify-content:space-between; gap:12px; flex-wrap:wrap;">
    <div>
      <div style="display:flex; align-items:center; gap:8px; margin-bottom:4px;">
        <span style="font-family:ui-monospace,monospace; font-size:10.5px; font-weight:700; letter-spacing:0.12em; color:#38bdf8; text-transform:uppercase; padding:2px 8px; border-radius:999px; background:rgba(56,189,248,0.12); border:1px solid rgba(56,189,248,0.28);">
          HAL_HACK · 3D Digital Twin
        </span>
        <span style="font-family:ui-monospace,monospace; font-size:11px; color:#94a3b8;">
          Helicopter Propulsion Metering
        </span>
      </div>
      <h1 style="margin:0; font-size:18px; font-weight:700; letter-spacing:-0.01em; color:#f8fafc;">
        Bendix RSA Fuel Injection System Simulation
      </h1>
    </div>
    <button id="hal-toggle-guide" type="button" style="font-family:ui-monospace,monospace; font-size:11px; color:#94a3b8; background:rgba(255,255,255,0.04); border:1px solid rgba(148,163,184,0.22); border-radius:999px; padding:4px 10px; cursor:pointer;">
      Hide Details
    </button>
  </div>
  <div id="hal-header-details" style="margin-top:8px;">
    <p style="margin:0 0 10px 0; font-size:12.5px; line-height:1.45; color:#94a3b8;">
      Interactive simulation of airflow, venturi impact pressure, and fuel metering across ground idle to cruise. Click <strong style="color:#e2e8f0;">Engine ON</strong>, drag <strong style="color:#fb923c;">Throttle</strong> &amp; <strong style="color:#2dd4bf;">Mixture</strong> levers, and drag the viewport to orbit.
    </p>
    <div style="display:flex; flex-wrap:wrap; gap:8px 14px; font-family:ui-monospace,monospace; font-size:11px; color:#cbd5e1; border-top:1px solid rgba(148,163,184,0.14); padding-top:8px;">
      <span style="display:inline-flex; align-items:center; gap:6px;"><span style="width:8px;height:8px;border-radius:999px;background:#a78bfa;"></span>Tank Inlet</span>
      <span style="display:inline-flex; align-items:center; gap:6px;"><span style="width:8px;height:8px;border-radius:999px;background:#38bdf8;"></span>Unmetered Fuel</span>
      <span style="display:inline-flex; align-items:center; gap:6px;"><span style="width:8px;height:8px;border-radius:999px;background:#fb7185;"></span>Metered Fuel</span>
      <span style="display:inline-flex; align-items:center; gap:6px;"><span style="width:8px;height:8px;border-radius:999px;background:#2dd4bf;"></span>Impact Air</span>
      <span style="display:inline-flex; align-items:center; gap:6px;"><span style="width:8px;height:8px;border-radius:999px;background:#fb923c;"></span>Fuel Outlet</span>
    </div>
  </div>
`;
document.body.appendChild(headerPanel);

const toggleGuideBtn = document.getElementById('hal-toggle-guide');
const headerDetails = document.getElementById('hal-header-details');
if (toggleGuideBtn && headerDetails) {
  toggleGuideBtn.addEventListener('click', () => {
    const collapsed = headerDetails.style.display === 'none';
    headerDetails.style.display = collapsed ? 'block' : 'none';
    toggleGuideBtn.textContent = collapsed ? 'Hide Details' : 'Show Details';
  });
}

// --- Container for Both Sliders ---
const controlPanel = document.createElement('div');
controlPanel.style.position = 'fixed';
controlPanel.style.bottom = '110px';
controlPanel.style.right = '36px';
controlPanel.style.display = 'flex';
controlPanel.style.gap = '18px';
controlPanel.style.padding = '18px 20px 72px';
Object.assign(controlPanel.style, hudGlassStyle);
document.body.appendChild(controlPanel);

// --- Throttle Container ---
const throttleContainer = document.createElement('div');
throttleContainer.style.width = '64px';
throttleContainer.style.height = '240px';
throttleContainer.style.border = '1px solid rgba(148, 163, 184, 0.2)';
throttleContainer.style.background = 'linear-gradient(180deg, rgba(15, 23, 42, 0.95), rgba(30, 41, 59, 0.7))';
throttleContainer.style.borderRadius = '12px';
throttleContainer.style.position = 'relative';
throttleContainer.style.display = 'flex';
throttleContainer.style.flexDirection = 'column';
throttleContainer.style.alignItems = 'center';
throttleContainer.style.justifyContent = 'flex-start';
controlPanel.appendChild(throttleContainer);

// --- Throttle Handle ---
const throttleHandle = document.createElement('div');
throttleHandle.style.width = '34px';
throttleHandle.style.height = '26px';
throttleHandle.style.background = 'linear-gradient(135deg, #fb923c, #ea580c)';
throttleHandle.style.border = '1px solid rgba(255, 255, 255, 0.35)';
throttleHandle.style.boxShadow = '0 4px 14px rgba(251, 146, 60, 0.45)';
throttleHandle.style.borderRadius = '7px';
throttleHandle.style.position = 'absolute';
throttleHandle.style.top = '170px';
throttleHandle.style.cursor = 'grab';
throttleContainer.appendChild(throttleHandle);

// --- Throttle % Label ---
const throttleLabel = document.createElement('div');
throttleLabel.textContent = '10%';
throttleLabel.style.color = '#f8fafc';
throttleLabel.style.fontWeight = '600';
throttleLabel.style.textAlign = 'center';
throttleLabel.style.position = 'absolute';
throttleLabel.style.top = '204px';
throttleLabel.style.width = '100%';
throttleLabel.style.fontSize = '13px';
throttleContainer.appendChild(throttleLabel);

// --- Throttle Name Label ---
const throttleName = document.createElement('div');
throttleName.textContent = 'Throttle';
throttleName.style.color = '#94a3b8';
throttleName.style.textAlign = 'center';
throttleName.style.position = 'absolute';
throttleName.style.top = '221px';
throttleName.style.width = '100%';
throttleName.style.fontSize = '11px';
throttleName.style.letterSpacing = '0.04em';
throttleContainer.appendChild(throttleName);

// --- Mixture Container ---
const mixtureContainer = document.createElement('div');
mixtureContainer.style.width = '64px';
mixtureContainer.style.height = '240px';
mixtureContainer.style.border = '1px solid rgba(148, 163, 184, 0.2)';
mixtureContainer.style.background = 'linear-gradient(180deg, rgba(15, 23, 42, 0.95), rgba(30, 41, 59, 0.7))';
mixtureContainer.style.borderRadius = '12px';
mixtureContainer.style.position = 'relative';
mixtureContainer.style.display = 'flex';
mixtureContainer.style.flexDirection = 'column';
mixtureContainer.style.alignItems = 'center';
mixtureContainer.style.justifyContent = 'flex-start';
controlPanel.appendChild(mixtureContainer);

// --- Mixture Handle ---
const mixtureHandle = document.createElement('div');
mixtureHandle.style.width = '34px';
mixtureHandle.style.height = '26px';
mixtureHandle.style.background = 'linear-gradient(135deg, #2dd4bf, #0d9488)';
mixtureHandle.style.border = '1px solid rgba(255, 255, 255, 0.35)';
mixtureHandle.style.boxShadow = '0 4px 14px rgba(45, 212, 191, 0.45)';
mixtureHandle.style.borderRadius = '7px';
mixtureHandle.style.position = 'absolute';
mixtureHandle.style.top = '170px';
mixtureHandle.style.cursor = 'grab';
mixtureContainer.appendChild(mixtureHandle);

// --- Mixture % Label ---
const mixtureLabel = document.createElement('div');
mixtureLabel.textContent = '10%';
mixtureLabel.style.color = '#f8fafc';
mixtureLabel.style.fontWeight = '600';
mixtureLabel.style.textAlign = 'center';
mixtureLabel.style.position = 'absolute';
mixtureLabel.style.top = '204px';
mixtureLabel.style.width = '100%';
mixtureLabel.style.fontSize = '13px';
mixtureContainer.appendChild(mixtureLabel);

// --- Mixture Name Label ---
const mixtureName = document.createElement('div');
mixtureName.textContent = 'Mixture';
mixtureName.style.color = '#94a3b8';
mixtureName.style.textAlign = 'center';
mixtureName.style.position = 'absolute';
mixtureName.style.top = '221px';
mixtureName.style.width = '100%';
mixtureName.style.fontSize = '11px';
mixtureName.style.letterSpacing = '0.04em';
mixtureContainer.appendChild(mixtureName);

// --- Engine Toggle Button ---
const engineButton = document.createElement('button');
engineButton.textContent = 'Engine OFF';
engineButton.style.padding = '10px 18px';
engineButton.style.width = 'calc(100% - 40px)';
engineButton.style.border = '1px solid rgba(148, 163, 184, 0.28)';
engineButton.style.borderRadius = '999px';
engineButton.style.background = '#1e293b';
engineButton.style.color = '#e2e8f0';
engineButton.style.cursor = 'pointer';
engineButton.style.fontSize = '13px';
engineButton.style.fontWeight = '600';
engineButton.style.letterSpacing = '0.04em';
engineButton.style.fontFamily = 'inherit';
engineButton.style.transition = 'all 0.2s ease';
engineButton.style.position = 'absolute';
engineButton.style.bottom = '18px';
engineButton.style.left = '20px';
controlPanel.appendChild(engineButton);

const chamberVariables = {
  chamberA: '0',
  chamberB: 0,
  chamberC: '0',
  chamberD: '0',
  massAirFlow: 0,
  fuelFlowRate: 0,
  elapsedTime: 0,
  totalFuelConsumed: 0,
  height: 0,
  velocity: 0,
};

// --- Graph Panel (Multi-Mode Aerospace Telemetry) ---
const graphPanel = document.createElement('div');
graphPanel.className = 'hal-graph';
graphPanel.style.padding = '14px 16px';
Object.assign(graphPanel.style, hudGlassStyle);
document.body.appendChild(graphPanel);

const graphTopRow = document.createElement('div');
graphTopRow.style.display = 'flex';
graphTopRow.style.alignItems = 'center';
graphTopRow.style.justifyContent = 'space-between';
graphTopRow.style.gap = '8px';
graphTopRow.style.marginBottom = '10px';
graphPanel.appendChild(graphTopRow);

const graphTitle = document.createElement('div');
graphTitle.textContent = 'METERING TELEMETRY';
graphTitle.style.fontWeight = '700';
graphTitle.style.fontSize = '11.5px';
graphTitle.style.letterSpacing = '0.1em';
graphTitle.style.color = '#38bdf8';
graphTopRow.appendChild(graphTitle);

const graphModes = [
  { id: 'fuel_air', label: 'Fuel & Air' },
  { id: 'pressure', label: 'Chamber ΔP' },
  { id: 'flight', label: 'Flight' },
];
let activeGraphMode = 'fuel_air';

const modeBar = document.createElement('div');
modeBar.style.display = 'flex';
modeBar.style.gap = '4px';
modeBar.style.background = 'rgba(7, 11, 20, 0.75)';
modeBar.style.padding = '3px';
modeBar.style.borderRadius = '999px';
modeBar.style.border = '1px solid rgba(148, 163, 184, 0.16)';
graphTopRow.appendChild(modeBar);

const modeButtons = {};
graphModes.forEach((m) => {
  const btn = document.createElement('button');
  btn.type = 'button';
  btn.textContent = m.label;
  btn.style.fontFamily = 'inherit';
  btn.style.fontSize = '10px';
  btn.style.fontWeight = '600';
  btn.style.padding = '3px 8px';
  btn.style.borderRadius = '999px';
  btn.style.border = 'none';
  btn.style.cursor = 'pointer';
  btn.style.transition = 'all 0.15s ease';
  btn.addEventListener('click', () => {
    activeGraphMode = m.id;
    syncModeButtons();
    renderGraph();
  });
  modeButtons[m.id] = btn;
  modeBar.appendChild(btn);
});

function syncModeButtons() {
  graphModes.forEach((m) => {
    const active = m.id === activeGraphMode;
    modeButtons[m.id].style.background = active ? '#38bdf8' : 'transparent';
    modeButtons[m.id].style.color = active ? '#06121f' : '#94a3b8';
  });
}
syncModeButtons();

const graphReadout = document.createElement('div');
graphReadout.style.display = 'flex';
graphReadout.style.justifyContent = 'space-between';
graphReadout.style.alignItems = 'center';
graphReadout.style.gap = '8px';
graphReadout.style.marginBottom = '8px';
graphReadout.style.fontSize = '11px';
graphReadout.style.color = '#cbd5e1';
graphPanel.appendChild(graphReadout);

// Create crisp HiDPI canvas for the telemetry chart
const canvas = document.createElement('canvas');
const canvasCssW = 356;
const canvasCssH = 200;
const dpr = Math.min(window.devicePixelRatio || 1, 2);
canvas.width = canvasCssW * dpr;
canvas.height = canvasCssH * dpr;
canvas.style.width = `${canvasCssW}px`;
canvas.style.height = `${canvasCssH}px`;
canvas.style.background = 'rgba(7, 11, 20, 0.88)';
canvas.style.border = '1px solid rgba(148, 163, 184, 0.16)';
canvas.style.borderRadius = '10px';
canvas.style.display = 'block';
graphPanel.appendChild(canvas);

const ctx = canvas.getContext('2d');
ctx.scale(dpr, dpr);

// Rolling 15s telemetry buffer (~120 samples at 125ms)
let graphData = [];
const maxDataPoints = 120;
let lastSampleMs = 0;

function getFlightPhase(height, velocity) {
  if (height === 0) return 'Ground Idle';
  if (height > 0 && height <= 500) return 'Takeoff Roll';
  if (velocity < 0 && height > 500) return 'Descent';
  if (height > 500 && height < maxHeight) return 'Climb';
  return 'Cruise';
}

function updateGraph() {
  const now = performance.now();
  if (graphData.length === 0 || now - lastSampleMs >= 125) {
    lastSampleMs = now;
    graphData.push({
      fuelFlow: chamberVariables.fuelFlowRate,
      airFlow: chamberVariables.massAirFlow,
      pImpact: Number(chamberVariables.chamberB) || 0,
      pVenturi: Number(chamberVariables.chamberA) || 0,
      height: chamberVariables.height,
      velocity: chamberVariables.velocity,
    });
    if (graphData.length > maxDataPoints) {
      graphData.shift();
    }
  }
  renderGraph();
}

function drawSeries(values, minVal, maxVal, color, fillAlpha, plot) {
  if (values.length < 2) return;
  const range = Math.max(maxVal - minVal, 1e-4);
  const pts = values.map((v, idx) => ({
    x: plot.left + (idx / (maxDataPoints - 1)) * plot.w,
    y: plot.top + plot.h - ((v - minVal) / range) * plot.h,
  }));
  // Shift points right-aligned to the live edge when buffer isn't full yet
  const offset = ((maxDataPoints - values.length) / (maxDataPoints - 1)) * plot.w;
  for (const pt of pts) pt.x += offset;

  if (fillAlpha > 0) {
    const grad = ctx.createLinearGradient(0, plot.top, 0, plot.top + plot.h);
    grad.addColorStop(0, `${color}${Math.round(fillAlpha * 255).toString(16).padStart(2, '0')}`);
    grad.addColorStop(1, `${color}00`);
    ctx.beginPath();
    ctx.moveTo(pts[0].x, plot.top + plot.h);
    for (const pt of pts) ctx.lineTo(pt.x, pt.y);
    ctx.lineTo(pts[pts.length - 1].x, plot.top + plot.h);
    ctx.closePath();
    ctx.fillStyle = grad;
    ctx.fill();
  }

  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.lineJoin = 'round';
  ctx.beginPath();
  pts.forEach((pt, i) => {
    if (i === 0) ctx.moveTo(pt.x, pt.y);
    else ctx.lineTo(pt.x, pt.y);
  });
  ctx.stroke();

  const last = pts[pts.length - 1];
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(last.x, last.y, 4, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = '#070b14';
  ctx.lineWidth = 1.5;
  ctx.stroke();
}

function renderGraph() {
  const W = canvasCssW;
  const H = canvasCssH;
  const plot = { left: 44, right: 44, top: 18, bottom: 24, w: W - 88, h: H - 42 };

  ctx.clearRect(0, 0, W, H);

  // Subtle coordinate grid
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.11)';
  ctx.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const y = plot.top + (plot.h / 4) * i;
    ctx.beginPath();
    ctx.moveTo(plot.left, y);
    ctx.lineTo(plot.left + plot.w, y);
    ctx.stroke();
  }
  for (let i = 0; i <= 6; i++) {
    const x = plot.left + (plot.w / 6) * i;
    ctx.beginPath();
    ctx.moveTo(x, plot.top);
    ctx.lineTo(x, plot.top + plot.h);
    ctx.stroke();
  }

  // Bottom x-axis baseline & time markers
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.25)';
  ctx.beginPath();
  ctx.moveTo(plot.left, plot.top + plot.h);
  ctx.lineTo(plot.left + plot.w, plot.top + plot.h);
  ctx.stroke();

  ctx.fillStyle = '#64748b';
  ctx.font = '10px ui-monospace, monospace';
  ctx.textAlign = 'left';
  ctx.fillText('-15s', plot.left, H - 7);
  ctx.textAlign = 'center';
  ctx.fillText('Rolling Window', plot.left + plot.w / 2, H - 7);
  ctx.textAlign = 'right';
  ctx.fillText('Live', plot.left + plot.w, H - 7);

  let leftVals = [];
  let rightVals = [];
  let leftColor = '#fb923c';
  let rightColor = '#2dd4bf';
  let leftMax = 50;
  let rightMax = 50;
  let leftUnit = '';
  let rightUnit = '';

  if (activeGraphMode === 'fuel_air') {
    leftVals = graphData.map((d) => d.fuelFlow);
    rightVals = graphData.map((d) => d.airFlow);
    leftColor = '#fb923c';
    rightColor = '#2dd4bf';
    leftMax = Math.max(40, ...leftVals) * 1.2;
    rightMax = Math.max(30, ...rightVals) * 1.2;
    leftUnit = 'kg/s';
    rightUnit = 'kg/s';
    const curFuel = chamberVariables.fuelFlowRate.toFixed(1);
    const curAir = chamberVariables.massAirFlow.toFixed(1);
    const afr =
      chamberVariables.fuelFlowRate > 0
        ? (chamberVariables.massAirFlow / chamberVariables.fuelFlowRate).toFixed(2)
        : '—';
    graphReadout.innerHTML = `
      <span style="display:inline-flex;align-items:center;gap:5px;"><span style="width:7px;height:7px;border-radius:999px;background:#fb923c;"></span>Fuel <strong>${curFuel}</strong></span>
      <span style="display:inline-flex;align-items:center;gap:5px;"><span style="width:7px;height:7px;border-radius:999px;background:#2dd4bf;"></span>Air <strong>${curAir}</strong></span>
      <span style="color:#94a3b8;">A/F <strong style="color:#e2e8f0;">${afr}</strong></span>
    `;
  } else if (activeGraphMode === 'pressure') {
    leftVals = graphData.map((d) => d.pImpact);
    rightVals = graphData.map((d) => d.pVenturi);
    leftColor = '#38bdf8';
    rightColor = '#a78bfa';
    const sharedPeak = Math.max(25, ...leftVals, ...rightVals) * 1.2;
    leftMax = sharedPeak;
    rightMax = sharedPeak;
    leftUnit = 'kPa';
    rightUnit = 'kPa';
    const pB = Number(chamberVariables.chamberB) || 0;
    const pA = Number(chamberVariables.chamberA) || 0;
    const dP = Math.max(0, pB - pA).toFixed(2);
    graphReadout.innerHTML = `
      <span style="display:inline-flex;align-items:center;gap:5px;"><span style="width:7px;height:7px;border-radius:999px;background:#38bdf8;"></span>Impact <strong>${pB.toFixed(1)}</strong></span>
      <span style="display:inline-flex;align-items:center;gap:5px;"><span style="width:7px;height:7px;border-radius:999px;background:#a78bfa;"></span>Venturi <strong>${pA.toFixed(1)}</strong></span>
      <span style="color:#94a3b8;">ΔP <strong style="color:#e2e8f0;">${dP} kPa</strong></span>
    `;
  } else {
    leftVals = graphData.map((d) => d.height);
    rightVals = graphData.map((d) => d.velocity);
    leftColor = '#34d399';
    rightColor = '#f472b6';
    leftMax = Math.max(500, ...leftVals) * 1.15;
    rightMax = Math.max(120, ...rightVals) * 1.2;
    leftUnit = 'm';
    rightUnit = 'm/s';
    graphReadout.innerHTML = `
      <span style="display:inline-flex;align-items:center;gap:5px;"><span style="width:7px;height:7px;border-radius:999px;background:#34d399;"></span>Alt <strong>${chamberVariables.height.toFixed(0)}m</strong></span>
      <span style="display:inline-flex;align-items:center;gap:5px;"><span style="width:7px;height:7px;border-radius:999px;background:#f472b6;"></span>Spd <strong>${chamberVariables.velocity.toFixed(0)}m/s</strong></span>
      <span style="color:#34d399;"><strong>${getFlightPhase(chamberVariables.height, chamberVariables.velocity)}</strong></span>
    `;
  }

  // Axis scale labels
  ctx.font = '9.5px ui-monospace, monospace';
  ctx.textAlign = 'right';
  ctx.fillStyle = leftColor;
  ctx.fillText(`${Math.round(leftMax)}`, plot.left - 5, plot.top + 8);
  ctx.fillText(`${Math.round(leftMax / 2)}`, plot.left - 5, plot.top + plot.h / 2 + 3);
  ctx.fillText(`0 ${leftUnit}`, plot.left - 5, plot.top + plot.h);

  ctx.textAlign = 'left';
  ctx.fillStyle = rightColor;
  ctx.fillText(`${Math.round(rightMax)}`, plot.left + plot.w + 5, plot.top + 8);
  ctx.fillText(`${Math.round(rightMax / 2)}`, plot.left + plot.w + 5, plot.top + plot.h / 2 + 3);
  ctx.fillText(`${rightUnit}`, plot.left + plot.w + 5, plot.top + plot.h);

  if (graphData.length < 2) {
    ctx.fillStyle = '#94a3b8';
    ctx.font = '11px ui-monospace, monospace';
    ctx.textAlign = 'center';
    ctx.fillText(
      engineOn ? 'Collecting telemetry samples...' : 'Click Engine ON to stream telemetry',
      plot.left + plot.w / 2,
      plot.top + plot.h / 2
    );
    ctx.textAlign = 'left';
    return;
  }

  drawSeries(rightVals, 0, rightMax, rightColor, 0.14, plot);
  drawSeries(leftVals, 0, leftMax, leftColor, 0.24, plot);
  ctx.textAlign = 'left';
}

renderGraph();


const chamberPanel = document.createElement('div');
chamberPanel.style.boxSizing = 'border-box';
chamberPanel.style.position = 'fixed';
chamberPanel.style.left = '20px';
chamberPanel.style.bottom = '20px';
chamberPanel.style.width = '300px';
chamberPanel.style.padding = '14px 16px';
chamberPanel.style.fontSize = '12.5px';
chamberPanel.style.lineHeight = '1.6';
Object.assign(chamberPanel.style, hudGlassStyle);
document.body.appendChild(chamberPanel);

function updateChamberPanel() {
  const minutes = Math.floor(chamberVariables.elapsedTime / 60);
  const seconds = Math.floor(chamberVariables.elapsedTime % 60);
  const timeString = `${minutes.toString().padStart(2, '0')}:${seconds.toString().padStart(2, '0')}`;
  const flightPhase = getFlightPhase(chamberVariables.height, chamberVariables.velocity);

  chamberPanel.innerHTML = `
    <div style="font-size: 12px; font-weight: 700; letter-spacing: 0.1em; color: #38bdf8; margin-bottom: 10px; text-transform: uppercase;">Simulation Telemetry</div>
    <div style="display:flex; justify-content:space-between;"><span>Flight Phase</span><strong style="color: #34d399;">${flightPhase}</strong></div>
    <div style="display:flex; justify-content:space-between;"><span>Height</span><strong>${chamberVariables.height.toFixed(1)} m</strong></div>
    <div style="display:flex; justify-content:space-between;"><span>Velocity</span><strong>${chamberVariables.velocity.toFixed(1)} m/s</strong></div>
    <div style="display:flex; justify-content:space-between;"><span>Chamber A</span><strong>${chamberVariables.chamberA} kPa</strong></div>
    <div style="display:flex; justify-content:space-between;"><span>Chamber B</span><strong>${chamberVariables.chamberB} kPa</strong></div>
    <div style="display:flex; justify-content:space-between;"><span>Chamber C</span><strong>${chamberVariables.chamberC} kPa</strong></div>
    <div style="display:flex; justify-content:space-between;"><span>Chamber D</span><strong>${chamberVariables.chamberD} kPa</strong></div>
    <div style="display:flex; justify-content:space-between;"><span>Mass Air Flow</span><strong style="color:#2dd4bf;">${chamberVariables.massAirFlow.toFixed(3)} kg/s</strong></div>
    <div style="display:flex; justify-content:space-between;"><span>Fuel Flow Rate</span><strong style="color:#fb923c;">${chamberVariables.fuelFlowRate.toFixed(3)} kg/s</strong></div>
    <div style="display:flex; justify-content:space-between;"><span>Elapsed Time</span><strong>${timeString}</strong></div>
    <div style="display:flex; justify-content:space-between;"><span>Total Fuel</span><strong>${chamberVariables.totalFuelConsumed.toFixed(4)} kg</strong></div>
  `;
}

updateChamberPanel();

engineButton.addEventListener('click', () => {
  engineOn = !engineOn;
  engineButton.textContent = engineOn ? 'Engine ON' : 'Engine OFF';
  engineButton.style.background = engineOn
    ? 'linear-gradient(135deg, #10b981, #059669)'
    : '#1e293b';
  engineButton.style.color = engineOn ? '#042f2e' : '#e2e8f0';
  engineButton.style.borderColor = engineOn
    ? 'rgba(52, 211, 153, 0.6)'
    : 'rgba(148, 163, 184, 0.28)';

  if (engineOn) {
    targetThrottleValue = 10;
    targetMixtureValue = 10;
    if (startTime === null) {
      startTime = Date.now();
      lastUpdateTime = startTime;
    }
  } else {
    targetThrottleValue = 0;
    targetMixtureValue = 0;
    startTime = null;
    elapsedTime = 0;
    totalFuelConsumed = 0;
    height = 0;
    velocity = 0;
    chamberVariables.elapsedTime = 0;
    chamberVariables.totalFuelConsumed = 0;
    chamberVariables.height = 0;
    chamberVariables.velocity = 0;
    chamberVariables.chamberA = '0';
    chamberVariables.chamberB = 0;
    chamberVariables.chamberC = '0';
    chamberVariables.chamberD = '0';
    chamberVariables.massAirFlow = 0;
    chamberVariables.fuelFlowRate = 0;
    graphData = [];
    lastSampleMs = 0;
    renderGraph();
    updateChamberPanel();
  }
});

// --- Drag Logic ---
let isDraggingThrottle = false;
let isDraggingMixture = false;
let startY = 0;

function handleDragStart(e, isThrottle) {
  startY = e.clientY;
  if (isThrottle) {
    isDraggingThrottle = true;
    throttleHandle.style.cursor = 'grabbing';
  } else {
    isDraggingMixture = true;
    mixtureHandle.style.cursor = 'grabbing';
  }
}

function handleDragMove(e) {
  const deltaY = e.clientY - startY;
  startY = e.clientY;

  if (isDraggingThrottle) {
    let top = parseFloat(throttleHandle.style.top);
    top = Math.min(170, Math.max(0, top + deltaY));
    throttleHandle.style.top = `${top}px`;
    throttleValue = Math.round(100 - (top / 170) * 100);
    throttleLabel.textContent = `${throttleValue}%`;
    targetThrottleValue = throttleValue;
    updateThrottle(throttleValue);
  }

  if (isDraggingMixture) {
    let top = parseFloat(mixtureHandle.style.top);
    top = Math.min(170, Math.max(0, top + deltaY));
    mixtureHandle.style.top = `${top}px`;
    mixtureValue = Math.round(100 - (top / 170) * 100);
    mixtureLabel.textContent = `${mixtureValue}%`;
    targetMixtureValue = mixtureValue;
    updateMixture(mixtureValue);
  }
}

function handleDragEnd() {
  isDraggingThrottle = false;
  isDraggingMixture = false;
  throttleHandle.style.cursor = 'grab';
  mixtureHandle.style.cursor = 'grab';
}

// --- Events ---
throttleHandle.addEventListener('mousedown', e => handleDragStart(e, true));
mixtureHandle.addEventListener('mousedown', e => handleDragStart(e, false));
window.addEventListener('mousemove', handleDragMove);
window.addEventListener('mouseup', handleDragEnd);

function updateChamberVariables() {
  if (engineOn) {
    if (throttleValue > 20) {
      height += (throttleValue - 20) * 0.1;
      height = Math.min(height, maxHeight);
    } else if (throttleValue < 20 && height > 0) {
      height -= (20 - throttleValue) * 0.05;
      height = Math.max(height, 0);
    }

    if (height === 0) {
      velocity = 60;
    } else if (height > 0 && height <= 500) {
      velocity = 60 + (throttleValue / 100) * (150 - 60);
    } else if (height > 500 && height < maxHeight) {
      velocity = 150 + (throttleValue / 100) * (250 - 150);
    } else {
      velocity = 250;
    }

    const rho = 1.225 * (1 - height * 0.0001);

    const baseImpactPressure = 130000;
    const altitudeFactor = Math.max(0.3, 1 - height * 0.00005);
    const velocityFactor = Math.pow(velocity / 200, 2);
    const P_impact = baseImpactPressure * altitudeFactor * velocityFactor;

    const dynamicPressure = 0.5 * rho * Math.pow(velocity, 2);
    const P_venturi = P_impact - dynamicPressure;

    const area = 0.2;
    const massAirFlow = rho * area * velocity;

    const AFR = 4.5;
    const fuelBase = (massAirFlow / AFR) * (mixtureValue / 100);
    let fuelFlowRate = fuelBase * (throttleValue);
    fuelFlowRate = Math.max(fuelFlowRate, 10);  // clamp


    // Update chamber readings
    chamberVariables.chamberA = Math.round(P_venturi) / 1000;
    chamberVariables.chamberB = Math.round(P_impact) / 1000;
    chamberVariables.chamberD = Math.round(P_impact * 1.75) / 1000;
    chamberVariables.chamberC = Math.round((P_venturi + P_impact) * 2) / 1000;

    chamberVariables.massAirFlow = massAirFlow;
    chamberVariables.fuelFlowRate = fuelFlowRate;
    chamberVariables.height = height;
    chamberVariables.velocity = velocity;

    chamberVariables.airDensity = rho;
    chamberVariables.impactPressure = P_impact;
    chamberVariables.dynamicPressure = dynamicPressure;

    updateChamberPanel();
    updateGraph();
  }
}


function updateMixture(percent) {
  mixtureValue = percent;
  if (l1Mesh) {
    const maxAngle = THREE.MathUtils.degToRad(30);
    l1Mesh.rotation.z = initialL1RotationZ - maxAngle * (percent / 100);
  }
}

let delayedPipesTimeout = null;
function updateThrottle(percent) {
  const throttleSpeed = 0.1 + (percent / 100) * 1.9;

  [pipe1Mesh, pipe1Mesh_1].forEach(mesh => {
    if (mesh) mesh.material.uniforms.flowSpeed.value = throttleSpeed;
  });

  const combinedFlowSpeed = 0.1 + (throttleValue / 100) * 1.5 + (mixtureValue / 100) * 1.5;

  [outletPipeMesh, pipe3Mesh, pipe3Mesh_1].forEach(mesh => {
    if (mesh) mesh.material.uniforms.flowSpeed.value = combinedFlowSpeed;
  });

  if (throttleMesh) {
    const maxAngle = Math.PI / 2;
    throttleMesh.rotation.z = -maxAngle * (percent / 100);
  }
  if (l2Mesh) {
    const maxL2Angle = THREE.MathUtils.degToRad(15);
    l2Mesh.rotation.y = initialL2RotationY - maxL2Angle * (percent / 100);
  }
  if (c_lever) {
    const maxCAngle = THREE.MathUtils.degToRad(8);
    c_lever.rotation.y = initialCLRotationY + maxCAngle * (percent / 100);
  }
  if (ballLeverMesh && airDiaphragmMesh) {
    const offset = 0.2 * (percent / 100);
    ballLeverMesh.position.z = initialBallLeverPosition.z + offset;
    airDiaphragmMesh.position.z = initialAirDiaphragmPosition.z + offset;
  }
}

let prevAnimTime = 0;
let mainFlowClock = 0;
let mixtureFlowClock = 0;
let inletFlowClock = 0;

function animate(time) {
  const dt = prevAnimTime > 0 ? Math.min(0.05, (time - prevAnimTime) * 0.001) : 0.016;
  prevAnimTime = time;
  currentTime = time * 0.001;

  if (engineOn && startTime !== null) {
    const now = Date.now();
    elapsedTime = (now - startTime) / 1000;

    const deltaTime = (now - lastUpdateTime) / 1000;
    if (deltaTime > 0) {
      const avgFuelFlowRate = (chamberVariables.fuelFlowRate + lastFuelFlowRate) / 2;
      totalFuelConsumed += avgFuelFlowRate * deltaTime;
      lastFuelFlowRate = chamberVariables.fuelFlowRate;
      lastUpdateTime = now;
    }

    chamberVariables.elapsedTime = elapsedTime;
    chamberVariables.totalFuelConsumed = totalFuelConsumed;

    updateChamberVariables();
  }

  // Smoothly animate towards target values
  const lerpFactor = 0.05;
  throttleValue += (targetThrottleValue - throttleValue) * lerpFactor;
  mixtureValue += (targetMixtureValue - mixtureValue) * lerpFactor;

  // Round for UI display
  const throttleRounded = Math.round(throttleValue);
  const mixtureRounded = Math.round(mixtureValue);

  // Update visuals
  throttleLabel.textContent = `${throttleRounded}%`;
  throttleHandle.style.top = `${170 - (throttleValue / 100) * 170}px`;

  mixtureLabel.textContent = `${mixtureRounded}%`;
  mixtureHandle.style.top = `${170 - (mixtureValue / 100) * 170}px`;

  updateThrottle(throttleValue);
  updateMixture(mixtureValue);

  const baseSpeed = engineOn ? (0.4 + (throttleValue / 100) * 2.6) : 0;
  const mixtureBoost = engineOn ? ((mixtureValue / 100) * 2.0) : 0;
  mainFlowClock += dt * baseSpeed;
  mixtureFlowClock += dt * (baseSpeed + mixtureBoost);
  inletFlowClock += dt * (engineOn ? 1.0 : 0.0);

  if (outletPipeMesh) outletPipeMesh.material.uniforms.time.value = mainFlowClock;
  if (pipe1Mesh) pipe1Mesh.material.uniforms.time.value = mainFlowClock;
  if (pipe1Mesh_1) pipe1Mesh_1.material.uniforms.time.value = mainFlowClock;
  if (pipe3Mesh) pipe3Mesh.material.uniforms.time.value = mixtureFlowClock;
  if (pipe3Mesh_1) pipe3Mesh_1.material.uniforms.time.value = mixtureFlowClock;
  if (inletMesh) inletMesh.material.uniforms.time.value = inletFlowClock;
  if (pipe2Mesh) pipe2Mesh.material.uniforms.time.value = mainFlowClock;
  if (pipe4Mesh) pipe4Mesh.material.uniforms.time.value = mainFlowClock;

  requestAnimationFrame(animate);
  controls.update();
  renderer.render(scene, camera);
}

animate();

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});
