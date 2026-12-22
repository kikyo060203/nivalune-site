/**
 * Nivalune — Flagship Interactive 3D Visuomotor & Kinematic Simulation
 * Self-contained vanilla ES module (zero external dependencies).
 * Implements DESIGN_SPEC.md Section 4.2 interface contract.
 */

const DEFAULT_PALETTE = {
  bg: '#080A0E',
  grid: 'rgba(226, 234, 246, 0.07)',
  ink: '#F3F5F8',
  muted: '#8792A4',
  ice: '#7CC4FA',
  amber: '#E6A95C',
  mint: '#63D2A2',
};

const VALID_MODES = new Set(['field', 'trajectory', 'kinematics']);

function clamp(v, min, max) {
  return Math.max(min, Math.min(max, v));
}

function lerp(a, b, t) {
  return a + (b - a) * t;
}

function smoothstep(edge0, edge1, x) {
  const t = clamp((x - edge0) / (edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

function hexToRgba(hex, alpha) {
  if (!hex || typeof hex !== 'string') return `rgba(124, 196, 250, ${alpha})`;
  if (hex.startsWith('rgba') || hex.startsWith('rgb')) {
    const nums = hex.match(/[\d.]+/g);
    if (nums && nums.length >= 3) {
      return `rgba(${nums[0]}, ${nums[1]}, ${nums[2]}, ${alpha})`;
    }
    return hex;
  }
  const clean = hex.replace('#', '');
  const full =
    clean.length === 3
      ? clean
          .split('')
          .map((c) => c + c)
          .join('')
      : clean;
  const int = parseInt(full, 16);
  const r = (int >> 16) & 255;
  const g = (int >> 8) & 255;
  const b = int & 255;
  return `rgba(${r}, ${g}, ${b}, ${alpha})`;
}

/**
 * Deterministic topographic workbench elevation manifold.
 */
function terrainHeight(x, z) {
  const h1 = 0.145 * Math.exp(-((x - 0.25) ** 2 + (z - 0.12) ** 2) / 0.16);
  const h2 = 0.095 * Math.exp(-((x + 0.34) ** 2 + (z - 0.28) ** 2) / 0.2);
  const h3 = 0.085 * Math.exp(-((x - 0.06) ** 2 + (z + 0.38) ** 2) / 0.19);
  const ripple = 0.014 * Math.sin(x * 5.0 + 0.3) * Math.cos(z * 4.6 - 0.2);
  return Math.max(0.008, h1 + h2 + h3 + ripple + 0.018);
}

/**
 * Generate structured 3D spatial perception point cloud + ridge mesh links.
 */
function buildPointCloud() {
  const points = [];
  const meshEdges = [];
  const gridN = 17;
  const span = 0.86;

  // 1. Structured topographic LiDAR lattice (17x17 = 289 pts)
  for (let iz = 0; iz < gridN; iz++) {
    for (let ix = 0; ix < gridN; ix++) {
      const u = ix / (gridN - 1);
      const v = iz / (gridN - 1);
      const x = (u * 2 - 1) * span;
      const z = (v * 2 - 1) * span;
      // Deterministic tiny jitter for realistic structured sensor sampling
      const jx = Math.sin(ix * 12.9898 + iz * 78.233) * 0.014;
      const jz = Math.cos(ix * 45.164 + iz * 27.912) * 0.014;
      const px = x + jx;
      const pz = z + jz;
      const py = terrainHeight(px, pz);
      const radial = Math.hypot(px, pz);
      const idx = points.length;

      points.push({
        x: px,
        y: py,
        z: pz,
        kind: 'terrain',
        baseAlpha: clamp(0.62 - radial * 0.38 + py * 1.4, 0.12, 0.72),
        size: py > 0.09 ? 1.55 : 1.15,
      });

      // Sparse topological mesh edges on elevated foreground terrain ridges
      if (ix > 0 && py > 0.075 && points[idx - 1].y > 0.075) {
        meshEdges.push([idx, idx - 1]);
      }
      if (iz > 0 && py > 0.075 && points[idx - gridN].y > 0.075) {
        meshEdges.push([idx, idx - gridN]);
      }
    }
  }

  // 2. Sculpted 3D workpiece / volumetric feature cluster (~64 pts)
  const rings = 4;
  const perRing = 16;
  const cx = 0.25;
  const cz = 0.12;
  for (let r = 0; r < rings; r++) {
    const phi = ((r + 0.6) / (rings + 0.3)) * Math.PI * 0.72;
    const rad = 0.19 * Math.sin(phi) + 0.03;
    const yOff = 0.15 + 0.13 * Math.cos(phi);
    for (let k = 0; k < perRing; k++) {
      const ang = (k / perRing) * Math.PI * 2 + r * 0.22;
      const px = cx + Math.cos(ang) * rad;
      const pz = cz + Math.sin(ang) * rad * 0.88;
      const py = Math.max(terrainHeight(px, pz) + 0.02, yOff);
      points.push({
        x: px,
        y: py,
        z: pz,
        kind: 'cluster',
        baseAlpha: 0.72,
        size: 1.75,
      });
    }
  }

  return { points, meshEdges };
}

/**
 * Analytical 3-DOF elbow-up inverse kinematics solver for the articulated robotic arm.
 * Base mounted at (-0.54, 0, -0.34).
 */
const ARM_BASE = { x: -0.54, y: 0.0, z: -0.34 };
const SHOULDER_H = 0.17;
const L1 = 0.62;
const L2 = 0.56;
const L3 = 0.15;

function solveIK(eeTarget) {
  const j0 = { x: ARM_BASE.x, y: ARM_BASE.y, z: ARM_BASE.z };
  const j1 = { x: ARM_BASE.x, y: SHOULDER_H, z: ARM_BASE.z };

  const dx = eeTarget.x - j1.x;
  const dy = eeTarget.y - j1.y;
  const dz = eeTarget.z - j1.z;

  const theta1 = Math.atan2(dz, dx);
  const cos1 = Math.cos(theta1);
  const sin1 = Math.sin(theta1);
  const horizTotal = Math.hypot(dx, dz);

  // Position wrist J3 stepped back slightly horizontally & slightly above EE for natural grasp approach
  const wristR = Math.max(0.14, horizTotal - L3 * 0.86);
  const wristY = dy + L3 * 0.48;

  const minReach = Math.abs(L1 - L2) + 0.06;
  const maxReach = L1 + L2 - 0.02;
  const dist = clamp(Math.hypot(wristR, wristY), minReach, maxReach);

  const cosElbow = clamp((L1 * L1 + L2 * L2 - dist * dist) / (2 * L1 * L2), -1, 1);
  const elbowInner = Math.acos(cosElbow);
  const theta3 = -(Math.PI - elbowInner);

  const alpha = Math.atan2(wristY, wristR);
  const cosShoulderOff = clamp((L1 * L1 + dist * dist - L2 * L2) / (2 * L1 * dist), -1, 1);
  const theta2 = alpha + Math.acos(cosShoulderOff);

  // Reconstruct 3D joint positions
  const r2 = L1 * Math.cos(theta2);
  const y2 = j1.y + L1 * Math.sin(theta2);
  const j2 = {
    x: j1.x + r2 * cos1,
    y: Math.max(0.05, y2),
    z: j1.z + r2 * sin1,
  };

  const sumAngle = theta2 + theta3;
  const r3 = r2 + L2 * Math.cos(sumAngle);
  const y3 = y2 + L2 * Math.sin(sumAngle);
  const j3 = {
    x: j1.x + r3 * cos1,
    y: Math.max(0.05, y3),
    z: j1.z + r3 * sin1,
  };

  // End-effector tip extends from J3 toward eeTarget by L3
  const wdx = eeTarget.x - j3.x;
  const wdy = eeTarget.y - j3.y;
  const wdz = eeTarget.z - j3.z;
  const wLen = Math.hypot(wdx, wdy, wdz) || 1;
  const tipScale = Math.min(L3, wLen);
  const j4 = {
    x: j3.x + (wdx / wLen) * tipScale,
    y: Math.max(0.03, j3.y + (wdy / wLen) * tipScale),
    z: j3.z + (wdz / wLen) * tipScale,
  };

  const radToDeg = 180 / Math.PI;
  return {
    joints: [j0, j1, j2, j3, j4],
    theta1,
    theta2,
    theta3,
    jointsDeg: [
      Math.round(theta1 * radToDeg * 10) / 10,
      Math.round(theta2 * radToDeg * 10) / 10,
      Math.round(theta3 * radToDeg * 10) / 10,
    ],
  };
}

/**
 * Evaluate cubic Bezier point at u in [0, 1].
 */
function cubicBezier3D(p0, p1, p2, p3, u) {
  const m = 1 - u;
  const m2 = m * m;
  const u2 = u * u;
  const b0 = m2 * m;
  const b1 = 3 * m2 * u;
  const b2 = 3 * m * u2;
  const b3 = u2 * u;
  return {
    x: b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
    y: b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y,
    z: b0 * p0.z + b1 * p1.z + b2 * p2.z + b3 * p3.z,
  };
}

/**
 * Initialize flagship 3D visuomotor perception & kinematic trajectory visualization.
 */
export function initHeroViz(container, options = {}) {
  if (!container) {
    return {
      setMode() {},
      triggerOcclusion() {},
      reset() {},
      destroy() {},
    };
  }

  const palette = { ...DEFAULT_PALETTE, ...(options.palette || {}) };
  const reducedMotion =
    typeof options.reducedMotion === 'boolean'
      ? options.reducedMotion
      : Boolean(window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches);

  const onTelemetry = typeof options.onTelemetry === 'function' ? options.onTelemetry : null;
  const onStateChange = typeof options.onStateChange === 'function' ? options.onStateChange : null;

  // Create and mount canvas cleanly inside container (decoupled from intrinsic height)
  if (typeof window.getComputedStyle === 'function' && window.getComputedStyle(container).position === 'static') {
    container.style.position = 'relative';
  }
  const canvas = document.createElement('canvas');
  canvas.style.position = 'absolute';
  canvas.style.inset = '0';
  canvas.style.display = 'block';
  canvas.style.width = '100%';
  canvas.style.height = '100%';
  canvas.style.touchAction = 'pan-y';
  canvas.style.cursor = 'crosshair';
  container.innerHTML = '';
  container.appendChild(canvas);

  const ctx = canvas.getContext('2d');
  if (!ctx) {
    return {
      setMode() {},
      triggerOcclusion() {},
      reset() {},
      destroy() {},
    };
  }

  const { points, meshEdges } = buildPointCloud();

  // Viewport dimensions
  let width = 600;
  let height = 440;
  let dpr = 1;

  // Simulation state
  let mode = 'field';
  let simState = 'LOCKED'; // 'LOCKED' | 'OCCLUDED' | 'RECOVERING'
  let elapsed = 0;
  let lastFrameMs = 0;
  let lastTelemetryMs = 0;
  let rafId = null;
  let isVisible = true;
  let isDestroyed = false;

  // Smooth mode emphasis weights for fluid mechanical transitions
  const weights = {
    field: 1,
    trajectory: 0,
    kinematics: 0,
  };

  // Occlusion simulation state (~3.2s cycle)
  const OCCLUDE_DURATION = 3.2;
  const OCCLUDE_SPLIT = 1.5;
  let occludeActive = false;
  let occludeElapsed = 0;
  let recoveryPulse = 0; // 0..1 mint pulse on return to LOCKED
  let reducedTimers = [];

  // Pointer interaction state
  let pointerInside = false;
  let pointerNormX = 0;
  let pointerNormY = 0;
  let pointerParallaxX = 0;
  let pointerParallaxY = 0;
  let pointerTarget = null;
  let pointerLastMoveSec = -10;
  let pointerDownPos = null;

  // 3D world entities initialized in a balanced golden-ratio pose for immediate frame-0 impact
  const targetPos = { x: 0.34, y: 0.35, z: 0.18 };
  const estPos = { x: 0.34, y: 0.35, z: 0.18 };
  const eePos = { x: 0.04, y: 0.43, z: 0.01 };
  let covarianceRadius = 0.0;
  let confidence = 0.97;
  let residualMm = 1.2;
  let lastIK = solveIK(eePos);

  // Camera state
  const camTarget = { x: 0.04, y: 0.12, z: -0.02 };
  let camState = null;

  function computeCamera(timeSec) {
    const idleDrift = reducedMotion ? 0 : Math.sin(timeSec * 0.24) * 0.055;
    const yaw = -0.58 + idleDrift + pointerParallaxX * 0.11;
    const pitch = clamp(0.46 + pointerParallaxY * 0.06, 0.28, 0.68);
    const dist = width < 480 ? 3.22 : 2.98;

    const cp = Math.cos(pitch);
    const sp = Math.sin(pitch);
    const cy = Math.cos(yaw);
    const sy = Math.sin(yaw);

    const pos = {
      x: camTarget.x + dist * cp * sy,
      y: camTarget.y + dist * sp,
      z: camTarget.z + dist * cp * cy,
    };

    // Forward vector from camera to camTarget
    let fx = camTarget.x - pos.x;
    let fy = camTarget.y - pos.y;
    let fz = camTarget.z - pos.z;
    const fLen = Math.hypot(fx, fy, fz) || 1;
    fx /= fLen;
    fy /= fLen;
    fz /= fLen;

    // Right = normalize(forward x worldUp(0,1,0))
    let rx = -fz;
    let ry = 0;
    let rz = fx;
    const rLen = Math.hypot(rx, rz) || 1;
    rx /= rLen;
    rz /= rLen;

    // Up = right x forward
    const ux = ry * fz - rz * fy;
    const uy = rz * fx - rx * fz;
    const uz = rx * fy - ry * fx;

    const focal = Math.min(width, height) * (width < 480 ? 1.15 : height > width * 0.95 ? 1.13 : 1.18);
    const cx = width * 0.475;
    const cyScreen = height * (height > width * 0.95 ? 0.445 : 0.46);

    return { pos, fx, fy, fz, rx, ry, rz, ux, uy, uz, focal, cx, cyScreen };
  }

  function project(x, y, z) {
    const c = camState;
    const dx = x - c.pos.x;
    const dy = y - c.pos.y;
    const dz = z - c.pos.z;

    const vx = dx * c.rx + dy * c.ry + dz * c.rz;
    const vy = dx * c.ux + dy * c.uy + dz * c.uz;
    const vz = dx * c.fx + dy * c.fy + dz * c.fz;

    if (vz <= 0.15) return null;
    const scale = c.focal / vz;
    return {
      sx: c.cx + vx * scale,
      sy: c.cyScreen - vy * scale,
      depth: vz,
      scale,
    };
  }

  /**
   * Unproject 2D canvas coordinates onto horizontal workspace plane y = planeY.
   */
  function unprojectToPlane(sx, sy, planeY) {
    const c = camState;
    if (!c) return null;
    const nx = (sx - c.cx) / c.focal;
    const ny = (c.cyScreen - sy) / c.focal;

    const dirX = c.fx + nx * c.rx + ny * c.ux;
    const dirY = c.fy + nx * c.ry + ny * c.uy;
    const dirZ = c.fz + nx * c.rz + ny * c.uz;

    if (Math.abs(dirY) < 1e-4) return null;
    const t = (planeY - c.pos.y) / dirY;
    if (t <= 0) return null;

    const wx = clamp(c.pos.x + dirX * t, -0.32, 0.66);
    const wz = clamp(c.pos.z + dirZ * t, -0.42, 0.52);
    const wy = clamp(terrainHeight(wx, wz) + 0.21, 0.2, 0.58);
    return { x: wx, y: wy, z: wz };
  }

  function emitStateChange() {
    if (onStateChange) {
      onStateChange({ state: simState, mode });
    }
  }

  function emitTelemetry(force = false) {
    if (!onTelemetry) return;
    const now = performance.now();
    if (!force && now - lastTelemetryMs < 82) return;
    lastTelemetryMs = now;

    onTelemetry({
      target: {
        x: Math.round(estPos.x * 100) / 100,
        y: Math.round(estPos.y * 100) / 100,
        z: Math.round(estPos.z * 100) / 100,
      },
      residualMm: Math.round(residualMm * 10) / 10,
      confidence: Math.round(confidence * 100) / 100,
      state: simState,
      mode,
      jointsDeg: [...lastIK.jointsDeg],
    });
  }

  function setSimState(next) {
    if (simState !== next) {
      simState = next;
      emitStateChange();
    }
  }

  function clearReducedTimers() {
    for (const id of reducedTimers) clearTimeout(id);
    reducedTimers = [];
  }

  function resize() {
    if (isDestroyed) return;
    const rect = container.getBoundingClientRect();
    const nextW = Math.max(240, Math.round(rect.width || container.clientWidth || 600));
    const nextH = Math.max(220, Math.round(rect.height || container.clientHeight || 440));
    const nextDpr = Math.min(window.devicePixelRatio || 1, 2);

    if (nextW !== width || nextH !== height || nextDpr !== dpr || canvas.width === 0) {
      width = nextW;
      height = nextH;
      dpr = nextDpr;
      canvas.width = Math.round(width * dpr);
      canvas.height = Math.round(height * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      renderFrame();
    }
  }

  function stepSimulation(dt) {
    elapsed += dt;

    // Smooth mode transition weights
    const wRate = clamp(dt * 6.5, 0, 1);
    weights.field = lerp(weights.field, mode === 'field' ? 1 : 0, wRate);
    weights.trajectory = lerp(weights.trajectory, mode === 'trajectory' ? 1 : 0, wRate);
    weights.kinematics = lerp(weights.kinematics, mode === 'kinematics' ? 1 : 0, wRate);

    // Pointer parallax smoothing
    const pRate = clamp(dt * 4.2, 0, 1);
    pointerParallaxX = lerp(pointerParallaxX, pointerInside ? pointerNormX : 0, pRate);
    pointerParallaxY = lerp(pointerParallaxY, pointerInside ? pointerNormY : 0, pRate);

    // Autonomous smooth orbital patrol vs pointer guidance
    const patrolPhase = elapsed * 0.46;
    const patrolX = 0.22 + 0.3 * Math.cos(patrolPhase + 0.45);
    const patrolZ = 0.08 + 0.27 * Math.sin(patrolPhase * 1.25 + 0.35);
    const patrolY = terrainHeight(patrolX, patrolZ) + 0.23 + 0.06 * Math.sin(elapsed * 0.85);

    const pointerActive = pointerTarget && elapsed - pointerLastMoveSec < 2.5;
    const desiredX = pointerActive ? pointerTarget.x : patrolX;
    const desiredY = pointerActive ? pointerTarget.y : patrolY;
    const desiredZ = pointerActive ? pointerTarget.z : patrolZ;

    const tgtFollow = clamp(dt * (pointerActive ? 5.2 : 2.6), 0, 1);
    targetPos.x = lerp(targetPos.x, desiredX, tgtFollow);
    targetPos.y = lerp(targetPos.y, desiredY, tgtFollow);
    targetPos.z = lerp(targetPos.z, desiredZ, tgtFollow);

    // Occlusion & recovery state machine
    let occPhase = 0; // 0..1 intensity of occlusion perturbation
    if (occludeActive) {
      occludeElapsed += dt;
      if (occludeElapsed < OCCLUDE_SPLIT) {
        setSimState('OCCLUDED');
        occPhase = smoothstep(0, 0.35, occludeElapsed);
        // Perturbed visual estimate drifts under occlusion
        const driftX = Math.sin(occludeElapsed * 3.1) * 0.045 * occPhase;
        const driftY = Math.cos(occludeElapsed * 2.5) * 0.032 * occPhase + 0.03 * occPhase;
        const driftZ = Math.cos(occludeElapsed * 2.8) * 0.04 * occPhase;
        estPos.x = lerp(estPos.x, targetPos.x + driftX, clamp(dt * 4.5, 0, 1));
        estPos.y = lerp(estPos.y, targetPos.y + driftY, clamp(dt * 4.5, 0, 1));
        estPos.z = lerp(estPos.z, targetPos.z + driftZ, clamp(dt * 4.5, 0, 1));

        covarianceRadius = lerp(covarianceRadius, 0.195 * occPhase, clamp(dt * 4.8, 0, 1));
        confidence = lerp(confidence, 0.42 + 0.05 * Math.sin(occludeElapsed * 4.2), clamp(dt * 5.0, 0, 1));
      } else if (occludeElapsed < OCCLUDE_DURATION) {
        setSimState('RECOVERING');
        const recT = (occludeElapsed - OCCLUDE_SPLIT) / (OCCLUDE_DURATION - OCCLUDE_SPLIT);
        const recSmooth = smoothstep(0, 1, recT);
        estPos.x = lerp(estPos.x, targetPos.x, clamp(dt * (4.5 + recSmooth * 7), 0, 1));
        estPos.y = lerp(estPos.y, targetPos.y, clamp(dt * (4.5 + recSmooth * 7), 0, 1));
        estPos.z = lerp(estPos.z, targetPos.z, clamp(dt * (4.5 + recSmooth * 7), 0, 1));

        covarianceRadius = lerp(covarianceRadius, 0.02 * (1 - recSmooth), clamp(dt * 5.2, 0, 1));
        confidence = lerp(confidence, 0.52 + 0.45 * recSmooth, clamp(dt * 5.5, 0, 1));
      } else {
        occludeActive = false;
        occludeElapsed = 0;
        recoveryPulse = 1.0;
        setSimState('LOCKED');
      }
    } else {
      setSimState('LOCKED');
      estPos.x = lerp(estPos.x, targetPos.x, clamp(dt * 9.5, 0, 1));
      estPos.y = lerp(estPos.y, targetPos.y, clamp(dt * 9.5, 0, 1));
      estPos.z = lerp(estPos.z, targetPos.z, clamp(dt * 9.5, 0, 1));
      covarianceRadius = lerp(covarianceRadius, 0, clamp(dt * 6.5, 0, 1));
      const nominalConf = 0.96 + 0.02 * Math.sin(elapsed * 1.4);
      confidence = lerp(confidence, nominalConf, clamp(dt * 5.0, 0, 1));
    }

    if (recoveryPulse > 0) {
      recoveryPulse = Math.max(0, recoveryPulse - dt * 1.15);
    }

    // End-effector maintains a graceful approach standoff vector from the active target
    // so the kinematic arm continuously tracks while keeping the planning spline clearly readable.
    const toTargetX = estPos.x - ARM_BASE.x;
    const toTargetZ = estPos.z - ARM_BASE.z;
    const dirLen = Math.hypot(toTargetX, toTargetZ) || 1;
    const standoff = mode === 'trajectory' ? 0.34 : 0.27;
    const hoverX = estPos.x - (toTargetX / dirLen) * standoff;
    const hoverZ = estPos.z - (toTargetZ / dirLen) * standoff;
    const hoverY = clamp(estPos.y + 0.09 + 0.02 * Math.sin(elapsed * 1.6), 0.22, 0.62);

    const eeRate = clamp(dt * (simState === 'OCCLUDED' ? 1.8 : 3.8), 0, 1);
    eePos.x = lerp(eePos.x, hoverX, eeRate);
    eePos.y = lerp(eePos.y, hoverY, eeRate);
    eePos.z = lerp(eePos.z, hoverZ, eeRate);

    lastIK = solveIK(eePos);

    // Truthfully computed residual error in millimeters from estimation discrepancy + closed-loop lag
    const estErrM = Math.hypot(estPos.x - targetPos.x, estPos.y - targetPos.y, estPos.z - targetPos.z);
    const dynamicLagMm = Math.hypot(hoverX - eePos.x, hoverY - eePos.y, hoverZ - eePos.z) * 14;
    const targetRes = clamp(estErrM * 420 + dynamicLagMm + 0.9, 0.7, 38.5);
    residualMm = lerp(residualMm, targetRes, clamp(dt * 6.5, 0, 1));
  }

  function drawLine3D(a, b, strokeStyle, lineWidth = 1, dash = null) {
    const pa = project(a.x, a.y, a.z);
    const pb = project(b.x, b.y, b.z);
    if (!pa || !pb) return;
    ctx.save();
    ctx.strokeStyle = strokeStyle;
    ctx.lineWidth = lineWidth;
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(pa.sx, pa.sy);
    ctx.lineTo(pb.sx, pb.sy);
    ctx.stroke();
    ctx.restore();
  }

  function drawCircle3D(center, radius, axis, strokeStyle, lineWidth = 1, dash = null, segments = 48) {
    ctx.save();
    ctx.strokeStyle = strokeStyle;
    ctx.lineWidth = lineWidth;
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    let started = false;
    for (let i = 0; i <= segments; i++) {
      const ang = (i / segments) * Math.PI * 2;
      const c = Math.cos(ang) * radius;
      const s = Math.sin(ang) * radius;
      let px = center.x;
      let py = center.y;
      let pz = center.z;
      if (axis === 'xz') {
        px += c;
        pz += s;
      } else if (axis === 'xy') {
        px += c;
        py += s;
      } else {
        py += c;
        pz += s;
      }
      const p = project(px, py, pz);
      if (!p) continue;
      if (!started) {
        ctx.moveTo(p.sx, p.sy);
        started = true;
      } else {
        ctx.lineTo(p.sx, p.sy);
      }
    }
    ctx.stroke();
    ctx.restore();
  }

  function drawBackdrop() {
    ctx.fillStyle = palette.bg;
    ctx.fillRect(0, 0, width, height);

    // Subtle lunar optical bench illumination centered gently over active workspace
    const grad = ctx.createRadialGradient(
      width * 0.56,
      height * 0.4,
      12,
      width * 0.52,
      height * 0.46,
      Math.max(width, height) * 0.76
    );
    grad.addColorStop(0, hexToRgba(palette.ice, 0.065));
    grad.addColorStop(0.55, 'rgba(124, 196, 250, 0.015)');
    grad.addColorStop(1, 'rgba(6, 7, 9, 0.34)');
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, width, height);

    // Subtle precision optical frame registration marks (no bulky text)
    const pad = 16;
    ctx.save();
    ctx.strokeStyle = 'rgba(226, 234, 246, 0.16)';
    ctx.lineWidth = 1;
    const corners = [
      [pad, pad],
      [width - pad, pad],
      [pad, height - pad],
      [width - pad, height - pad],
    ];
    for (const [cx, cy] of corners) {
      ctx.beginPath();
      ctx.moveTo(cx - 4.5, cy);
      ctx.lineTo(cx + 4.5, cy);
      ctx.moveTo(cx, cy - 4.5);
      ctx.lineTo(cx, cy + 4.5);
      ctx.stroke();
    }

    // Microscopic calibrated tick strip along left edge
    ctx.strokeStyle = 'rgba(226, 234, 246, 0.1)';
    const ticks = 9;
    for (let i = 0; i < ticks; i++) {
      const y = height * 0.22 + (i / (ticks - 1)) * height * 0.56;
      const len = i % 4 === 0 ? 7 : 3.5;
      ctx.beginPath();
      ctx.moveTo(pad - 4, y);
      ctx.lineTo(pad - 4 + len, y);
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawWorkspaceGrid() {
    const half = 0.92;
    const divs = 8;
    const step = (half * 2) / divs;

    ctx.save();
    ctx.lineWidth = 1;
    for (let i = 0; i <= divs; i++) {
      const v = -half + i * step;
      const isCenter = i === divs / 2;
      const stroke = isCenter ? 'rgba(226, 234, 246, 0.13)' : palette.grid;
      drawLine3D({ x: v, y: 0, z: -half }, { x: v, y: 0, z: half }, stroke, 1);
      drawLine3D({ x: -half, y: 0, z: v }, { x: half, y: 0, z: v }, stroke, 1);
    }

    // Subtle circular workspace boundary ring on floor
    drawCircle3D({ x: 0, y: 0.002, z: 0 }, 0.84, 'xz', 'rgba(226, 234, 246, 0.085)', 1, [3, 5], 64);

    // Compact XYZ origin tripod at front-left corner of grid
    const orig = { x: -0.84, y: 0.005, z: 0.78 };
    const axisLen = 0.18;
    const axX = { x: orig.x + axisLen, y: orig.y, z: orig.z };
    const axY = { x: orig.x, y: orig.y + axisLen, z: orig.z };
    const axZ = { x: orig.x, y: orig.y, z: orig.z - axisLen };

    drawLine3D(orig, axX, hexToRgba(palette.ice, 0.72), 1.1);
    drawLine3D(orig, axY, hexToRgba(palette.mint, 0.72), 1.1);
    drawLine3D(orig, axZ, hexToRgba(palette.muted, 0.72), 1.1);

    ctx.font = '500 9px "Geist Mono", ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';

    const px = project(axX.x + 0.035, axX.y, axX.z);
    const py = project(axY.x, axY.y + 0.035, axY.z);
    const pz = project(axZ.x, axZ.y, axZ.z - 0.035);
    if (px) {
      ctx.fillStyle = hexToRgba(palette.ice, 0.85);
      ctx.fillText('X', px.sx, px.sy);
    }
    if (py) {
      ctx.fillStyle = hexToRgba(palette.mint, 0.85);
      ctx.fillText('Y', py.sx, py.sy);
    }
    if (pz) {
      ctx.fillStyle = hexToRgba(palette.muted, 0.85);
      ctx.fillText('Z', pz.sx, pz.sy);
    }
    ctx.restore();
  }

  function drawPointCloud() {
    // Field mode highlights cloud strongly; trajectory & kinematics dim cloud subtly for visual hierarchy
    const cloudScale = 0.42 + weights.field * 0.58 + weights.kinematics * 0.06;
    const scanPos = -1.1 + ((elapsed * 0.55) % 2.4);

    // Project all points once for both sparse ridge mesh and depth-sorted point render
    const projected = new Array(points.length);
    for (let i = 0; i < points.length; i++) {
      const pt = points[i];
      projected[i] = project(pt.x, pt.y, pt.z);
    }

    // Sparse ridge topological mesh filaments
    ctx.save();
    ctx.strokeStyle = hexToRgba(palette.ice, 0.095 * cloudScale);
    ctx.lineWidth = 0.85;
    ctx.beginPath();
    for (let i = 0; i < meshEdges.length; i++) {
      const [a, b] = meshEdges[i];
      const pa = projected[a];
      const pb = projected[b];
      if (!pa || !pb) continue;
      ctx.moveTo(pa.sx, pa.sy);
      ctx.lineTo(pb.sx, pb.sy);
    }
    ctx.stroke();
    ctx.restore();

    // Depth-sorted luminous points (back-to-front)
    const drawList = [];
    for (let i = 0; i < points.length; i++) {
      const p = projected[i];
      if (!p) continue;
      drawList.push({ i, depth: p.depth, sx: p.sx, sy: p.sy, scale: p.scale });
    }
    drawList.sort((a, b) => b.depth - a.depth);

    for (let k = 0; k < drawList.length; k++) {
      const item = drawList[k];
      const pt = points[item.i];

      // LiDAR scan wave illumination
      const waveCoord = pt.x * 0.85 + pt.z * 0.52;
      const scanDist = Math.abs(waveCoord - scanPos);
      const scanBoost = reducedMotion ? 0 : Math.max(0, 1 - scanDist / 0.24);

      // Proximity to active target
      const distTarget = Math.hypot(pt.x - estPos.x, pt.y - estPos.y, pt.z - estPos.z);
      const nearTarget = Math.max(0, 1 - distTarget / 0.34);

      const depthAtten = clamp(1.36 - item.depth * 0.2, 0.3, 1.0);
      const alpha = clamp(
        (pt.baseAlpha * depthAtten * 1.12 + scanBoost * 0.46 + nearTarget * 0.4) * cloudScale,
        0.08,
        0.96
      );
      const radius = clamp(
        pt.size * (item.scale / 215) * (1 + scanBoost * 0.35 + nearTarget * 0.25),
        0.75,
        2.9
      );

      let color;
      if (simState === 'OCCLUDED' && nearTarget > 0.25) {
        color = hexToRgba(palette.amber, alpha);
      } else if (scanBoost > 0.22 || nearTarget > 0.28 || pt.kind === 'cluster') {
        color = hexToRgba(palette.ice, alpha);
      } else {
        color = hexToRgba(palette.ink, alpha * 0.78);
      }

      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(item.sx, item.sy, radius, 0, Math.PI * 2);
      ctx.fill();

      // Delicate optical bloom on strongest scanned/locked keypoints
      if ((scanBoost > 0.65 || nearTarget > 0.72) && cloudScale > 0.6) {
        ctx.fillStyle =
          simState === 'OCCLUDED' && nearTarget > 0.5
            ? hexToRgba(palette.amber, alpha * 0.22)
            : hexToRgba(palette.ice, alpha * 0.22);
        ctx.beginPath();
        ctx.arc(item.sx, item.sy, radius * 2.6, 0, Math.PI * 2);
        ctx.fill();
      }
    }
  }

  function drawWorkspaceEnvelope() {
    if (weights.kinematics < 0.03) return;
    const alpha = weights.kinematics;
    const j1 = lastIK.joints[1];
    const reach = (L1 + L2) * 0.74;

    ctx.save();
    // Horizontal reach ring around base pedestal
    drawCircle3D({ x: j1.x, y: 0.004, z: j1.z }, reach * 0.86, 'xz', hexToRgba(palette.ice, 0.22 * alpha), 1, [4, 4], 64);
    drawCircle3D({ x: j1.x, y: 0.004, z: j1.z }, 0.34, 'xz', hexToRgba(palette.muted, 0.22 * alpha), 1, [2, 4], 40);

    // 3 meridian reach arcs rising from shoulder plane
    const angles = [lastIK.theta1 - 0.55, lastIK.theta1, lastIK.theta1 + 0.55];
    for (let a = 0; a < angles.length; a++) {
      const yaw = angles[a];
      const cy = Math.cos(yaw);
      const sy = Math.sin(yaw);
      ctx.strokeStyle = hexToRgba(a === 1 ? palette.ice : palette.ink, (a === 1 ? 0.24 : 0.1) * alpha);
      ctx.lineWidth = a === 1 ? 1.1 : 0.85;
      ctx.setLineDash([3, 4]);
      ctx.beginPath();
      let started = false;
      for (let i = 0; i <= 26; i++) {
        const pitch = -0.15 + (i / 26) * 1.45;
        const r = reach * Math.cos(pitch);
        const y = j1.y + reach * Math.sin(pitch);
        if (y < 0) continue;
        const p = project(j1.x + r * cy, y, j1.z + r * sy);
        if (!p) continue;
        if (!started) {
          ctx.moveTo(p.sx, p.sy);
          started = true;
        } else {
          ctx.lineTo(p.sx, p.sy);
        }
      }
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawTrajectories() {
    const ee = lastIK.joints[4];
    const goal = estPos;
    const trajEmphasis = 0.55 + weights.trajectory * 0.65;
    const isRecovery = simState === 'RECOVERING';
    const isOccluded = simState === 'OCCLUDED';

    // Lateral perpendicular vector in XZ plane for fanning candidate splines
    const dx = goal.x - ee.x;
    const dz = goal.z - ee.z;
    const len = Math.hypot(dx, dz) || 1;
    const perpX = -dz / len;
    const perpZ = dx / len;

    // 1. Candidate rollout splines (5 in field, 7 prominent in trajectory mode)
    const candidateOffsets = [
      { lat: -0.22, lift: 0.24 },
      { lat: -0.13, lift: 0.17 },
      { lat: -0.06, lift: 0.12 },
      { lat: 0.06, lift: 0.13 },
      { lat: 0.14, lift: 0.2 },
      { lat: 0.23, lift: 0.27 },
    ];

    ctx.save();
    for (let i = 0; i < candidateOffsets.length; i++) {
      const c = candidateOffsets[i];
      const latBoost = isRecovery ? 1.35 : 1.0;
      const p1 = {
        x: lerp(ee.x, goal.x, 0.34) + perpX * c.lat * latBoost,
        y: Math.max(ee.y, goal.y) + c.lift,
        z: lerp(ee.z, goal.z, 0.34) + perpZ * c.lat * latBoost,
      };
      const p2 = {
        x: lerp(ee.x, goal.x, 0.7) + perpX * c.lat * 0.55 * latBoost,
        y: Math.max(ee.y, goal.y) + c.lift * 0.72,
        z: lerp(ee.z, goal.z, 0.7) + perpZ * c.lat * 0.55 * latBoost,
      };

      const candAlpha = (0.1 + weights.trajectory * 0.24) * (1 - Math.abs(c.lat) * 1.4);
      ctx.strokeStyle = isOccluded
        ? hexToRgba(palette.amber, candAlpha * 1.15)
        : hexToRgba(palette.ice, candAlpha);
      ctx.lineWidth = 0.85 + weights.trajectory * 0.35;
      ctx.setLineDash([3, 4]);
      ctx.beginPath();
      let started = false;
      for (let s = 0; s <= 24; s++) {
        const pt = cubicBezier3D(ee, p1, p2, goal, s / 24);
        const pr = project(pt.x, pt.y, pt.z);
        if (!pr) continue;
        if (!started) {
          ctx.moveTo(pr.sx, pr.sy);
          started = true;
        } else {
          ctx.lineTo(pr.sx, pr.sy);
        }
      }
      ctx.stroke();
    }
    ctx.setLineDash([]);

    // 2. Optimal minimum-jerk active spline (detours cleanly around occluder during RECOVERING)
    const detourLat = isRecovery ? 0.22 : 0.0;
    const detourLift = isRecovery ? 0.26 : 0.15;
    const cp1 = {
      x: lerp(ee.x, goal.x, 0.35) + perpX * detourLat,
      y: Math.max(ee.y, goal.y) + detourLift,
      z: lerp(ee.z, goal.z, 0.35) + perpZ * detourLat,
    };
    const cp2 = {
      x: lerp(ee.x, goal.x, 0.72) + perpX * detourLat * 0.6,
      y: Math.max(ee.y, goal.y) + detourLift * 0.65,
      z: lerp(ee.z, goal.z, 0.72) + perpZ * detourLat * 0.6,
    };

    const samples = 36;
    const spline2D = [];
    const floor2D = [];
    for (let s = 0; s <= samples; s++) {
      const u = s / samples;
      const pt = cubicBezier3D(ee, cp1, cp2, goal, u);
      const pr = project(pt.x, pt.y, pt.z);
      const fp = project(pt.x, 0.004, pt.z);
      if (pr) spline2D.push({ ...pr, u });
      if (fp) floor2D.push(fp);
    }

    // Floor ground shadow trace of optimal trajectory
    if (floor2D.length > 1) {
      ctx.strokeStyle = hexToRgba(isOccluded ? palette.amber : palette.ice, 0.14 + weights.trajectory * 0.18);
      ctx.lineWidth = 1;
      ctx.setLineDash([2, 4]);
      ctx.beginPath();
      ctx.moveTo(floor2D[0].sx, floor2D[0].sy);
      for (let i = 1; i < floor2D.length; i++) ctx.lineTo(floor2D[i].sx, floor2D[i].sy);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    if (spline2D.length > 1) {
      const primaryColor = isOccluded ? palette.amber : palette.ice;
      // Soft atmospheric ribbon halo
      ctx.strokeStyle = hexToRgba(primaryColor, 0.2 * trajEmphasis);
      ctx.lineWidth = 5.5 + weights.trajectory * 3.0;
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(spline2D[0].sx, spline2D[0].sy);
      for (let i = 1; i < spline2D.length; i++) ctx.lineTo(spline2D[i].sx, spline2D[i].sy);
      ctx.stroke();

      // Crisp core spline
      ctx.strokeStyle = hexToRgba(primaryColor, 0.92);
      ctx.lineWidth = 1.65 + weights.trajectory * 0.65;
      ctx.beginPath();
      ctx.moveTo(spline2D[0].sx, spline2D[0].sy);
      for (let i = 1; i < spline2D.length; i++) ctx.lineTo(spline2D[i].sx, spline2D[i].sy);
      ctx.stroke();

      // Animated velocity curvature ticks gliding along the optimal trajectory
      const tickCount = weights.trajectory > 0.35 ? 6 : 3;
      for (let k = 0; k < tickCount; k++) {
        const phase = reducedMotion
          ? (k + 1) / (tickCount + 1)
          : ((elapsed * 0.42 + k / tickCount) % 1);
        const idx = clamp(Math.floor(phase * (spline2D.length - 2)), 0, spline2D.length - 2);
        const a = spline2D[idx];
        const b = spline2D[idx + 1];
        const tx = b.sx - a.sx;
        const ty = b.sy - a.sy;
        const tLen = Math.hypot(tx, ty) || 1;
        const nx = -ty / tLen;
        const ny = tx / tLen;
        const tickHalf = 3.2 + weights.trajectory * 3.2;

        ctx.strokeStyle = hexToRgba(palette.ink, 0.65 + weights.trajectory * 0.3);
        ctx.lineWidth = 1.1;
        ctx.beginPath();
        ctx.moveTo(a.sx - nx * tickHalf, a.sy - ny * tickHalf);
        ctx.lineTo(a.sx + nx * tickHalf, a.sy + ny * tickHalf);
        ctx.stroke();

        // Luminous pulse bead on primary trajectory
        ctx.fillStyle = palette.ink;
        ctx.beginPath();
        ctx.arc(a.sx, a.sy, 1.7 + weights.trajectory * 0.6, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    ctx.restore();
  }

  function drawOccluderSlab() {
    if (!occludeActive) return;
    // Slides across optical line of sight during OCCLUDED, clears smoothly during RECOVERING
    let slabVis = 0;
    let slideOffset = 0;
    if (occludeElapsed < OCCLUDE_SPLIT) {
      slabVis = smoothstep(0, 0.25, occludeElapsed);
      slideOffset = (1 - slabVis) * 0.35;
    } else {
      const recT = (occludeElapsed - OCCLUDE_SPLIT) / (OCCLUDE_DURATION - OCCLUDE_SPLIT);
      slabVis = 1 - smoothstep(0, 0.55, recT);
      slideOffset = -smoothstep(0, 0.65, recT) * 0.42;
    }
    if (slabVis <= 0.01) return;

    const midX = lerp(lastIK.joints[4].x, targetPos.x, 0.54) + slideOffset;
    const midZ = lerp(lastIK.joints[4].z, targetPos.z, 0.54) + 0.06;
    const y0 = 0.04;
    const y1 = 0.56;
    const halfW = 0.16;

    const corners3D = [
      { x: midX - halfW * 0.45, y: y0, z: midZ - halfW },
      { x: midX + halfW * 0.45, y: y0, z: midZ + halfW },
      { x: midX + halfW * 0.45, y: y1, z: midZ + halfW },
      { x: midX - halfW * 0.45, y: y1, z: midZ - halfW },
    ];
    const pts = corners3D.map((c) => project(c.x, c.y, c.z));
    if (pts.some((p) => !p)) return;

    ctx.save();
    ctx.fillStyle = hexToRgba(palette.amber, 0.08 * slabVis);
    ctx.strokeStyle = hexToRgba(palette.amber, 0.62 * slabVis);
    ctx.lineWidth = 1.1;
    ctx.beginPath();
    ctx.moveTo(pts[0].sx, pts[0].sy);
    for (let i = 1; i < 4; i++) ctx.lineTo(pts[i].sx, pts[i].sy);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Subtle diagonal occlusion hatch lines inside slab
    ctx.strokeStyle = hexToRgba(palette.amber, 0.24 * slabVis);
    ctx.lineWidth = 0.85;
    for (let k = 1; k <= 5; k++) {
      const t = k / 6;
      const left = project(
        lerp(corners3D[0].x, corners3D[3].x, t),
        lerp(corners3D[0].y, corners3D[3].y, t),
        lerp(corners3D[0].z, corners3D[3].z, t)
      );
      const right = project(
        lerp(corners3D[1].x, corners3D[2].x, t),
        lerp(corners3D[1].y, corners3D[2].y, t),
        lerp(corners3D[1].z, corners3D[2].z, t)
      );
      if (left && right) {
        ctx.beginPath();
        ctx.moveTo(left.sx, left.sy);
        ctx.lineTo(right.sx, right.sy);
        ctx.stroke();
      }
    }
    ctx.restore();
  }

  function drawArticulatedArm() {
    const { joints, theta1, theta2, theta3 } = lastIK;
    const [j0, j1, j2, j3, j4] = joints;
    const kinBoost = weights.kinematics;

    // 1. Ground shadow projections for instant 3D legibility
    ctx.save();
    for (let i = 2; i <= 4; i++) {
      const jt = joints[i];
      drawLine3D(jt, { x: jt.x, y: 0.003, z: jt.z }, 'rgba(226, 234, 246, 0.11)', 0.9, [2, 3]);
      const fp = project(jt.x, 0.003, jt.z);
      if (fp) {
        ctx.fillStyle = 'rgba(226, 234, 246, 0.24)';
        ctx.beginPath();
        ctx.arc(fp.sx, fp.sy, 2, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    // Projected arm silhouette on floor
    drawLine3D({ x: j0.x, y: 0.003, z: j0.z }, { x: j2.x, y: 0.003, z: j2.z }, 'rgba(226, 234, 246, 0.1)', 1);
    drawLine3D({ x: j2.x, y: 0.003, z: j2.z }, { x: j4.x, y: 0.003, z: j4.z }, 'rgba(124, 196, 250, 0.14)', 1);

    // 2. Base pedestal concentric optical bearing rings
    drawCircle3D(j0, 0.12, 'xz', hexToRgba(palette.ink, 0.34 + kinBoost * 0.26), 1.1, null, 36);
    drawCircle3D(j0, 0.07, 'xz', hexToRgba(palette.ice, 0.45 + kinBoost * 0.35), 1, null, 28);
    drawLine3D(j0, j1, hexToRgba(palette.ink, 0.8), 2.2);

    // 3. Helper to render dual-rail precision CAD link
    function drawStrut(a, b, spreadPx, spineColor, railAlpha, spineWidth) {
      const pa = project(a.x, a.y, a.z);
      const pb = project(b.x, b.y, b.z);
      if (!pa || !pb) return;
      const vx = pb.sx - pa.sx;
      const vy = pb.sy - pa.sy;
      const vLen = Math.hypot(vx, vy) || 1;
      const nx = (-vy / vLen) * spreadPx;
      const ny = (vx / vLen) * spreadPx;

      // Subtle translucent mechanical body
      ctx.fillStyle = 'rgba(17, 20, 27, 0.65)';
      ctx.beginPath();
      ctx.moveTo(pa.sx + nx, pa.sy + ny);
      ctx.lineTo(pb.sx + nx * 0.78, pb.sy + ny * 0.78);
      ctx.lineTo(pb.sx - nx * 0.78, pb.sy - ny * 0.78);
      ctx.lineTo(pa.sx - nx, pa.sy - ny);
      ctx.closePath();
      ctx.fill();

      // Parallel CAD rail hairlines
      ctx.strokeStyle = hexToRgba(palette.ink, railAlpha);
      ctx.lineWidth = 0.9;
      ctx.beginPath();
      ctx.moveTo(pa.sx + nx, pa.sy + ny);
      ctx.lineTo(pb.sx + nx * 0.78, pb.sy + ny * 0.78);
      ctx.moveTo(pa.sx - nx, pa.sy - ny);
      ctx.lineTo(pb.sx - nx * 0.78, pb.sy - ny * 0.78);
      ctx.stroke();

      // Primary illuminated spine
      ctx.strokeStyle = spineColor;
      ctx.lineWidth = spineWidth;
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(pa.sx, pa.sy);
      ctx.lineTo(pb.sx, pb.sy);
      ctx.stroke();
    }

    drawStrut(j1, j2, 4.2 + kinBoost * 1.4, hexToRgba(palette.ink, 0.94), 0.34 + kinBoost * 0.28, 2.0 + kinBoost * 0.5);
    drawStrut(j2, j3, 3.3 + kinBoost * 1.1, hexToRgba(palette.ink, 0.9), 0.32 + kinBoost * 0.25, 1.75 + kinBoost * 0.4);
    drawStrut(j3, j4, 2.0, hexToRgba(palette.ice, 0.95), 0.42, 1.8);

    // 4. Kinematics mode: 3D joint angle protractor arcs (theta1, theta2, theta3)
    if (kinBoost > 0.04) {
      const cos1 = Math.cos(theta1);
      const sin1 = Math.sin(theta1);

      // theta1 yaw arc on floor plane from +X reference to theta1
      ctx.strokeStyle = hexToRgba(palette.ice, 0.78 * kinBoost);
      ctx.lineWidth = 1.3;
      ctx.beginPath();
      const yawR = 0.2;
      const steps1 = 20;
      for (let i = 0; i <= steps1; i++) {
        const a = (i / steps1) * theta1;
        const p = project(j0.x + Math.cos(a) * yawR, 0.008, j0.z + Math.sin(a) * yawR);
        if (!p) continue;
        if (i === 0) ctx.moveTo(p.sx, p.sy);
        else ctx.lineTo(p.sx, p.sy);
      }
      ctx.stroke();
      drawLine3D(j0, { x: j0.x + yawR * 1.15, y: 0.008, z: j0.z }, hexToRgba(palette.muted, 0.45 * kinBoost), 0.9, [2, 2]);

      // theta2 shoulder pitch arc in arm vertical plane
      const pitchR = 0.19;
      ctx.beginPath();
      for (let i = 0; i <= 18; i++) {
        const a = (i / 18) * theta2;
        const r = Math.cos(a) * pitchR;
        const y = j1.y + Math.sin(a) * pitchR;
        const p = project(j1.x + r * cos1, y, j1.z + r * sin1);
        if (!p) continue;
        if (i === 0) ctx.moveTo(p.sx, p.sy);
        else ctx.lineTo(p.sx, p.sy);
      }
      ctx.stroke();

      // theta3 elbow pitch arc relative to upper arm extension
      const elbowR = 0.16;
      ctx.strokeStyle = hexToRgba(palette.mint, 0.8 * kinBoost);
      ctx.beginPath();
      for (let i = 0; i <= 18; i++) {
        const a = theta2 + (i / 18) * theta3;
        const r = Math.cos(a) * elbowR;
        const y = j2.y + Math.sin(a) * elbowR;
        const p = project(j2.x + r * cos1, y, j2.z + r * sin1);
        if (!p) continue;
        if (i === 0) ctx.moveTo(p.sx, p.sy);
        else ctx.lineTo(p.sx, p.sy);
      }
      ctx.stroke();

      // Microscopic joint indices right next to the arcs
      ctx.font = '500 9px "Geist Mono", ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      const l1 = project(j0.x + Math.cos(theta1 * 0.5) * 0.27, 0.02, j0.z + Math.sin(theta1 * 0.5) * 0.27);
      const l2 = project(j1.x + Math.cos(theta2 * 0.5) * 0.25 * cos1, j1.y + Math.sin(theta2 * 0.5) * 0.25, j1.z + Math.cos(theta2 * 0.5) * 0.25 * sin1);
      const l3 = project(j2.x + Math.cos(theta2 + theta3 * 0.5) * 0.22 * cos1, j2.y + Math.sin(theta2 + theta3 * 0.5) * 0.22, j2.z + Math.cos(theta2 + theta3 * 0.5) * 0.22 * sin1);
      if (l1) {
        ctx.fillStyle = hexToRgba(palette.ice, 0.9 * kinBoost);
        ctx.fillText('θ1', l1.sx, l1.sy);
      }
      if (l2) {
        ctx.fillStyle = hexToRgba(palette.ice, 0.9 * kinBoost);
        ctx.fillText('θ2', l2.sx, l2.sy);
      }
      if (l3) {
        ctx.fillStyle = hexToRgba(palette.mint, 0.9 * kinBoost);
        ctx.fillText('θ3', l3.sx, l3.sy);
      }
    }

    // 5. Precision joint bearings
    const radii = [4.5, 5.2, 4.8, 4.0, 3.2];
    for (let i = 1; i <= 4; i++) {
      const p = project(joints[i].x, joints[i].y, joints[i].z);
      if (!p) continue;
      const r = radii[i] + kinBoost * 0.9;
      ctx.fillStyle = palette.bg;
      ctx.strokeStyle = i === 4 ? palette.ice : palette.ink;
      ctx.lineWidth = i === 4 ? 1.5 : 1.35;
      ctx.beginPath();
      ctx.arc(p.sx, p.sy, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = i === 4 ? palette.ice : hexToRgba(palette.ice, 0.9);
      ctx.beginPath();
      ctx.arc(p.sx, p.sy, i === 4 ? 1.9 : 1.7, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  function drawTargetLockAndCovariance() {
    const isOccluded = simState === 'OCCLUDED';
    const isRecovering = simState === 'RECOVERING';
    const accent = isOccluded ? palette.amber : palette.ice;

    // 1. Vertical plumb drop line & floor reticle
    drawLine3D(estPos, { x: estPos.x, y: 0.004, z: estPos.z }, hexToRgba(accent, 0.34), 1, [2, 3]);
    drawCircle3D({ x: estPos.x, y: 0.004, z: estPos.z }, 0.075 + covarianceRadius * 0.55, 'xz', hexToRgba(accent, 0.42), 1, null, 32);
    drawCircle3D({ x: estPos.x, y: 0.004, z: estPos.z }, 0.025, 'xz', hexToRgba(accent, 0.72), 1, null, 20);

    // 2. 3D Occlusion covariance ellipsoid (visible when covarianceRadius > 0.01)
    if (covarianceRadius > 0.01) {
      const covAlpha = clamp(covarianceRadius / 0.16, 0, 1);
      const covColor = isOccluded ? palette.amber : palette.ice;
      const center2D = project(estPos.x, estPos.y, estPos.z);
      if (center2D) {
        const screenR = clamp(covarianceRadius * center2D.scale, 8, 95);
        const radGrad = ctx.createRadialGradient(center2D.sx, center2D.sy, 2, center2D.sx, center2D.sy, screenR);
        radGrad.addColorStop(0, hexToRgba(covColor, 0.16 * covAlpha));
        radGrad.addColorStop(0.7, hexToRgba(covColor, 0.06 * covAlpha));
        radGrad.addColorStop(1, hexToRgba(covColor, 0));
        ctx.fillStyle = radGrad;
        ctx.beginPath();
        ctx.arc(center2D.sx, center2D.sy, screenR, 0, Math.PI * 2);
        ctx.fill();
      }
      drawCircle3D(estPos, covarianceRadius, 'xz', hexToRgba(covColor, 0.55 * covAlpha), 1, [3, 3], 40);
      drawCircle3D(estPos, covarianceRadius * 0.92, 'xy', hexToRgba(covColor, 0.45 * covAlpha), 1, [3, 3], 40);
      drawCircle3D(estPos, covarianceRadius * 0.92, 'yz', hexToRgba(covColor, 0.45 * covAlpha), 1, [3, 3], 40);
    }

    // 3. Projected 3D corner lock-on bounding box brackets around estPos
    const boxHalf = 0.095 + covarianceRadius * 0.36;
    const armFrac = 0.36;
    const signs = [-1, 1];

    ctx.save();
    for (const sx of signs) {
      for (const sy of signs) {
        for (const sz of signs) {
          const cx = estPos.x + sx * boxHalf;
          const cy = estPos.y + sy * boxHalf;
          const cz = estPos.z + sz * boxHalf;
          const pc = project(cx, cy, cz);
          if (!pc) continue;

          const depthOpacity = clamp(1.38 - pc.depth * 0.25, 0.32, 0.95);
          ctx.strokeStyle = hexToRgba(accent, depthOpacity);
          ctx.lineWidth = depthOpacity > 0.65 ? 1.4 : 1.0;
          ctx.lineCap = 'square';

          const neighbors = [
            { x: cx - sx * boxHalf * 2 * armFrac, y: cy, z: cz },
            { x: cx, y: cy - sy * boxHalf * 2 * armFrac, z: cz },
            { x: cx, y: cy, z: cz - sz * boxHalf * 2 * armFrac },
          ];
          for (const nb of neighbors) {
            const pn = project(nb.x, nb.y, nb.z);
            if (!pn) continue;
            ctx.beginPath();
            ctx.moveTo(pc.sx, pc.sy);
            ctx.lineTo(pn.sx, pn.sy);
            ctx.stroke();
          }
        }
      }
    }

    // 4. Target optical reticle core + confidence ring
    const pt = project(estPos.x, estPos.y, estPos.z);
    if (pt) {
      const confRadius = 11 + (1 - confidence) * 10;
      ctx.strokeStyle = hexToRgba(accent, 0.55);
      ctx.lineWidth = 1.1;
      ctx.beginPath();
      ctx.arc(pt.sx, pt.sy, confRadius, -Math.PI / 2, -Math.PI / 2 + Math.PI * 2 * confidence);
      ctx.stroke();

      // Subtle crosshair ticks
      ctx.strokeStyle = hexToRgba(palette.ink, 0.52);
      ctx.lineWidth = 0.9;
      ctx.beginPath();
      ctx.moveTo(pt.sx - 6, pt.sy);
      ctx.lineTo(pt.sx - 2.5, pt.sy);
      ctx.moveTo(pt.sx + 2.5, pt.sy);
      ctx.lineTo(pt.sx + 6, pt.sy);
      ctx.moveTo(pt.sx, pt.sy - 6);
      ctx.lineTo(pt.sx, pt.sy - 2.5);
      ctx.moveTo(pt.sx, pt.sy + 2.5);
      ctx.lineTo(pt.sx, pt.sy + 6);
      ctx.stroke();

      // Inner lock dot (Nominal Mint when LOCKED, Amber when OCCLUDED, Ice when RECOVERING)
      const coreColor = isOccluded ? palette.amber : isRecovering ? palette.ice : palette.mint;
      ctx.fillStyle = coreColor;
      ctx.beginPath();
      ctx.arc(pt.sx, pt.sy, 2.7, 0, Math.PI * 2);
      ctx.fill();

      // Convergence pulse ring right after recovery finishes
      if (recoveryPulse > 0.01) {
        const pulseR = 12 + (1 - recoveryPulse) * 34;
        ctx.strokeStyle = hexToRgba(palette.mint, recoveryPulse * 0.85);
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.arc(pt.sx, pt.sy, pulseR, 0, Math.PI * 2);
        ctx.stroke();
      }
    }
    ctx.restore();
  }

  function renderFrame() {
    if (isDestroyed || width <= 0 || height <= 0) return;
    camState = computeCamera(elapsed);

    drawBackdrop();
    drawWorkspaceGrid();
    drawWorkspaceEnvelope();
    drawPointCloud();
    drawTrajectories();
    drawOccluderSlab();
    drawArticulatedArm();
    drawTargetLockAndCovariance();
  }

  function tick(nowMs) {
    if (isDestroyed) return;
    if (!isVisible) {
      rafId = null;
      return;
    }

    const dt = lastFrameMs ? clamp((nowMs - lastFrameMs) / 1000, 0.001, 0.05) : 1 / 60;
    lastFrameMs = nowMs;

    stepSimulation(dt);
    renderFrame();
    emitTelemetry(false);

    rafId = window.requestAnimationFrame(tick);
  }

  function startLoop() {
    if (isDestroyed || reducedMotion || !isVisible || rafId !== null) return;
    lastFrameMs = performance.now();
    rafId = window.requestAnimationFrame(tick);
  }

  function stopLoop() {
    if (rafId !== null) {
      window.cancelAnimationFrame(rafId);
      rafId = null;
    }
  }

  // Pointer & click handlers
  function onPointerMove(ev) {
    const rect = canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) return;
    const sx = ev.clientX - rect.left;
    const sy = ev.clientY - rect.top;
    pointerInside = true;
    pointerNormX = clamp((sx / rect.width) * 2 - 1, -1, 1);
    pointerNormY = clamp((sy / rect.height) * 2 - 1, -1, 1);
    pointerLastMoveSec = elapsed;

    if (!camState) camState = computeCamera(elapsed);
    const hit = unprojectToPlane(sx, sy, 0.28);
    if (hit) {
      pointerTarget = hit;
      if (reducedMotion) {
        targetPos.x = hit.x;
        targetPos.y = hit.y;
        targetPos.z = hit.z;
        estPos.x = hit.x;
        estPos.y = hit.y;
        estPos.z = hit.z;
        lastIK = solveIK({
          x: clamp(hit.x - 0.24, -0.35, 0.45),
          y: clamp(hit.y + 0.08, 0.22, 0.6),
          z: clamp(hit.z - 0.12, -0.35, 0.45),
        });
        renderFrame();
        emitTelemetry(true);
      }
    }
  }

  function onPointerLeave() {
    pointerInside = false;
  }

  function onPointerDown(ev) {
    pointerDownPos = { x: ev.clientX, y: ev.clientY };
  }

  function onPointerUp(ev) {
    if (!pointerDownPos) return;
    const dist = Math.hypot(ev.clientX - pointerDownPos.x, ev.clientY - pointerDownPos.y);
    pointerDownPos = null;
    if (dist < 8) {
      controller.triggerOcclusion();
    }
  }

  canvas.addEventListener('pointermove', onPointerMove, { passive: true });
  canvas.addEventListener('pointerleave', onPointerLeave, { passive: true });
  canvas.addEventListener('pointerdown', onPointerDown, { passive: true });
  canvas.addEventListener('pointerup', onPointerUp, { passive: true });

  // ResizeObserver
  let resizeObserver = null;
  if (typeof ResizeObserver !== 'undefined') {
    resizeObserver = new ResizeObserver(() => resize());
    resizeObserver.observe(container);
  }
  window.addEventListener('resize', resize, { passive: true });

  // IntersectionObserver to pause off-screen animation cleanly
  let intersectionObserver = null;
  if (typeof IntersectionObserver !== 'undefined') {
    intersectionObserver = new IntersectionObserver(
      (entries) => {
        const entry = entries[0];
        if (!entry) return;
        isVisible = entry.isIntersecting;
        if (isVisible) startLoop();
        else stopLoop();
      },
      { threshold: 0.05 }
    );
    intersectionObserver.observe(container);
  }

  // Controller API
  const controller = {
    setMode(nextMode) {
      if (!VALID_MODES.has(nextMode) || isDestroyed) return;
      if (mode !== nextMode) {
        mode = nextMode;
        if (reducedMotion) {
          weights.field = mode === 'field' ? 1 : 0;
          weights.trajectory = mode === 'trajectory' ? 1 : 0;
          weights.kinematics = mode === 'kinematics' ? 1 : 0;
          renderFrame();
        }
        emitStateChange();
        emitTelemetry(true);
      }
    },

    triggerOcclusion() {
      if (isDestroyed) return;
      clearReducedTimers();
      occludeActive = true;
      occludeElapsed = 0;
      setSimState('OCCLUDED');

      if (reducedMotion) {
        // Static stepped preview for reduced-motion accessibility
        covarianceRadius = 0.18;
        confidence = 0.44;
        residualMm = 24.6;
        estPos.x = targetPos.x + 0.04;
        estPos.y = targetPos.y + 0.03;
        estPos.z = targetPos.z - 0.03;
        occludeElapsed = 0.8;
        renderFrame();
        emitTelemetry(true);

        reducedTimers.push(
          window.setTimeout(() => {
            if (isDestroyed) return;
            setSimState('RECOVERING');
            occludeElapsed = 2.1;
            covarianceRadius = 0.07;
            confidence = 0.78;
            residualMm = 7.4;
            estPos.x = lerp(estPos.x, targetPos.x, 0.65);
            estPos.y = lerp(estPos.y, targetPos.y, 0.65);
            estPos.z = lerp(estPos.z, targetPos.z, 0.65);
            renderFrame();
            emitTelemetry(true);
          }, 1450),
          window.setTimeout(() => {
            if (isDestroyed) return;
            occludeActive = false;
            occludeElapsed = 0;
            covarianceRadius = 0;
            confidence = 0.97;
            residualMm = 1.2;
            estPos.x = targetPos.x;
            estPos.y = targetPos.y;
            estPos.z = targetPos.z;
            setSimState('LOCKED');
            renderFrame();
            emitTelemetry(true);
          }, 3150)
        );
      } else {
        emitTelemetry(true);
      }
    },

    reset() {
      if (isDestroyed) return;
      clearReducedTimers();
      occludeActive = false;
      occludeElapsed = 0;
      recoveryPulse = 0;
      pointerTarget = null;
      pointerInside = false;
      pointerLastMoveSec = -10;
      const prevMode = mode;
      const prevState = simState;
      mode = 'field';
      simState = 'LOCKED';
      covarianceRadius = 0;
      confidence = 0.97;
      residualMm = 1.2;
      targetPos.x = 0.34;
      targetPos.y = 0.35;
      targetPos.z = 0.18;
      estPos.x = 0.34;
      estPos.y = 0.35;
      estPos.z = 0.18;
      eePos.x = 0.04;
      eePos.y = 0.43;
      eePos.z = 0.01;
      lastIK = solveIK(eePos);
      if (reducedMotion) {
        weights.field = 1;
        weights.trajectory = 0;
        weights.kinematics = 0;
      }
      renderFrame();
      if (prevMode !== mode || prevState !== simState) {
        emitStateChange();
      }
      emitTelemetry(true);
    },

    destroy() {
      if (isDestroyed) return;
      isDestroyed = true;
      stopLoop();
      clearReducedTimers();
      if (resizeObserver) resizeObserver.disconnect();
      if (intersectionObserver) intersectionObserver.disconnect();
      window.removeEventListener('resize', resize);
      canvas.removeEventListener('pointermove', onPointerMove);
      canvas.removeEventListener('pointerleave', onPointerLeave);
      canvas.removeEventListener('pointerdown', onPointerDown);
      canvas.removeEventListener('pointerup', onPointerUp);
      if (canvas.parentNode === container) {
        container.removeChild(canvas);
      }
    },
  };

  // Synchronous initial measurement, first-frame paint, and initial callback emit
  resize();
  emitStateChange();
  emitTelemetry(true);
  startLoop();

  return controller;
}
