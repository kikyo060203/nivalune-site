/**
 * Nivalune — Interactive Closed-Loop Architecture & Telemetry Bus Visualizer
 * Self-contained vanilla ES module (zero external dependencies).
 * Implements DESIGN_SPEC.md Section 4.3 interface contract.
 */

const DEFAULT_PALETTE = {
  bg: '#0B0D11',
  surface: '#11141B',
  border: 'rgba(226, 234, 246, 0.14)',
  ink: '#F3F5F8',
  muted: '#8792A4',
  ice: '#7CC4FA',
  amber: '#E6A95C',
  mint: '#63D2A2',
};

const STAGES = [
  { id: 'perception', index: '01', code: 'PERCEPTION', label: 'Edge Vision', short: 'POSE' },
  { id: 'reasoning', index: '02', code: 'REASONING', label: 'Policy & Plan', short: 'PLAN' },
  { id: 'actuation', index: '03', code: 'ACTUATION', label: 'Closed-Loop Ctrl', short: 'CTRL' },
  { id: 'diagnostics', index: '04', code: 'DIAGNOSTICS', label: 'Trajectory Eval', short: 'EVAL' },
];

const VALID_STAGES = new Set(STAGES.map((s) => s.id));

function clamp(v, min, max) {
  return Math.max(min, Math.min(max, v));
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
 * Sample a point and tangent along a polyline at normalized distance t in [0, 1].
 */
function samplePolyline(pts, t) {
  const segLens = [];
  let total = 0;
  for (let i = 0; i < pts.length - 1; i++) {
    const d = Math.hypot(pts[i + 1].x - pts[i].x, pts[i + 1].y - pts[i].y);
    segLens.push(d);
    total += d;
  }
  if (total <= 1e-6) return { x: pts[0].x, y: pts[0].y, dx: 1, dy: 0 };

  let target = clamp(t, 0, 1) * total;
  for (let i = 0; i < segLens.length; i++) {
    const seg = segLens[i];
    if (target <= seg || i === segLens.length - 1) {
      const frac = seg > 1e-6 ? target / seg : 0;
      const a = pts[i];
      const b = pts[i + 1];
      const dx = (b.x - a.x) / (seg || 1);
      const dy = (b.y - a.y) / (seg || 1);
      return {
        x: a.x + (b.x - a.x) * frac,
        y: a.y + (b.y - a.y) * frac,
        dx,
        dy,
      };
    }
    target -= seg;
  }
  return { x: pts[pts.length - 1].x, y: pts[pts.length - 1].y, dx: 1, dy: 0 };
}

/**
 * Draw rounded rectangle path cleanly.
 */
function roundedRectPath(ctx, x, y, w, h, r) {
  const rad = Math.min(r, w / 2, h / 2);
  ctx.beginPath();
  ctx.moveTo(x + rad, y);
  ctx.lineTo(x + w - rad, y);
  ctx.quadraticCurveTo(x + w, y, x + w, y + rad);
  ctx.lineTo(x + w, y + h - rad);
  ctx.quadraticCurveTo(x + w, y + h, x + w - rad, y + h);
  ctx.lineTo(x + rad, y + h);
  ctx.quadraticCurveTo(x, y + h, x, y + h - rad);
  ctx.lineTo(x, y + rad);
  ctx.quadraticCurveTo(x, y, x + rad, y);
  ctx.closePath();
}

/**
 * Draw a crisp polyline with rounded corners.
 */
function traceRoundedPolyline(ctx, pts, radius = 10) {
  if (pts.length < 2) return;
  ctx.beginPath();
  ctx.moveTo(pts[0].x, pts[0].y);
  for (let i = 1; i < pts.length - 1; i++) {
    const prev = pts[i - 1];
    const curr = pts[i];
    const next = pts[i + 1];
    const d1 = Math.hypot(curr.x - prev.x, curr.y - prev.y);
    const d2 = Math.hypot(next.x - curr.x, next.y - curr.y);
    const r = Math.min(radius, d1 * 0.45, d2 * 0.45);
    const p1x = curr.x - ((curr.x - prev.x) / (d1 || 1)) * r;
    const p1y = curr.y - ((curr.y - prev.y) / (d1 || 1)) * r;
    const p2x = curr.x + ((next.x - curr.x) / (d2 || 1)) * r;
    const p2y = curr.y + ((next.y - curr.y) / (d2 || 1)) * r;
    ctx.lineTo(p1x, p1y);
    ctx.quadraticCurveTo(curr.x, curr.y, p2x, p2y);
  }
  ctx.lineTo(pts[pts.length - 1].x, pts[pts.length - 1].y);
}

/**
 * Initialize interactive closed-loop pipeline schematic visualizer.
 */
export function initLoopViz(container, options = {}) {
  if (!container) {
    return {
      selectStage() {},
      triggerDisturbance() {},
      destroy() {},
    };
  }

  const palette = { ...DEFAULT_PALETTE, ...(options.palette || {}) };
  const reducedMotion =
    typeof options.reducedMotion === 'boolean'
      ? options.reducedMotion
      : Boolean(window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches);

  const onStageSelect = typeof options.onStageSelect === 'function' ? options.onStageSelect : null;
  const onDisturbanceChange = typeof options.onDisturbanceChange === 'function' ? options.onDisturbanceChange : null;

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
  container.innerHTML = '';
  container.appendChild(canvas);

  const ctx = canvas.getContext('2d');
  if (!ctx) {
    return {
      selectStage() {},
      triggerDisturbance() {},
      destroy() {},
    };
  }

  let width = 960;
  let height = 340;
  let dpr = 1;
  let selectedStage = VALID_STAGES.has(options.initialStage) ? options.initialStage : 'perception';
  let hoveredStage = null;

  let elapsed = 0;
  let lastFrameMs = 0;
  let rafId = null;
  let isVisible = true;
  let isDestroyed = false;

  // Disturbance cycle (~4.5s)
  const DISTURB_DURATION = 4.5;
  let disturbActive = false;
  let disturbElapsed = 0;
  let reducedTimers = [];

  // Cached layout geometry for hit-testing & rendering
  let layout = null;

  function computeLayout() {
    const compact = width < 640;
    const nodes = [];
    const forwardTraces = [];
    let returnTraceMain = [];
    let returnTraceReasoning = [];
    let feedbackBadge = { x: width / 2, y: height - 42, text: 'CLOSED-LOOP REFINEMENT // SIM-TO-REAL FEEDBACK' };

    if (!compact) {
      const padX = clamp(width * 0.045, 22, 48);
      const gap = clamp(width * 0.042, 26, 54);
      const nodeW = (width - padX * 2 - gap * 3) / 4;
      const nodeH = clamp(height * 0.45, 132, 154);
      const nodeY = clamp(height * 0.145, 36, 56);

      for (let i = 0; i < 4; i++) {
        const x = padX + i * (nodeW + gap);
        nodes.push({
          ...STAGES[i],
          x,
          y: nodeY,
          w: nodeW,
          h: nodeH,
          cx: x + nodeW / 2,
          cy: nodeY + nodeH / 2,
        });
      }

      // Forward connectors 0->1, 1->2, 2->3
      const busY = nodeY + nodeH * 0.48;
      for (let i = 0; i < 3; i++) {
        const a = nodes[i];
        const b = nodes[i + 1];
        forwardTraces.push({
          from: a.id,
          to: b.id,
          tag: a.short,
          pts: [
            { x: a.x + a.w + 2, y: busY },
            { x: b.x - 4, y: busY },
          ],
          arrowDir: { x: 1, y: 0 },
          tagPos: { x: (a.x + a.w + b.x) / 2, y: busY - 12 },
        });
      }

      // Lower sweeping architectural feedback return rail (04 -> 02 and 04 -> 01)
      const railY = Math.min(height - 34, nodeY + nodeH + clamp(height * 0.23, 56, 76));
      const n0 = nodes[0];
      const n1 = nodes[1];
      const n3 = nodes[3];

      returnTraceMain = [
        { x: n3.cx, y: n3.y + n3.h + 2 },
        { x: n3.cx, y: railY },
        { x: n0.cx, y: railY },
        { x: n0.cx, y: n0.y + n0.h + 5 },
      ];

      returnTraceReasoning = [
        { x: n3.cx, y: n3.y + n3.h + 2 },
        { x: n3.cx, y: railY },
        { x: n1.cx, y: railY },
        { x: n1.cx, y: n1.y + n1.h + 5 },
      ];

      feedbackBadge = {
        x: (n1.cx + n3.cx) / 2,
        y: railY,
        text: width < 780 ? 'SIM-TO-REAL FEEDBACK LOOP' : 'CLOSED-LOOP REFINEMENT // SIM-TO-REAL FEEDBACK',
      };
    } else {
      // Compact 2x2 clockwise ring layout for mobile (< 640px)
      const padX = 14;
      const padY = 16;
      const gapX = 24;
      const gapY = 36;
      const nodeW = (width - padX * 2 - gapX) / 2;
      const nodeH = (height - padY * 2 - gapY) / 2;

      // 01 top-left, 02 top-right, 03 bottom-right, 04 bottom-left
      const coords = [
        { x: padX, y: padY },
        { x: padX + nodeW + gapX, y: padY },
        { x: padX + nodeW + gapX, y: padY + nodeH + gapY },
        { x: padX, y: padY + nodeH + gapY },
      ];

      for (let i = 0; i < 4; i++) {
        const c = coords[i];
        nodes.push({
          ...STAGES[i],
          x: c.x,
          y: c.y,
          w: nodeW,
          h: nodeH,
          cx: c.x + nodeW / 2,
          cy: c.y + nodeH / 2,
        });
      }

      const [n0, n1, n2, n3] = nodes;
      const midY = padY + nodeH + gapY / 2;

      // 01 -> 02 (top horizontal right)
      forwardTraces.push({
        from: n0.id,
        to: n1.id,
        tag: null,
        pts: [
          { x: n0.x + n0.w + 2, y: n0.cy },
          { x: n1.x - 4, y: n1.cy },
        ],
        arrowDir: { x: 1, y: 0 },
      });

      // 02 -> 03 (right vertical down)
      forwardTraces.push({
        from: n1.id,
        to: n2.id,
        tag: null,
        pts: [
          { x: n1.cx, y: n1.y + n1.h + 2 },
          { x: n2.cx, y: n2.y - 4 },
        ],
        arrowDir: { x: 0, y: 1 },
      });

      // 03 -> 04 (bottom horizontal left)
      forwardTraces.push({
        from: n2.id,
        to: n3.id,
        tag: null,
        pts: [
          { x: n2.x - 2, y: n2.cy },
          { x: n3.x + n3.w + 4, y: n3.cy },
        ],
        arrowDir: { x: -1, y: 0 },
      });

      // Return feedback: 04 -> 01 (left vertical up) and branch 04 -> 02 through corridor
      returnTraceMain = [
        { x: n3.cx, y: n3.y - 2 },
        { x: n0.cx, y: n0.y + n0.h + 5 },
      ];

      returnTraceReasoning = [
        { x: n3.cx, y: n3.y - 2 },
        { x: n3.cx, y: midY },
        { x: n1.cx - 24, y: midY },
        { x: n1.cx - 24, y: n1.y + n1.h + 5 },
      ];

      feedbackBadge = {
        x: width / 2,
        y: midY,
        text: 'SIM-TO-REAL LOOP',
      };
    }

    layout = {
      compact,
      nodes,
      forwardTraces,
      returnTraceMain,
      returnTraceReasoning,
      feedbackBadge,
    };
  }

  function resize() {
    if (isDestroyed) return;
    const rect = container.getBoundingClientRect();
    const nextW = Math.max(260, Math.round(rect.width || container.clientWidth || 800));
    const nextH = Math.max(240, Math.round(rect.height || container.clientHeight || 340));
    const nextDpr = Math.min(window.devicePixelRatio || 1, 2);

    if (nextW !== width || nextH !== height || nextDpr !== dpr || canvas.width === 0) {
      width = nextW;
      height = nextH;
      dpr = nextDpr;
      canvas.width = Math.round(width * dpr);
      canvas.height = Math.round(height * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      computeLayout();
      renderFrame();
    }
  }

  /**
   * Compute disturbance visual intensity per stage & bus during the 4.5s cycle.
   */
  function getDisturbanceState() {
    if (!disturbActive) {
      return {
        active: false,
        phase: 'nominal',
        stageAlert: { perception: null, reasoning: null, actuation: null, diagnostics: null },
        forwardAlert: [null, null, null],
        returnMint: 0,
        packetT: 0,
      };
    }

    const t = disturbElapsed;
    const stageAlert = { perception: null, reasoning: null, actuation: null, diagnostics: null };
    const forwardAlert = [null, null, null];
    let returnMint = 0;

    if (t < 1.15) {
      // Phase 1: Anomaly enters 01 Perception and propagates to 02 Reasoning
      stageAlert.perception = 'amber';
      forwardAlert[0] = 'amber';
      if (t > 0.72) stageAlert.reasoning = 'amber';
      return { active: true, phase: 'detect', stageAlert, forwardAlert, returnMint: 0, packetT: clamp(t / 1.15, 0, 1) };
    }
    if (t < 2.25) {
      // Phase 2: Anomaly travels 02 -> 03 -> 04 Diagnostics
      const p = (t - 1.15) / 1.1;
      stageAlert.reasoning = 'amber';
      forwardAlert[1] = 'amber';
      if (p > 0.35) {
        stageAlert.actuation = 'amber';
        forwardAlert[2] = 'amber';
      }
      if (p > 0.65) {
        stageAlert.diagnostics = 'amber';
      }
      return { active: true, phase: 'propagate', stageAlert, forwardAlert, returnMint: 0, packetT: clamp(p, 0, 1) };
    }
    if (t < 3.9) {
      // Phase 3: Diagnostics emits Mint refinement packets returning to 02 & 01
      const p = (t - 2.25) / 1.65;
      stageAlert.diagnostics = 'mint';
      returnMint = clamp(p < 0.85 ? 1 : (1 - p) / 0.15, 0, 1);
      if (p > 0.58) stageAlert.reasoning = 'mint';
      if (p > 0.76) stageAlert.perception = 'mint';
      return { active: true, phase: 'refine', stageAlert, forwardAlert, returnMint, packetT: clamp(p, 0, 1) };
    }
    // Phase 4: Stabilization fade (3.9s .. 4.5s)
    const p = (t - 3.9) / 0.6;
    stageAlert.perception = 'mint';
    stageAlert.reasoning = 'mint';
    return { active: true, phase: 'converged', stageAlert, forwardAlert, returnMint: 1 - p, packetT: clamp(p, 0, 1) };
  }

  function drawArrowHead(tipX, tipY, dirX, dirY, color, size = 5.5) {
    const px = -dirY;
    const py = dirX;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.35;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.beginPath();
    ctx.moveTo(tipX - dirX * size + px * (size * 0.65), tipY - dirY * size + py * (size * 0.65));
    ctx.lineTo(tipX, tipY);
    ctx.lineTo(tipX - dirX * size - px * (size * 0.65), tipY - dirY * size - py * (size * 0.65));
    ctx.stroke();
    ctx.restore();
  }

  function drawPacket(pts, t, color, radius = 3.2) {
    const pos = samplePolyline(pts, t);
    ctx.save();
    ctx.fillStyle = hexToRgba(color, 0.28);
    ctx.beginPath();
    ctx.arc(pos.x, pos.y, radius * 2.4, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(pos.x, pos.y, radius, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = palette.ink;
    ctx.beginPath();
    ctx.arc(pos.x, pos.y, radius * 0.48, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
  }

  function drawBackgroundGrid() {
    ctx.fillStyle = palette.bg;
    ctx.fillRect(0, 0, width, height);

    // Subtle engineering dot/hairline backdrop grid
    const step = layout.compact ? 28 : 36;
    ctx.save();
    ctx.strokeStyle = 'rgba(226, 234, 246, 0.035)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = step; x < width; x += step) {
      ctx.moveTo(x + 0.5, 0);
      ctx.lineTo(x + 0.5, height);
    }
    for (let y = step; y < height; y += step) {
      ctx.moveTo(0, y + 0.5);
      ctx.lineTo(width, y + 0.5);
    }
    ctx.stroke();

    // Corner optical registration crosshairs
    const pad = 12;
    ctx.strokeStyle = 'rgba(226, 234, 246, 0.16)';
    for (const [cx, cy] of [
      [pad, pad],
      [width - pad, pad],
      [pad, height - pad],
      [width - pad, height - pad],
    ]) {
      ctx.beginPath();
      ctx.moveTo(cx - 4, cy);
      ctx.lineTo(cx + 4, cy);
      ctx.moveTo(cx, cy - 4);
      ctx.lineTo(cx, cy + 4);
      ctx.stroke();
    }
    ctx.restore();
  }

  /**
   * Draw bespoke live micro-telemetry glyph inside each stage card.
   */
  function drawNodeGlyph(node, accentColor, isSelected, alertKind) {
    const gx = node.x + 12;
    const gw = node.w - 24;
    const gh = layout.compact ? 34 : 44;
    const gy = node.y + node.h - gh - 11;

    ctx.save();
    // Recessed micro-oscilloscope well
    roundedRectPath(ctx, gx, gy, gw, gh, 2);
    ctx.fillStyle = 'rgba(6, 7, 9, 0.55)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(226, 234, 246, 0.08)';
    ctx.lineWidth = 1;
    ctx.stroke();

    ctx.beginPath();
    ctx.rect(gx + 1, gy + 1, gw - 2, gh - 2);
    ctx.clip();

    const t = reducedMotion ? 1.2 : elapsed;
    const activeAlpha = isSelected || alertKind ? 0.92 : 0.62;

    if (node.id === 'perception') {
      // Mini optical scanline + locked target bounding brackets
      const scanX = gx + ((t * 34) % gw);
      const grad = ctx.createLinearGradient(scanX - 18, 0, scanX + 4, 0);
      grad.addColorStop(0, hexToRgba(accentColor, 0));
      grad.addColorStop(1, hexToRgba(accentColor, 0.24));
      ctx.fillStyle = grad;
      ctx.fillRect(scanX - 18, gy + 1, 22, gh - 2);

      ctx.strokeStyle = hexToRgba(accentColor, 0.72);
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(scanX, gy + 2);
      ctx.lineTo(scanX, gy + gh - 2);
      ctx.stroke();

      // Target box with subtle amber jitter under anomaly
      const jitterX = alertKind === 'amber' && !reducedMotion ? Math.sin(t * 28) * 3.5 : 0;
      const bx = gx + gw * 0.5 + jitterX;
      const by = gy + gh * 0.5;
      const bw = Math.min(26, gw * 0.28);
      const bh = gh * 0.52;

      ctx.strokeStyle = hexToRgba(accentColor, activeAlpha);
      ctx.lineWidth = 1.15;
      // Corner L-brackets
      const c = 5;
      ctx.beginPath();
      ctx.moveTo(bx - bw / 2, by - bh / 2 + c);
      ctx.lineTo(bx - bw / 2, by - bh / 2);
      ctx.lineTo(bx - bw / 2 + c, by - bh / 2);
      ctx.moveTo(bx + bw / 2 - c, by - bh / 2);
      ctx.lineTo(bx + bw / 2, by - bh / 2);
      ctx.lineTo(bx + bw / 2, by - bh / 2 + c);
      ctx.moveTo(bx - bw / 2, by + bh / 2 - c);
      ctx.lineTo(bx - bw / 2, by + bh / 2);
      ctx.lineTo(bx - bw / 2 + c, by + bh / 2);
      ctx.moveTo(bx + bw / 2 - c, by + bh / 2);
      ctx.lineTo(bx + bw / 2, by + bh / 2);
      ctx.lineTo(bx + bw / 2, by + bh / 2 - c);
      ctx.stroke();

      ctx.fillStyle = alertKind === 'amber' ? palette.amber : palette.mint;
      ctx.beginPath();
      ctx.arc(bx, by, 2, 0, Math.PI * 2);
      ctx.fill();
    } else if (node.id === 'reasoning') {
      // Mini branching policy tree with highlighted optimal rollout
      const x0 = gx + gw * 0.14;
      const x1 = gx + gw * 0.5;
      const x2 = gx + gw * 0.86;
      const ym = gy + gh * 0.5;
      const spread1 = gh * 0.28;
      const spread2 = gh * 0.34;

      const edges = [
        [x0, ym, x1, ym - spread1, false],
        [x0, ym, x1, ym + spread1, true],
        [x1, ym - spread1, x2, ym - spread2, false],
        [x1, ym - spread1, x2, ym - 4, false],
        [x1, ym + spread1, x2, ym + 5, true],
        [x1, ym + spread1, x2, ym + spread2, false],
      ];

      for (const [ax, ay, bx, by, isOpt] of edges) {
        const useOpt = alertKind === 'amber' ? !isOpt : isOpt;
        ctx.strokeStyle = useOpt ? hexToRgba(accentColor, activeAlpha) : 'rgba(226, 234, 246, 0.16)';
        ctx.lineWidth = useOpt ? 1.4 : 0.9;
        ctx.beginPath();
        ctx.moveTo(ax, ay);
        ctx.lineTo(bx, by);
        ctx.stroke();
      }

      const nodesPts = [
        [x0, ym, true],
        [x1, ym - spread1, alertKind === 'amber'],
        [x1, ym + spread1, alertKind !== 'amber'],
        [x2, ym - spread2, false],
        [x2, ym - 4, alertKind === 'amber'],
        [x2, ym + 5, alertKind !== 'amber'],
        [x2, ym + spread2, false],
      ];
      for (const [nx, ny, hi] of nodesPts) {
        ctx.fillStyle = hi ? accentColor : 'rgba(135, 146, 164, 0.5)';
        ctx.beginPath();
        ctx.arc(nx, ny, hi ? 2.2 : 1.5, 0, Math.PI * 2);
        ctx.fill();
      }
    } else if (node.id === 'actuation') {
      // Live closed-loop damped control response waveform
      const midY = gy + gh * 0.52;
      ctx.strokeStyle = 'rgba(226, 234, 246, 0.1)';
      ctx.lineWidth = 0.85;
      ctx.beginPath();
      ctx.moveTo(gx + 4, midY);
      ctx.lineTo(gx + gw - 4, midY);
      ctx.stroke();

      ctx.strokeStyle = hexToRgba(accentColor, activeAlpha);
      ctx.lineWidth = 1.35;
      ctx.beginPath();
      const steps = 32;
      for (let i = 0; i <= steps; i++) {
        const u = i / steps;
        const px = gx + 6 + u * (gw - 12);
        const amp = alertKind === 'amber' ? gh * 0.34 : gh * 0.28 * Math.exp(-u * 1.9);
        const freq = alertKind === 'amber' ? 16 : 11;
        const py = midY - Math.sin(u * freq - t * 3.2) * amp;
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      }
      ctx.stroke();
    } else if (node.id === 'diagnostics') {
      // Descending residual error bars + convergence envelope
      const count = 8;
      const innerW = gw - 16;
      const barGap = 4;
      const barW = Math.max(3, (innerW - barGap * (count - 1)) / count);
      const baseLine = gy + gh - 6;

      for (let i = 0; i < count; i++) {
        const u = i / (count - 1);
        const pulse = reducedMotion ? 0 : Math.sin(t * 2.2 - i * 0.55) * 0.06;
        let normH = clamp(0.84 * Math.exp(-u * 1.65) + 0.14 + pulse, 0.12, 0.92);
        if (alertKind === 'amber' && i >= count - 3) {
          normH = clamp(0.55 + (i - 4) * 0.14, 0.3, 0.9);
        }
        const h = normH * (gh - 14);
        const bx = gx + 8 + i * (barW + barGap);
        const isFinal = i === count - 1;
        ctx.fillStyle =
          alertKind === 'amber' && i >= count - 3
            ? hexToRgba(palette.amber, 0.85)
            : isFinal
              ? hexToRgba(palette.mint, 0.9)
              : hexToRgba(accentColor, 0.38 + u * 0.45);
        ctx.fillRect(bx, baseLine - h, barW, h);
      }
    }

    ctx.restore();
  }

  function drawBuses(disturb) {
    const { forwardTraces, returnTraceMain, returnTraceReasoning, feedbackBadge } = layout;

    // 1. Return feedback traces (drawn first so pill badge sits crisply over them)
    const isRefining = disturb.returnMint > 0.02;
    const retColor = isRefining ? palette.mint : palette.ice;
    const retAlpha = isRefining ? 0.4 + disturb.returnMint * 0.52 : 0.24;

    ctx.save();
    // Main return rail (04 -> 01)
    ctx.strokeStyle = hexToRgba(retColor, retAlpha);
    ctx.lineWidth = isRefining ? 1.85 : 1.25;
    ctx.setLineDash(isRefining ? [] : [4, 4]);
    traceRoundedPolyline(ctx, returnTraceMain, 10);
    ctx.stroke();

    // Secondary branch to 02 Reasoning
    ctx.strokeStyle = hexToRgba(retColor, retAlpha * 0.82);
    ctx.lineWidth = isRefining ? 1.55 : 1.1;
    traceRoundedPolyline(ctx, returnTraceReasoning, 10);
    ctx.stroke();
    ctx.setLineDash([]);

    // Upward arrowheads entering 01 & 02
    const endMain = returnTraceMain[returnTraceMain.length - 1];
    const endReason = returnTraceReasoning[returnTraceReasoning.length - 1];
    drawArrowHead(endMain.x, endMain.y, 0, -1, hexToRgba(retColor, Math.min(1, retAlpha + 0.35)), 5.5);
    drawArrowHead(endReason.x, endReason.y, 0, -1, hexToRgba(retColor, Math.min(1, retAlpha + 0.25)), 5);

    // Animated packets on return bus
    if (!reducedMotion) {
      if (isRefining && disturb.phase === 'refine') {
        drawPacket(returnTraceMain, disturb.packetT, palette.mint, 3.6);
        drawPacket(returnTraceReasoning, clamp(disturb.packetT * 1.15, 0, 1), palette.mint, 3.0);
        if (disturb.packetT > 0.22) {
          drawPacket(returnTraceMain, disturb.packetT - 0.22, palette.mint, 2.7);
        }
      } else {
        const retP = (elapsed * 0.18) % 1;
        drawPacket(returnTraceMain, retP, palette.ice, 2.4);
      }
    }

    // Crisp feedback pill label with obsidian cutout backdrop so trace never overlaps text
    ctx.font = layout.compact
      ? '500 9px "Geist Mono", ui-monospace, SFMono-Regular, Menlo, monospace'
      : '500 10px "Geist Mono", ui-monospace, SFMono-Regular, Menlo, monospace';
    const textW = ctx.measureText(feedbackBadge.text).width;
    const pillPadX = layout.compact ? 8 : 12;
    const pillH = layout.compact ? 18 : 22;
    const pillW = textW + pillPadX * 2;
    const px = feedbackBadge.x - pillW / 2;
    const py = feedbackBadge.y - pillH / 2;

    roundedRectPath(ctx, px, py, pillW, pillH, 3);
    ctx.fillStyle = palette.bg;
    ctx.fill();
    ctx.strokeStyle = isRefining ? hexToRgba(palette.mint, 0.55) : 'rgba(226, 234, 246, 0.14)';
    ctx.lineWidth = 1;
    ctx.stroke();

    ctx.fillStyle = isRefining ? palette.mint : palette.muted;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(feedbackBadge.text, feedbackBadge.x, feedbackBadge.y + 0.5);

    // 2. Forward traces (01->02, 02->03, 03->04)
    for (let i = 0; i < forwardTraces.length; i++) {
      const tr = forwardTraces[i];
      const isTouchSelected = tr.from === selectedStage || tr.to === selectedStage;
      const alert = disturb.forwardAlert[i];
      const strokeColor =
        alert === 'amber'
          ? palette.amber
          : isTouchSelected
            ? palette.ice
            : 'rgba(226, 234, 246, 0.26)';

      ctx.strokeStyle = alert === 'amber' ? hexToRgba(palette.amber, 0.85) : isTouchSelected ? hexToRgba(palette.ice, 0.72) : strokeColor;
      ctx.lineWidth = alert === 'amber' || isTouchSelected ? 1.65 : 1.2;
      ctx.beginPath();
      ctx.moveTo(tr.pts[0].x, tr.pts[0].y);
      ctx.lineTo(tr.pts[1].x, tr.pts[1].y);
      ctx.stroke();

      const tip = tr.pts[1];
      drawArrowHead(tip.x, tip.y, tr.arrowDir.x, tr.arrowDir.y, strokeColor, 5.2);

      // Tiny stream protocol label above trace in wide mode
      if (tr.tag && tr.tagPos) {
        ctx.font = '500 9px "Geist Mono", ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.fillStyle = alert === 'amber' ? palette.amber : isTouchSelected ? palette.ice : palette.muted;
        ctx.textAlign = 'center';
        ctx.textBaseline = 'bottom';
        ctx.fillText(tr.tag, tr.tagPos.x, tr.tagPos.y);
      }

      // Animated directional signal packet
      if (!reducedMotion) {
        const speed = isTouchSelected ? 0.72 : 0.42;
        const p = (elapsed * speed + i * 0.29) % 1;
        const packetColor = alert === 'amber' ? palette.amber : palette.ice;
        drawPacket(tr.pts, p, packetColor, alert === 'amber' ? 3.5 : isTouchSelected ? 3.1 : 2.5);
      }
    }
    ctx.restore();
  }

  function drawNodes(disturb) {
    const { nodes, compact } = layout;

    for (let i = 0; i < nodes.length; i++) {
      const n = nodes[i];
      const isSelected = n.id === selectedStage;
      const isHovered = n.id === hoveredStage;
      const alertKind = disturb.stageAlert[n.id];

      const accentColor =
        alertKind === 'amber' ? palette.amber : alertKind === 'mint' ? palette.mint : palette.ice;

      ctx.save();

      // Surface fill + subtle wash when selected or alerted
      roundedRectPath(ctx, n.x, n.y, n.w, n.h, 4);
      ctx.fillStyle = palette.surface;
      ctx.fill();

      if (alertKind === 'amber') {
        ctx.fillStyle = hexToRgba(palette.amber, 0.11);
        ctx.fill();
      } else if (alertKind === 'mint') {
        ctx.fillStyle = hexToRgba(palette.mint, 0.1);
        ctx.fill();
      } else if (isSelected) {
        ctx.fillStyle = hexToRgba(palette.ice, 0.095);
        ctx.fill();
      } else if (isHovered) {
        ctx.fillStyle = 'rgba(226, 234, 246, 0.04)';
        ctx.fill();
      }

      // Main hairline border
      ctx.strokeStyle = alertKind
        ? hexToRgba(accentColor, 0.82)
        : isSelected
          ? hexToRgba(palette.ice, 0.85)
          : isHovered
            ? hexToRgba(palette.ice, 0.48)
            : palette.border;
      ctx.lineWidth = isSelected || alertKind ? 1.35 : 1;
      ctx.stroke();

      // Subtle 1px top-edge specular light catch
      ctx.strokeStyle = isSelected || alertKind ? hexToRgba(accentColor, 0.45) : 'rgba(255, 255, 255, 0.13)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(n.x + 4, n.y + 0.5);
      ctx.lineTo(n.x + n.w - 4, n.y + 0.5);
      ctx.stroke();

      // Active precision corner L-ticks on selected or alerted node
      if (isSelected || alertKind) {
        const tick = 7;
        ctx.strokeStyle = accentColor;
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        // Top-left
        ctx.moveTo(n.x, n.y + tick);
        ctx.lineTo(n.x, n.y);
        ctx.lineTo(n.x + tick, n.y);
        // Top-right
        ctx.moveTo(n.x + n.w - tick, n.y);
        ctx.lineTo(n.x + n.w, n.y);
        ctx.lineTo(n.x + n.w, n.y + tick);
        // Bottom-left
        ctx.moveTo(n.x, n.y + n.h - tick);
        ctx.lineTo(n.x, n.y + n.h);
        ctx.lineTo(n.x + tick, n.y + n.h);
        // Bottom-right
        ctx.moveTo(n.x + n.w - tick, n.y + n.h);
        ctx.lineTo(n.x + n.w, n.y + n.h);
        ctx.lineTo(n.x + n.w, n.y + n.h - tick);
        ctx.stroke();
      }

      // Status indicator dot at top-right of card
      const dotX = n.x + n.w - 13;
      const dotY = n.y + 15;
      const dotColor =
        alertKind === 'amber'
          ? palette.amber
          : alertKind === 'mint'
            ? palette.mint
            : isSelected
              ? palette.ice
              : 'rgba(135, 146, 164, 0.45)';
      ctx.fillStyle = dotColor;
      ctx.beginPath();
      ctx.arc(dotX, dotY, 2.5, 0, Math.PI * 2);
      ctx.fill();

      // Index + Code eyebrow (Geist Mono)
      ctx.font = compact
        ? '500 9.5px "Geist Mono", ui-monospace, SFMono-Regular, Menlo, monospace'
        : width < 780
          ? '500 10px "Geist Mono", ui-monospace, SFMono-Regular, Menlo, monospace'
          : '500 10.5px "Geist Mono", ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.fillStyle = alertKind || isSelected ? accentColor : palette.muted;
      ctx.textAlign = 'left';
      ctx.textBaseline = 'top';
      ctx.fillText(`${n.index} · ${n.code}`, n.x + 12, n.y + 11);

      // Node technical title (Geist)
      ctx.font = compact
        ? '500 12.5px "Geist", -apple-system, BlinkMacSystemFont, sans-serif'
        : width < 780
          ? '500 13px "Geist", -apple-system, BlinkMacSystemFont, sans-serif'
          : '500 14.5px "Geist", -apple-system, BlinkMacSystemFont, sans-serif';
      ctx.fillStyle = palette.ink;
      ctx.fillText(n.label, n.x + 12, n.y + (compact ? 27 : 31));

      // Micro-sparkline / oscilloscope glyph inside bottom of card
      drawNodeGlyph(n, accentColor, isSelected, alertKind);

      ctx.restore();
    }
  }

  function renderFrame() {
    if (isDestroyed || !layout) return;
    const disturb = getDisturbanceState();
    drawBackgroundGrid();
    drawBuses(disturb);
    drawNodes(disturb);
  }

  function tick(nowMs) {
    if (isDestroyed) return;
    if (!isVisible) {
      rafId = null;
      return;
    }

    const dt = lastFrameMs ? clamp((nowMs - lastFrameMs) / 1000, 0.001, 0.05) : 1 / 60;
    lastFrameMs = nowMs;
    elapsed += dt;

    if (disturbActive) {
      disturbElapsed += dt;
      if (disturbElapsed >= DISTURB_DURATION) {
        disturbActive = false;
        disturbElapsed = 0;
        if (onDisturbanceChange) onDisturbanceChange(false);
      }
    }

    renderFrame();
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

  function clearReducedTimers() {
    for (const id of reducedTimers) clearTimeout(id);
    reducedTimers = [];
  }

  function hitTestNode(sx, sy) {
    if (!layout) return null;
    for (const n of layout.nodes) {
      if (sx >= n.x && sx <= n.x + n.w && sy >= n.y && sy <= n.y + n.h) {
        return n.id;
      }
    }
    return null;
  }

  function onPointerMove(ev) {
    const rect = canvas.getBoundingClientRect();
    const sx = ev.clientX - rect.left;
    const sy = ev.clientY - rect.top;
    const hit = hitTestNode(sx, sy);
    if (hit !== hoveredStage) {
      hoveredStage = hit;
      canvas.style.cursor = hit ? 'pointer' : 'default';
      if (reducedMotion) renderFrame();
    }
  }

  function onPointerLeave() {
    if (hoveredStage !== null) {
      hoveredStage = null;
      canvas.style.cursor = 'default';
      if (reducedMotion) renderFrame();
    }
  }

  function onClick(ev) {
    const rect = canvas.getBoundingClientRect();
    const sx = ev.clientX - rect.left;
    const sy = ev.clientY - rect.top;
    const hit = hitTestNode(sx, sy);
    if (hit) {
      selectedStage = hit;
      renderFrame();
      if (onStageSelect) onStageSelect(hit);
    }
  }

  canvas.addEventListener('pointermove', onPointerMove, { passive: true });
  canvas.addEventListener('pointerleave', onPointerLeave, { passive: true });
  canvas.addEventListener('click', onClick);

  let resizeObserver = null;
  if (typeof ResizeObserver !== 'undefined') {
    resizeObserver = new ResizeObserver(() => resize());
    resizeObserver.observe(container);
  }
  window.addEventListener('resize', resize, { passive: true });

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

  const controller = {
    selectStage(stageId) {
      if (!VALID_STAGES.has(stageId) || isDestroyed) return;
      if (selectedStage !== stageId) {
        selectedStage = stageId;
        renderFrame();
      }
    },

    triggerDisturbance() {
      if (isDestroyed) return;
      clearReducedTimers();
      disturbActive = true;
      disturbElapsed = 0;
      if (onDisturbanceChange) onDisturbanceChange(true);

      if (reducedMotion) {
        // Calm stepped static preview under reduced motion
        disturbElapsed = 0.65;
        renderFrame();
        reducedTimers.push(
          window.setTimeout(() => {
            if (isDestroyed) return;
            disturbElapsed = 1.75;
            renderFrame();
          }, 1200),
          window.setTimeout(() => {
            if (isDestroyed) return;
            disturbElapsed = 3.05;
            renderFrame();
          }, 2400),
          window.setTimeout(() => {
            if (isDestroyed) return;
            disturbActive = false;
            disturbElapsed = 0;
            renderFrame();
            if (onDisturbanceChange) onDisturbanceChange(false);
          }, 4400)
        );
      } else {
        renderFrame();
      }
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
      canvas.removeEventListener('click', onClick);
      if (canvas.parentNode === container) {
        container.removeChild(canvas);
      }
    },
  };

  // Synchronous initial sizing & first frame paint
  resize();
  startLoop();

  return controller;
}
