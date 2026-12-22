import { initHeroViz } from './assets/hero-viz.js';
import { initLoopViz } from './assets/loop-viz.js';

const REDUCED_MOTION = window.matchMedia('(prefers-reduced-motion: reduce)').matches;

const STAGE_SPECS = {
  perception: {
    title: 'Edge Vision & Spatial State',
    desc: 'Extracts calibrated 3D object poses, scene geometry, and visibility confidence from synchronized optical streams under bounded embedded latency.',
    inputs: 'RGB-D frames, camera extrinsics, optical flow cues, proprioceptive state',
    mechanism: 'Quantized edge detection backbones fused with temporal pose filtering and occlusion-aware covariance tracking.',
    constraint: 'Motion blur, illumination shifts, partial occlusion, and tight edge compute budgets.'
  },
  reasoning: {
    title: 'Policy & Long-Horizon Planning',
    desc: 'Synthesizes task-level action plans and selects corrective recovery branches when physical execution deviates from nominal state bounds.',
    inputs: 'Filtered 3D pose graph, contact feedback, task goal specification, uncertainty estimates',
    mechanism: 'Hierarchical visuomotor policy conditioning coupled with mid-task semantic error verification and replanning.',
    constraint: 'Compounding multi-step drift, ambiguous contact transitions, and unseen clutter.'
  },
  actuation: {
    title: 'Closed-Loop Physical Control',
    desc: 'Executes smooth, minimum-jerk trajectories and compliant joint-level commands synchronized directly with real-time perceptual updates.',
    inputs: 'Reference trajectory splines, joint encoders, impedance targets, safety limits',
    mechanism: 'High-frequency feedback control and inverse kinematics with deterministic end-to-end timing schedules.',
    constraint: 'Actuator saturation, frame-to-torque jitter, and contact-rich stability margins.'
  },
  diagnostics: {
    title: 'Trajectory Diagnostics & Refinement',
    desc: 'Logs physical rollout anomalies, isolates failure root causes, and feeds structured algorithm updates back into perception and control.',
    inputs: 'Divergent rollout traces, residual pose error logs, disturbance events, sim baselines',
    mechanism: 'Frontier-model-assisted failure attribution, automated policy critique, and targeted sim-to-real calibration.',
    constraint: 'Sim-to-real friction mismatch, sensor drift, and diminishing returns of manual tuning.'
  }
};

const STAGE_ORDER = ['perception', 'reasoning', 'actuation', 'diagnostics'];

function announce(message) {
  const node = document.getElementById('sr-announcer');
  if (!node) return;
  node.textContent = '';
  requestAnimationFrame(() => {
    node.textContent = message;
  });
}

function formatSigned(value) {
  const num = Number.isFinite(value) ? value : 0;
  const sign = num >= 0 ? '+' : '-';
  return `${sign}${Math.abs(num).toFixed(2)}`;
}

function formatJoint(deg) {
  const rounded = Math.round(Number.isFinite(deg) ? deg : 0);
  const sign = rounded < 0 ? '-' : '';
  return `${sign}${String(Math.abs(rounded)).padStart(2, '0')}°`;
}

/* 1. Hero Optical Viewport Integration */
function setupHeroViewport() {
  const mount = document.getElementById('hero-viz-mount');
  if (!mount) return null;

  const badge = document.getElementById('hero-state-badge');
  const badgeLabel = document.getElementById('hero-state-label');
  const targetEl = document.getElementById('tel-target');
  const residualEl = document.getElementById('tel-residual');
  const confEl = document.getElementById('tel-conf');
  const jointsEl = document.getElementById('tel-joints');
  const modeButtons = Array.from(document.querySelectorAll('[data-hero-mode]'));
  const occlusionBtn = document.getElementById('hero-occlusion-btn');

  let activeMode = 'field';
  let activeState = 'LOCKED';

  const applyModeUI = (mode) => {
    if (!mode || mode === activeMode) {
      modeButtons.forEach((btn) => {
        const isCurrent = btn.dataset.heroMode === activeMode;
        btn.classList.toggle('is-active', isCurrent);
        btn.setAttribute('aria-pressed', String(isCurrent));
      });
      return;
    }
    activeMode = mode;
    modeButtons.forEach((btn) => {
      const isCurrent = btn.dataset.heroMode === mode;
      btn.classList.toggle('is-active', isCurrent);
      btn.setAttribute('aria-pressed', String(isCurrent));
    });
  };

  const applyStateUI = (state) => {
    if (!state || state === activeState) return;
    activeState = state;
    if (badge) badge.dataset.state = state;
    if (badgeLabel) badgeLabel.textContent = state;
    if (occlusionBtn) {
      occlusionBtn.classList.toggle('is-active', state === 'OCCLUDED');
    }
  };

  const controller = initHeroViz(mount, {
    reducedMotion: REDUCED_MOTION,
    onTelemetry(data) {
      if (!data) return;
      if (data.target && targetEl) {
        targetEl.textContent = `${formatSigned(data.target.x)}, ${formatSigned(data.target.y)}, ${formatSigned(data.target.z)}`;
      }
      if (typeof data.residualMm === 'number' && residualEl) {
        residualEl.textContent = `${data.residualMm.toFixed(1)} mm`;
      }
      if (typeof data.confidence === 'number' && confEl) {
        confEl.textContent = data.confidence.toFixed(2);
      }
      if (Array.isArray(data.jointsDeg) && data.jointsDeg.length >= 3 && jointsEl) {
        jointsEl.textContent = `${formatJoint(data.jointsDeg[0])} · ${formatJoint(data.jointsDeg[1])} · ${formatJoint(data.jointsDeg[2])}`;
      }
      if (data.state) applyStateUI(data.state);
      if (data.mode) applyModeUI(data.mode);
    },
    onStateChange(next) {
      if (typeof next === 'string') {
        applyStateUI(next);
      } else if (next && typeof next === 'object') {
        if (next.state) applyStateUI(next.state);
        if (next.mode) applyModeUI(next.mode);
      }
    }
  });

  modeButtons.forEach((btn) => {
    btn.addEventListener('click', () => {
      const mode = btn.dataset.heroMode;
      if (!mode) return;
      applyModeUI(mode);
      if (controller && typeof controller.setMode === 'function') {
        controller.setMode(mode);
      }
      announce(`Visualization mode switched to ${mode}`);
    });
  });

  if (occlusionBtn) {
    occlusionBtn.addEventListener('click', () => {
      if (controller && typeof controller.triggerOcclusion === 'function') {
        controller.triggerOcclusion();
      }
      announce('Simulated visual occlusion injected');
    });
  }

  return controller;
}

/* 2. Interactive Closed-Loop Pipeline & Inspector Drawer */
function setupArchitectureLoop() {
  const mount = document.getElementById('loop-viz-mount');
  const tabs = Array.from(document.querySelectorAll('[data-stage]'));
  const panel = document.getElementById('inspector-panel');
  const titleEl = document.getElementById('insp-role-title');
  const descEl = document.getElementById('insp-role-desc');
  const inputsEl = document.getElementById('insp-inputs');
  const mechanismEl = document.getElementById('insp-mechanism');
  const constraintEl = document.getElementById('insp-constraint');
  const disturbBtn = document.getElementById('loop-disturb-btn');
  const disturbLabel = document.getElementById('loop-disturb-label');

  if (!mount || !tabs.length) return null;

  let currentStage = 'perception';
  let updateTimer = null;

  const renderStageUI = (stageId, { notifyViz = false } = {}) => {
    if (!STAGE_SPECS[stageId]) return;
    currentStage = stageId;

    tabs.forEach((tab) => {
      const selected = tab.dataset.stage === stageId;
      tab.classList.toggle('is-active', selected);
      tab.setAttribute('aria-selected', String(selected));
      tab.tabIndex = selected ? 0 : -1;
    });

    const spec = STAGE_SPECS[stageId];
    if (panel) {
      panel.setAttribute('aria-labelledby', `tab-${stageId}`);
      if (!REDUCED_MOTION) {
        panel.classList.add('is-updating');
        window.clearTimeout(updateTimer);
        updateTimer = window.setTimeout(() => {
          panel.classList.remove('is-updating');
        }, 120);
      }
    }

    if (titleEl) titleEl.textContent = spec.title;
    if (descEl) descEl.textContent = spec.desc;
    if (inputsEl) inputsEl.textContent = spec.inputs;
    if (mechanismEl) mechanismEl.textContent = spec.mechanism;
    if (constraintEl) constraintEl.textContent = spec.constraint;

    if (notifyViz && loopController && typeof loopController.selectStage === 'function') {
      loopController.selectStage(stageId);
    }
  };

  const loopController = initLoopViz(mount, {
    initialStage: currentStage,
    reducedMotion: REDUCED_MOTION,
    onStageSelect(stageId) {
      if (STAGE_SPECS[stageId]) {
        renderStageUI(stageId, { notifyViz: false });
        announce(`Selected architecture stage: ${STAGE_SPECS[stageId].title}`);
      }
    },
    onDisturbanceChange(active) {
      if (!disturbBtn) return;
      disturbBtn.setAttribute('aria-pressed', String(Boolean(active)));
      if (disturbLabel) {
        disturbLabel.textContent = active ? 'Propagating Anomaly…' : 'Simulate Disturbance';
      }
    }
  });

  tabs.forEach((tab) => {
    tab.addEventListener('click', () => {
      const stageId = tab.dataset.stage;
      if (stageId) {
        renderStageUI(stageId, { notifyViz: true });
      }
    });

    tab.addEventListener('keydown', (event) => {
      const currentIndex = STAGE_ORDER.indexOf(tab.dataset.stage || 'perception');
      let targetIndex = -1;

      if (event.key === 'ArrowRight') {
        targetIndex = (currentIndex + 1) % STAGE_ORDER.length;
      } else if (event.key === 'ArrowLeft') {
        targetIndex = (currentIndex - 1 + STAGE_ORDER.length) % STAGE_ORDER.length;
      } else if (event.key === 'Home') {
        targetIndex = 0;
      } else if (event.key === 'End') {
        targetIndex = STAGE_ORDER.length - 1;
      }

      if (targetIndex !== -1) {
        event.preventDefault();
        const nextStage = STAGE_ORDER[targetIndex];
        renderStageUI(nextStage, { notifyViz: true });
        const nextTab = document.getElementById(`tab-${nextStage}`);
        if (nextTab) nextTab.focus();
      }
    });
  });

  if (disturbBtn) {
    disturbBtn.addEventListener('click', () => {
      if (loopController && typeof loopController.triggerDisturbance === 'function') {
        loopController.triggerDisturbance();
      }
      announce('Disturbance packet injected into closed-loop architecture');
    });
  }

  return loopController;
}

/* 3. Copy-Email Micro-Interaction */
function setupCopyEmail() {
  const buttons = Array.from(document.querySelectorAll('[data-copy-email]'));
  if (!buttons.length) return;

  const fallbackCopy = (text) => {
    const area = document.createElement('textarea');
    area.value = text;
    area.setAttribute('readonly', '');
    area.style.position = 'fixed';
    area.style.opacity = '0';
    area.style.pointerEvents = 'none';
    document.body.appendChild(area);
    area.select();
    let ok = false;
    try {
      ok = document.execCommand('copy');
    } catch {
      ok = false;
    }
    document.body.removeChild(area);
    return ok;
  };

  buttons.forEach((btn) => {
    let resetTimer = null;

    btn.addEventListener('click', async () => {
      const email = btn.dataset.copyEmail;
      if (!email) return;

      let copied = false;
      if (navigator.clipboard && typeof navigator.clipboard.writeText === 'function') {
        try {
          await navigator.clipboard.writeText(email);
          copied = true;
        } catch {
          copied = fallbackCopy(email);
        }
      } else {
        copied = fallbackCopy(email);
      }

      if (!copied) {
        window.location.href = `mailto:${email}`;
        return;
      }

      const labelEl = btn.querySelector('.copy-btn-label');
      const defaultLabel = labelEl?.dataset.defaultLabel || email;

      btn.dataset.copied = 'true';
      if (labelEl) labelEl.textContent = 'Copied';
      announce(`Copied ${email} to clipboard`);

      window.clearTimeout(resetTimer);
      resetTimer = window.setTimeout(() => {
        delete btn.dataset.copied;
        if (labelEl) labelEl.textContent = defaultLabel;
      }, 2000);
    });
  });
}

/* 4. Scroll Progress Hairline & Active Navigation Sync */
function setupScrollChrome() {
  const progressBar = document.getElementById('scroll-progress-bar');
  const navLinks = Array.from(document.querySelectorAll('[data-nav-link]'));
  const sections = ['research', 'architecture', 'tracks', 'studio', 'contact']
    .map((id) => document.getElementById(id))
    .filter(Boolean);

  let rafPending = false;
  const updateProgress = () => {
    rafPending = false;
    if (!progressBar) return;
    const scrollMax = Math.max(document.documentElement.scrollHeight - window.innerHeight, 1);
    const ratio = Math.min(Math.max(window.scrollY / scrollMax, 0), 1);
    progressBar.style.transform = `scaleX(${ratio.toFixed(4)})`;
  };

  const requestProgressUpdate = () => {
    if (!rafPending) {
      rafPending = true;
      requestAnimationFrame(updateProgress);
    }
  };

  window.addEventListener('scroll', requestProgressUpdate, { passive: true });
  window.addEventListener('resize', requestProgressUpdate, { passive: true });
  updateProgress();

  if (sections.length && navLinks.length && 'IntersectionObserver' in window) {
    const visibleMap = new Map();

    const observer = new IntersectionObserver(
      (entries) => {
        entries.forEach((entry) => {
          visibleMap.set(entry.target.id, entry.isIntersecting ? entry.intersectionRatio : 0);
        });

        let activeId = '';
        let bestRatio = 0;
        for (const [id, ratio] of visibleMap.entries()) {
          if (ratio > bestRatio) {
            bestRatio = ratio;
            activeId = id;
          }
        }

        navLinks.forEach((link) => {
          link.classList.toggle('is-active', link.dataset.navLink === activeId);
        });
      },
      {
        rootMargin: '-20% 0px -55% 0px',
        threshold: [0, 0.15, 0.35, 0.6]
      }
    );

    sections.forEach((section) => observer.observe(section));
  }
}

/* 5. Mobile Navigation Drawer */
function setupMobileNav() {
  const toggle = document.getElementById('nav-toggle');
  const drawer = document.getElementById('mobile-nav');
  if (!toggle || !drawer) return;

  const setOpen = (open) => {
    toggle.setAttribute('aria-expanded', String(open));
    drawer.hidden = !open;
  };

  toggle.addEventListener('click', () => {
    const isOpen = toggle.getAttribute('aria-expanded') === 'true';
    setOpen(!isOpen);
  });

  drawer.querySelectorAll('a').forEach((link) => {
    link.addEventListener('click', () => setOpen(false));
  });

  document.addEventListener('keydown', (event) => {
    if (event.key === 'Escape' && !drawer.hidden) {
      setOpen(false);
      toggle.focus();
    }
  });

  window.addEventListener(
    'resize',
    () => {
      if (window.innerWidth >= 768 && !drawer.hidden) {
        setOpen(false);
      }
    },
    { passive: true }
  );
}

/* 6. Safe Progressive Scroll Reveals (Zero Invisible-Section Guarantee) */
function setupScrollReveals() {
  if (REDUCED_MOTION || !('IntersectionObserver' in window)) return;

  const elements = Array.from(document.querySelectorAll('[data-reveal]'));
  const pending = [];

  elements.forEach((el) => {
    const rect = el.getBoundingClientRect();
    if (rect.top > window.innerHeight * 0.96) {
      el.classList.add('reveal-pending');
      pending.push(el);
    }
  });

  if (!pending.length) return;

  const reveal = (el) => {
    el.classList.remove('reveal-pending');
  };

  const observer = new IntersectionObserver(
    (entries) => {
      entries.forEach((entry) => {
        if (entry.isIntersecting) {
          reveal(entry.target);
          observer.unobserve(entry.target);
        }
      });
    },
    { rootMargin: '0px 0px -40px 0px', threshold: 0.05 }
  );

  pending.forEach((el) => observer.observe(el));

  const sweep = () => {
    pending.forEach((el) => {
      if (!el.classList.contains('reveal-pending')) return;
      const rect = el.getBoundingClientRect();
      if (rect.top < window.innerHeight * 0.98) {
        reveal(el);
        observer.unobserve(el);
      }
    });
  };

  window.addEventListener('scroll', sweep, { passive: true });
}

/* 7. Cursor-Tracking Hairline Spotlight */
function setupSpotlights() {
  if (REDUCED_MOTION) return;
  if (!window.matchMedia('(hover: hover) and (pointer: fine)').matches) return;

  const surfaces = Array.from(document.querySelectorAll('.spotlight-surface'));
  surfaces.forEach((surface) => {
    surface.addEventListener('pointermove', (event) => {
      const rect = surface.getBoundingClientRect();
      surface.style.setProperty('--mx', `${(event.clientX - rect.left).toFixed(1)}px`);
      surface.style.setProperty('--my', `${(event.clientY - rect.top).toFixed(1)}px`);
    });
  });
}

/* Boot */
function init() {
  setupCopyEmail();
  setupScrollChrome();
  setupMobileNav();
  setupScrollReveals();
  setupSpotlights();
  setupHeroViewport();
  setupArchitectureLoop();
}

if (document.readyState === 'loading') {
  document.addEventListener('DOMContentLoaded', init, { once: true });
} else {
  init();
}
