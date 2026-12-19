/* Hexapod Experiment Builder — 3D Interactive Protocol Designer
 * Zero external CDNs; uses vendored /web/three.min.js + /web/OrbitControls.js + native 2D <canvas>.
 */
(function () {
  "use strict";

  // ==================== Physical & Rig Constants ====================

  const GRAVITY = 9.80665;
  const SMOOTH_KV = 1.875;
  const SMOOTH_KA = 10.0 / Math.sqrt(3.0); // ~5.7735026919
  const MIN_MOVE_S = 0.2;
  const MAX_SPEED_MM_S = 500.0;
  const MAX_ACCEL_G = 0.66;
  const DEFAULT_RETURN_SPEED = 100.0;

  const LIMITS_MM = { 1: [-281.0, 248.0], 2: [-241.0, 241.0] }; // 1=surge, 2=sway
  const LIMITS_LOW_MM = { 1: [-302.0, 268.0], 2: [-259.0, 259.0] };
  const LOW_HOME_HEAVE_MM = [-30.0, -15.0];
  const HOME_HEAVE_MM = [-30.0, 0.0];
  const HOME_XY_MAX_MM = 50.0;

  const STATIONKEEP_DEFAULTS = {
    margin_mm: 25.0,
    center_bias: 0.0,
    max_consecutive_dir: 3,
    feedback_window_s: 0.0,
  };

  const ORDER_MODE_META = {
    predictable_blocked: {
      label: "Blocked",
      hint: "Runs all repetitions of each trial type in sequence (predictable direction; always returns home).",
    },
    alternating: {
      label: "Alternating",
      hint: "Strict round-robin alternation A, B, A, B… (predictable direction).",
    },
    unpredictable_random: {
      label: "Randomized",
      hint: "Random trial order across the block (eligible for Stationkeep).",
    },
  };

  function normalizeOrderMode(mode) {
    const m = String(mode || "").trim().toLowerCase();
    if (m === "unpredictable_pseudo" || m === "unpredictable_random") return "unpredictable_random";
    if (m === "alternating") return "alternating";
    return "predictable_blocked";
  }

  const BLOCK_PALETTE = [
    "#38bdf8", "#a855f7", "#22c55e", "#f59e0b",
    "#ec4899", "#14b8a6", "#f97316", "#818cf8",
  ];

  const FONT_MONO = "'JetBrains Mono', 'SF Mono', Menlo, Consolas, monospace";
  const FONT_SANS = "-apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif";

  // Fallback PS-6TL-350 schematic geometry (identical to scene3d.py)
  function defaultSceneGeometry() {
    const base_j = [];
    const top_j = [];
    const BASE_R = 0.62, BASE_JZ = 0.12, TOP_R = 0.42, TOP_JZ = -0.10;
    for (let k = 0; k < 3; k++) {
      const c = 90 + 120 * k;
      for (const s of [-1, 1]) {
        const a = (c + 12 * s) * Math.PI / 180;
        base_j.push([BASE_R * Math.cos(a), BASE_R * Math.sin(a), BASE_JZ]);
      }
      for (const s of [-1, 1]) {
        const a = (c + 48 * s) * Math.PI / 180;
        top_j.push([TOP_R * Math.cos(a), TOP_R * Math.sin(a), TOP_JZ]);
      }
    }
    return {
      foot: [1.726, 1.660],
      base_t: 0.02,
      top_side: 1.0,
      top_t: 0.03,
      top_z0: 0.790 + 0.1658,
      plate_side: 0.20,
      plate_t: 0.02,
      plate_x: 0.125,
      base_j,
      top_j,
      colors: [[0xe74c3c, 0xc0392b, 0xff3b30], [0x2e86c1, 0x2471a3, 0x0a84ff]],
      triad_l: 0.28,
      cam_target: [0.0, 0.0, 0.78],
      cam_offset: [1.55, -2.15, 1.25],
    };
  }

  // ==================== Math & Format Helpers ====================

  function isFiniteNum(v) {
    return typeof v === "number" && Number.isFinite(v);
  }

  function clamp(v, lo, hi) {
    return Math.min(hi, Math.max(lo, v));
  }

  function fmtSigned(v, dec) {
    if (!isFiniteNum(v)) return "--";
    const s = v.toFixed(dec);
    return v >= 0 ? "+" + s : s;
  }

  function fmtDuration(sec) {
    if (!isFiniteNum(sec) || sec < 0) return "--";
    const s = Math.round(sec);
    const m = Math.floor(s / 60);
    const rem = s % 60;
    if (m >= 60) {
      const h = Math.floor(m / 60);
      return h + "h " + String(m % 60).padStart(2, "0") + "m";
    }
    return m > 0 ? (m + "m " + String(rem).padStart(2, "0") + "s") : (sec.toFixed(1) + "s");
  }

  function fmtClock(sec) {
    if (!isFiniteNum(sec) || sec < 0) return "00:00.0";
    const m = Math.floor(sec / 60);
    const rem = sec - m * 60;
    return String(m).padStart(2, "0") + ":" + (rem < 10 ? "0" : "") + rem.toFixed(1);
  }

  function sanitizeId(text, fallback) {
    const c = String(text || "").trim().replace(/[^A-Za-z0-9._-]+/g, "_").replace(/^[._-]+|[._-]+$/g, "");
    return c || fallback || "type_1";
  }

  function smoothstepS(u) {
    const x = clamp(u, 0, 1);
    return x * x * x * (10 - 15 * x + 6 * x * x);
  }

  function smoothstepDS(u) {
    const x = clamp(u, 0, 1);
    const o = 1 - x;
    return 30 * x * x * o * o;
  }

  function smoothstepD2S(u) {
    const x = clamp(u, 0, 1);
    return 60 * x * (1 - x) * (1 - 2 * x);
  }

  function niceStep(range, maxTicks) {
    if (!Number.isFinite(range) || range <= 0) return 1;
    const rough = range / Math.max(2, maxTicks);
    const mag = Math.pow(10, Math.floor(Math.log10(rough)));
    const norm = rough / mag;
    let nice;
    if (norm <= 1.2) nice = 1;
    else if (norm <= 2.2) nice = 2;
    else if (norm <= 3.0) nice = 2.5;
    else if (norm <= 5.5) nice = 5;
    else nice = 10;
    return nice * mag;
  }

  function fmtTick(v, step) {
    if (Math.abs(v) < step * 1e-6) return "0";
    if (step >= 1) return String(Math.round(v));
    const dec = Math.min(3, Math.max(1, Math.ceil(-Math.log10(step))));
    return v.toFixed(dec);
  }

  // Truncated exponential helpers (exact mirror of protocol.py)
  function truncatedExpMedian(lo, hi, lam) {
    const span = hi - lo;
    if (span <= 0) return lo;
    const x = lam * span;
    if (x < 1e-6) return lo + span * (0.5 - x / 8.0);
    const cdfMax = -Math.expm1(-x);
    return lo - Math.log1p(-0.5 * cdfMax) / lam;
  }

  function truncatedExpLambdaFromMedian(med, lo, hi) {
    const mid = 0.5 * (lo + hi);
    if (!(lo < med && med < mid)) return null;
    let lamLo = 0.0;
    let lamHi = Math.log(2.0) / (med - lo);
    for (let i = 0; i < 64; i++) {
      const m = 0.5 * (lamLo + lamHi);
      if (m <= 0) break;
      if (truncatedExpMedian(lo, hi, m) > med) lamLo = m;
      else lamHi = m;
    }
    return 0.5 * (lamLo + lamHi);
  }

  // ==================== Workspace & Reachability Helpers ====================

  let reachData = null; // { angles_deg: number[], heights: number[], slices: Map<heave, number[]> }
  let rigLimits = {
    LIMITS_MM: LIMITS_MM,
    LIMITS_LOW_MM: LIMITS_LOW_MM,
    LOW_HOME_HEAVE_MM: LOW_HOME_HEAVE_MM,
    HOME_HEAVE_MM: HOME_HEAVE_MM,
    HOME_XY_MAX_MM: HOME_XY_MAX_MM,
  };

  function parseReachabilityPayload(geomObj) {
    if (!geomObj || typeof geomObj !== "object") return;
    const r = geomObj.reachability || geomObj.reach || geomObj;
    const angles = r.angles_deg || r.directions_deg;
    const slicesObj = r.slices;
    if (Array.isArray(angles) && angles.length >= 8 && slicesObj && typeof slicesObj === "object") {
      const heights = [];
      const slices = new Map();
      for (const k of Object.keys(slicesObj)) {
        const hv = Number(k);
        const arr = slicesObj[k];
        if (Number.isFinite(hv) && Array.isArray(arr) && arr.length === angles.length) {
          heights.push(hv);
          slices.set(hv, arr.map(Number));
        }
      }
      heights.sort((a, b) => a - b);
      if (heights.length > 0) {
        reachData = { angles_deg: angles.map(Number), heights, slices };
      }
    }
    if (geomObj.limits) {
      const L = geomObj.limits;
      if (L.LIMITS_MM) rigLimits.LIMITS_MM = normalizeLimitsObj(L.LIMITS_MM);
      if (L.LIMITS_LOW_MM) rigLimits.LIMITS_LOW_MM = normalizeLimitsObj(L.LIMITS_LOW_MM);
      if (Array.isArray(L.LOW_HOME_HEAVE_MM)) rigLimits.LOW_HOME_HEAVE_MM = L.LOW_HOME_HEAVE_MM.map(Number);
      if (Array.isArray(L.HOME_HEAVE_MM)) rigLimits.HOME_HEAVE_MM = L.HOME_HEAVE_MM.map(Number);
      if (isFiniteNum(L.HOME_XY_MAX_MM)) rigLimits.HOME_XY_MAX_MM = Number(L.HOME_XY_MAX_MM);
    } else {
      if (geomObj.LIMITS_MM) rigLimits.LIMITS_MM = normalizeLimitsObj(geomObj.LIMITS_MM);
      if (geomObj.LIMITS_LOW_MM) rigLimits.LIMITS_LOW_MM = normalizeLimitsObj(geomObj.LIMITS_LOW_MM);
      if (Array.isArray(geomObj.LOW_HOME_HEAVE_MM)) rigLimits.LOW_HOME_HEAVE_MM = geomObj.LOW_HOME_HEAVE_MM.map(Number);
      if (Array.isArray(geomObj.HOME_HEAVE_MM)) rigLimits.HOME_HEAVE_MM = geomObj.HOME_HEAVE_MM.map(Number);
      if (isFiniteNum(geomObj.HOME_XY_MAX_MM)) rigLimits.HOME_XY_MAX_MM = Number(geomObj.HOME_XY_MAX_MM);
    }
  }

  function normalizeLimitsObj(raw) {
    if (!raw) return LIMITS_MM;
    const s1 = raw[1] || raw["1"] || raw.surge || LIMITS_MM[1];
    const s2 = raw[2] || raw["2"] || raw.sway || LIMITS_MM[2];
    return { 1: [Number(s1[0]), Number(s1[1])], 2: [Number(s2[0]), Number(s2[1])] };
  }

  function limitsForHome(heaveMm) {
    const z = Number(heaveMm) || 0;
    const loH = rigLimits.LOW_HOME_HEAVE_MM;
    if (z >= loH[0] && z <= loH[1]) return rigLimits.LIMITS_LOW_MM;
    return rigLimits.LIMITS_MM;
  }

  function inKite(sway, surge, lim) {
    const swLim = sway >= 0 ? lim[2][1] : lim[2][0];
    const suLim = surge >= 0 ? lim[1][1] : lim[1][0];
    if (!swLim || !suLim) return false;
    return Math.abs(sway) / Math.abs(swLim) + Math.abs(surge) / Math.abs(suLim) <= 1.0 + 1e-9;
  }

  function homeOk(home) {
    if (!Array.isArray(home) || home.length !== 3 || !home.every(isFiniteNum)) return false;
    const hZ = rigLimits.HOME_HEAVE_MM;
    if (home[2] < hZ[0] || home[2] > hZ[1]) return false;
    if (Math.max(Math.abs(home[0]), Math.abs(home[1])) > rigLimits.HOME_XY_MAX_MM) return false;
    return inKite(home[0], home[1], limitsForHome(home[2]));
  }

  function reachRadiiAtHeave(heaveMm) {
    if (!reachData) return null;
    const hs = reachData.heights;
    const z = clamp(Number(heaveMm) || 0, hs[0], hs[hs.length - 1]);
    let j0 = 0;
    for (let i = 0; i < hs.length - 1; i++) {
      if (z >= hs[i]) j0 = i;
    }
    const j1 = Math.min(hs.length - 1, j0 + 1);
    const r0 = reachData.slices.get(hs[j0]);
    const r1 = reachData.slices.get(hs[j1]);
    if (j0 === j1 || hs[j1] === hs[j0]) return r0.slice();
    const f = (z - hs[j0]) / (hs[j1] - hs[j0]);
    const out = new Array(r0.length);
    for (let i = 0; i < r0.length; i++) {
      out[i] = r0[i] * (1 - f) + r1[i] * f;
    }
    return out;
  }

  function reachMarginAt(sway, surge, heave) {
    if (!reachData) {
      // Fallback approximate margin from Speedgoat kite
      const lim = limitsForHome(heave);
      const swLim = sway >= 0 ? lim[2][1] : Math.abs(lim[2][0]);
      const suLim = surge >= 0 ? lim[1][1] : Math.abs(lim[1][0]);
      const ratio = Math.abs(sway) / swLim + Math.abs(surge) / suLim;
      return (1.0 - ratio) * Math.min(swLim, suLim) + 25.0;
    }
    const radii = reachRadiiAtHeave(heave);
    if (!radii) return NaN;
    const n = radii.length;
    const step = 360.0 / n;
    const ang = ((Math.atan2(surge, sway) * 180.0 / Math.PI) % 360.0 + 360.0) % 360.0;
    const a = ang / step;
    const i0 = Math.floor(a) % n;
    const i1 = (i0 + 1) % n;
    const fa = a - Math.floor(a);
    const rLim = radii[i0] * (1 - fa) + radii[i1] * fa;
    return rLim - Math.hypot(sway, surge);
  }

  // ==================== Kinematics & 1D LIPM Stepping-Threshold Model ====================

  function computeSmoothstepKinematics(distSignedMm, peakSpeedMmS) {
    const dist = Math.abs(Number(distSignedMm) || 0);
    const speed = clamp(Number(peakSpeedMmS) || 100, 1.0, MAX_SPEED_MM_S);
    const T = dist > 1e-9 ? Math.max(MIN_MOVE_S, SMOOTH_KV * dist / speed) : MIN_MOVE_S;
    const vEff = dist > 1e-9 ? SMOOTH_KV * dist / T : 0.0;
    const aMmS2 = dist > 1e-9 ? SMOOTH_KA * dist / (T * T) : 0.0;
    const aMS2 = aMmS2 / 1000.0;
    const aG = aMS2 / GRAVITY;
    return {
      distMm: dist,
      signedDistMm: Number(distSignedMm) || 0,
      speedMmS: speed,
      effSpeedMmS: vEff,
      durationS: T,
      durationMs: T * 1000.0,
      peakAccelMS2: aMS2,
      peakAccelG: aG,
    };
  }

  // 1D Linear Inverted Pendulum + Hof Extrapolated CoM (120 ms reactive delay)
  function bosForPerturbation(axis, distSignedMm, legLengthCm) {
    const scale = clamp(legLengthCm || 90, 50, 130) / 90.0;
    if (axis === "sway") {
      return { bosM: 0.140 * scale, fallLabel: distSignedMm >= 0 ? "Lateral left fall" : "Lateral right fall" };
    }
    if (distSignedMm >= 0) {
      // +Surge (anterior platform move) induces backward body fall toward heels (strictest BoS)
      return { bosM: 0.085 * scale, fallLabel: "Backward fall (heels)" };
    }
    // -Surge (posterior platform move) induces forward body fall toward toes
    return { bosM: 0.145 * scale, fallLabel: "Forward fall (toes)" };
  }

  function simulateLIPMMinMoS(D_m, v_m_s, bosM, omega0, enforceMinMove) {
    if (D_m <= 1e-6 || v_m_s <= 1e-6) return bosM;
    const rawT = SMOOTH_KV * D_m / v_m_s;
    const T = enforceMinMove ? Math.max(MIN_MOVE_S, rawT) : Math.max(0.05, rawT);
    const tReact = 0.120; // 120 ms reactive neural delay
    const tauCop = 0.050; // 50 ms torque rise time
    const dt = 0.004; // 250 Hz RK4 (<0.05 mm accuracy, 2x faster than 500 Hz)
    const tEnd = Math.min(T + 0.32, 3.0);

    let x = 0.0; // CoM position relative to quiet-standing feet origin (m), fall is negative
    let v = 0.0;
    let minMos = bosM;

    const platAccel = (t) => {
      if (t < 0 || t > T) return 0.0;
      return D_m * smoothstepD2S(t / T) / (T * T);
    };

    const copCmd = (t, xr, vr) => {
      if (t < tReact) return 0.0;
      const ramp = Math.min(1.0, (t - tReact) / tauCop);
      // Stabilizing CoP tracks XcoM with gain > 1, physically saturated by BoS edge [-bosM, +bosM]
      const xcom = xr + vr / omega0;
      const uRaw = clamp(1.35 * xcom, -bosM, bosM);
      return ramp * uRaw;
    };

    const w2 = omega0 * omega0;
    const nSteps = Math.ceil(tEnd / dt);
    for (let i = 0; i < nSteps; i++) {
      const t = i * dt;
      // RK4 step
      const a1 = w2 * (x - copCmd(t, x, v)) - platAccel(t);
      const x2 = x + 0.5 * dt * v;
      const v2 = v + 0.5 * dt * a1;
      const a2 = w2 * (x2 - copCmd(t + 0.5 * dt, x2, v2)) - platAccel(t + 0.5 * dt);
      const x3 = x + 0.5 * dt * v2;
      const v3 = v + 0.5 * dt * a2;
      const a3 = w2 * (x3 - copCmd(t + 0.5 * dt, x3, v3)) - platAccel(t + 0.5 * dt);
      const x4 = x + dt * v3;
      const v4 = v + dt * a3;
      const a4 = w2 * (x4 - copCmd(t + dt, x4, v4)) - platAccel(t + dt);

      x += (dt / 6.0) * (v + 2 * v2 + 2 * v3 + v4);
      v += (dt / 6.0) * (a1 + 2 * a2 + 2 * a3 + a4);

      // Hof (2005) Extrapolated CoM: XcoM = x + v / omega0; primary fall is in - direction
      const xcom = x + v / omega0;
      const mos = bosM - (-xcom);
      if (mos < minMos) minMos = mos;
      if (minMos < -0.25) break;
    }
    return minMos;
  }

  const _bioCache = new Map();

  function evaluateBiomechanics(axis, distSignedMm, peakSpeedMmS, legLengthCm, bodyMassKg) {
    const L_m = clamp(Number(legLengthCm) || 90, 50, 130) / 100.0;
    const M_kg = clamp(Number(bodyMassKg) || 75, 30, 180);
    const cacheKey = `${axis}|${Number(distSignedMm) || 0}|${Number(peakSpeedMmS) || 0}|${L_m.toFixed(4)}|${M_kg.toFixed(2)}`;
    const cached = _bioCache.get(cacheKey);
    if (cached) return cached;

    const lEff = 1.24 * L_m; // Hof et al. (2005) effective pendulum length
    const omega0 = Math.sqrt(GRAVITY / lEff);
    const kin = computeSmoothstepKinematics(distSignedMm, peakSpeedMmS);
    const bosInfo = bosForPerturbation(axis, distSignedMm, legLengthCm);
    const D_m = kin.distMm / 1000.0;
    const shearN = M_kg * kin.peakAccelMS2;

    if (D_m <= 1e-6) {
      const res0 = {
        kin,
        mosMm: bosInfo.bosM * 1000.0,
        vStepMmS: null,
        aStepG: null,
        shearN: 0.0,
        status: "ok",
        fallLabel: "Stationary",
        omega0,
        bosMm: bosInfo.bosM * 1000.0,
      };
      _bioCache.set(cacheKey, res0);
      return res0;
    }

    const mosM = simulateLIPMMinMoS(D_m, kin.effSpeedMmS / 1000.0, bosInfo.bosM, omega0, true);
    const mosMm = mosM * 1000.0;

    // Solve exact stepping threshold v_step (where min MoS == 0) via monotone bisection
    let vLo = 5.0; // mm/s
    let vHi = 1400.0; // mm/s
    let vStepMmS = null;
    let aStepG = null;

    // Check if stepping is even reachable at this distance within min_move_s = 0.2 s
    const vMaxAtMinT = (SMOOTH_KV * kin.distMm) / MIN_MOVE_S;
    const mosAtMax = simulateLIPMMinMoS(D_m, vMaxAtMinT / 1000.0, bosInfo.bosM, omega0, true);
    if (mosAtMax <= 0.0) {
      vHi = Math.max(vLo + 1.0, vMaxAtMinT);
      for (let it = 0; it < 14; it++) {
        const vm = 0.5 * (vLo + vHi);
        const m = simulateLIPMMinMoS(D_m, vm / 1000.0, bosInfo.bosM, omega0, true);
        if (m > 0.0) vLo = vm;
        else vHi = vm;
      }
      vStepMmS = 0.5 * (vLo + vHi);
      const tStep = Math.max(MIN_MOVE_S, SMOOTH_KV * kin.distMm / vStepMmS);
      aStepG = (SMOOTH_KA * kin.distMm / (tStep * tStep)) / (1000.0 * GRAVITY);
    } else {
      // Unconstrained LIPM theoretical threshold (faster than 200 ms min move)
      const mosHigh = simulateLIPMMinMoS(D_m, vHi / 1000.0, bosInfo.bosM, omega0, false);
      if (mosHigh <= 0.0) {
        for (let it = 0; it < 14; it++) {
          const vm = 0.5 * (vLo + vHi);
          const m = simulateLIPMMinMoS(D_m, vm / 1000.0, bosInfo.bosM, omega0, false);
          if (m > 0.0) vLo = vm;
          else vHi = vm;
        }
        vStepMmS = 0.5 * (vLo + vHi);
        const tStep = Math.max(0.05, SMOOTH_KV * kin.distMm / vStepMmS);
        aStepG = (SMOOTH_KA * kin.distMm / (tStep * tStep)) / (1000.0 * GRAVITY);
      }
    }

    let status = "ok";
    if (mosMm < 0) status = "likely";
    else if (mosMm < 15) status = "warn";

    const result = {
      kin,
      mosMm,
      vStepMmS,
      aStepG,
      shearN,
      status,
      fallLabel: bosInfo.fallLabel,
      omega0,
      bosMm: bosInfo.bosM * 1000.0,
    };
    if (_bioCache.size >= 128) _bioCache.clear();
    _bioCache.set(cacheKey, result);
    return result;
  }

  // ==================== HiDPI 2D Canvas Helper ====================

  class HiDPICanvas {
    constructor(canvasEl, onResize) {
      this.canvas = canvasEl;
      this.ctx = canvasEl.getContext("2d", { alpha: false });
      this.w = 1;
      this.h = 1;
      this.dpr = window.devicePixelRatio || 1;
      this._onResize = onResize;
      this._parent = canvasEl.parentElement;
      this.syncSize(true);
      if (typeof ResizeObserver !== "undefined" && this._parent) {
        this._ro = new ResizeObserver(() => this.syncSize(false));
        this._ro.observe(this._parent);
      }
    }

    syncSize(suppressCallback) {
      if (!this._parent) return;
      const rect = this._parent.getBoundingClientRect();
      const w = Math.max(1, Math.floor(rect.width));
      const h = Math.max(1, Math.floor(rect.height));
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const pw = Math.max(1, Math.round(w * dpr));
      const ph = Math.max(1, Math.round(h * dpr));
      if (this.canvas.width !== pw || this.canvas.height !== ph || this.w !== w || this.h !== h || this.dpr !== dpr) {
        this.canvas.width = pw;
        this.canvas.height = ph;
        this.w = w;
        this.h = h;
        this.dpr = dpr;
        if (!suppressCallback && this._onResize) this._onResize();
      }
    }

    begin(bgHex) {
      const ctx = this.ctx;
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      ctx.fillStyle = bgHex || "#0e151e";
      ctx.fillRect(0, 0, this.w, this.h);
      return ctx;
    }
  }

  // ==================== 3D Interactive Hexapod Scene (Three.js) ====================

  class BuilderScene3D {
    constructor(containerEl) {
      this.container = containerEl;
      this.ready = false;
      this.G = defaultSceneGeometry();
      this.scene = null;
      this.camera = null;
      this.renderer = null;
      this.controls = null;
      this.topG = null;
      this.legs = [];
      this.plates = [];

      // Overlay groups
      this.reachGroup = null;
      this.kiteGroup = null;
      this.walkGroup = null;
      this.homeMarker = null;
      this.activeSegMesh = null;

      this.showReach = true;
      this.showKite = true;
      this.showWalk = true;

      this._v0 = new THREE.Vector3();
      this._v1 = new THREE.Vector3();
      this._mT = new THREE.Matrix4();
      this._curPose = [0, 0, 0];
      this._dirty = true;
      this._onDirty = null;

      this.init(this.G);
    }

    markDirty() {
      this._dirty = true;
      if (this._onDirty) this._onDirty();
    }

    init(geomScene) {
      if (typeof THREE === "undefined" || !this.container) return;
      if (geomScene && geomScene.base_j && geomScene.top_j) {
        this.G = Object.assign(defaultSceneGeometry(), geomScene);
      }
      const G = this.G;

      // Avoid leaking a second WebGL context when /api/init returns matching scene geometry
      if (this.ready && this.renderer) {
        this.setPose(this._curPose[0], this._curPose[1], this._curPose[2]);
        this.markDirty();
        return;
      }

      const rect = this.container.getBoundingClientRect();
      const w = Math.max(100, Math.floor(rect.width));
      const h = Math.max(100, Math.floor(rect.height));

      this.scene = new THREE.Scene();
      this.scene.background = new THREE.Color(0x101822);

      this.camera = new THREE.PerspectiveCamera(42, w / h, 0.05, 40);
      this.camera.up.set(0, 0, 1);

      try {
        this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
      } catch (err) {
        console.error("WebGL init failed:", err);
        const msg = document.createElement("div");
        msg.style.cssText = "position:absolute;inset:0;display:flex;align-items:center;justify-content:center;color:#fca5a5;font-size:12px;padding:16px;text-align:center;";
        msg.textContent = "3D WebGL viewport unavailable in this browser session (" + err.message + "). All protocol editing & kinematics still work.";
        this.container.insertBefore(msg, this.container.firstChild);
        return;
      }
      this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
      this.renderer.setSize(w, h, false);
      this.renderer.domElement.style.width = "100%";
      this.renderer.domElement.style.height = "100%";
      this.container.insertBefore(this.renderer.domElement, this.container.firstChild);

      if (typeof THREE.OrbitControls !== "undefined") {
        this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
        this.controls.enableDamping = false;
        this.controls.minDistance = 0.7;
        this.controls.maxDistance = 8.0;
        this.controls.addEventListener("change", () => this.markDirty());
      }

      // Lights
      this.scene.add(new THREE.HemisphereLight(0xf1f5f9, 0x334155, 0.95));
      const sun = new THREE.DirectionalLight(0xffffff, 0.65);
      sun.position.set(2.2, -3.0, 4.2);
      this.scene.add(sun);
      const fill = new THREE.DirectionalLight(0x7dd3fc, 0.25);
      fill.position.set(-2.0, 2.5, 2.0);
      this.scene.add(fill);

      // Floor Grid
      const grid = new THREE.GridHelper(4.8, 24, 0x3b4d63, 0x1d2836);
      grid.rotation.x = Math.PI / 2;
      this.scene.add(grid);

      const mat = (c) => new THREE.MeshLambertMaterial({ color: c });
      const box = (sx, sy, sz, c) => new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat(c));

      // Base slab
      const base = box(G.foot[0], G.foot[1], G.base_t, 0x262b33);
      base.position.z = G.base_t / 2;
      this.scene.add(base);

      // Coordinate triad helper (+X red sway, +Y green surge, +Z blue heave)
      const triad = (parent, at, z, L) => {
        const axes = [
          [L, 0.013, 0.013, 0xef4444, [L / 2, 0, 0]],
          [0.013, L, 0.013, 0x22c55e, [0, L / 2, 0]],
          [0.013, 0.013, L, 0x38bdf8, [0, 0, L / 2]],
        ];
        for (const [a, b, c, col, o] of axes) {
          const m = box(a, b, c, col);
          m.position.set(at[0] + o[0], at[1] + o[1], z + o[2]);
          parent.add(m);
        }
      };
      triad(this.scene, [-G.foot[0] / 2, -G.foot[1] / 2], G.base_t + 0.005, G.triad_l);

      // Base joints
      const sph = new THREE.SphereGeometry(0.028, 12, 8);
      const jm = mat(0x747b85);
      for (const p of G.base_j) {
        const s = new THREE.Mesh(sph, jm);
        s.position.set(p[0], p[1], p[2]);
        this.scene.add(s);
      }

      // Top deck group (rigid transform)
      this.topG = new THREE.Group();
      this.topG.matrixAutoUpdate = false;
      this.scene.add(this.topG);

      const slab = box(G.top_side, G.top_side, G.top_t, 0xd9a441);
      slab.position.z = -G.top_t / 2;
      this.topG.add(slab);

      for (const p of G.top_j) {
        const s = new THREE.Mesh(sph, jm);
        s.position.set(p[0], p[1], p[2]);
        this.topG.add(s);
      }
      triad(this.topG, [0, 0], G.plate_t + 0.005, G.triad_l * 0.85);

      // Red Right (+plate_x) & Blue Left (-plate_x) Bertec Force Plates
      this.plates = [];
      const plateCols = [
        (G.colors && G.colors[0] ? G.colors[0][1] : 0xc0392b),
        (G.colors && G.colors[1] ? G.colors[1][1] : 0x2471a3),
      ];
      for (let i = 0; i < 2; i++) {
        const m = box(G.plate_side, G.plate_side, G.plate_t, plateCols[i]);
        m.position.set(i === 0 ? G.plate_x : -G.plate_x, 0, G.plate_t / 2);
        this.topG.add(m);
        this.plates.push(m);
      }

      // 6 telescoping legs
      const legGeo = new THREE.CylinderGeometry(0.02, 0.02, 1, 10);
      legGeo.rotateX(Math.PI / 2);
      const legMat = mat(0xc9ccd1);
      this.legs = G.base_j.map(() => {
        const m = new THREE.Mesh(legGeo, legMat);
        this.scene.add(m);
        return m;
      });

      // Workspace & Walk Overlay Groups
      this.reachGroup = new THREE.Group();
      this.kiteGroup = new THREE.Group();
      this.walkGroup = new THREE.Group();
      this.homeMarker = new THREE.Group();
      this.scene.add(this.reachGroup);
      this.scene.add(this.kiteGroup);
      this.scene.add(this.walkGroup);
      this.scene.add(this.homeMarker);

      // Build green Home '+' marker
      const hMat = new THREE.MeshBasicMaterial({ color: 0x22c55e });
      const hBar1 = new THREE.Mesh(new THREE.BoxGeometry(0.065, 0.012, 0.006), hMat);
      const hBar2 = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.065, 0.006), hMat);
      this.homeMarker.add(hBar1, hBar2);

      this.setCameraPreset("3d");
      this.setPose(0, 0, 0);

      if (typeof ResizeObserver !== "undefined" && !this._ro) {
        this._ro = new ResizeObserver(() => this.resize());
        this._ro.observe(this.container);
      }
      this.ready = true;
    }

    setCameraPreset(mode) {
      if (!this.camera || !this.controls) return;
      const G = this.G;
      if (mode === "top") {
        this.camera.position.set(0.0, -0.02, G.top_z0 + 1.55);
        this.controls.target.set(0.0, 0.0, G.top_z0);
      } else if (mode === "side") {
        this.camera.position.set(2.35, 0.0, G.top_z0 - 0.05);
        this.controls.target.set(0.0, 0.0, G.top_z0 - 0.15);
      } else {
        this.camera.position.set(
          G.cam_target[0] + G.cam_offset[0],
          G.cam_target[1] + G.cam_offset[1],
          G.cam_target[2] + G.cam_offset[2]
        );
        this.controls.target.set(G.cam_target[0], G.cam_target[1], G.cam_target[2]);
      }
      this.controls.update();
      this.markDirty();
    }

    resize() {
      if (!this.ready || !this.renderer) return;
      const rect = this.container.getBoundingClientRect();
      const w = Math.max(10, Math.floor(rect.width));
      const h = Math.max(10, Math.floor(rect.height));
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
      this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
      this.renderer.setSize(w, h, false);
      this.markDirty();
    }

    setPose(swayMm, surgeMm, heaveMm) {
      if (!this.topG) return;
      const sx = (Number(swayMm) || 0) / 1000.0;
      const sy = (Number(surgeMm) || 0) / 1000.0;
      const sz = this.G.top_z0 + (Number(heaveMm) || 0) / 1000.0;
      this._curPose = [Number(swayMm) || 0, Number(surgeMm) || 0, Number(heaveMm) || 0];

      this._mT.makeTranslation(sx, sy, sz);
      this.topG.matrix.copy(this._mT);
      this.topG.matrixWorldNeedsUpdate = true;

      for (let j = 0; j < 6; j++) {
        const bj = this.G.base_j[j];
        const tj = this.G.top_j[j];
        this._v0.set(bj[0], bj[1], bj[2]);
        this._v1.set(tj[0], tj[1], tj[2]).applyMatrix4(this._mT);
        const L = this._v0.distanceTo(this._v1);
        const leg = this.legs[j];
        leg.position.copy(this._v0).add(this._v1).multiplyScalar(0.5);
        leg.scale.set(1, 1, L);
        leg.lookAt(this._v1);
      }
      this.markDirty();
    }

    _clearGroup(grp) {
      while (grp.children.length > 0) {
        const ch = grp.children[0];
        grp.remove(ch);
        if (ch.geometry) ch.geometry.dispose();
        if (ch.material) {
          if (Array.isArray(ch.material)) ch.material.forEach((m) => m.dispose());
          else ch.material.dispose();
        }
      }
    }

    updateWorkspaceOverlays(homeXyzMm, marginMm) {
      if (!this.ready) return;
      const hx = (Number(homeXyzMm[0]) || 0) / 1000.0;
      const hy = (Number(homeXyzMm[1]) || 0) / 1000.0;
      const hzMm = Number(homeXyzMm[2]) || 0;
      const zOverlay = this.G.top_z0 + hzMm / 1000.0 + this.G.plate_t + 0.012;

      // Update Home marker position
      this.homeMarker.position.set(hx, hy, zOverlay + 0.004);

      // Rebuild Reachability polygon + dashed inner margin polygon
      this._clearGroup(this.reachGroup);
      const radii = reachRadiiAtHeave(hzMm);
      if (radii && reachData) {
        const angles = reachData.angles_deg;
        const outerPts = [];
        const shape = new THREE.Shape();
        for (let i = 0; i < angles.length; i++) {
          const rad = angles[i] * Math.PI / 180.0;
          const r = radii[i] / 1000.0;
          const px = r * Math.cos(rad);
          const py = r * Math.sin(rad);
          outerPts.push(new THREE.Vector3(px, py, zOverlay));
          if (i === 0) shape.moveTo(px, py);
          else shape.lineTo(px, py);
        }
        shape.closePath();

        // Translucent cyan fill
        const fillGeo = new THREE.ShapeGeometry(shape);
        const fillMat = new THREE.MeshBasicMaterial({
          color: 0x38bdf8,
          transparent: true,
          opacity: 0.13,
          side: THREE.DoubleSide,
          depthWrite: false,
        });
        const fillMesh = new THREE.Mesh(fillGeo, fillMat);
        fillMesh.position.z = zOverlay - 0.002;
        this.reachGroup.add(fillMesh);

        // Crisp cyan outline
        const outGeo = new THREE.BufferGeometry().setFromPoints(outerPts);
        const outLine = new THREE.LineLoop(outGeo, new THREE.LineBasicMaterial({ color: 0x38bdf8 }));
        this.reachGroup.add(outLine);

        // Dashed inner margin polygon
        const mMm = Math.max(0, Number(marginMm) || 0);
        if (mMm > 0.5) {
          const innerPts = [];
          for (let i = 0; i < angles.length; i++) {
            const rad = angles[i] * Math.PI / 180.0;
            const r = Math.max(0.01, (radii[i] - mMm) / 1000.0);
            innerPts.push(new THREE.Vector3(r * Math.cos(rad), r * Math.sin(rad), zOverlay + 0.001));
          }
          innerPts.push(innerPts[0].clone());
          const inGeo = new THREE.BufferGeometry().setFromPoints(innerPts);
          const inMat = new THREE.LineDashedMaterial({
            color: 0x2dd4bf,
            dashSize: 0.024,
            gapSize: 0.016,
          });
          const inLine = new THREE.Line(inGeo, inMat);
          inLine.computeLineDistances();
          this.reachGroup.add(inLine);
        }
      }
      this.reachGroup.visible = this.showReach;

      // Rebuild Yellow Speedgoat Convex Kite
      this._clearGroup(this.kiteGroup);
      const lim = limitsForHome(hzMm);
      const kitePts = [
        new THREE.Vector3(lim[2][1] / 1000.0, 0, zOverlay + 0.002),
        new THREE.Vector3(0, lim[1][1] / 1000.0, zOverlay + 0.002),
        new THREE.Vector3(lim[2][0] / 1000.0, 0, zOverlay + 0.002),
        new THREE.Vector3(0, lim[1][0] / 1000.0, zOverlay + 0.002),
      ];
      const kiteGeo = new THREE.BufferGeometry().setFromPoints(kitePts);
      const kiteLine = new THREE.LineLoop(kiteGeo, new THREE.LineBasicMaterial({ color: 0xfacc15 }));
      this.kiteGroup.add(kiteLine);
      this.kiteGroup.visible = this.showKite;
      this.markDirty();
    }

    updateWalkOverlay(steps, homeXyzMm, activeTrialIdx) {
      if (!this.ready) return;
      this._clearGroup(this.walkGroup);
      this.activeSegMesh = null;
      if (!Array.isArray(steps) || steps.length === 0) {
        this.markDirty();
        return;
      }

      const hx = (Number(homeXyzMm[0]) || 0) / 1000.0;
      const hy = (Number(homeXyzMm[1]) || 0) / 1000.0;
      const hzMm = Number(homeXyzMm[2]) || 0;
      const zWalk = this.G.top_z0 + hzMm / 1000.0 + this.G.plate_t + 0.019;
      this._walkMeta = { steps, hx, hy, zWalk };

      // Group line segments by block color
      const byBlock = new Map();
      const forcedCoords = [];

      for (let i = 0; i < steps.length; i++) {
        const s = steps[i];
        const x0 = hx + (s.start[0] / 1000.0);
        const y0 = hy + (s.start[1] / 1000.0);
        const x1 = hx + (s.end[0] / 1000.0);
        const y1 = hy + (s.end[1] / 1000.0);
        const bi = s.blockIdx || 0;

        if (!byBlock.has(bi)) byBlock.set(bi, []);
        byBlock.get(bi).push(new THREE.Vector3(x0, y0, zWalk), new THREE.Vector3(x1, y1, zWalk));

        if (s.boundaryForced) {
          forcedCoords.push([x0, y0]);
        }
      }

      for (const [bi, pts] of byBlock.entries()) {
        const colHex = BLOCK_PALETTE[bi % BLOCK_PALETTE.length];
        const segGeo = new THREE.BufferGeometry().setFromPoints(pts);
        const segMat = new THREE.LineBasicMaterial({ color: colHex });
        this.walkGroup.add(new THREE.LineSegments(segGeo, segMat));
      }

      // Reusable 2-vertex highlight line for scrubbing (updated in-place without rebuilding geometry!)
      const hiGeo = new THREE.BufferGeometry();
      hiGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6), 3));
      this.activeSegMesh = new THREE.Line(hiGeo, new THREE.LineBasicMaterial({ color: 0xffffff }));
      this.activeSegMesh.visible = false;
      this.walkGroup.add(this.activeSegMesh);

      // Red '✕' markers on boundary-forced steps
      if (forcedCoords.length > 0) {
        const xMat = new THREE.MeshBasicMaterial({ color: 0xef4444 });
        const barGeo1 = new THREE.BoxGeometry(0.036, 0.007, 0.005);
        const barGeo2 = new THREE.BoxGeometry(0.036, 0.007, 0.005);
        for (const [fx, fy] of forcedCoords) {
          const g = new THREE.Group();
          const b1 = new THREE.Mesh(barGeo1, xMat);
          b1.rotation.z = Math.PI / 4;
          const b2 = new THREE.Mesh(barGeo2, xMat);
          b2.rotation.z = -Math.PI / 4;
          g.add(b1, b2);
          g.position.set(fx, fy, zWalk + 0.007);
          this.walkGroup.add(g);
        }
      }

      this.walkGroup.visible = this.showWalk;
      this.setActiveWalkTrial(activeTrialIdx);
      this.markDirty();
    }

    setActiveWalkTrial(activeTrialIdx) {
      if (!this.activeSegMesh || !this._walkMeta) return;
      const { steps, hx, hy, zWalk } = this._walkMeta;
      if (activeTrialIdx == null || activeTrialIdx < 0 || activeTrialIdx >= steps.length) {
        if (this.activeSegMesh.visible) {
          this.activeSegMesh.visible = false;
          this.markDirty();
        }
        return;
      }
      const s = steps[activeTrialIdx];
      const attr = this.activeSegMesh.geometry.getAttribute("position");
      attr.setXYZ(0, hx + s.start[0] / 1000.0, hy + s.start[1] / 1000.0, zWalk + 0.005);
      attr.setXYZ(1, hx + s.end[0] / 1000.0, hy + s.end[1] / 1000.0, zWalk + 0.005);
      attr.needsUpdate = true;
      this.activeSegMesh.visible = true;
      this.markDirty();
    }

    render() {
      if (!this.ready || !this._dirty) return;
      this._dirty = false;
      this.renderer.render(this.scene, this.camera);
    }
  }

  // ==================== DOM References ====================

  const dom = {
    selPreset: document.getElementById("sel-preset"),
    btnLoadPreset: document.getElementById("btn-load-preset"),
    btnOpen: document.getElementById("btn-open"),
    btnInspect: document.getElementById("btn-inspect"),
    activeFileLabel: document.getElementById("active-file-label"),
    statusPill: document.getElementById("status-pill"),

    // Tabs
    tabBtns: Array.from(document.querySelectorAll(".tab-btn")),
    panes: {
      setup: document.getElementById("pane-setup"),
      types: document.getElementById("pane-types"),
      blocks: document.getElementById("pane-blocks"),
    },
    badgeTtCount: document.getElementById("badge-tt-count"),
    badgeBlkCount: document.getElementById("badge-blk-count"),

    // Setup inputs
    inpProtoName: document.getElementById("inp-proto-name"),
    inpProtoDesc: document.getElementById("inp-proto-desc"),
    btnHomeLevel: document.getElementById("btn-home-level"),
    btnHomeLow: document.getElementById("btn-home-low"),
    inpHomeSway: document.getElementById("inp-home-sway"),
    inpHomeSurge: document.getElementById("inp-home-surge"),
    inpHomeHeave: document.getElementById("inp-home-heave"),
    homeReachReadout: document.getElementById("home-reach-readout"),
    segReturnMode: document.getElementById("seg-return-mode"),
    setupReturnHint: document.getElementById("setup-return-hint"),
    skBoundsBox: document.getElementById("stationkeep-bounds-box"),
    inpSkMargin: document.getElementById("inp-sk-margin"),
    inpSkMaxConsec: document.getElementById("inp-sk-max-consec"),
    inpSkBias: document.getElementById("inp-sk-bias"),
    valSkBias: document.getElementById("val-sk-bias"),
    rowSkFbWindow: document.getElementById("row-sk-fb-window"),
    inpSkFbWin: document.getElementById("inp-sk-fb-win"),
    inpDefSpeed: document.getElementById("inp-def-speed"),
    inpDefStable: document.getElementById("inp-def-stable"),
    inpDefMaxwait: document.getElementById("inp-def-maxwait"),
    inpDefRadius: document.getElementById("inp-def-radius"),
    inpDefSd: document.getElementById("inp-def-sd"),
    chkCuesEnabled: document.getElementById("chk-cues-enabled"),
    cuesFieldsBox: document.getElementById("cues-fields-box"),
    selCuesBeeps: document.getElementById("sel-cues-beeps"),
    inpCuesInterval: document.getElementById("inp-cues-interval"),
    chkCuesWn: document.getElementById("chk-cues-wn"),

    // Trial types tab
    btnTtAdd: document.getElementById("btn-tt-add"),
    btnTtDup: document.getElementById("btn-tt-dup"),
    btnTtDel: document.getElementById("btn-tt-del"),
    btnTtSweepToggle: document.getElementById("btn-tt-sweep-toggle"),
    sweepDrawer: document.getElementById("sweep-drawer"),
    selSweepAxis: document.getElementById("sel-sweep-axis"),
    inpSweepSpeed: document.getElementById("inp-sweep-speed"),
    inpSweepMags: document.getElementById("inp-sweep-mags"),
    chkSweepSym: document.getElementById("chk-sweep-sym"),
    btnSweepApply: document.getElementById("btn-sweep-apply"),
    ttList: document.getElementById("tt-list"),
    ttEditor: document.getElementById("tt-editor"),
    selTtSelect: document.getElementById("sel-tt-select"),
    inpTtLabel: document.getElementById("inp-tt-label"),
    inpTtId: document.getElementById("inp-tt-id"),
    ttParamsBox: document.getElementById("tt-params-box"),
    ttRangeDist: document.getElementById("tt-range-dist"),
    ttQuietRow: document.getElementById("tt-quiet-row"),
    inpTtQuietDur: document.getElementById("inp-tt-quiet-dur"),

    // Blocks tab
    btnBlkAdd: document.getElementById("btn-blk-add"),
    btnBlkQuiet: document.getElementById("btn-blk-quiet"),
    btnBlkDup: document.getElementById("btn-blk-dup"),
    btnBlkUp: document.getElementById("btn-blk-up"),
    btnBlkDown: document.getElementById("btn-blk-down"),
    btnBlkDel: document.getElementById("btn-blk-del"),
    blkList: document.getElementById("blk-list"),
    blkEditor: document.getElementById("blk-editor"),
    inpBlkName: document.getElementById("inp-blk-name"),
    inpBlkCond: document.getElementById("inp-blk-cond"),
    selBlkOrder: document.getElementById("sel-blk-order"),
    fldBlkStationkeep: document.getElementById("fld-blk-stationkeep"),
    segBlkReturn: document.getElementById("seg-blk-return"),
    blkSkHint: document.getElementById("blk-sk-hint"),
    blkOrderHint: document.getElementById("blk-order-hint"),
    selBlkDelayMode: document.getElementById("sel-blk-delay-mode"),
    delayFieldsNone: document.getElementById("delay-fields-none"),
    delayFieldsFixed: document.getElementById("delay-fields-fixed"),
    delayFieldsUniform: document.getElementById("delay-fields-uniform"),
    delayFieldsExp: document.getElementById("delay-fields-exp"),
    delayFieldsNormal: document.getElementById("delay-fields-normal"),
    inpBlkDelayS: document.getElementById("inp-blk-delay-s"),
    inpBlkUMin: document.getElementById("inp-blk-u-min"),
    inpBlkUMax: document.getElementById("inp-blk-u-max"),
    inpBlkEMin: document.getElementById("inp-blk-e-min"),
    inpBlkEMax: document.getElementById("inp-blk-e-max"),
    inpBlkEMed: document.getElementById("inp-blk-e-med"),
    inpBlkELam: document.getElementById("inp-blk-e-lam"),
    inpBlkNMin: document.getElementById("inp-blk-n-min"),
    inpBlkNMax: document.getElementById("inp-blk-n-max"),
    inpBlkNMean: document.getElementById("inp-blk-n-mean"),
    inpBlkNSd: document.getElementById("inp-blk-n-sd"),
    selBlkBeeps: document.getElementById("sel-blk-beeps"),
    inpBlkBeepGap: document.getElementById("inp-blk-beep-gap"),
    blkRhythmHint: document.getElementById("blk-rhythm-hint"),
    selBlkVoice: document.getElementById("sel-blk-voice"),
    rowBlkVoiceCustom: document.getElementById("row-blk-voice-custom"),
    inpBlkVoiceCustom: document.getElementById("inp-blk-voice-custom"),
    chkBlkGrade: document.getElementById("chk-blk-grade"),
    blkTotalReps: document.getElementById("blk-total-reps"),
    blkCountsGrid: document.getElementById("blk-counts-grid"),

    // Build / Export card
    btnBuild: document.getElementById("btn-build"),
    inpSeed: document.getElementById("inp-seed"),
    btnRandSeed: document.getElementById("btn-rand-seed"),
    validationBox: document.getElementById("validation-box"),
    buildErrorBox: document.getElementById("build-error-box"),
    metTrials: document.getElementById("met-trials"),
    metDuration: document.getElementById("met-duration"),
    metHome: document.getElementById("met-home"),
    metExcursion: document.getElementById("met-excursion"),
    metMargin: document.getElementById("met-margin"),
    metForced: document.getElementById("met-forced"),
    btnSaveJson: document.getElementById("btn-save-json"),
    btnExportBlocks: document.getElementById("btn-export-blocks"),
    saveToast: document.getElementById("save-toast"),

    // 3D Panel
    sceneWrap: document.getElementById("scene3d-wrap"),
    btnOvReach: document.getElementById("btn-ov-reach"),
    btnOvKite: document.getElementById("btn-ov-kite"),
    btnOvWalk: document.getElementById("btn-ov-walk"),
    btnCam3d: document.getElementById("btn-cam-3d"),
    btnCamTop: document.getElementById("btn-cam-top"),
    btnCamSide: document.getElementById("btn-cam-side"),
    btnCamReset: document.getElementById("btn-cam-reset"),
    hudPose: document.getElementById("hud-pose"),
    hudTrial: document.getElementById("hud-trial"),
    hudMargin: document.getElementById("hud-margin"),

    // Kinematics Panel (Visualization-Only + Subject Mechanics + Citations)
    kinTtPill: document.getElementById("kin-tt-pill"),
    inpSubjL: document.getElementById("inp-subj-L"),
    inpSubjM: document.getElementById("inp-subj-M"),
    kinShearBadge: document.getElementById("kin-shear-badge"),
    kinStepBadge: document.getElementById("kin-step-badge"),
    kinAxisSeg: document.getElementById("kin-axis-seg"),
    kinDirSeg: document.getElementById("kin-dir-seg"),
    kinDist: document.getElementById("kin-dist"),
    kinSpeed: document.getElementById("kin-speed"),
    kinAccel: document.getElementById("kin-accel"),
    kinDur: document.getElementById("kin-dur"),
    kinLimitWarn: document.getElementById("kin-limit-warn"),
    kinRoAxis: document.getElementById("kin-ro-axis"),
    kinRoDist: document.getElementById("kin-ro-dist"),
    kinRoSpeed: document.getElementById("kin-ro-speed"),
    kinRoAccel: document.getElementById("kin-ro-accel"),
    kinRoDur: document.getElementById("kin-ro-dur"),
    kinRoWarn: document.getElementById("kin-ro-warn"),
    btnEditInTt: document.getElementById("btn-edit-in-tt"),
    kinMetaPos: document.getElementById("kin-meta-pos"),
    kinMetaVel: document.getElementById("kin-meta-vel"),
    kinMetaAcc: document.getElementById("kin-meta-acc"),
    cvKinPos: document.getElementById("cv-kin-pos"),
    cvKinVel: document.getElementById("cv-kin-vel"),
    cvKinAcc: document.getElementById("cv-kin-acc"),
    btnLitDetails: document.getElementById("btn-lit-details"),
    litPopover: document.getElementById("lit-popover"),
    litMechLive: document.getElementById("lit-mech-live"),
    btnLitClose: document.getElementById("btn-lit-close"),

    // Bottom Timeline Scrubber
    timelineBar: document.getElementById("timeline-bar"),
    btnTlPlay: document.getElementById("btn-tl-play"),
    btnTlPrev: document.getElementById("btn-tl-prev"),
    btnTlNext: document.getElementById("btn-tl-next"),
    tlSpeedSeg: document.getElementById("tl-speed-seg"),
    tlTime: document.getElementById("tl-time"),
    tlStalePill: document.getElementById("tl-stale-pill"),
    tlActiveSeg: document.getElementById("tl-active-seg"),
    tlPoseReadout: document.getElementById("tl-pose-readout"),
    tlCanvasWrap: document.getElementById("tl-canvas-wrap"),
    cvTimeline: document.getElementById("cv-timeline"),
    tlDisabledOverlay: document.getElementById("tl-disabled-overlay"),
    tlHoverTip: document.getElementById("tl-hover-tip"),
    tlSlider: document.getElementById("tl-slider"),

    // Built Delay Outcome Mini-Plots & Expanded Modal
    tlOutcomesCol: document.getElementById("tl-outcomes-col"),
    btnDistExpand: document.getElementById("btn-dist-expand"),
    cardDistDelay: document.getElementById("card-dist-delay"),
    cardDistRatio: document.getElementById("card-dist-ratio"),
    distDelayStat: document.getElementById("dist-delay-stat"),
    distRatioStat: document.getElementById("dist-ratio-stat"),
    cvDistDelay: document.getElementById("cv-dist-delay"),
    cvDistRatio: document.getElementById("cv-dist-ratio"),
    distModal: document.getElementById("dist-modal"),
    btnDistModalClose: document.getElementById("btn-dist-modal-close"),
    cvDistLgDelay: document.getElementById("cv-dist-lg-delay"),
    cvDistLgRatio: document.getElementById("cv-dist-lg-ratio"),
    distLgDelayMeta: document.getElementById("dist-lg-delay-meta"),
    distLgRatioMeta: document.getElementById("dist-lg-ratio-meta"),
    distTableBody: document.getElementById("dist-table-body"),

    // Modal
    inspectModal: document.getElementById("inspect-modal"),
    mtabTable: document.getElementById("mtab-table"),
    mtabJson: document.getElementById("mtab-json"),
    btnCopyJson: document.getElementById("btn-copy-json"),
    btnModalClose: document.getElementById("btn-modal-close"),
    modalPaneTable: document.getElementById("modal-pane-table"),
    modalPaneJson: document.getElementById("modal-pane-json"),
    inspectTableBody: document.getElementById("inspect-table-body"),
    inspectJsonPre: document.getElementById("inspect-json-pre"),
  };

  // ==================== Application State ====================

  const state = {
    config: {
      name: "experiment",
      description: "",
      seed: 0,
      home_xyz_mm: [0, 0, 0],
      return_mode: "return_always",
      stationkeep: Object.assign({}, STATIONKEEP_DEFAULTS),
      defaults: {
        peak_speed_mm_s: 150,
        thresh_seconds_cop_stable: 1.0,
        cop_radius_mm: 30,
        cop_sd_mm: 5,
        max_wait_s: 6.0,
      },
      cues: null,
      trial_types: [],
      blocks: [],
    },
    selectedTtIdx: 0,
    selectedBlkIdx: 0,
    activePath: null,
    defaultDir: "",
    presets: [],

    // Build / Timeline state
    buildStatus: "edited", // "edited" | "valid" | "error"
    buildError: "",
    builtSpec: null,
    builtTimeline: null, // normalized { total_s, home_xyz_mm, segments, blocks, n_trials, trial_starts_s }
    builtWalkSteps: [],
    builtStats: null,
    timelineStale: false,

    // Playback state
    playing: false,
    playSpeed: 1.0,
    scrubT: 0.0,
    lastFrameMs: 0,
    activeScrubTrialIdx: -1,
    activeScrubMoveU: null, // [0..1] when scrubbing inside a movetgt segment matching selected TT

    // Subject anthropometrics for stepping threshold
    subjLegCm: 90.0,
    subjMassKg: 75.0,
  };

  // ==================== Instantiate Visualizers ====================

  const scene3d = new BuilderScene3D(dom.sceneWrap);
  let _kinRedrawPending = false;
  function scheduleKinRedraw() {
    if (_kinRedrawPending) return;
    _kinRedrawPending = true;
    requestAnimationFrame(() => {
      _kinRedrawPending = false;
      drawKinematicsPlots();
    });
  }
  const kinSurfaces = {
    pos: new HiDPICanvas(dom.cvKinPos, scheduleKinRedraw),
    vel: new HiDPICanvas(dom.cvKinVel, scheduleKinRedraw),
    acc: new HiDPICanvas(dom.cvKinAcc, scheduleKinRedraw),
  };
  const tlSurface = new HiDPICanvas(dom.cvTimeline, () => drawTimelineCanvas());
  const distDelaySurface = new HiDPICanvas(dom.cvDistDelay, () => drawMiniDistPlots());
  const distRatioSurface = new HiDPICanvas(dom.cvDistRatio, () => drawMiniDistPlots());
  const distLgDelaySurface = new HiDPICanvas(dom.cvDistLgDelay, () => {
    if (dom.distModal && !dom.distModal.classList.contains("hidden")) drawExpandedDistPlots();
  });
  const distLgRatioSurface = new HiDPICanvas(dom.cvDistLgRatio, () => {
    if (dom.distModal && !dom.distModal.classList.contains("hidden")) drawExpandedDistPlots();
  });

  // ==================== Config Normalization & Dirty Tracking ====================

  function normalizeConfig(raw) {
    const c = raw && typeof raw === "object" ? raw : {};
    const home = Array.isArray(c.home_xyz_mm) && c.home_xyz_mm.length === 3
      ? c.home_xyz_mm.map((v) => Number(v) || 0)
      : [0, 0, 0];

    const defs = Object.assign({
      peak_speed_mm_s: 150,
      thresh_seconds_cop_stable: 1.0,
      cop_radius_mm: 30,
      cop_sd_mm: 5,
      max_wait_s: 6.0,
    }, c.defaults || {});

    const trialTypes = Array.isArray(c.trial_types) ? c.trial_types.map((tt, idx) => ({
      id: String(tt.id || ("type_" + (idx + 1))),
      label: String(tt.label || tt.id || ("Trial Type " + (idx + 1))),
      axis: (tt.axis === "sway" || tt.axis === 2) ? "sway" : "surge",
      distance_mm: Number(tt.distance_mm) || 0,
      peak_speed_mm_s: isFiniteNum(Number(tt.peak_speed_mm_s)) && Number(tt.peak_speed_mm_s) > 0
        ? Number(tt.peak_speed_mm_s)
        : Number(defs.peak_speed_mm_s),
      trial_kind: tt.trial_kind || undefined,
      duration_s: tt.duration_s != null ? Number(tt.duration_s) : undefined,
      thresh_seconds_cop_stable: tt.thresh_seconds_cop_stable != null ? Number(tt.thresh_seconds_cop_stable) : undefined,
      max_wait_s: tt.max_wait_s != null ? Number(tt.max_wait_s) : undefined,
      cop_radius_mm: tt.cop_radius_mm != null ? Number(tt.cop_radius_mm) : undefined,
      cop_sd_mm: tt.cop_sd_mm != null ? Number(tt.cop_sd_mm) : undefined,
    })) : [];

    // Infer protocol-level return_mode and stationkeep from config or blocks
    const rawBlocks = Array.isArray(c.blocks) ? c.blocks : [];
    let protoReturnMode = c.return_mode ? (isStationkeepMode(c.return_mode) ? "return_stationkeep" : "return_always") : "return_always";
    let protoSk = Object.assign({}, STATIONKEEP_DEFAULTS, c.stationkeep || {});

    if (!c.return_mode && rawBlocks.length > 0) {
      const anySk = rawBlocks.some((b) => {
        const om = normalizeOrderMode(b && b.order_mode);
        return om !== "predictable_blocked" && isStationkeepMode(b && b.return_mode);
      });
      if (anySk) {
        protoReturnMode = "return_stationkeep";
        const firstSk = rawBlocks.find((b) => b && b.stationkeep && typeof b.stationkeep === "object");
        if (firstSk) protoSk = Object.assign({}, STATIONKEEP_DEFAULTS, firstSk.stationkeep);
      }
    }

    const blocks = rawBlocks.map((b, idx) => {
      const blk = Object.assign({
        name: "Block " + (idx + 1),
        condition: "",
        order_mode: "predictable_blocked",
        delay_mode: "fixed",
        delay_s: 0.5,
        delay_min_s: 0.5,
        delay_max_s: 4.0,
        counts: {},
      }, b || {});
      blk.order_mode = normalizeOrderMode(blk.order_mode);

      const quietOnly = isBlockQuietOnlyForTypes(blk, trialTypes);
      const rawRm = b && b.return_mode != null ? String(b.return_mode).trim() : "";
      const hasExplicitRm = rawRm !== "" && rawRm.toLowerCase() !== "default";
      const explicitIsSk = hasExplicitRm && isStationkeepMode(b.return_mode);

      if (blk.order_mode === "predictable_blocked" || quietOnly) {
        blk._ui_return_mode = "default";
        blk.return_mode = "return_always";
      } else if (blk.order_mode === "alternating") {
        // Opt-in only for alternating blocks; defaults OFF unless explicitly saved as stationkeep
        blk._ui_return_mode = explicitIsSk ? "return_stationkeep" : "default";
        blk.return_mode = explicitIsSk ? "return_stationkeep" : "return_always";
      } else {
        // unpredictable_random: follows Setup by default, preserves explicit per-block override
        if (hasExplicitRm) {
          const normRm = explicitIsSk ? "return_stationkeep" : "return_always";
          blk._ui_return_mode = normRm === protoReturnMode ? "default" : normRm;
          blk.return_mode = normRm;
        } else {
          blk._ui_return_mode = "default";
          blk.return_mode = protoReturnMode;
        }
      }
      if (b && b.stationkeep) {
        blk.stationkeep = Object.assign({}, protoSk, b.stationkeep);
      }
      return blk;
    });

    const cues = c.cues && typeof c.cues === "object"
      ? Object.assign({ enabled: true, beeps: 2, interval_s: 0.5, white_noise: true }, c.cues)
      : null;

    return {
      name: String(c.name || "experiment"),
      description: String(c.description || ""),
      seed: Number.isFinite(Number(c.seed)) ? Math.round(Number(c.seed)) : 0,
      home_xyz_mm: home,
      return_mode: isStationkeepMode(protoReturnMode) ? "return_stationkeep" : "return_always",
      stationkeep: protoSk,
      defaults: defs,
      cues,
      trial_types: trialTypes,
      blocks,
    };
  }

  function isStationkeepMode(val) {
    if (val === 1 || val === true) return true;
    const s = String(val || "").trim().toLowerCase();
    return s === "return_stationkeep" || s === "stationkeep" || s === "no_return" || s === "1";
  }

  function isBlockQuietOnlyForTypes(blk, trialTypes) {
    if (!blk || !blk.counts) return false;
    const ttById = new Map((trialTypes || []).map((t) => [t.id, t]));
    let total = 0;
    let hasPerturb = false;
    for (const [ttId, rawCnt] of Object.entries(blk.counts)) {
      const cnt = Math.max(0, Math.round(Number(rawCnt) || 0));
      if (cnt <= 0) continue;
      total += cnt;
      const tt = ttById.get(ttId);
      if (tt && tt.trial_kind !== "quiet_stance" && Math.abs(Number(tt.distance_mm) || 0) >= 1e-6) {
        hasPerturb = true;
      }
    }
    return total > 0 && !hasPerturb;
  }

  function isBlockQuietOnly(blk) {
    return isBlockQuietOnlyForTypes(blk, state.config.trial_types);
  }

  function blockStationkeepEligibility(blk) {
    if (!blk) return "blocked";
    const mode = normalizeOrderMode(blk.order_mode);
    if (mode === "predictable_blocked") return "blocked";
    if (isBlockQuietOnly(blk)) return "quiet";
    if (mode === "alternating") return "alternating";
    return "random";
  }

  function effectiveBlockStationkeep(blk) {
    if (!blk) return false;
    const elig = blockStationkeepEligibility(blk);
    if (elig === "blocked" || elig === "quiet") return false;
    if (elig === "alternating") return blk._ui_return_mode === "return_stationkeep";
    if (blk._ui_return_mode === "return_stationkeep") return true;
    if (blk._ui_return_mode === "return_always") return false;
    return state.config.return_mode === "return_stationkeep";
  }

  function syncBlockReturnModesFromSetup() {
    for (const b of state.config.blocks) {
      b.return_mode = effectiveBlockStationkeep(b) ? "return_stationkeep" : "return_always";
    }
  }

  function exportableConfig() {
    const c = state.config;
    const sk = {
      margin_mm: Number(c.stationkeep.margin_mm) || 0,
      center_bias: Number(c.stationkeep.center_bias) || 0,
      max_consecutive_dir: Math.max(0, Math.round(Number(c.stationkeep.max_consecutive_dir) || 0)),
      feedback_window_s: anyBlockHasGradeFeedback() ? Math.max(0, Number(c.stationkeep.feedback_window_s) || 0) : 0.0,
    };

    const blocksOut = c.blocks.map((b) => {
      const effSk = effectiveBlockStationkeep(b);
      const effReturn = effSk ? "return_stationkeep" : "return_always";
      const out = {
        name: b.name || "Block",
        condition: b.condition || "",
        order_mode: normalizeOrderMode(b.order_mode),
        delay_mode: b.delay_mode || "none",
        delay_s: Number(b.delay_s) || 0,
        delay_min_s: Number(b.delay_min_s) || 0,
        delay_max_s: Number(b.delay_max_s) || 0,
        return_mode: effReturn,
        counts: Object.assign({}, b.counts || {}),
      };
      if (out.delay_mode === "random_exponential") {
        if (isFiniteNum(Number(b.delay_lambda)) && Number(b.delay_lambda) > 0) {
          out.delay_lambda = Number(b.delay_lambda);
        }
        if (isFiniteNum(Number(b.delay_median_s))) {
          out.delay_median_s = Number(b.delay_median_s);
        }
      } else if (out.delay_mode === "random_normal") {
        out.delay_mean_s = Number(b.delay_mean_s != null ? b.delay_mean_s : 2.0);
        out.delay_sd_s = Number(b.delay_sd_s != null ? b.delay_sd_s : 0.75);
      }
      if (b.beeps !== undefined && b.beeps !== "" && b.beeps !== null) {
        out.beeps = Number(b.beeps);
      }
      if (b.beep_gap_s !== undefined && b.beep_gap_s !== "" && b.beep_gap_s !== null) {
        out.beep_gap_s = Number(b.beep_gap_s);
      }
      if (b.voice_cue) out.voice_cue = String(b.voice_cue);
      if (b.grade_feedback) out.grade_feedback = true;
      if (effSk) {
        out.stationkeep = Object.assign({}, sk);
      }
      return out;
    });

    const ttOut = c.trial_types.map((tt) => {
      const o = {
        id: tt.id,
        label: tt.label,
        axis: tt.axis,
        distance_mm: Number(tt.distance_mm) || 0,
        peak_speed_mm_s: Number(tt.peak_speed_mm_s) || Number(c.defaults.peak_speed_mm_s) || 150,
      };
      if (tt.trial_kind) o.trial_kind = tt.trial_kind;
      if (tt.duration_s != null) o.duration_s = Number(tt.duration_s);
      if (tt.thresh_seconds_cop_stable != null) o.thresh_seconds_cop_stable = Number(tt.thresh_seconds_cop_stable);
      if (tt.max_wait_s != null) o.max_wait_s = Number(tt.max_wait_s);
      if (tt.cop_radius_mm != null) o.cop_radius_mm = Number(tt.cop_radius_mm);
      if (tt.cop_sd_mm != null) o.cop_sd_mm = Number(tt.cop_sd_mm);
      return o;
    });

    return {
      name: (c.name || "experiment").trim() || "experiment",
      description: c.description || "",
      seed: Math.round(Number(c.seed) || 0),
      home_xyz_mm: c.home_xyz_mm.map((v) => Number(v) || 0),
      return_mode: c.return_mode,
      stationkeep: sk,
      defaults: {
        peak_speed_mm_s: Number(c.defaults.peak_speed_mm_s) || 150,
        thresh_seconds_cop_stable: Number(c.defaults.thresh_seconds_cop_stable) || 1.0,
        cop_radius_mm: Number(c.defaults.cop_radius_mm) || 30,
        cop_sd_mm: Number(c.defaults.cop_sd_mm) || 5,
        max_wait_s: Number(c.defaults.max_wait_s) || 6.0,
      },
      cues: c.cues && c.cues.enabled ? {
        enabled: true,
        beeps: Number(c.cues.beeps) || 0,
        interval_s: Number(c.cues.interval_s) || 0.5,
        white_noise: Boolean(c.cues.white_noise),
      } : null,
      trial_types: ttOut,
      blocks: blocksOut,
    };
  }

  function anyBlockUsesStationkeep() {
    return state.config.blocks.some((b) => effectiveBlockStationkeep(b));
  }

  function anyBlockHasGradeFeedback() {
    return state.config.blocks.some((b) => Boolean(b.grade_feedback));
  }

  function markEdited() {
    state.buildStatus = "edited";
    state.buildError = "";
    if (state.builtTimeline) {
      state.timelineStale = true;
    }
    updateStatusUI();
  }

  function switchToTab(key) {
    dom.tabBtns.forEach((b) => {
      const active = b.dataset.tab === key;
      b.classList.toggle("active", active);
      b.setAttribute("aria-selected", active ? "true" : "false");
    });
    Object.entries(dom.panes).forEach(([k, pane]) => {
      pane.classList.toggle("active", k === key);
    });
  }

  function validateConfigAndHighlight() {
    const c = state.config;
    const issues = []; // { tab, severity: "error"|"warn", msg, el, ttIdx, blkIdx }

    // Clear previous inline highlights
    const allFields = [
      dom.inpProtoName, dom.inpHomeSway, dom.inpHomeSurge, dom.inpHomeHeave,
      dom.inpDefSpeed, dom.inpDefStable, dom.inpDefMaxwait, dom.inpDefRadius, dom.inpDefSd,
      dom.inpTtLabel, dom.inpTtId, dom.kinDist, dom.kinSpeed,
      dom.inpBlkName, dom.inpBlkUMin, dom.inpBlkUMax, dom.inpBlkEMin, dom.inpBlkEMax,
      dom.inpBlkEMed, dom.inpBlkELam, dom.inpBlkNMin, dom.inpBlkNMax, dom.inpBlkNSd,
      dom.inpBlkVoiceCustom, dom.blkCountsGrid,
    ];
    for (const el of allFields) {
      if (el) el.classList.remove("field-invalid", "field-warn");
    }

    const markEl = (el, sev) => {
      if (!el) return;
      el.classList.add(sev === "error" ? "field-invalid" : "field-warn");
    };

    // --- Setup Tab ---
    if (!String(c.name || "").trim()) {
      issues.push({ tab: "setup", severity: "error", msg: "Setup: Protocol Name is empty", el: dom.inpProtoName });
      markEl(dom.inpProtoName, "error");
    }
    if (!homeOk(c.home_xyz_mm)) {
      issues.push({ tab: "setup", severity: "error", msg: "Setup: Home XYZ outside safe bounds (|X|,|Y| ≤ 50, Z ∈ −30..0 mm)", el: dom.inpHomeHeave });
      markEl(dom.inpHomeSway, "error");
      markEl(dom.inpHomeSurge, "error");
      markEl(dom.inpHomeHeave, "error");
    }
    const defSpd = Number(c.defaults.peak_speed_mm_s);
    if (!isFiniteNum(defSpd) || defSpd <= 0 || defSpd > MAX_SPEED_MM_S) {
      issues.push({ tab: "setup", severity: "error", msg: "Setup: Default Peak Speed must be 1–" + MAX_SPEED_MM_S + " mm/s", el: dom.inpDefSpeed });
      markEl(dom.inpDefSpeed, "error");
    }
    if (!(Number(c.defaults.cop_radius_mm) > 0)) {
      issues.push({ tab: "setup", severity: "error", msg: "Setup: CoP Radius must be > 0 mm", el: dom.inpDefRadius });
      markEl(dom.inpDefRadius, "error");
    }
    if (!(Number(c.defaults.cop_sd_mm) > 0)) {
      issues.push({ tab: "setup", severity: "error", msg: "Setup: CoP SD must be > 0 mm", el: dom.inpDefSd });
      markEl(dom.inpDefSd, "error");
    }
    if (!(Number(c.defaults.max_wait_s) > 0)) {
      issues.push({ tab: "setup", severity: "error", msg: "Setup: Max Wait must be > 0 s", el: dom.inpDefMaxwait });
      markEl(dom.inpDefMaxwait, "error");
    }

    // --- Trial Types Tab ---
    if (!c.trial_types || c.trial_types.length === 0) {
      issues.push({ tab: "types", severity: "error", msg: "Trial Types: Add at least 1 trial type" });
    } else {
      const lim = limitsForHome(c.home_xyz_mm[2]);
      c.trial_types.forEach((tt, idx) => {
        const isSel = idx === state.selectedTtIdx;
        const nameLbl = tt.label || tt.id || ("Type #" + (idx + 1));
        if (!String(tt.label || "").trim()) {
          issues.push({ tab: "types", severity: "warn", msg: "Trial Type #" + (idx + 1) + ": Label is blank", el: dom.inpTtLabel, ttIdx: idx });
          if (isSel) markEl(dom.inpTtLabel, "warn");
        }
        if (!String(tt.id || "").trim()) {
          issues.push({ tab: "types", severity: "error", msg: "Trial Type #" + (idx + 1) + ": ID is required", el: dom.inpTtId, ttIdx: idx });
          if (isSel) markEl(dom.inpTtId, "error");
        }
        const isQuiet = tt.trial_kind === "quiet_stance" || Math.abs(Number(tt.distance_mm) || 0) < 1e-6;
        if (!isQuiet) {
          const spd = Number(tt.peak_speed_mm_s);
          if (!isFiniteNum(spd) || spd <= 0 || spd > MAX_SPEED_MM_S) {
            issues.push({ tab: "types", severity: "error", msg: "Trial Type '" + nameLbl + "': Peak speed must be 1–" + MAX_SPEED_MM_S + " mm/s", el: dom.kinSpeed, ttIdx: idx });
            if (isSel) markEl(dom.kinSpeed, "error");
          } else {
            const kin = computeSmoothstepKinematics(tt.distance_mm, spd);
            if (kin.peakAccelG > MAX_ACCEL_G + 1e-4) {
              issues.push({ tab: "types", severity: "warn", msg: "Trial Type '" + nameLbl + "': Peak accel " + kin.peakAccelG.toFixed(2) + " g exceeds 0.66 g limit", el: dom.kinSpeed, ttIdx: idx });
              if (isSel) markEl(dom.kinSpeed, "warn");
            }
          }
          const targetSw = c.home_xyz_mm[0] + (tt.axis === "sway" ? Number(tt.distance_mm) : 0);
          const targetSu = c.home_xyz_mm[1] + (tt.axis === "surge" ? Number(tt.distance_mm) : 0);
          if (!inKite(targetSw, targetSu, lim)) {
            issues.push({ tab: "types", severity: "error", msg: "Trial Type '" + nameLbl + "': Target exceeds workspace reach from Home", el: dom.kinDist, ttIdx: idx });
            if (isSel) markEl(dom.kinDist, "error");
          }
        }
      });
    }

    // --- Blocks Tab ---
    if (!c.blocks || c.blocks.length === 0) {
      issues.push({ tab: "blocks", severity: "error", msg: "Blocks: Add at least 1 block" });
    } else {
      c.blocks.forEach((blk, idx) => {
        const isSel = idx === state.selectedBlkIdx;
        const bName = (blk.name || "").trim() || ("Block #" + (idx + 1));
        if (!String(blk.name || "").trim()) {
          issues.push({ tab: "blocks", severity: "warn", msg: "Block #" + (idx + 1) + ": Name is blank", el: dom.inpBlkName, blkIdx: idx });
          if (isSel) markEl(dom.inpBlkName, "warn");
        }
        if (blockTrialTotal(blk) <= 0) {
          issues.push({ tab: "blocks", severity: "error", msg: "Block '" + bName + "': Set at least 1 trial repetition", el: dom.blkCountsGrid, blkIdx: idx });
          if (isSel) markEl(dom.blkCountsGrid, "error");
        }
        const dm = blk.delay_mode || "none";
        if (dm === "random_uniform" && Number(blk.delay_min_s) > Number(blk.delay_max_s)) {
          issues.push({ tab: "blocks", severity: "error", msg: "Block '" + bName + "': Delay Min > Max", el: dom.inpBlkUMax, blkIdx: idx });
          if (isSel) { markEl(dom.inpBlkUMin, "error"); markEl(dom.inpBlkUMax, "error"); }
        } else if (dm === "random_exponential") {
          const lo = Number(blk.delay_min_s), hi = Number(blk.delay_max_s);
          if (!(hi > lo)) {
            issues.push({ tab: "blocks", severity: "error", msg: "Block '" + bName + "': Exp Delay Max must exceed Min", el: dom.inpBlkEMax, blkIdx: idx });
            if (isSel) markEl(dom.inpBlkEMax, "error");
          }
        } else if (dm === "random_normal") {
          const lo = Number(blk.delay_min_s), hi = Number(blk.delay_max_s);
          if (!(hi > lo) || !(Number(blk.delay_sd_s) > 0)) {
            issues.push({ tab: "blocks", severity: "error", msg: "Block '" + bName + "': Normal Delay requires Max > Min and SD > 0", el: dom.inpBlkNSd, blkIdx: idx });
            if (isSel) markEl(dom.inpBlkNSd, "error");
          }
        }
        if (isSel && dom.selBlkVoice.value === "custom" && !String(blk.voice_cue || "").trim()) {
          issues.push({ tab: "blocks", severity: "warn", msg: "Block '" + bName + "': Enter custom spoken voice phrase", el: dom.inpBlkVoiceCustom, blkIdx: idx });
          markEl(dom.inpBlkVoiceCustom, "warn");
        }
      });
    }

    // Update tab '!' badges
    const tabSev = { setup: null, types: null, blocks: null };
    for (const iss of issues) {
      if (tabSev[iss.tab] !== "error") tabSev[iss.tab] = iss.severity;
    }
    dom.tabBtns.forEach((btn) => {
      const s = tabSev[btn.dataset.tab];
      btn.classList.toggle("has-err", s === "error");
      btn.classList.toggle("has-warn", s === "warn");
    });

    // Update checklist banner above Build button
    const box = dom.validationBox;
    if (!box) return issues;
    if (issues.length === 0) {
      box.classList.add("hidden");
      box.innerHTML = "";
    } else {
      const hasErr = issues.some((i) => i.severity === "error");
      box.classList.remove("hidden");
      box.classList.toggle("has-errors", hasErr);
      box.innerHTML = "";
      const hdr = document.createElement("div");
      hdr.className = "val-hdr";
      hdr.textContent = (hasErr ? "Fields needing attention (" : "Heads up (") + issues.length + ") — click to jump:";
      box.appendChild(hdr);
      issues.slice(0, 4).forEach((iss) => {
        const btn = document.createElement("button");
        btn.type = "button";
        btn.className = "val-item";
        btn.textContent = (iss.severity === "error" ? "• " : "△ ") + iss.msg;
        btn.addEventListener("click", () => {
          switchToTab(iss.tab);
          if (iss.ttIdx != null && iss.ttIdx !== state.selectedTtIdx) {
            state.selectedTtIdx = iss.ttIdx;
            renderTrialTypesList();
            syncSelectedTrialTypeUI();
            syncKinematicsFromSelectedTT(true);
          }
          if (iss.blkIdx != null && iss.blkIdx !== state.selectedBlkIdx) {
            state.selectedBlkIdx = iss.blkIdx;
            renderBlocksList();
            syncSelectedBlockUI();
          }
          if (iss.el && typeof iss.el.focus === "function") {
            iss.el.focus();
            if (typeof iss.el.scrollIntoView === "function") iss.el.scrollIntoView({ block: "nearest" });
          }
        });
        box.appendChild(btn);
      });
    }
    return issues;
  }

  function updateStatusUI() {
    const pill = dom.statusPill;
    pill.classList.remove("status-valid", "status-edited", "status-error");
    if (state.buildStatus === "valid") {
      pill.textContent = "VALID";
      pill.classList.add("status-valid");
    } else if (state.buildStatus === "error") {
      pill.textContent = "ERROR";
      pill.classList.add("status-error");
    } else {
      pill.textContent = "EDITED";
      pill.classList.add("status-edited");
    }

    if (state.buildError) {
      dom.buildErrorBox.textContent = state.buildError;
      dom.buildErrorBox.classList.remove("hidden");
    } else {
      dom.buildErrorBox.textContent = "";
      dom.buildErrorBox.classList.add("hidden");
    }

    dom.tlStalePill.classList.toggle("hidden", !(state.builtTimeline && state.timelineStale));
    validateConfigAndHighlight();
  }

  function showToast(msg, isError) {
    const el = dom.saveToast;
    el.textContent = msg;
    el.classList.toggle("err", Boolean(isError));
    el.classList.add("show");
    clearTimeout(showToast._t);
    showToast._t = setTimeout(() => el.classList.remove("show"), 3600);
  }

  // ==================== Sync Config -> Left Editor UI ====================

  function syncAllUIFromConfig() {
    const c = state.config;

    // Setup tab
    dom.inpProtoName.value = c.name;
    dom.inpProtoDesc.value = c.description;
    dom.inpSeed.value = String(c.seed);

    dom.inpHomeSway.value = String(c.home_xyz_mm[0]);
    dom.inpHomeSurge.value = String(c.home_xyz_mm[1]);
    dom.inpHomeHeave.value = String(c.home_xyz_mm[2]);
    updateHomeReadoutAndOverlay();

    // Return mode segmented control
    const btns = dom.segReturnMode.querySelectorAll(".seg-btn");
    btns.forEach((btn) => btn.classList.toggle("active", btn.dataset.val === c.return_mode));

    dom.inpSkMargin.value = String(c.stationkeep.margin_mm);
    dom.inpSkMaxConsec.value = String(c.stationkeep.max_consecutive_dir);
    dom.inpSkBias.value = String(c.stationkeep.center_bias);
    dom.valSkBias.textContent = Number(c.stationkeep.center_bias).toFixed(2);
    dom.inpSkFbWin.value = String(c.stationkeep.feedback_window_s);
    updateStationkeepVisibility();

    // Defaults
    dom.inpDefSpeed.value = String(c.defaults.peak_speed_mm_s);
    dom.inpDefStable.value = String(c.defaults.thresh_seconds_cop_stable);
    dom.inpDefMaxwait.value = String(c.defaults.max_wait_s);
    dom.inpDefRadius.value = String(c.defaults.cop_radius_mm);
    dom.inpDefSd.value = String(c.defaults.cop_sd_mm);

    // Global cues
    const cuesOn = Boolean(c.cues && c.cues.enabled);
    dom.chkCuesEnabled.checked = cuesOn;
    dom.cuesFieldsBox.classList.toggle("hidden", !cuesOn);
    if (c.cues) {
      dom.selCuesBeeps.value = String(c.cues.beeps != null ? c.cues.beeps : 2);
      dom.inpCuesInterval.value = String(c.cues.interval_s != null ? c.cues.interval_s : 0.5);
      dom.chkCuesWn.checked = Boolean(c.cues.white_noise);
    }

    // Clamp selections
    if (state.selectedTtIdx >= c.trial_types.length) state.selectedTtIdx = Math.max(0, c.trial_types.length - 1);
    if (state.selectedBlkIdx >= c.blocks.length) state.selectedBlkIdx = Math.max(0, c.blocks.length - 1);

    renderTrialTypesList();
    syncSelectedTrialTypeUI();
    renderBlocksList();
    syncSelectedBlockUI();
    syncKinematicsFromSelectedTT(true);
    updateMetricsCard();
  }

  function updateStationkeepVisibility() {
    const blocks = state.config.blocks || [];
    const nSk = blocks.filter((b) => effectiveBlockStationkeep(b)).length;
    const showSk = nSk > 0;
    dom.skBoundsBox.classList.toggle("hidden", !showSk);
    const showFb = showSk && anyBlockHasGradeFeedback();
    dom.rowSkFbWindow.classList.toggle("hidden", !showFb);

    if (dom.setupReturnHint) {
      if (state.config.return_mode === "return_stationkeep") {
        dom.setupReturnHint.classList.remove("hidden");
        if (nSk > 0) {
          dom.setupReturnHint.textContent =
            "Stationkeep active on " + nSk + " of " + blocks.length +
            " block" + (blocks.length === 1 ? "" : "s") +
            " — Blocked & Quiet Stance blocks always return home.";
        } else {
          dom.setupReturnHint.textContent =
            "No randomized blocks active yet — Blocked & Quiet Stance blocks always return home (Alternating can opt in per block).";
        }
      } else if (nSk > 0) {
        dom.setupReturnHint.classList.remove("hidden");
        dom.setupReturnHint.textContent =
          "Stationkeep enabled on " + nSk + " block" + (nSk === 1 ? "" : "s") + " via per-block setting.";
      } else {
        dom.setupReturnHint.classList.add("hidden");
        dom.setupReturnHint.textContent = "";
      }
    }
  }

  function updateHomeReadoutAndOverlay() {
    const h = state.config.home_xyz_mm;
    const lim = limitsForHome(h[2]);
    const ok = homeOk(h);
    const margin = reachMarginAt(h[0], h[1], h[2]);
    const el = dom.homeReachReadout;
    el.classList.remove("warn", "err");
    if (!ok) {
      el.textContent = "Home outside safe Speedgoat range (Z: -30..0, |X|,|Y| <= 50 mm)";
      el.classList.add("err");
    } else {
      const mTxt = isFiniteNum(margin) ? (" · Margin " + margin.toFixed(0) + " mm") : "";
      const boost = h[2] <= -15 ? " [Low-Home Envelope]" : "";
      el.textContent =
        "Surge [" + lim[1][0] + ", +" + lim[1][1] + "] · Sway ±" + lim[2][1] + " mm" + mTxt + boost;
    }

    const effMargin = anyBlockUsesStationkeep() ? (Number(state.config.stationkeep.margin_mm) || 25) : 10;
    scene3d.updateWorkspaceOverlays(h, effMargin);
    if (!state.builtTimeline) {
      scene3d.setPose(h[0], h[1], h[2]);
      updateSceneHud(h, "Idle — at Home", margin);
    }
    dom.metHome.textContent = h.map((v) => Math.round(v)).join(", ");
  }

  // ==================== Trial Types Rendering & Editing ====================

  function colorForTrialType(tt) {
    if (tt.trial_kind === "quiet_stance" || Math.abs(tt.distance_mm) < 1e-6) return "#14b8a6";
    if (tt.axis === "surge") return tt.distance_mm >= 0 ? "#38bdf8" : "#f59e0b";
    return tt.distance_mm >= 0 ? "#22c55e" : "#a855f7";
  }

  function renderTrialTypesList() {
    const list = state.config.trial_types;
    dom.badgeTtCount.textContent = String(list.length);
    dom.ttList.innerHTML = "";
    list.forEach((tt, idx) => {
      const kin = computeSmoothstepKinematics(tt.distance_mm, tt.peak_speed_mm_s);
      const card = document.createElement("div");
      card.className = "item-card" + (idx === state.selectedTtIdx ? " selected" : "");
      card.setAttribute("role", "option");
      card.setAttribute("aria-selected", idx === state.selectedTtIdx ? "true" : "false");

      const isQuiet = tt.trial_kind === "quiet_stance" || Math.abs(tt.distance_mm) < 1e-6;
      const subText = isQuiet
        ? ("Quiet Stance · " + (tt.duration_s || tt.thresh_seconds_cop_stable || 30) + " s")
        : (tt.axis.toUpperCase() + " " + fmtSigned(tt.distance_mm, 0) + " mm · " +
          Math.round(tt.peak_speed_mm_s) + " mm/s · " + Math.round(kin.durationMs) + " ms · " +
          kin.peakAccelG.toFixed(2) + " g");

      card.innerHTML =
        "<div class='item-card-main'>" +
          "<span class='item-dot' style='background:" + colorForTrialType(tt) + "'></span>" +
          "<div class='item-text'>" +
            "<span class='item-title'></span>" +
            "<span class='item-sub mono'></span>" +
          "</div>" +
        "</div>" +
        "<div class='item-badges'>" +
          "<span class='chip-tag " + (isQuiet ? "teal" : "sky") + "'>" +
            (isQuiet ? "QUIET" : (tt.axis === "surge" ? "AP" : "ML")) +
          "</span>" +
        "</div>";
      card.querySelector(".item-title").textContent = tt.label || tt.id;
      card.querySelector(".item-sub").textContent = subText;
      card.addEventListener("click", () => {
        state.selectedTtIdx = idx;
        renderTrialTypesList();
        syncSelectedTrialTypeUI();
        syncKinematicsFromSelectedTT(true);
      });
      dom.ttList.appendChild(card);
    });

    dom.btnTtDup.disabled = list.length === 0;
    dom.btnTtDel.disabled = list.length <= 1;

    // Keep Type ID selector dropdown synced with list
    if (dom.selTtSelect) {
      dom.selTtSelect.innerHTML = "";
      list.forEach((tt, idx) => {
        const opt = document.createElement("option");
        opt.value = String(idx);
        opt.textContent = (tt.id || ("type_" + (idx + 1))) + (tt.label ? (" — " + tt.label) : "");
        dom.selTtSelect.appendChild(opt);
      });
      if (list.length > 0) dom.selTtSelect.value = String(state.selectedTtIdx);
    }
  }

  function syncSelectedTrialTypeUI() {
    const tt = state.config.trial_types[state.selectedTtIdx];
    if (!tt) {
      dom.ttEditor.classList.add("hidden");
      return;
    }
    dom.ttEditor.classList.remove("hidden");
    if (dom.selTtSelect) dom.selTtSelect.value = String(state.selectedTtIdx);
    dom.inpTtLabel.value = tt.label || "";
    dom.inpTtId.value = tt.id || "";
    const isQuiet = tt.trial_kind === "quiet_stance";
    if (dom.ttParamsBox) dom.ttParamsBox.classList.toggle("hidden", isQuiet);
    dom.ttQuietRow.classList.toggle("hidden", !isQuiet);
    if (isQuiet) {
      dom.inpTtQuietDur.value = String(tt.duration_s || tt.thresh_seconds_cop_stable || 30);
    }
  }

  function uniqueTrialTypeId(base) {
    const used = new Set(state.config.trial_types.map((t) => t.id));
    let cand = sanitizeId(base, "trial_type");
    let n = 2;
    while (used.has(cand)) {
      cand = sanitizeId(base, "trial_type") + "_" + n;
      n++;
    }
    return cand;
  }

  function makeAutoLabel(axis, dist) {
    if (Math.abs(dist) < 1e-6) return "Catch Trial (0 mm)";
    if (axis === "surge") return (dist > 0 ? "Anterior Surge" : "Posterior Surge") + " (" + fmtSigned(dist, 0) + " mm)";
    return (dist > 0 ? "Sway Right" : "Sway Left") + " (" + fmtSigned(dist, 0) + " mm)";
  }

  // ==================== Blocks Rendering & Editing ====================

  function blockTrialTotal(blk) {
    if (!blk || !blk.counts) return 0;
    let sum = 0;
    for (const k of Object.keys(blk.counts)) {
      sum += Math.max(0, Math.round(Number(blk.counts[k]) || 0));
    }
    return sum;
  }

  function renderBlocksList() {
    const blocks = state.config.blocks;
    dom.badgeBlkCount.textContent = String(blocks.length);
    dom.blkList.innerHTML = "";

    blocks.forEach((blk, idx) => {
      const nTr = blockTrialTotal(blk);
      const isSk = effectiveBlockStationkeep(blk);
      const col = BLOCK_PALETTE[idx % BLOCK_PALETTE.length];

      const card = document.createElement("div");
      card.className = "item-card" + (idx === state.selectedBlkIdx ? " selected" : "");
      card.setAttribute("role", "option");
      card.setAttribute("aria-selected", idx === state.selectedBlkIdx ? "true" : "false");

      const delayShort = {
        none: "0s",
        fixed: "Fix " + (blk.delay_s || 0) + "s",
        random_uniform: "Unif " + (blk.delay_min_s || 0) + "–" + (blk.delay_max_s || 0) + "s",
        random_exponential: "Exp " + (blk.delay_min_s || 0) + "–" + (blk.delay_max_s || 0) + "s",
        random_normal: "Norm " + (blk.delay_min_s || 0) + "–" + (blk.delay_max_s || 0) + "s",
      }[blk.delay_mode || "none"] || blk.delay_mode;

      const orderMeta = ORDER_MODE_META[normalizeOrderMode(blk.order_mode)];
      card.innerHTML =
        "<div class='item-card-main'>" +
          "<span class='item-dot' style='background:" + col + "'></span>" +
          "<div class='item-text'>" +
            "<span class='item-title'></span>" +
            "<span class='item-sub'></span>" +
          "</div>" +
        "</div>" +
        "<div class='item-badges'>" +
          (isSk ? "<span class='chip-tag teal' title='Stationkeep (no-return) active on this block'>SK</span>" : "") +
          "<span class='chip-tag'>" + delayShort + "</span>" +
          "<span class='chip-tag sky'>" + nTr + " tr</span>" +
        "</div>";
      card.querySelector(".item-title").textContent = (idx + 1) + ". " + (blk.name || "Block " + (idx + 1));
      card.querySelector(".item-sub").textContent = blk.condition || (orderMeta ? orderMeta.label : blk.order_mode);
      card.addEventListener("click", () => {
        state.selectedBlkIdx = idx;
        renderBlocksList();
        syncSelectedBlockUI();
      });
      dom.blkList.appendChild(card);
    });

    dom.btnBlkDup.disabled = blocks.length === 0;
    dom.btnBlkUp.disabled = state.selectedBlkIdx <= 0;
    dom.btnBlkDown.disabled = state.selectedBlkIdx >= blocks.length - 1;
    dom.btnBlkDel.disabled = blocks.length <= 1;
  }

  function effectiveBlockBeepsAndGap(blk) {
    const cues = state.config.cues;
    const cuesOn = Boolean(cues && cues.enabled);
    const hasBlkBeeps = blk && blk.beeps !== undefined && blk.beeps !== null && blk.beeps !== "";
    const beeps = hasBlkBeeps
      ? Math.max(0, Math.min(4, Math.round(Number(blk.beeps) || 0)))
      : (cuesOn ? Math.max(0, Math.min(4, Math.round(Number(cues.beeps) || 0))) : 0);
    const hasBlkGap = blk && blk.beep_gap_s !== undefined && blk.beep_gap_s !== null && blk.beep_gap_s !== "";
    const gapS = hasBlkGap
      ? Math.max(0, Number(blk.beep_gap_s) || 0)
      : (cuesOn ? Math.max(0, Number(cues.interval_s != null ? cues.interval_s : 0.5)) : 0.5);
    return { beeps, gapS };
  }

  function updateBlockRhythmHint(blk) {
    if (!dom.blkRhythmHint || !blk) return;
    const el = dom.blkRhythmHint;
    el.classList.remove("warn", "err");
    if (isBlockQuietOnly(blk)) {
      el.textContent = "Quiet stance block — no perturbation beeps.";
      return;
    }
    const { beeps, gapS } = effectiveBlockBeepsAndGap(blk);
    const dm = blk.delay_mode || "none";
    let dLo = 0, dHi = 0, dTxt = "0s";
    if (dm === "fixed") {
      dLo = dHi = Math.max(0, Number(blk.delay_s) || 0);
      dTxt = dLo.toFixed(2).replace(/\.?0+$/, "") + "s";
    } else if (dm === "random_uniform" || dm === "random_exponential" || dm === "random_normal") {
      dLo = Math.max(0, Number(blk.delay_min_s) || 0);
      dHi = Math.max(dLo, Number(blk.delay_max_s) || dLo);
      dTxt = "[" + dLo.toFixed(2).replace(/\.?0+$/, "") + "–" + dHi.toFixed(2).replace(/\.?0+$/, "") + "s]";
    }
    const gTxt = gapS.toFixed(2).replace(/\.?0+$/, "") + "s";
    const spanS = beeps >= 2 ? (beeps - 1) * gapS : 0;

    if (beeps === 0) {
      el.textContent = "No warning beeps · Delay " + dTxt + " → MOVE";
      return;
    }

    const parts = [];
    for (let i = 1; i <= beeps; i++) parts.push("B" + i);
    const chain = parts.join(" — " + gTxt + " — ");
    let ratioStr = "";
    if (beeps >= 2 && gapS > 1e-6) {
      const rLo = dLo / gapS;
      const rHi = dHi / gapS;
      ratioStr = dHi > dLo + 1e-6
        ? (" (" + rLo.toFixed(1) + "×–" + rHi.toFixed(1) + "× gap)")
        : (" (" + rLo.toFixed(1) + "× gap)");
      if (dm !== "none" && dLo < gapS - 1e-6) {
        el.classList.add("warn");
        ratioStr += " · min < gap";
      }
    }
    const totLo = spanS + dLo;
    const totHi = spanS + dHi;
    const totTxt = totHi > totLo + 1e-6
      ? ("total " + totLo.toFixed(2).replace(/\.?0+$/, "") + "–" + totHi.toFixed(2).replace(/\.?0+$/, "") + "s")
      : ("total " + totLo.toFixed(2).replace(/\.?0+$/, "") + "s");
    el.textContent = chain + " — " + dTxt + " → MOVE" + ratioStr + " · " + totTxt;
  }

  function updateDelayModeFieldsVisibility(mode) {
    dom.delayFieldsNone.classList.toggle("hidden", mode !== "none");
    dom.delayFieldsFixed.classList.toggle("hidden", mode !== "fixed");
    dom.delayFieldsUniform.classList.toggle("hidden", mode !== "random_uniform");
    dom.delayFieldsExp.classList.toggle("hidden", mode !== "random_exponential");
    dom.delayFieldsNormal.classList.toggle("hidden", mode !== "random_normal");
  }

  function syncBlockOrderAndStationkeepUI(blk) {
    if (!blk) return;
    const mode = normalizeOrderMode(blk.order_mode);
    blk.order_mode = mode;
    const meta = ORDER_MODE_META[mode] || ORDER_MODE_META.predictable_blocked;

    dom.selBlkOrder.value = mode;
    dom.selBlkOrder.title = meta.hint;
    if (dom.blkOrderHint) {
      dom.blkOrderHint.textContent = meta.hint;
    }

    const elig = blockStationkeepEligibility(blk);
    const active = effectiveBlockStationkeep(blk);
    const disabled = elig === "blocked" || elig === "quiet";

    let hintTxt = "";
    let tipTxt = "";
    if (elig === "blocked") {
      hintTxt = "Blocked repeats one direction — must home every trial";
      tipTxt = "Blocked trials repeat one direction and must return home after every trial.";
    } else if (elig === "quiet") {
      hintTxt = "Quiet stance stays at home";
      tipTxt = "Quiet stance trials stay at home and always return home.";
    } else if (elig === "alternating") {
      hintTxt = active
        ? "Faster; stays in place between alternating pairs & homes at end"
        : "Homes after every trial (Stationkeep optional for alternating)";
      tipTxt = "Alternating pairs bounce symmetrically; opt into Stationkeep to stay in place between trials and home at end.";
    } else {
      if (active) {
        hintTxt = blk._ui_return_mode === "return_stationkeep"
          ? "Faster; homes at end (block override)"
          : "Faster; homes at end (follows Setup)";
      } else {
        hintTxt = blk._ui_return_mode === "return_always"
          ? "Homes after every trial (block override)"
          : "Homes after every trial (follows Setup)";
      }
      tipTxt = "Randomized blocks can use Stationkeep (faster; stays in place and homes at end of block).";
    }

    if (dom.segBlkReturn) {
      dom.segBlkReturn.classList.toggle("is-disabled", disabled);
      dom.segBlkReturn.title = tipTxt;
      dom.segBlkReturn.querySelectorAll(".mini-seg-btn").forEach((btn) => {
        const isSkBtn = btn.dataset.val === "return_stationkeep";
        btn.classList.toggle("active", isSkBtn ? active : !active);
        btn.disabled = disabled && isSkBtn;
        if (isSkBtn) btn.title = disabled ? tipTxt : "Stationkeep (faster; homes at end of block).";
      });
    }
    if (dom.blkSkHint) {
      dom.blkSkHint.textContent = hintTxt;
      dom.blkSkHint.classList.toggle("is-active", active && !disabled);
      dom.blkSkHint.classList.toggle("is-disabled", disabled);
    }
    if (dom.fldBlkStationkeep) {
      dom.fldBlkStationkeep.title = tipTxt;
    }
  }

  function syncSelectedBlockUI() {
    const blk = state.config.blocks[state.selectedBlkIdx];
    if (!blk) {
      dom.blkEditor.classList.add("hidden");
      return;
    }
    dom.blkEditor.classList.remove("hidden");

    dom.inpBlkName.value = blk.name || "";
    dom.inpBlkCond.value = blk.condition || "";
    syncBlockOrderAndStationkeepUI(blk);

    const dm = blk.delay_mode || "none";
    dom.selBlkDelayMode.value = dm;
    updateDelayModeFieldsVisibility(dm);

    dom.inpBlkDelayS.value = String(blk.delay_s != null ? blk.delay_s : 0.5);
    dom.inpBlkUMin.value = String(blk.delay_min_s != null ? blk.delay_min_s : 0.5);
    dom.inpBlkUMax.value = String(blk.delay_max_s != null ? blk.delay_max_s : 4.0);

    const eLo = blk.delay_min_s != null ? Number(blk.delay_min_s) : 0.5;
    const eHi = blk.delay_max_s != null ? Number(blk.delay_max_s) : 4.0;
    const eLam = (blk.delay_lambda != null && Number(blk.delay_lambda) > 0)
      ? Number(blk.delay_lambda)
      : (truncatedExpLambdaFromMedian(Number(blk.delay_median_s) || 1.5, eLo, eHi) || 0.5624);
    const eMed = truncatedExpMedian(eLo, eHi, eLam);
    dom.inpBlkEMin.value = String(eLo);
    dom.inpBlkEMax.value = String(eHi);
    dom.inpBlkEMed.value = eMed.toFixed(2);
    dom.inpBlkELam.value = eLam.toFixed(4);

    dom.inpBlkNMin.value = String(blk.delay_min_s != null ? blk.delay_min_s : 0.5);
    dom.inpBlkNMax.value = String(blk.delay_max_s != null ? blk.delay_max_s : 4.0);
    dom.inpBlkNMean.value = String(blk.delay_mean_s != null ? blk.delay_mean_s : 2.0);
    dom.inpBlkNSd.value = String(blk.delay_sd_s != null ? blk.delay_sd_s : 0.75);

    dom.selBlkBeeps.value = (blk.beeps !== undefined && blk.beeps !== null && blk.beeps !== "")
      ? String(blk.beeps) : "";
    dom.inpBlkBeepGap.value = String(blk.beep_gap_s != null ? blk.beep_gap_s : 0.5);
    updateBlockRhythmHint(blk);

    const vc = String(blk.voice_cue || "").trim();
    if (!vc) {
      dom.selBlkVoice.value = "";
      dom.rowBlkVoiceCustom.classList.add("hidden");
    } else if (vc.toLowerCase() === "direction") {
      dom.selBlkVoice.value = "direction";
      dom.rowBlkVoiceCustom.classList.add("hidden");
    } else {
      dom.selBlkVoice.value = "custom";
      dom.inpBlkVoiceCustom.value = vc;
      dom.rowBlkVoiceCustom.classList.remove("hidden");
    }

    dom.chkBlkGrade.checked = Boolean(blk.grade_feedback);

    // Repetitions grid
    renderBlockCountsGrid(blk);
  }

  function renderBlockCountsGrid(blk) {
    dom.blkCountsGrid.innerHTML = "";
    if (!blk.counts) blk.counts = {};
    dom.blkTotalReps.textContent = blockTrialTotal(blk) + " trials";

    for (const tt of state.config.trial_types) {
      const cnt = Math.max(0, Math.round(Number(blk.counts[tt.id]) || 0));
      const row = document.createElement("div");
      row.className = "count-row";
      row.innerHTML =
        "<span class='item-dot' style='background:" + colorForTrialType(tt) + "'></span>" +
        "<span class='count-lbl'></span>" +
        "<div class='stepper'>" +
          "<button type='button' class='step-btn' data-d='-1'>−</button>" +
          "<input type='number' class='ctrl-input mono step-inp' min='0' max='500' step='1' value='" + cnt + "'>" +
          "<button type='button' class='step-btn' data-d='1'>+</button>" +
        "</div>";
      row.querySelector(".count-lbl").textContent = tt.label || tt.id;
      const inp = row.querySelector("input");

      const applyCount = (val) => {
        const nv = Math.max(0, Math.min(500, Math.round(Number(val) || 0)));
        if (nv === 0) delete blk.counts[tt.id];
        else blk.counts[tt.id] = nv;
        inp.value = String(nv);
        dom.blkTotalReps.textContent = blockTrialTotal(blk) + " trials";
        blk.return_mode = effectiveBlockStationkeep(blk) ? "return_stationkeep" : "return_always";
        syncBlockOrderAndStationkeepUI(blk);
        updateStationkeepVisibility();
        updateHomeReadoutAndOverlay();
        renderBlocksList();
        markEdited();
      };

      row.querySelectorAll(".step-btn").forEach((btn) => {
        btn.addEventListener("click", () => applyCount((Number(inp.value) || 0) + Number(btn.dataset.d)));
      });
      inp.addEventListener("change", () => applyCount(inp.value));
      dom.blkCountsGrid.appendChild(row);
    }
  }

  // ==================== Bottom-Right Coupled Kinematics & Plotting ====================

  function getSelectedTrialType() {
    return state.config.trial_types[state.selectedTtIdx] || null;
  }

  function syncKinematicsFromSelectedTT(updateAllInputs, skipField) {
    const tt = getSelectedTrialType();
    if (!tt) {
      dom.kinTtPill.textContent = "No trial type";
      drawKinematicsPlots();
      return;
    }

    dom.kinTtPill.textContent = tt.label || tt.id;
    const isQuiet = tt.trial_kind === "quiet_stance";
    const axis = tt.axis === "sway" ? "sway" : "surge";
    const dir = tt.distance_mm < 0 ? -1 : 1;
    const kin = computeSmoothstepKinematics(tt.distance_mm, tt.peak_speed_mm_s);

    dom.kinAxisSeg.querySelectorAll(".mini-seg-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.val === axis);
      b.disabled = isQuiet;
    });
    dom.kinDirSeg.querySelectorAll(".mini-seg-btn").forEach((b) => {
      b.classList.toggle("active", Number(b.dataset.val) === dir);
      b.disabled = isQuiet;
    });

    if (updateAllInputs || skipField !== "dist") {
      dom.kinDist.value = Number(kin.distMm.toFixed(1));
    }
    if (updateAllInputs || skipField !== "speed") {
      dom.kinSpeed.value = Math.round(kin.effSpeedMmS * 10) / 10;
    }
    if (updateAllInputs || skipField !== "accel") {
      dom.kinAccel.value = kin.peakAccelG.toFixed(3);
    }
    if (updateAllInputs || skipField !== "dur") {
      dom.kinDur.value = Math.round(kin.durationMs);
    }

    dom.kinDist.disabled = isQuiet;
    dom.kinSpeed.disabled = isQuiet;
    dom.kinAccel.disabled = isQuiet;
    dom.kinDur.disabled = isQuiet;

    // Safe-range hint & rig safety warnings
    const lim = limitsForHome(state.config.home_xyz_mm[2]);
    const axisId = axis === "surge" ? 1 : 2;
    const [lo, hi] = lim[axisId];
    const homeAxis = axis === "surge" ? Number(state.config.home_xyz_mm[1] || 0) : Number(state.config.home_xyz_mm[0] || 0);
    const maxSafeMag = Math.max(0, Math.floor(dir >= 0 ? (hi - homeAxis) : (homeAxis - lo)));
    if (dom.ttRangeDist) dom.ttRangeDist.textContent = "0–" + maxSafeMag;
    if (dom.kinDist) dom.kinDist.max = String(Math.max(10, maxSafeMag));

    const warns = [];
    if (homeAxis + tt.distance_mm < lo || homeAxis + tt.distance_mm > hi) {
      warns.push("Exceeds " + axis + " limit [" + lo + ", " + hi + "] mm");
    }
    if (kin.peakAccelG > MAX_ACCEL_G + 1e-4) {
      warns.push("Accel " + kin.peakAccelG.toFixed(2) + "g > 0.66g spec");
    }
    if (tt.peak_speed_mm_s > MAX_SPEED_MM_S) {
      warns.push("Speed > 500 mm/s cap");
    }
    if (warns.length > 0) {
      dom.kinLimitWarn.textContent = "⚠ " + warns[0];
      dom.kinLimitWarn.classList.remove("hidden");
      if (dom.kinRoWarn) {
        dom.kinRoWarn.textContent = "⚠ " + warns[0];
        dom.kinRoWarn.classList.remove("hidden");
      }
    } else {
      dom.kinLimitWarn.classList.add("hidden");
      if (dom.kinRoWarn) dom.kinRoWarn.classList.add("hidden");
    }

    // Update Bottom-Right Read-Only Visualization Summary Bar
    if (dom.kinRoAxis) {
      dom.kinRoAxis.textContent = isQuiet
        ? "QUIET STANCE"
        : (axis.toUpperCase() + (dir >= 0 ? " +" : " −"));
    }
    if (dom.kinRoDist) dom.kinRoDist.textContent = isQuiet ? "0 mm" : (fmtSigned(tt.distance_mm, 1) + " mm");
    if (dom.kinRoSpeed) dom.kinRoSpeed.textContent = isQuiet ? "0 mm/s" : (Math.round(kin.effSpeedMmS) + " mm/s");
    if (dom.kinRoAccel) dom.kinRoAccel.textContent = isQuiet ? "0.000 g" : (kin.peakAccelG.toFixed(3) + " g");
    if (dom.kinRoDur) {
      dom.kinRoDur.textContent = isQuiet
        ? ((tt.duration_s || tt.thresh_seconds_cop_stable || 30) + " s")
        : (Math.round(kin.durationMs) + " ms");
    }

    // Update Biomechanical Stepping Threshold badge & shear readout
    const bio = evaluateBiomechanics(axis, tt.distance_mm, tt.peak_speed_mm_s, state.subjLegCm, state.subjMassKg);
    dom.kinShearBadge.textContent = "F ≈ " + Math.round(bio.shearN) + " N";

    const badge = dom.kinStepBadge;
    badge.classList.remove("step-ok", "step-warn", "step-likely");
    if (isQuiet || kin.distMm < 1e-6) {
      badge.textContent = "Quiet / Stationary";
      badge.classList.add("step-ok");
    } else if (bio.mosMm < 0) {
      badge.textContent = "Step Likely [1] (MoS " + fmtSigned(bio.mosMm, 0) + " mm)";
      badge.classList.add("step-likely");
    } else if (bio.mosMm < 15) {
      badge.textContent = "Near Step [1] (MoS " + fmtSigned(bio.mosMm, 0) + " mm)";
      badge.classList.add("step-warn");
    } else {
      badge.textContent = "Feet-in-place [1] (MoS " + fmtSigned(bio.mosMm, 0) + " mm)";
      badge.classList.add("step-ok");
    }
    badge.title = "Stepping estimate based on [1] Hof et al. (2005) · " + bio.fallLabel +
      " · BoS " + Math.round(bio.bosMm) + " mm · ω₀=" + bio.omega0.toFixed(2) + " rad/s · 120 ms delay";

    // Update live subject-mechanics readout inside Details popover
    if (dom.litMechLive) {
      const lM = state.subjLegCm / 100.0;
      const lEffM = 1.24 * lM;
      const footCm = 0.28 * state.subjLegCm;
      const vTxt = bio.vStepMmS != null ? (Math.round(bio.vStepMmS) + " mm/s") : "n/a";
      const aTxt = bio.aStepG != null ? (bio.aStepG.toFixed(2) + " g") : "n/a";
      dom.litMechLive.textContent =
        "Current subject: L = " + state.subjLegCm.toFixed(0) + " cm (l_eff = " + lEffM.toFixed(2) +
        " m, ω₀ = " + bio.omega0.toFixed(2) + " rad/s, est. foot ≈ " + footCm.toFixed(1) + " cm), M = " +
        state.subjMassKg.toFixed(0) + " kg (peak shear ≈ " + Math.round(bio.shearN) + " N) · " +
        bio.fallLabel + " active BoS = " + Math.round(bio.bosMm) + " mm → est. stepping threshold v_step ≈ " +
        vTxt + " (" + aTxt + "), Min MoS = " + fmtSigned(bio.mosMm, 0) + " mm.";
    }

    drawKinematicsPlots(bio);
  }

  function handleCoupledKinematicsEdit(source) {
    const tt = getSelectedTrialType();
    if (!tt || tt.trial_kind === "quiet_stance") return;

    const oldSign = tt.distance_mm < 0 ? -1 : 1;

    if (source === "dist") {
      const raw = Number(dom.kinDist.value);
      if (!Number.isFinite(raw)) return;
      const sign = raw < 0 ? -1 : oldSign;
      const lim = limitsForHome(state.config.home_xyz_mm[2]);
      const axisId = tt.axis === "sway" ? 2 : 1;
      const [lo, hi] = lim[axisId];
      const homeAxis = tt.axis === "sway" ? Number(state.config.home_xyz_mm[0] || 0) : Number(state.config.home_xyz_mm[1] || 0);
      const maxSafe = Math.max(0, sign >= 0 ? (hi - homeAxis) : (homeAxis - lo));
      const mag = clamp(Math.abs(raw), 0, maxSafe);
      tt.distance_mm = Math.round(sign * mag * 10) / 10;
    } else if (source === "speed") {
      const v = Number(dom.kinSpeed.value);
      if (!Number.isFinite(v) || v <= 0) return;
      tt.peak_speed_mm_s = Math.round(clamp(v, 1.0, MAX_SPEED_MM_S) * 10) / 10;
    } else if (source === "accel") {
      const aG = Number(dom.kinAccel.value);
      const D = Math.abs(tt.distance_mm);
      if (!Number.isFinite(aG) || aG <= 0 || D <= 1e-6) return;
      const safeAG = clamp(aG, 0.005, MAX_ACCEL_G);
      const aMmS2 = safeAG * 1000.0 * GRAVITY;
      const T = Math.max(MIN_MOVE_S, Math.sqrt(SMOOTH_KA * D / aMmS2));
      const v = clamp(SMOOTH_KV * D / T, 1.0, MAX_SPEED_MM_S);
      tt.peak_speed_mm_s = Math.round(v * 10) / 10;
    } else if (source === "dur") {
      const durMs = Number(dom.kinDur.value);
      const D = Math.abs(tt.distance_mm);
      if (!Number.isFinite(durMs) || durMs <= 0 || D <= 1e-6) return;
      const T = clamp(durMs / 1000.0, MIN_MOVE_S, 15.0);
      const v = clamp(SMOOTH_KV * D / T, 1.0, MAX_SPEED_MM_S);
      tt.peak_speed_mm_s = Math.round(v * 10) / 10;
    }

    // Update auto-generated label if it still matches standard pattern
    if (/^(Anterior Surge|Posterior Surge|Sway Right|Sway Left|Catch Trial)/.test(tt.label || "")) {
      tt.label = makeAutoLabel(tt.axis, tt.distance_mm);
      if (document.activeElement !== dom.inpTtLabel) dom.inpTtLabel.value = tt.label;
    }

    renderTrialTypesList();
    syncKinematicsFromSelectedTT(false, source);
    markEdited();
  }

  function drawKinematicsPlots(precomputedBio) {
    const tt = getSelectedTrialType();
    if (!tt) return;
    const bio = precomputedBio || evaluateBiomechanics(
      tt.axis, tt.distance_mm, tt.peak_speed_mm_s, state.subjLegCm, state.subjMassKg
    );
    const kin = bio.kin;
    const T_ms = kin.durationMs;
    const sign = tt.distance_mm < 0 ? -1 : 1;
    const D = kin.signedDistMm;
    const N = 120;
    const ts = new Array(N);
    const pos = new Array(N);
    const vel = new Array(N);
    const acc = new Array(N);

    for (let i = 0; i < N; i++) {
      const u = i / (N - 1);
      ts[i] = u * T_ms;
      pos[i] = D * smoothstepS(u);
      vel[i] = D * smoothstepDS(u) / kin.durationS;
      acc[i] = (D * smoothstepD2S(u) / (kin.durationS * kin.durationS)) / (1000.0 * GRAVITY);
    }

    dom.kinMetaPos.textContent = fmtSigned(D, 0) + " mm";
    dom.kinMetaVel.textContent = fmtSigned(sign * kin.effSpeedMmS, 0) + " mm/s";
    dom.kinMetaAcc.textContent = "±" + kin.peakAccelG.toFixed(3) + " g";

    // Threshold line positions (signed in same direction as perturbation peak)
    const vThr = bio.vStepMmS != null ? (sign * bio.vStepMmS) : null;
    const aThr = bio.aStepG != null ? (sign * bio.aStepG) : null;

    drawSingleKinPlot(kinSurfaces.pos, {
      ts, ys: pos, T_ms,
      color: "#38bdf8",
      fillColor: "rgba(56, 189, 248, 0.14)",
      threshold: null,
      scrubU: state.activeScrubMoveU,
      dec: 0,
    });

    drawSingleKinPlot(kinSurfaces.vel, {
      ts, ys: vel, T_ms,
      color: "#22c55e",
      fillColor: "rgba(34, 197, 94, 0.14)",
      threshold: vThr,
      thresholdLabel: bio.vStepMmS != null ? ("STEP [1] " + Math.round(bio.vStepMmS) + " mm/s") : null,
      thresholdExceeded: bio.mosMm < 0,
      scrubU: state.activeScrubMoveU,
      dec: 0,
    });

    drawSingleKinPlot(kinSurfaces.acc, {
      ts, ys: acc, T_ms,
      color: "#a855f7",
      fillColor: "rgba(168, 85, 247, 0.14)",
      threshold: aThr,
      thresholdSym: true,
      thresholdLabel: bio.aStepG != null ? ("STEP [1] " + bio.aStepG.toFixed(2) + " g") : null,
      thresholdExceeded: bio.mosMm < 0,
      rigCap: MAX_ACCEL_G,
      scrubU: state.activeScrubMoveU,
      dec: 2,
    });
  }

  function drawSingleKinPlot(surface, opts) {
    const ctx = surface.begin("#0d141d");
    const w = surface.w;
    const h = surface.h;
    if (w < 40 || h < 30) return;

    const padL = 38;
    const padR = 8;
    const padT = 8;
    const padB = 18;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);

    // Determine Y domain including threshold if close enough to be informative
    let yMin = 0;
    let yMax = 0;
    for (let i = 0; i < opts.ys.length; i++) {
      if (opts.ys[i] < yMin) yMin = opts.ys[i];
      if (opts.ys[i] > yMax) yMax = opts.ys[i];
    }
    const peakAbs = Math.max(Math.abs(yMin), Math.abs(yMax), 1e-4);

    if (opts.threshold != null && Math.abs(opts.threshold) <= peakAbs * 2.4) {
      yMin = Math.min(yMin, opts.threshold);
      yMax = Math.max(yMax, opts.threshold);
      if (opts.thresholdSym) {
        yMin = Math.min(yMin, -opts.threshold);
        yMax = Math.max(yMax, -opts.threshold);
      }
    }
    const span = Math.max(yMax - yMin, peakAbs * 0.2, 0.05);
    yMin -= span * 0.14;
    yMax += span * 0.16;

    const px = (t) => padL + (t / Math.max(1, opts.T_ms)) * plotW;
    const py = (y) => padT + (1.0 - (y - yMin) / (yMax - yMin)) * plotH;

    // Grid & Y ticks
    const yStep = niceStep(yMax - yMin, 4);
    const yStart = Math.ceil(yMin / yStep) * yStep;
    ctx.font = "9.5px " + FONT_MONO;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    ctx.lineWidth = 1;

    for (let yv = yStart; yv <= yMax + yStep * 0.01; yv += yStep) {
      const yy = Math.round(py(yv)) + 0.5;
      if (yy < padT || yy > padT + plotH) continue;
      ctx.strokeStyle = Math.abs(yv) < yStep * 1e-5 ? "rgba(148,163,184,0.30)" : "rgba(148,163,184,0.10)";
      ctx.beginPath();
      ctx.moveTo(padL, yy);
      ctx.lineTo(padL + plotW, yy);
      ctx.stroke();
      ctx.fillStyle = "#64748b";
      ctx.fillText(fmtTick(yv, yStep), padL - 4, yy);
    }

    // X ticks (ms)
    const xStep = niceStep(opts.T_ms, 3);
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (let xv = 0; xv <= opts.T_ms + 0.01; xv += xStep) {
      const xx = Math.round(px(xv)) + 0.5;
      ctx.strokeStyle = "rgba(148,163,184,0.08)";
      ctx.beginPath();
      ctx.moveTo(xx, padT);
      ctx.lineTo(xx, padT + plotH);
      ctx.stroke();
      ctx.fillStyle = "#64748b";
      ctx.fillText(Math.round(xv) + "ms", xx, padT + plotH + 3);
    }

    // Plot border
    ctx.strokeStyle = "#243344";
    ctx.strokeRect(padL + 0.5, padT + 0.5, plotW - 1, plotH - 1);

    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, plotW, plotH);
    ctx.clip();

    // Subtle 0.66 g rig cap line if visible
    if (opts.rigCap != null) {
      for (const sgn of [1, -1]) {
        const yy = py(sgn * opts.rigCap);
        if (yy >= padT && yy <= padT + plotH) {
          ctx.save();
          ctx.setLineDash([2, 3]);
          ctx.strokeStyle = "rgba(148, 163, 184, 0.35)";
          ctx.beginPath();
          ctx.moveTo(padL, yy);
          ctx.lineTo(padL + plotW, yy);
          ctx.stroke();
          ctx.restore();
        }
      }
    }

    // Area fill under curve to zero line
    const y0 = py(0);
    ctx.beginPath();
    ctx.moveTo(px(opts.ts[0]), y0);
    for (let i = 0; i < opts.ts.length; i++) {
      ctx.lineTo(px(opts.ts[i]), py(opts.ys[i]));
    }
    ctx.lineTo(px(opts.ts[opts.ts.length - 1]), y0);
    ctx.closePath();
    ctx.fillStyle = opts.fillColor;
    ctx.fill();

    // Smooth curve
    ctx.beginPath();
    for (let i = 0; i < opts.ts.length; i++) {
      const sx = px(opts.ts[i]);
      const sy = py(opts.ys[i]);
      if (i === 0) ctx.moveTo(sx, sy);
      else ctx.lineTo(sx, sy);
    }
    ctx.strokeStyle = opts.color;
    ctx.lineWidth = 2.0;
    ctx.stroke();

    // Prominent dashed STEPPING THRESHOLD line
    if (opts.threshold != null) {
      const thrColor = opts.thresholdExceeded ? "#ef4444" : "#f59e0b";
      const drawThr = (val, showLbl) => {
        const yy = py(val);
        if (yy < padT + 2 || yy > padT + plotH - 2) return;
        ctx.save();
        ctx.setLineDash([5, 3]);
        ctx.strokeStyle = thrColor;
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(padL, yy);
        ctx.lineTo(padL + plotW, yy);
        ctx.stroke();
        ctx.restore();
        if (showLbl && opts.thresholdLabel) {
          ctx.font = "bold 9px " + FONT_MONO;
          const tw = ctx.measureText(opts.thresholdLabel).width + 8;
          const lx = padL + plotW - tw - 3;
          const ly = yy > padT + 15 ? (yy - 13) : (yy + 3);
          ctx.fillStyle = "rgba(12, 18, 25, 0.85)";
          ctx.fillRect(lx, ly, tw, 12);
          ctx.fillStyle = thrColor;
          ctx.textAlign = "left";
          ctx.textBaseline = "top";
          ctx.fillText(opts.thresholdLabel, lx + 4, ly + 1.5);
        }
      };
      drawThr(opts.threshold, true);
      if (opts.thresholdSym) drawThr(-opts.threshold, false);
    }

    // Active scrub cursor when playing/scrubbing a matching trial
    if (opts.scrubU != null && opts.scrubU >= 0 && opts.scrubU <= 1) {
      const cx = px(opts.scrubU * opts.T_ms);
      ctx.strokeStyle = "rgba(255, 255, 255, 0.85)";
      ctx.lineWidth = 1.25;
      ctx.beginPath();
      ctx.moveTo(cx, padT);
      ctx.lineTo(cx, padT + plotH);
      ctx.stroke();
    }

    ctx.restore();
  }

  // ==================== Timeline Normalization & Exact Smoothstep Evaluation ====================

  function normalizeTimelinePayload(rawTl, spec) {
    if (!rawTl || !Array.isArray(rawTl.segments)) return null;
    const home = Array.isArray(rawTl.home_xyz_mm) && rawTl.home_xyz_mm.length === 3
      ? rawTl.home_xyz_mm.map(Number)
      : (Array.isArray(spec && spec.home_xyz_mm) ? spec.home_xyz_mm.map(Number) : [0, 0, 0]);

    const segments = rawTl.segments.map((s) => {
      const t0 = Number(s.t0 != null ? s.t0 : (s.start_s != null ? s.start_s : 0));
      const t1 = Number(s.t1 != null ? s.t1 : (s.end_s != null ? s.end_s : t0));
      const p0Raw = s.p0_xyz || s.p0 || s.start_xyz_mm || s.start_mm || home;
      const p1Raw = s.p1_xyz || s.p1 || s.end_xyz_mm || s.end_mm || p0Raw;
      const p0 = [Number(p0Raw[0]) || 0, Number(p0Raw[1]) || 0, p0Raw.length > 2 ? Number(p0Raw[2]) : home[2]];
      const p1 = [Number(p1Raw[0]) || 0, Number(p1Raw[1]) || 0, p1Raw.length > 2 ? Number(p1Raw[2]) : home[2]];
      const phase = String(s.kind || s.phase || s.state || "homed").toLowerCase();
      const trialIdx = s.trial_idx != null
        ? Number(s.trial_idx)
        : (s.trial_num != null ? Number(s.trial_num) - 1 : (s.trial != null ? Number(s.trial) - 1 : -1));
      const axNorm = (s.axis === "sway" || s.axis === 2) ? "sway" : "surge";
      const specTrial = (spec && Array.isArray(spec.trials) && trialIdx >= 0 && trialIdx < spec.trials.length)
        ? spec.trials[trialIdx] : null;
      return {
        t0,
        t1,
        dur: Math.max(0, t1 - t0),
        phase,
        p0,
        p1,
        trialIdx,
        blockIdx: s.block_idx != null ? Number(s.block_idx) : 0,
        blockName: s.block_name || s.block || (specTrial && specTrial.block) || "",
        trialType: s.trial_type || (specTrial && specTrial.trial_type) || "",
        label: s.label || (specTrial && specTrial.label) || "",
        axis: axNorm,
        distanceMm: Number(s.distance_mm) || 0,
        boundaryForced: Boolean(s.boundary_forced),
        quietStance: Boolean(s.quiet_stance || s.trial_kind === "quiet_stance"),
        beepTimes: Array.isArray(s.beep_times) ? s.beep_times.map(Number)
          : ([s.beep1_t, s.beep2_t].filter((v) => isFiniteNum(v))),
      };
    });

    const totalS = Number(rawTl.total_s) || (segments.length ? segments[segments.length - 1].t1 : 0);

    // Build trial start timestamps for Prev/Next stepping
    const trialStarts = [];
    const seenTrials = new Set();
    for (const seg of segments) {
      if (seg.trialIdx >= 0 && !seenTrials.has(seg.trialIdx)) {
        seenTrials.add(seg.trialIdx);
        trialStarts.push({ trialIdx: seg.trialIdx, t0: seg.t0 });
      }
    }
    trialStarts.sort((a, b) => a.trialIdx - b.trialIdx);

    // Block spans across timeline
    const blocks = [];
    if (Array.isArray(rawTl.blocks) && rawTl.blocks.length > 0) {
      rawTl.blocks.forEach((b, i) => {
        blocks.push({
          idx: b.block_idx != null ? Number(b.block_idx) : i,
          name: b.name || ("Block " + (i + 1)),
          t0: Number(b.t0 != null ? b.t0 : (b.start_s || 0)),
          t1: Number(b.t1 != null ? b.t1 : (b.end_s || totalS)),
        });
      });
    } else {
      for (const seg of segments) {
        const bn = seg.blockName || ("Block " + (seg.blockIdx + 1));
        if (!blocks.length || blocks[blocks.length - 1].idx !== seg.blockIdx) {
          blocks.push({ idx: seg.blockIdx, name: bn, t0: seg.t0, t1: seg.t1 });
        } else {
          blocks[blocks.length - 1].t1 = seg.t1;
        }
      }
    }

    return {
      total_s: Math.max(0.001, totalS),
      home_xyz_mm: home,
      segments,
      blocks,
      n_trials: Number(rawTl.n_trials) || trialStarts.length,
      trialStarts,
    };
  }

  function evalTimelineAt(tl, tRaw) {
    if (!tl || !tl.segments.length) return null;
    const t = clamp(tRaw, 0, tl.total_s);
    // Binary search for segment containing t
    const segs = tl.segments;
    let lo = 0, hi = segs.length - 1;
    let idx = segs.length - 1;
    while (lo <= hi) {
      const mid = (lo + hi) >> 1;
      if (t < segs[mid].t0) hi = mid - 1;
      else if (t > segs[mid].t1) lo = mid + 1;
      else { idx = mid; break; }
    }
    const seg = segs[idx];
    const moving = seg.phase === "movetgt" || seg.phase === "return" || seg.phase === "glide";
    const dur = Math.max(1e-6, seg.dur);
    const u = clamp((t - seg.t0) / dur, 0, 1);

    let xyz, vel, acc;
    if (moving && seg.dur > 1e-6) {
      const s = smoothstepS(u);
      const ds = smoothstepDS(u) / dur;
      const d2s = smoothstepD2S(u) / (dur * dur);
      xyz = [
        seg.p0[0] + (seg.p1[0] - seg.p0[0]) * s,
        seg.p0[1] + (seg.p1[1] - seg.p0[1]) * s,
        seg.p0[2] + (seg.p1[2] - seg.p0[2]) * s,
      ];
      vel = [
        (seg.p1[0] - seg.p0[0]) * ds,
        (seg.p1[1] - seg.p0[1]) * ds,
        (seg.p1[2] - seg.p0[2]) * ds,
      ];
      acc = [
        (seg.p1[0] - seg.p0[0]) * d2s / 1000.0,
        (seg.p1[1] - seg.p0[1]) * d2s / 1000.0,
        (seg.p1[2] - seg.p0[2]) * d2s / 1000.0,
      ];
    } else {
      xyz = seg.p0.slice();
      vel = [0, 0, 0];
      acc = [0, 0, 0];
    }
    return { t, u, seg, xyz, vel, acc };
  }

  function extractWalkSteps(spec, stationkeepStats, timeline) {
    if (!spec || !Array.isArray(spec.trials)) return [];
    const trials = spec.trials;
    const blockNames = [];
    const nameToIdx = new Map();

    // Unwrap per_block dict from either builder-backend's summary wrapper or spec.builder.stationkeep_stats
    const perBlock = (stationkeepStats && typeof stationkeepStats.per_block === "object" && stationkeepStats.per_block)
      ? stationkeepStats.per_block
      : ((spec.builder && typeof spec.builder.stationkeep_stats === "object" && spec.builder.stationkeep_stats)
        ? spec.builder.stationkeep_stats
        : (stationkeepStats && typeof stationkeepStats === "object" ? stationkeepStats : null));

    // Also harvest boundary_forced flags directly from timeline segments if present
    const forcedFromTl = new Set();
    if (timeline && Array.isArray(timeline.segments)) {
      for (const seg of timeline.segments) {
        if (seg.boundaryForced && seg.trialIdx >= 0) forcedFromTl.add(seg.trialIdx);
      }
    }

    // Map per-block local boundary_forced_indices into global trial indices
    const blkLocalCount = new Map();
    const steps = [];

    for (let i = 0; i < trials.length; i++) {
      const tr = trials[i];
      const bname = String(tr.block || "Block 1").trim();
      if (!nameToIdx.has(bname)) {
        nameToIdx.set(bname, blockNames.length);
        blockNames.push(bname);
      }
      const bi = nameToIdx.get(bname);
      const localIdx = blkLocalCount.get(bname) || 0;
      blkLocalCount.set(bname, localIdx + 1);

      let isForced = Boolean(tr.boundary_forced) || forcedFromTl.has(i);
      if (!isForced && perBlock) {
        const bstat = perBlock[bname] || perBlock["Block " + (bi + 1)];
        if (bstat && Array.isArray(bstat.boundary_forced_indices) && bstat.boundary_forced_indices.includes(localIdx)) {
          isForced = true;
        }
      }

      const sx = Number(tr.start_sway_mm) || 0;
      const sy = Number(tr.start_surge_mm) || 0;
      const axis = (tr.axis === "sway" || tr.axis === 2) ? "sway" : "surge";
      const d = Number(tr.distance_mm) || 0;
      const ex = sx + (axis === "sway" ? d : 0);
      const ey = sy + (axis === "surge" ? d : 0);

      steps.push({
        trialIdx: i,
        blockIdx: bi,
        blockName: bname,
        axis,
        distanceMm: d,
        start: [sx, sy],
        end: [ex, ey],
        boundaryForced: isForced,
      });
    }
    return steps;
  }

  // ==================== Timeline Scrubber Rendering & Interaction ====================

  function setTimelineEnabled(enabled) {
    dom.timelineBar.classList.toggle("disabled", !enabled);
    dom.tlDisabledOverlay.classList.toggle("hidden", enabled);
    dom.btnTlPlay.disabled = !enabled;
    dom.btnTlPrev.disabled = !enabled;
    dom.btnTlNext.disabled = !enabled;
    dom.tlSlider.disabled = !enabled;
    dom.tlSpeedSeg.querySelectorAll(".mini-seg-btn").forEach((b) => { b.disabled = !enabled; });
    if (dom.btnDistExpand) dom.btnDistExpand.disabled = !enabled;
    if (dom.tlOutcomesCol) dom.tlOutcomesCol.classList.toggle("is-disabled", !enabled);
    if (!enabled) {
      state.playing = false;
      updatePlayBtn();
      dom.tlTime.textContent = "00:00.0 / 00:00.0";
      dom.tlActiveSeg.textContent = "--";
      dom.tlPoseReadout.textContent = "[+0.0, +0.0, +0.0] mm";
      drawMiniDistPlots();
    }
  }

  function updatePlayBtn() {
    dom.btnTlPlay.classList.toggle("playing", state.playing);
    dom.btnTlPlay.textContent = state.playing ? "⏸ Pause" : "▶ Play";
  }

  function applyScrubTime(tSec) {
    const tl = state.builtTimeline;
    if (!tl) return;
    state.scrubT = clamp(tSec, 0, tl.total_s);

    const sliderVal = Math.round((state.scrubT / tl.total_s) * 10000);
    if (Number(dom.tlSlider.value) !== sliderVal) {
      dom.tlSlider.value = String(sliderVal);
    }

    const ev = evalTimelineAt(tl, state.scrubT);
    if (!ev) return;

    // Drive 3D Hexapod live!
    scene3d.setPose(ev.xyz[0], ev.xyz[1], ev.xyz[2]);

    const margin = reachMarginAt(ev.xyz[0], ev.xyz[1], ev.xyz[2]);
    const phaseLabel = ev.seg.quietStance ? "QUIET STANCE" : ev.seg.phase.toUpperCase();
    const trNum = ev.seg.trialIdx >= 0 ? ("#" + (ev.seg.trialIdx + 1) + "/" + tl.n_trials) : "--";
    const infoStr = (ev.seg.blockName ? (ev.seg.blockName + " · ") : "") +
      "Trial " + trNum + " · " + phaseLabel +
      (ev.seg.label ? (" (" + ev.seg.label + ")") : "");

    updateSceneHud(ev.xyz, infoStr, margin);

    // Highlight active segment in 3D walk overlay only when trial index changes (in-place update!)
    if (ev.seg.trialIdx !== state.activeScrubTrialIdx) {
      state.activeScrubTrialIdx = ev.seg.trialIdx;
      scene3d.setActiveWalkTrial(state.activeScrubTrialIdx);
    }

    // Update kinematics scrub cursor if inside a movetgt matching selected TT
    const selTt = getSelectedTrialType();
    const prevU = state.activeScrubMoveU;
    if (ev.seg.phase === "movetgt" && selTt && ev.seg.trialType === selTt.id) {
      state.activeScrubMoveU = ev.u;
    } else {
      state.activeScrubMoveU = null;
    }
    if (prevU !== state.activeScrubMoveU) {
      drawKinematicsPlots();
    }

    // Timeline text readouts
    dom.tlTime.textContent = fmtClock(state.scrubT) + " / " + fmtClock(tl.total_s);
    dom.tlActiveSeg.textContent = infoStr;
    const speedMag = Math.hypot(ev.vel[0], ev.vel[1]);
    dom.tlPoseReadout.textContent =
      "[" + fmtSigned(ev.xyz[0], 1) + ", " + fmtSigned(ev.xyz[1], 1) + ", " + fmtSigned(ev.xyz[2], 1) + "] mm" +
      (speedMag > 0.5 ? (" · " + Math.round(speedMag) + " mm/s") : "");

    drawTimelineCanvas();
  }

  function updateSceneHud(xyz, trialText, marginMm) {
    dom.hudPose.textContent =
      "[" + fmtSigned(xyz[0], 1) + ", " + fmtSigned(xyz[1], 1) + ", " + fmtSigned(xyz[2], 1) + "] mm";
    dom.hudTrial.textContent = trialText;
    dom.hudMargin.classList.remove("hud-ok", "hud-warn", "hud-err");
    if (!isFiniteNum(marginMm)) {
      dom.hudMargin.textContent = "-- mm";
    } else {
      const req = anyBlockUsesStationkeep() ? (Number(state.config.stationkeep.margin_mm) || 25) : 10;
      dom.hudMargin.textContent = fmtSigned(marginMm, 1) + " mm" + (marginMm >= req ? " (OK)" : (marginMm >= 0 ? " (TIGHT)" : " (OUT!)"));
      if (marginMm < 0) dom.hudMargin.classList.add("hud-err");
      else if (marginMm < req) dom.hudMargin.classList.add("hud-warn");
      else dom.hudMargin.classList.add("hud-ok");
    }
  }

  function phaseColor(seg) {
    if (seg.quietStance) return "#0d9488";
    switch (seg.phase) {
      case "pre_cop": return "#334155";
      case "glide": return "#0284c7";
      case "homed": return "rgba(46, 134, 193, 0.55)";
      case "movetgt":
        if (seg.axis === "surge") return seg.distanceMm >= 0 ? "#38bdf8" : "#f59e0b";
        return seg.distanceMm >= 0 ? "#22c55e" : "#a855f7";
      case "wait_cop": return "rgba(142, 68, 173, 0.52)";
      case "return": return "rgba(20, 184, 166, 0.60)";
      default: return "#475569";
    }
  }

  function drawTimelineCanvas() {
    const ctx = tlSurface.begin("#0c131c");
    const w = tlSurface.w;
    const h = tlSurface.h;
    if (w < 30 || h < 20) return;

    const tl = state.builtTimeline;
    if (!tl) return;

    const padX = 6;
    const trackW = Math.max(10, w - padX * 2);
    const blkH = 13;
    const axisH = 11;
    const segY = blkH + 2;
    const segH = Math.max(12, h - blkH - axisH - 4);
    const totalS = tl.total_s;

    const tx = (t) => padX + (t / totalS) * trackW;

    // 1. Block bands across top
    ctx.font = "bold 9px " + FONT_SANS;
    ctx.textBaseline = "middle";
    ctx.textAlign = "left";
    for (const blk of tl.blocks) {
      const x0 = tx(blk.t0);
      const x1 = tx(blk.t1);
      const bw = Math.max(1, x1 - x0);
      const col = BLOCK_PALETTE[blk.idx % BLOCK_PALETTE.length];
      ctx.fillStyle = col;
      ctx.globalAlpha = 0.24;
      ctx.fillRect(x0, 1, bw, blkH);
      ctx.globalAlpha = 1.0;
      ctx.fillStyle = col;
      ctx.fillRect(x0, 1, bw, 2);
      if (bw > 34) {
        ctx.save();
        ctx.beginPath();
        ctx.rect(x0 + 3, 1, bw - 5, blkH);
        ctx.clip();
        ctx.fillStyle = "#e2e8f0";
        ctx.fillText(blk.name, x0 + 4, 1 + blkH * 0.55);
        ctx.restore();
      }
    }

    // 2. Proportional real-time segments
    for (const seg of tl.segments) {
      const x0 = tx(seg.t0);
      const x1 = tx(seg.t1);
      const sw = Math.max(seg.phase === "movetgt" ? 2.2 : 1.0, x1 - x0);
      const isMove = seg.phase === "movetgt";
      const yTop = isMove ? segY : (segY + segH * 0.22);
      const sh = isMove ? segH : (segH * 0.78);

      ctx.fillStyle = phaseColor(seg);
      ctx.fillRect(x0, yTop, sw, sh);

      // Beep ticks inside HOMED
      if (seg.beepTimes && seg.beepTimes.length) {
        ctx.fillStyle = "#fde047";
        for (const bt of seg.beepTimes) {
          const bx = tx(bt);
          ctx.fillRect(bx - 0.5, segY + 1, 1.5, 4);
        }
      }
    }

    // 3. Time ticks along bottom
    const tickStep = niceStep(totalS, Math.max(4, Math.floor(trackW / 95)));
    ctx.font = "9px " + FONT_MONO;
    ctx.fillStyle = "#64748b";
    ctx.textAlign = "center";
    ctx.textBaseline = "bottom";
    for (let tv = 0; tv <= totalS + 1e-6; tv += tickStep) {
      const xx = tx(tv);
      ctx.fillStyle = "rgba(148,163,184,0.22)";
      ctx.fillRect(Math.round(xx), segY + segH, 1, 3);
      if (xx > padX + 18 && xx < w - padX - 18) {
        ctx.fillStyle = "#64748b";
        ctx.fillText(fmtDuration(tv), xx, h - 1);
      }
    }

    // 4. Playhead needle
    const px = tx(state.scrubT);
    ctx.strokeStyle = "#f8fafc";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(px, 0);
    ctx.lineTo(px, h - axisH);
    ctx.stroke();

    // Glowing triangle cap
    ctx.fillStyle = "#38bdf8";
    ctx.beginPath();
    ctx.moveTo(px - 4.5, 0);
    ctx.lineTo(px + 4.5, 0);
    ctx.lineTo(px, 6.5);
    ctx.closePath();
    ctx.fill();
  }

  // ==================== Built Delay Outcome Distributions (Gaussian / KDE) ====================

  const DELAY_MODE_SHORT = {
    none: "None",
    fixed: "Fixed",
    random_uniform: "Uniform",
    random_exponential: "Exponential",
    random_normal: "Trunc. Normal",
  };

  function arrayStats(vals) {
    if (!vals || vals.length === 0) return null;
    const sorted = vals.slice().sort((a, b) => a - b);
    const n = sorted.length;
    let sum = 0;
    for (let i = 0; i < n; i++) sum += sorted[i];
    const mean = sum / n;
    let sq = 0;
    for (let i = 0; i < n; i++) {
      const d = sorted[i] - mean;
      sq += d * d;
    }
    const sd = n > 1 ? Math.sqrt(sq / (n - 1)) : 0;
    const median = n % 2 === 1 ? sorted[(n - 1) >> 1] : 0.5 * (sorted[(n >> 1) - 1] + sorted[n >> 1]);
    return { n, min: sorted[0], max: sorted[n - 1], mean, sd, median };
  }

  function extractBuiltDelayStats(spec) {
    if (!spec || !Array.isArray(spec.trials) || spec.trials.length === 0) return null;
    const globalCues = spec.cues && typeof spec.cues === "object" && spec.cues.enabled !== false ? spec.cues : null;
    const cfgBlocks = (state.config && Array.isArray(state.config.blocks)) ? state.config.blocks : [];

    const byKey = new Map();
    const groups = [];

    for (let i = 0; i < spec.trials.length; i++) {
      const t = spec.trials[i];
      if (!t || t.trial_kind === "quiet_stance") continue;
      const bName = String(t.block || "Block 1").trim();
      let grp = byKey.get(bName);
      if (!grp) {
        const bIdx = groups.length;
        const cfgBlk = cfgBlocks.find((b) => String(b.name || "").trim() === bName) || cfgBlocks[bIdx] || null;
        grp = {
          idx: bIdx,
          name: bName,
          color: BLOCK_PALETTE[bIdx % BLOCK_PALETTE.length],
          delayMode: cfgBlk ? (cfgBlk.delay_mode || "fixed") : "",
          beeps: null,
          gapS: null,
          postDelays: [],
          ratios: [],
        };
        byKey.set(bName, grp);
        groups.push(grp);
      }

      const beeps = t.beeps != null
        ? Math.max(0, Math.round(Number(t.beeps) || 0))
        : (globalCues ? Math.max(0, Math.round(Number(globalCues.beeps) || 0)) : 0);
      const gapS = t.beep_gap_s != null
        ? Math.max(0, Number(t.beep_gap_s) || 0)
        : (globalCues ? Math.max(0, Number(globalCues.interval_s != null ? globalCues.interval_s : 0.5)) : 0.5);

      const beepSpanS = beeps >= 2 ? (beeps - 1) * gapS : 0;
      const postDelay = t.post_beep_delay_s != null
        ? Math.max(0, Number(t.post_beep_delay_s) || 0)
        : Math.max(0, (Number(t.random_s) || 0) - beepSpanS);

      if (grp.beeps == null) grp.beeps = beeps;
      if (grp.gapS == null) grp.gapS = gapS;
      grp.postDelays.push(postDelay);
      if (beeps >= 2 && gapS > 1e-6) {
        grp.ratios.push(postDelay / gapS);
      }
    }

    const allDelays = [];
    const allRatios = [];
    const randDelays = [];
    const randRatios = [];
    const uniqueGaps = new Set();

    for (const g of groups) {
      g.delayStats = arrayStats(g.postDelays);
      g.ratioStats = arrayStats(g.ratios);
      g.isRandom = Boolean(g.delayStats && (g.delayStats.max - g.delayStats.min) > 1e-4);
      if (!g.delayMode) g.delayMode = g.isRandom ? "random_uniform" : "fixed";
      if (g.beeps >= 2 && g.gapS > 1e-6) uniqueGaps.add(Number(g.gapS.toFixed(4)));
      for (const v of g.postDelays) {
        allDelays.push(v);
        if (g.isRandom) randDelays.push(v);
      }
      for (const r of g.ratios) {
        allRatios.push(r);
        if (g.isRandom) randRatios.push(r);
      }
    }

    return {
      groups,
      allDelayStats: arrayStats(allDelays),
      allRatioStats: arrayStats(allRatios),
      randDelayStats: arrayStats(randDelays),
      randRatioStats: arrayStats(randRatios),
      commonGapS: uniqueGaps.size === 1 ? Array.from(uniqueGaps)[0] : null,
    };
  }

  function hexToRgba(hex, alpha) {
    const h = String(hex || "#38bdf8").replace("#", "");
    if (h.length !== 6) return "rgba(56, 189, 248, " + alpha + ")";
    const r = parseInt(h.slice(0, 2), 16);
    const g = parseInt(h.slice(2, 4), 16);
    const b = parseInt(h.slice(4, 6), 16);
    return "rgba(" + r + ", " + g + ", " + b + ", " + alpha + ")";
  }

  function drawDelayDistributionPlot(surface, seriesList, opts) {
    if (!surface) return;
    const ctx = surface.begin("#0b121c");
    const w = surface.w;
    const h = surface.h;
    if (w < 24 || h < 18) return;

    const compact = Boolean(opts && opts.compact);
    const unit = (opts && opts.unit) || "s";
    const refVal = opts && isFiniteNum(opts.refVal) ? opts.refVal : null;
    const refLabel = (opts && opts.refLabel) || "";
    const emptyMsg = (opts && opts.emptyMsg) || "Build to plot";

    const validSeries = (seriesList || []).filter((s) => s && Array.isArray(s.values) && s.values.length > 0);
    if (validSeries.length === 0) {
      ctx.font = (compact ? "9.5px " : "11px ") + FONT_SANS;
      ctx.fillStyle = "#64748b";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(emptyMsg, w * 0.5, h * 0.5);
      return;
    }

    // Determine x-range across all series
    let rawMin = Infinity;
    let rawMax = -Infinity;
    for (const s of validSeries) {
      for (let i = 0; i < s.values.length; i++) {
        const v = s.values[i];
        if (v < rawMin) rawMin = v;
        if (v > rawMax) rawMax = v;
      }
    }
    if (refVal != null && refVal >= 0 && refVal <= Math.max(rawMax * 1.5, rawMax + 1.0)) {
      rawMin = Math.min(rawMin, refVal);
      rawMax = Math.max(rawMax, refVal);
    }

    const baseSpan = Math.max(rawMax - rawMin, Math.max(0.4, rawMax * 0.25));
    const xMin = Math.max(0, rawMin - baseSpan * 0.14);
    const xMax = rawMax + baseSpan * 0.16;
    const xSpan = Math.max(1e-3, xMax - xMin);

    const padL = compact ? 6 : 36;
    const padR = compact ? 6 : 12;
    const padT = compact ? 4 : 12;
    const padB = compact ? 13 : 22;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);
    const px = (x) => padL + ((x - xMin) / xSpan) * plotW;
    const py = (normY) => padT + plotH * (1 - clamp(normY, 0, 1.05));

    // Subtle gridlines
    ctx.strokeStyle = "rgba(148, 163, 184, 0.12)";
    ctx.lineWidth = 1;
    const xStep = niceStep(xSpan, compact ? 4 : 7);
    const xStart = Math.ceil(xMin / xStep) * xStep;
    ctx.font = (compact ? "8.5px " : "9.5px ") + FONT_MONO;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";

    for (let xv = xStart; xv <= xMax + 1e-6; xv += xStep) {
      const xx = px(xv);
      if (xx < padL + 2 || xx > padL + plotW - 2) continue;
      ctx.beginPath();
      ctx.moveTo(xx, padT);
      ctx.lineTo(xx, padT + plotH);
      ctx.stroke();
      ctx.fillStyle = "#64748b";
      const lbl = fmtTick(xv, xStep) + (compact ? "" : unit);
      ctx.fillText(lbl, xx, padT + plotH + 2);
    }

    // Baseline
    ctx.strokeStyle = "rgba(148, 163, 184, 0.28)";
    ctx.beginPath();
    ctx.moveTo(padL, padT + plotH);
    ctx.lineTo(padL + plotW, padT + plotH);
    ctx.stroke();

    if (!compact) {
      ctx.save();
      ctx.fillStyle = "#64748b";
      ctx.font = "9px " + FONT_SANS;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText("Density", padL - 5, padT + 6);
      ctx.restore();
    }

    // Reference vertical dashed line (e.g., 1.0x beat or gap)
    if (refVal != null && refVal >= xMin && refVal <= xMax) {
      const rx = px(refVal);
      ctx.save();
      ctx.strokeStyle = "rgba(245, 158, 11, 0.72)";
      ctx.lineWidth = 1.1;
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(rx, padT);
      ctx.lineTo(rx, padT + plotH);
      ctx.stroke();
      ctx.setLineDash([]);
      if (refLabel) {
        ctx.font = (compact ? "8px " : "9px ") + FONT_MONO;
        ctx.fillStyle = "#fbbf24";
        const alignRight = rx > padL + plotW * 0.72;
        ctx.textAlign = alignRight ? "right" : "left";
        ctx.textBaseline = "top";
        ctx.fillText(refLabel, alignRight ? rx - 3 : rx + 3, padT + 1);
      }
      ctx.restore();
    }

    // Plot each series: subtle histogram bars + smooth Gaussian KDE curve + rug marks
    const N = compact ? 76 : 140;
    const invSqrt2Pi = 1.0 / Math.sqrt(2.0 * Math.PI);

    for (const s of validSeries) {
      const vals = s.values;
      const n = vals.length;
      const st = arrayStats(vals);
      const isFixed = !st || (st.max - st.min) < 1e-5;
      const col = s.color || "#38bdf8";

      // 1. Histogram bars (for random series, or narrow bar for fixed)
      if (!isFixed) {
        const nBins = compact ? 12 : 20;
        const counts = new Array(nBins).fill(0);
        for (let i = 0; i < n; i++) {
          const b = Math.min(nBins - 1, Math.max(0, Math.floor(((vals[i] - xMin) / xSpan) * nBins)));
          counts[b]++;
        }
        const maxC = Math.max(1, ...counts);
        const bwPx = plotW / nBins;
        ctx.fillStyle = hexToRgba(col, compact ? 0.14 : 0.16);
        for (let b = 0; b < nBins; b++) {
          if (counts[b] <= 0) continue;
          const bh = (counts[b] / maxC) * plotH * 0.72;
          ctx.fillRect(padL + b * bwPx + 0.5, padT + plotH - bh, Math.max(1, bwPx - 1), bh);
        }
      }

      // 2. Smooth Gaussian KDE curve (peak-normalized per series so fixed spikes and broad curves coexist clearly)
      const bw = isFixed
        ? Math.max(xSpan * (compact ? 0.028 : 0.018), 0.02)
        : Math.max(xSpan * 0.045, 1.06 * Math.max(st.sd, 1e-4) * Math.pow(n, -0.2));

      const ys = new Array(N);
      let yPeak = 1e-12;
      for (let k = 0; k < N; k++) {
        const x = xMin + (k / (N - 1)) * xSpan;
        let acc = 0;
        for (let i = 0; i < n; i++) {
          const z = (x - vals[i]) / bw;
          if (z > -4.5 && z < 4.5) acc += Math.exp(-0.5 * z * z);
        }
        const dens = (acc * invSqrt2Pi) / (n * bw);
        ys[k] = dens;
        if (dens > yPeak) yPeak = dens;
      }

      const peakScale = isFixed ? 0.90 : 0.86;
      ctx.beginPath();
      for (let k = 0; k < N; k++) {
        const xx = padL + (k / (N - 1)) * plotW;
        const yy = py((ys[k] / yPeak) * peakScale);
        if (k === 0) ctx.moveTo(xx, yy);
        else ctx.lineTo(xx, yy);
      }

      // Filled area under curve
      ctx.save();
      ctx.lineTo(padL + plotW, padT + plotH);
      ctx.lineTo(padL, padT + plotH);
      ctx.closePath();
      ctx.fillStyle = hexToRgba(col, compact ? 0.16 : 0.13);
      ctx.fill();
      ctx.restore();

      // Stroke KDE curve
      ctx.beginPath();
      for (let k = 0; k < N; k++) {
        const xx = padL + (k / (N - 1)) * plotW;
        const yy = py((ys[k] / yPeak) * peakScale);
        if (k === 0) ctx.moveTo(xx, yy);
        else ctx.lineTo(xx, yy);
      }
      ctx.strokeStyle = col;
      ctx.lineWidth = compact ? 1.5 : 2.0;
      ctx.stroke();

      // 3. Realized sample rug ticks along baseline
      ctx.strokeStyle = hexToRgba(col, 0.72);
      ctx.lineWidth = 1;
      const rugH = compact ? 3 : 5;
      for (let i = 0; i < n; i++) {
        const rx = px(vals[i]);
        ctx.beginPath();
        ctx.moveTo(rx, padT + plotH);
        ctx.lineTo(rx, padT + plotH - rugH);
        ctx.stroke();
      }
    }

    // Legend in expanded modal
    if (!compact && validSeries.length > 0) {
      ctx.save();
      ctx.font = "10px " + FONT_SANS;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      let ly = padT + 9;
      for (let i = 0; i < Math.min(validSeries.length, 6); i++) {
        const s = validSeries[i];
        const lbl = s.name + " (n=" + s.values.length + ")";
        const tw = ctx.measureText(lbl).width;
        const rx = padL + plotW - 4;
        ctx.fillStyle = "rgba(11, 18, 28, 0.78)";
        ctx.fillRect(rx - tw - 16, ly - 6, tw + 18, 12);
        ctx.fillStyle = s.color || "#38bdf8";
        ctx.fillRect(rx - tw - 12, ly - 3, 7, 6);
        ctx.fillStyle = "#e2e8f0";
        ctx.fillText(lbl, rx - 1, ly);
        ly += 14;
      }
      ctx.restore();
    }
  }

  function drawMiniDistPlots() {
    const stats = extractBuiltDelayStats(state.builtSpec);
    if (!stats || !state.builtTimeline) {
      if (dom.distDelayStat) dom.distDelayStat.textContent = "--";
      if (dom.distRatioStat) dom.distRatioStat.textContent = "--";
      drawDelayDistributionPlot(distDelaySurface, [], { compact: true, emptyMsg: "Build to view" });
      drawDelayDistributionPlot(distRatioSurface, [], { compact: true, emptyMsg: "Build to view" });
      return;
    }

    const delaySeries = stats.groups.map((g) => ({ name: g.name, color: g.color, values: g.postDelays }));
    const ratioSeries = stats.groups
      .filter((g) => g.ratios.length > 0)
      .map((g) => ({ name: g.name, color: g.color, values: g.ratios }));

    const dSt = stats.randDelayStats || stats.allDelayStats;
    const rSt = stats.randRatioStats || stats.allRatioStats;

    if (dom.distDelayStat) {
      dom.distDelayStat.textContent = dSt
        ? (dSt.max - dSt.min > 1e-4
          ? (dSt.min.toFixed(1) + "–" + dSt.max.toFixed(1) + "s (μ " + dSt.mean.toFixed(2) + ")")
          : ("fixed " + dSt.mean.toFixed(2) + "s"))
        : "--";
    }
    if (dom.distRatioStat) {
      dom.distRatioStat.textContent = rSt
        ? (rSt.max - rSt.min > 1e-4
          ? (rSt.min.toFixed(1) + "–" + rSt.max.toFixed(1) + "× (μ " + rSt.mean.toFixed(1) + "×)")
          : ("fixed " + rSt.mean.toFixed(1) + "×"))
        : "n/a (<2 beeps)";
    }

    drawDelayDistributionPlot(distDelaySurface, delaySeries, {
      compact: true,
      unit: "s",
      refVal: stats.commonGapS,
      refLabel: stats.commonGapS != null ? "gap" : "",
      emptyMsg: "No delays",
    });
    drawDelayDistributionPlot(distRatioSurface, ratioSeries, {
      compact: true,
      unit: "×",
      refVal: ratioSeries.length > 0 ? 1.0 : null,
      refLabel: "1×",
      emptyMsg: "Requires ≥2 beeps",
    });
  }

  function drawExpandedDistPlots() {
    const stats = extractBuiltDelayStats(state.builtSpec);
    if (!stats) return;

    const delaySeries = stats.groups.map((g) => ({ name: g.name, color: g.color, values: g.postDelays }));
    const ratioSeries = stats.groups
      .filter((g) => g.ratios.length > 0)
      .map((g) => ({ name: g.name, color: g.color, values: g.ratios }));

    if (dom.distLgDelayMeta) {
      const st = stats.allDelayStats;
      dom.distLgDelayMeta.textContent = st
        ? ("n=" + st.n + " · range " + st.min.toFixed(2) + "–" + st.max.toFixed(2) + " s · median " + st.median.toFixed(2) + " s")
        : "--";
    }
    if (dom.distLgRatioMeta) {
      const st = stats.allRatioStats;
      dom.distLgRatioMeta.textContent = st
        ? ("n=" + st.n + " · range " + st.min.toFixed(2) + "–" + st.max.toFixed(2) + "× · median " + st.median.toFixed(2) + "×")
        : "No multi-beep blocks";
    }

    drawDelayDistributionPlot(distLgDelaySurface, delaySeries, {
      compact: false,
      unit: "s",
      refVal: stats.commonGapS,
      refLabel: stats.commonGapS != null ? ("gap " + stats.commonGapS.toFixed(2) + "s") : "",
      emptyMsg: "No perturbation trials built",
    });
    drawDelayDistributionPlot(distLgRatioSurface, ratioSeries, {
      compact: false,
      unit: "×",
      refVal: ratioSeries.length > 0 ? 1.0 : null,
      refLabel: "1.0× beat",
      emptyMsg: "Requires ≥2 warning beeps with Gap > 0 s",
    });

    if (dom.distTableBody) {
      dom.distTableBody.innerHTML = "";
      for (const g of stats.groups) {
        const dSt = g.delayStats;
        const rSt = g.ratioStats;
        const tr = document.createElement("tr");
        const modeTxt = DELAY_MODE_SHORT[g.delayMode] || g.delayMode || (g.isRandom ? "Random" : "Fixed");
        const beepsTxt = g.beeps > 0 ? (g.beeps + "b / " + (g.gapS || 0).toFixed(2) + "s") : "0 (Off)";
        const rangeTxt = dSt
          ? (dSt.max - dSt.min > 1e-4 ? (dSt.min.toFixed(2) + " – " + dSt.max.toFixed(2)) : dSt.mean.toFixed(2))
          : "--";
        const meanSdTxt = dSt ? (dSt.mean.toFixed(2) + " ± " + dSt.sd.toFixed(2)) : "--";
        const medTxt = dSt ? dSt.median.toFixed(2) : "--";
        const ratioTxt = rSt
          ? (rSt.max - rSt.min > 1e-4
            ? (rSt.min.toFixed(2) + "–" + rSt.max.toFixed(2) + "× (μ " + rSt.mean.toFixed(2) + "×)")
            : (rSt.mean.toFixed(2) + "×"))
          : "—";

        tr.innerHTML =
          "<td><span class='item-dot' style='display:inline-block;margin-right:6px;background:" + g.color + "'></span><span class='blk-name-cell'></span></td>" +
          "<td>" + g.postDelays.length + "</td>" +
          "<td>" + beepsTxt + "</td>" +
          "<td>" + modeTxt + "</td>" +
          "<td>" + rangeTxt + "</td>" +
          "<td>" + meanSdTxt + "</td>" +
          "<td>" + medTxt + "</td>" +
          "<td>" + ratioTxt + "</td>";
        tr.querySelector(".blk-name-cell").textContent = g.name;
        dom.distTableBody.appendChild(tr);
      }
    }
  }

  function openDistModal() {
    if (!state.builtSpec || !dom.distModal) return;
    dom.distModal.classList.remove("hidden");
    distLgDelaySurface.syncSize(true);
    distLgRatioSurface.syncSize(true);
    drawExpandedDistPlots();
  }

  function closeDistModal() {
    if (dom.distModal) dom.distModal.classList.add("hidden");
  }

  // ==================== Summary Metrics & Inspect Modal ====================

  function updateMetricsCard() {
    const spec = state.builtSpec;
    const tl = state.builtTimeline;
    const h = state.config.home_xyz_mm;
    dom.metHome.textContent = h.map((v) => Math.round(v)).join(", ");

    if (!spec || !tl) {
      dom.metTrials.textContent = "--";
      dom.metDuration.textContent = "--";
      dom.metExcursion.textContent = "--";
      dom.metMargin.textContent = "--";
      dom.metForced.textContent = "--";
      return;
    }

    dom.metTrials.textContent = String(spec.trials ? spec.trials.length : tl.n_trials);
    dom.metDuration.textContent = fmtDuration(tl.total_s);

    // Compute max excursion & min margin across all built steps
    let maxExc = 0;
    let minMar = Infinity;
    for (const s of state.builtWalkSteps) {
      const exc = Math.hypot(s.end[0], s.end[1]);
      if (exc > maxExc) maxExc = exc;
      const m = reachMarginAt(h[0] + s.end[0], h[1] + s.end[1], h[2]);
      if (isFiniteNum(m) && m < minMar) minMar = m;
    }

    // Prefer exact backend stationkeep_stats summary object if provided
    let forcedPct = null;
    const skStats = state.builtStats;
    if (skStats && typeof skStats === "object") {
      if (isFiniteNum(skStats.max_excursion_mm)) {
        maxExc = skStats.max_excursion_mm;
      }
      if (isFiniteNum(skStats.min_margin_mm)) {
        minMar = skStats.min_margin_mm;
      }
      if (skStats.any_stationkeep) {
        if (isFiniteNum(skStats.boundary_forced_pct)) {
          forcedPct = skStats.boundary_forced_pct;
        } else if (isFiniteNum(skStats.boundary_forced_n) && isFiniteNum(skStats.boundary_forced_total) && skStats.boundary_forced_total > 0) {
          forcedPct = (100.0 * skStats.boundary_forced_n) / skStats.boundary_forced_total;
        }
      } else if (skStats.per_block && typeof skStats.per_block === "object") {
        const vals = Object.values(skStats.per_block);
        if (vals.length > 0) {
          let fN = 0, totN = 0;
          for (const v of vals) {
            if (!v || typeof v !== "object") continue;
            if (isFiniteNum(v.max_excursion_mm)) maxExc = Math.max(maxExc, v.max_excursion_mm);
            if (isFiniteNum(v.min_margin_mm)) minMar = Math.min(minMar, v.min_margin_mm);
            fN += Number(v.boundary_forced_n) || 0;
            totN += Number(v.n) || 0;
          }
          if (totN > 0) forcedPct = (100.0 * fN) / totN;
        }
      }
    }

    dom.metExcursion.textContent = Math.round(maxExc) + " mm";

    dom.metMargin.classList.remove("ok", "warn", "err");
    if (Number.isFinite(minMar)) {
      dom.metMargin.textContent = minMar.toFixed(1) + " mm";
      const req = anyBlockUsesStationkeep() ? (Number(state.config.stationkeep.margin_mm) || 25) : 10;
      if (minMar < 0) dom.metMargin.classList.add("err");
      else if (minMar < req) dom.metMargin.classList.add("warn");
      else dom.metMargin.classList.add("ok");
    } else {
      dom.metMargin.textContent = "--";
    }

    dom.metForced.classList.remove("ok", "warn");
    if (forcedPct != null) {
      dom.metForced.textContent = forcedPct.toFixed(1) + "%";
      dom.metForced.classList.add(forcedPct > 25 ? "warn" : "ok");
    } else {
      dom.metForced.textContent = "0% (ret)";
    }
  }

  function openInspectModal() {
    const spec = state.builtSpec;
    dom.inspectTableBody.innerHTML = "";
    if (!spec || !Array.isArray(spec.trials)) {
      dom.inspectTableBody.innerHTML =
        "<tr><td colspan='11' style='text-align:center;color:#94a3b8;padding:18px;'>Click ▶ Build Experiment first to populate the concrete trial table.</td></tr>";
      dom.inspectJsonPre.textContent = JSON.stringify(exportableConfig(), null, 2);
    } else {
      const defs = spec.defaults || {};
      spec.trials.forEach((t, idx) => {
        const tr = document.createElement("tr");
        const spd = t.peak_speed_mm_s != null ? t.peak_speed_mm_s : defs.peak_speed_mm_s;
        const rmode = isStationkeepMode(t.return_mode) ? "Stationkeep" : "Return";
        const startTxt = "[" + Math.round(t.start_sway_mm || 0) + ", " + Math.round(t.start_surge_mm || 0) + "]";
        const cuesParts = [];
        if (t.beeps) cuesParts.push(t.beeps + "b");
        if (t.voice_cue) cuesParts.push(t.voice_cue);
        if (t.grade_feedback) cuesParts.push("grade");

        const postDelay = t.post_beep_delay_s != null ? Number(t.post_beep_delay_s) : (Number(t.random_s) || 0);
        const totWait = Number(t.random_s) || 0;
        const delayTip = Math.abs(totWait - postDelay) > 1e-4
          ? ("Post-beep delay: " + postDelay.toFixed(2) + " s (total pre-move wait incl. beeps: " + totWait.toFixed(2) + " s)")
          : ("Post-beep delay: " + postDelay.toFixed(2) + " s");

        tr.innerHTML =
          "<td>" + (idx + 1) + "</td>" +
          "<td></td><td></td>" +
          "<td>" + (t.axis || "") + "</td>" +
          "<td>" + fmtSigned(Number(t.distance_mm) || 0, 1) + "</td>" +
          "<td>" + (spd != null ? Math.round(Number(spd)) : "--") + "</td>" +
          "<td title='" + delayTip + "'>" + postDelay.toFixed(2) + "</td>" +
          "<td>" + rmode + "</td>" +
          "<td>" + startTxt + "</td>" +
          "<td>" + (Number(t.min_pre_s) || 0).toFixed(1) + "s</td>" +
          "<td>" + (cuesParts.join(" · ") || "—") + "</td>";
        tr.children[1].textContent = t.block || "";
        tr.children[2].textContent = t.label || t.trial_type || "";
        tr.title = "Click to jump timeline scrubber to Trial #" + (idx + 1);
        tr.addEventListener("click", () => {
          jumpToTrial(idx);
          dom.inspectModal.classList.add("hidden");
        });
        dom.inspectTableBody.appendChild(tr);
      });
      dom.inspectJsonPre.textContent = JSON.stringify(spec, null, 2);
    }
    dom.inspectModal.classList.remove("hidden");
  }

  function jumpToTrial(trialIdx) {
    const tl = state.builtTimeline;
    if (!tl || !tl.trialStarts.length) return;
    const found = tl.trialStarts.find((x) => x.trialIdx === trialIdx);
    if (found) applyScrubTime(found.t0);
  }

  // ==================== Backend API Communication ====================

  async function apiJson(url, method, body) {
    const opts = {
      method: method || "GET",
      cache: "no-store",
      headers: {},
    };
    if (body !== undefined) {
      opts.headers["Content-Type"] = "application/json";
      opts.body = JSON.stringify(body);
    }
    const resp = await fetch(url, opts);
    let data = {};
    try { data = await resp.json(); } catch (_err) { /* ignore */ }
    return { ok: resp.ok, status: resp.status, data };
  }

  function populatePresetsDropdown(presetsList, protocolsList) {
    dom.selPreset.innerHTML = "";
    const presets = [];
    if (Array.isArray(presetsList)) {
      for (const p of presetsList) {
        if (typeof p === "string") presets.push({ value: p, label: p, description: "" });
        else if (p && typeof p === "object") {
          presets.push({
            value: p.id || p.name || p.key || p.label,
            label: p.label || p.title || p.name || p.id,
            description: p.description || "",
          });
        }
      }
    } else if (presetsList && typeof presetsList === "object") {
      for (const [k, v] of Object.entries(presetsList)) {
        presets.push({ value: k, label: typeof v === "string" ? v : k, description: "" });
      }
    }
    if (presets.length === 0) {
      presets.push(
        { value: "quick_pilot", label: "Quick Pilot", description: "" },
        { value: "predictability_2x2", label: "Predictability 2×2", description: "" },
        { value: "demo_surge", label: "Demo Surge", description: "" },
        { value: "stationkeep_demo", label: "Stationkeep Demo (−20 mm)", description: "" }
      );
    }
    state.presets = presets;
    state.protocols = Array.isArray(protocolsList) ? protocolsList : (state.protocols || []);

    // Group 1: Existing saved protocol JSON files from Documents/hexapod & experiments/
    if (state.protocols.length > 0) {
      const grpSaved = document.createElement("optgroup");
      grpSaved.label = "Saved Protocols (1-click load)";
      for (const pr of state.protocols) {
        if (!pr || !pr.path) continue;
        const opt = document.createElement("option");
        opt.value = "file:" + pr.path;
        opt.textContent = pr.label || pr.filename || pr.name || pr.path;
        opt.title = pr.path;
        grpSaved.appendChild(opt);
      }
      if (grpSaved.children.length > 0) dom.selPreset.appendChild(grpSaved);
    }

    // Group 2: Built-in starter presets
    const grpPresets = document.createElement("optgroup");
    grpPresets.label = "Starter Presets";
    for (const it of presets) {
      const opt = document.createElement("option");
      opt.value = "preset:" + it.value;
      opt.textContent = it.label;
      if (it.description) opt.title = it.description;
      grpPresets.appendChild(opt);
    }
    dom.selPreset.appendChild(grpPresets);
  }

  let _persistTimer = null;
  let _camPreset = "3d";

  function persistBuilderState(extraPatch) {
    clearTimeout(_persistTimer);
    _persistTimer = setTimeout(() => {
      const c = state.config;
      const patch = Object.assign({
        home_xyz_mm: c.home_xyz_mm.map((v) => Number(v) || 0),
        return_mode: c.return_mode || "return_always",
        stationkeep: Object.assign({}, c.stationkeep || {}),
        defaults: Object.assign({}, c.defaults || {}),
        cues: c.cues && c.cues.enabled ? Object.assign({}, c.cues) : { enabled: false },
        seed: Math.round(Number(c.seed) || 0),
        subject: {
          leg_length_cm: Number(state.subjLegCm) || 90,
          body_mass_kg: Number(state.subjMassKg) || 75,
        },
        view: {
          show_reach: Boolean(scene3d.showReach),
          show_kite: Boolean(scene3d.showKite),
          show_walk: Boolean(scene3d.showWalk),
          camera_preset: _camPreset,
        },
      }, extraPatch || {});
      apiJson("/api/state", "POST", patch).catch(() => {});
    }, 350);
  }

  function applyPersistedViewAndSubject(bs) {
    if (!bs || typeof bs !== "object") return;
    if (bs.subject && typeof bs.subject === "object") {
      if (isFiniteNum(Number(bs.subject.leg_length_cm))) {
        state.subjLegCm = clamp(Number(bs.subject.leg_length_cm), 50, 130);
        dom.inpSubjL.value = String(Math.round(state.subjLegCm));
      }
      if (isFiniteNum(Number(bs.subject.body_mass_kg))) {
        state.subjMassKg = clamp(Number(bs.subject.body_mass_kg), 30, 180);
        dom.inpSubjM.value = String(Math.round(state.subjMassKg));
      }
    }
    if (bs.view && typeof bs.view === "object") {
      if (typeof bs.view.show_reach === "boolean") {
        scene3d.showReach = bs.view.show_reach;
        if (scene3d.reachGroup) scene3d.reachGroup.visible = scene3d.showReach;
        dom.btnOvReach.classList.toggle("active", scene3d.showReach);
      }
      if (typeof bs.view.show_kite === "boolean") {
        scene3d.showKite = bs.view.show_kite;
        if (scene3d.kiteGroup) scene3d.kiteGroup.visible = scene3d.showKite;
        dom.btnOvKite.classList.toggle("active", scene3d.showKite);
      }
      if (typeof bs.view.show_walk === "boolean") {
        scene3d.showWalk = bs.view.show_walk;
        if (scene3d.walkGroup) scene3d.walkGroup.visible = scene3d.showWalk;
        dom.btnOvWalk.classList.toggle("active", scene3d.showWalk);
      }
      const cp = bs.view.camera_preset;
      if (cp === "3d" || cp === "top" || cp === "side") {
        _camPreset = cp;
        scene3d.setCameraPreset(cp);
        dom.btnCam3d.classList.toggle("active", cp === "3d");
        dom.btnCamTop.classList.toggle("active", cp === "top");
        dom.btnCamSide.classList.toggle("active", cp === "side");
      }
      scene3d.markDirty();
    }
  }

  async function initFromBackend() {
    try {
      const res = await apiJson("/api/init", "GET");
      if (!res.ok) throw new Error("Init failed (" + res.status + ")");
      const d = res.data;

      if (d.geometry) {
        parseReachabilityPayload(d.geometry);
        const sceneGeom = d.geometry.scene || d.geometry;
        if (sceneGeom && sceneGeom.base_j) {
          scene3d.init(sceneGeom);
        }
      }
      if (d.builder_state) {
        applyPersistedViewAndSubject(d.builder_state);
      }
      populatePresetsDropdown(d.presets, d.protocols);
      state.defaultDir = d.default_dir || "";

      if (d.initial_path) {
        state.activePath = d.initial_path;
        dom.activeFileLabel.textContent = d.initial_path.split(/[\\/]/).pop();
        dom.activeFileLabel.title = d.initial_path;
        dom.selPreset.value = "file:" + d.initial_path;
      }

      if (d.initial_config) {
        state.config = normalizeConfig(d.initial_config);
        syncAllUIFromConfig();
        if (!d.initial_path) {
          const matched = state.presets.find((p) =>
            p.value.toLowerCase() === state.config.name.toLowerCase() ||
            p.label.toLowerCase().includes(state.config.name.toLowerCase())
          );
          if (matched) dom.selPreset.value = "preset:" + matched.value;
          dom.activeFileLabel.textContent = "Preset: " + (matched ? matched.label : state.config.name);
          dom.activeFileLabel.title = "Starter preset (unsaved)";
        }
      }

      if (d.initial_spec && d.initial_timeline) {
        applyBuildResult(d.initial_spec, d.initial_timeline, null);
      } else {
        setTimelineEnabled(false);
        state.buildStatus = "edited";
        updateStatusUI();
      }
    } catch (err) {
      state.buildStatus = "error";
      state.buildError = "Could not connect to builder backend: " + err.message;
      updateStatusUI();
    }
  }

  async function openProtocolByPath(pathStr) {
    try {
      dom.btnLoadPreset.disabled = true;
      dom.btnOpen.disabled = true;
      const res = await apiJson("/api/open", "POST", pathStr ? { path: pathStr } : {});
      const d = res.data || {};
      if (d.cancelled) return;
      if (!d.ok) {
        if (d.error) showToast(d.error, true);
        return;
      }
      state.config = normalizeConfig(d.config);
      state.activePath = d.path || null;
      if (Array.isArray(d.protocols)) {
        populatePresetsDropdown(state.presets, d.protocols);
      }
      if (state.activePath) {
        dom.activeFileLabel.textContent = state.activePath.split(/[\\/]/).pop();
        dom.activeFileLabel.title = state.activePath;
        dom.selPreset.value = "file:" + state.activePath;
      }
      state.selectedTtIdx = 0;
      state.selectedBlkIdx = 0;
      syncAllUIFromConfig();

      if (d.spec && d.timeline) {
        applyBuildResult(d.spec, d.timeline, d.stationkeep_stats || null);
      } else {
        state.builtSpec = null;
        state.builtTimeline = null;
        state.builtWalkSteps = [];
        state.builtStats = null;
        scene3d.updateWalkOverlay([], state.config.home_xyz_mm, -1);
        setTimelineEnabled(false);
        markEdited();
      }
      showToast("Loaded " + (state.activePath ? state.activePath.split(/[\\/]/).pop() : "protocol") + " — timeline ready to scrub!", false);
    } catch (err) {
      showToast("Open failed: " + err.message, true);
    } finally {
      dom.btnLoadPreset.disabled = false;
      dom.btnOpen.disabled = false;
    }
  }

  async function loadSelectedPreset() {
    const raw = dom.selPreset.value;
    if (!raw) return;
    if (raw.startsWith("file:")) {
      await openProtocolByPath(raw.slice(5));
      return;
    }
    const name = raw.startsWith("preset:") ? raw.slice(7) : raw;
    try {
      dom.btnLoadPreset.disabled = true;
      const res = await apiJson("/api/preset", "POST", { name });
      if (!res.data || !res.data.ok) {
        throw new Error((res.data && res.data.error) || "Failed to load preset");
      }
      state.config = normalizeConfig(res.data.config);
      state.activePath = null;
      dom.activeFileLabel.textContent = "Preset: " + (res.data.label || state.config.name);
      dom.activeFileLabel.title = "Starter preset (unsaved)";
      state.builtSpec = null;
      state.builtTimeline = null;
      state.builtWalkSteps = [];
      state.builtStats = null;
      state.timelineStale = false;
      state.selectedTtIdx = 0;
      state.selectedBlkIdx = 0;
      setTimelineEnabled(false);
      scene3d.updateWalkOverlay([], state.config.home_xyz_mm, -1);
      syncAllUIFromConfig();
      state.buildStatus = "edited";
      state.buildError = "";
      updateStatusUI();
      showToast("Loaded preset: " + (res.data.label || res.data.name || name) + " — click ▶ Build Experiment", false);
    } catch (err) {
      state.buildStatus = "error";
      state.buildError = err.message;
      updateStatusUI();
      showToast("Preset load failed: " + err.message, true);
    } finally {
      dom.btnLoadPreset.disabled = false;
    }
  }

  async function openProtocolFile() {
    await openProtocolByPath("");
  }

  function applyBuildResult(spec, rawTimeline, stationkeepStats) {
    state.builtSpec = spec;
    state.builtStats = stationkeepStats || (spec && spec.builder && spec.builder.stationkeep_stats) || null;
    state.builtTimeline = normalizeTimelinePayload(rawTimeline, spec);
    state.builtWalkSteps = extractWalkSteps(spec, state.builtStats, state.builtTimeline);
    state.timelineStale = false;
    state.buildStatus = "valid";
    state.buildError = "";
    state.playing = false;
    state.activeScrubTrialIdx = -1;
    updatePlayBtn();
    updateStatusUI();

    const home = (state.builtTimeline && state.builtTimeline.home_xyz_mm) || state.config.home_xyz_mm;
    const effMargin = anyBlockUsesStationkeep() ? (Number(state.config.stationkeep.margin_mm) || 25) : 10;
    scene3d.updateWorkspaceOverlays(home, effMargin);
    scene3d.updateWalkOverlay(state.builtWalkSteps, home, -1);

    if (state.builtTimeline) {
      setTimelineEnabled(true);
      applyScrubTime(0);
    } else {
      setTimelineEnabled(false);
    }
    updateMetricsCard();
    drawMiniDistPlots();
    if (dom.distModal && !dom.distModal.classList.contains("hidden")) {
      drawExpandedDistPlots();
    }
  }

  async function buildExperiment() {
    dom.btnBuild.disabled = true;
    dom.btnBuild.textContent = "Building…";
    try {
      const payload = { config: exportableConfig() };
      const res = await apiJson("/api/build", "POST", payload);
      const d = res.data || {};
      if (!res.ok || !d.ok) {
        throw new Error(d.error || ("Build failed (HTTP " + res.status + ")"));
      }
      applyBuildResult(d.spec, d.timeline, d.stationkeep_stats);
      showToast("Built " + d.n_trials + " trials (" + fmtDuration(d.duration_s) + ")", false);
    } catch (err) {
      state.buildStatus = "error";
      state.buildError = err.message;
      updateStatusUI();
    } finally {
      dom.btnBuild.disabled = false;
      dom.btnBuild.textContent = "▶ Build Experiment";
    }
  }

  async function saveProtocol(perBlock) {
    const btn = perBlock ? dom.btnExportBlocks : dom.btnSaveJson;
    btn.disabled = true;
    try {
      const res = await apiJson("/api/save", "POST", {
        config: exportableConfig(),
        path: null,
        per_block: Boolean(perBlock),
      });
      const d = res.data || {};
      if (d.cancelled) return;
      if (!res.ok || !d.ok) {
        throw new Error(d.error || "Save failed");
      }
      if (Array.isArray(d.protocols)) {
        populatePresetsDropdown(state.presets, d.protocols);
      }
      const paths = Array.isArray(d.paths) ? d.paths : (d.path ? [d.path] : []);
      if (!perBlock && paths.length > 0) {
        state.activePath = paths[0];
        dom.activeFileLabel.textContent = paths[0].split(/[\\/]/).pop();
        dom.activeFileLabel.title = paths[0];
        dom.selPreset.value = "file:" + paths[0];
      }
      const msg = perBlock
        ? ("Exported " + paths.length + " block file" + (paths.length === 1 ? "" : "s"))
        : ("Saved " + (paths[0] ? paths[0].split(/[\\/]/).pop() : "protocol JSON"));
      showToast(msg, false);
    } catch (err) {
      state.buildStatus = "error";
      state.buildError = err.message;
      updateStatusUI();
      showToast(err.message, true);
    } finally {
      btn.disabled = false;
    }
  }

  // ==================== Event Bindings ====================

  function bindEvents() {
    // Topbar
    dom.selPreset.addEventListener("change", loadSelectedPreset);
    dom.btnLoadPreset.addEventListener("click", loadSelectedPreset);
    dom.btnOpen.addEventListener("click", openProtocolFile);
    dom.btnInspect.addEventListener("click", openInspectModal);

    // Editor Tabs
    dom.tabBtns.forEach((btn) => {
      btn.addEventListener("click", () => switchToTab(btn.dataset.tab));
    });

    // Setup Tab bindings
    dom.inpProtoName.addEventListener("input", () => {
      state.config.name = dom.inpProtoName.value;
      markEdited();
    });
    dom.inpProtoDesc.addEventListener("input", () => {
      state.config.description = dom.inpProtoDesc.value;
      markEdited();
    });

    const onHomeInput = () => {
      state.config.home_xyz_mm = [
        Number(dom.inpHomeSway.value) || 0,
        Number(dom.inpHomeSurge.value) || 0,
        Number(dom.inpHomeHeave.value) || 0,
      ];
      updateHomeReadoutAndOverlay();
      syncKinematicsFromSelectedTT(false);
      markEdited();
      persistBuilderState();
    };
    dom.inpHomeSway.addEventListener("input", onHomeInput);
    dom.inpHomeSurge.addEventListener("input", onHomeInput);
    dom.inpHomeHeave.addEventListener("input", onHomeInput);

    dom.btnHomeLevel.addEventListener("click", () => {
      state.config.home_xyz_mm = [0, 0, 0];
      dom.inpHomeSway.value = "0";
      dom.inpHomeSurge.value = "0";
      dom.inpHomeHeave.value = "0";
      updateHomeReadoutAndOverlay();
      syncKinematicsFromSelectedTT(false);
      markEdited();
      persistBuilderState();
    });
    dom.btnHomeLow.addEventListener("click", () => {
      state.config.home_xyz_mm = [0, 0, -20];
      dom.inpHomeSway.value = "0";
      dom.inpHomeSurge.value = "0";
      dom.inpHomeHeave.value = "-20";
      updateHomeReadoutAndOverlay();
      syncKinematicsFromSelectedTT(false);
      markEdited();
      persistBuilderState();
    });

    // Return mode segmented control
    dom.segReturnMode.querySelectorAll(".seg-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        state.config.return_mode = btn.dataset.val;
        dom.segReturnMode.querySelectorAll(".seg-btn").forEach((b) =>
          b.classList.toggle("active", b.dataset.val === state.config.return_mode)
        );
        syncBlockReturnModesFromSetup();
        updateStationkeepVisibility();
        updateHomeReadoutAndOverlay();
        renderBlocksList();
        syncSelectedBlockUI();
        markEdited();
        persistBuilderState();
      });
    });

    dom.inpSkMargin.addEventListener("input", () => {
      state.config.stationkeep.margin_mm = Math.max(0, Number(dom.inpSkMargin.value) || 0);
      updateHomeReadoutAndOverlay();
      markEdited();
      persistBuilderState();
    });
    dom.inpSkMaxConsec.addEventListener("input", () => {
      state.config.stationkeep.max_consecutive_dir = Math.max(0, Math.round(Number(dom.inpSkMaxConsec.value) || 0));
      markEdited();
      persistBuilderState();
    });
    dom.inpSkBias.addEventListener("input", () => {
      const v = clamp(Number(dom.inpSkBias.value) || 0, 0, 1);
      state.config.stationkeep.center_bias = v;
      dom.valSkBias.textContent = v.toFixed(2);
      markEdited();
      persistBuilderState();
    });
    dom.inpSkFbWin.addEventListener("input", () => {
      state.config.stationkeep.feedback_window_s = clamp(Number(dom.inpSkFbWin.value) || 0, 0, 10);
      markEdited();
      persistBuilderState();
    });

    // Defaults
    const bindDef = (el, key) => {
      el.addEventListener("input", () => {
        state.config.defaults[key] = Number(el.value) || 0;
        markEdited();
        persistBuilderState();
      });
    };
    bindDef(dom.inpDefSpeed, "peak_speed_mm_s");
    bindDef(dom.inpDefStable, "thresh_seconds_cop_stable");
    bindDef(dom.inpDefMaxwait, "max_wait_s");
    bindDef(dom.inpDefRadius, "cop_radius_mm");
    bindDef(dom.inpDefSd, "cop_sd_mm");

    // Global audio cues
    const syncCuesFromUI = () => {
      if (dom.chkCuesEnabled.checked) {
        state.config.cues = {
          enabled: true,
          beeps: Number(dom.selCuesBeeps.value) || 0,
          interval_s: Math.max(0, Number(dom.inpCuesInterval.value) || 0),
          white_noise: dom.chkCuesWn.checked,
        };
      } else {
        state.config.cues = null;
      }
      dom.cuesFieldsBox.classList.toggle("hidden", !dom.chkCuesEnabled.checked);
      const b = state.config.blocks[state.selectedBlkIdx];
      if (b) updateBlockRhythmHint(b);
      markEdited();
      persistBuilderState();
    };
    dom.chkCuesEnabled.addEventListener("change", syncCuesFromUI);
    dom.selCuesBeeps.addEventListener("change", syncCuesFromUI);
    dom.inpCuesInterval.addEventListener("input", syncCuesFromUI);
    dom.chkCuesWn.addEventListener("change", syncCuesFromUI);

    // Trial Types Tab actions
    if (dom.selTtSelect) {
      dom.selTtSelect.addEventListener("change", () => {
        const idx = Number(dom.selTtSelect.value);
        if (Number.isInteger(idx) && idx >= 0 && idx < state.config.trial_types.length) {
          state.selectedTtIdx = idx;
          renderTrialTypesList();
          syncSelectedTrialTypeUI();
          syncKinematicsFromSelectedTT(true);
        }
      });
    }
    if (dom.btnEditInTt) {
      dom.btnEditInTt.addEventListener("click", () => {
        switchToTab("types");
        if (dom.selTtSelect) dom.selTtSelect.focus();
      });
    }
    dom.btnTtAdd.addEventListener("click", () => {
      const spd = Number(state.config.defaults.peak_speed_mm_s) || 150;
      const id = uniqueTrialTypeId("surge_pos_60");
      state.config.trial_types.push({
        id,
        label: "Anterior Surge (+60 mm)",
        axis: "surge",
        distance_mm: 60,
        peak_speed_mm_s: spd,
      });
      state.selectedTtIdx = state.config.trial_types.length - 1;
      renderTrialTypesList();
      syncSelectedTrialTypeUI();
      syncKinematicsFromSelectedTT(true);
      syncSelectedBlockUI();
      markEdited();
    });

    dom.btnTtDup.addEventListener("click", () => {
      const cur = getSelectedTrialType();
      if (!cur) return;
      const clone = Object.assign({}, cur, {
        id: uniqueTrialTypeId(cur.id),
        label: (cur.label || cur.id) + " Copy",
      });
      state.config.trial_types.splice(state.selectedTtIdx + 1, 0, clone);
      state.selectedTtIdx++;
      renderTrialTypesList();
      syncSelectedTrialTypeUI();
      syncKinematicsFromSelectedTT(true);
      syncSelectedBlockUI();
      markEdited();
    });

    dom.btnTtDel.addEventListener("click", () => {
      if (state.config.trial_types.length <= 1) return;
      const removed = state.config.trial_types.splice(state.selectedTtIdx, 1)[0];
      if (removed) {
        state.config.blocks.forEach((b) => { if (b.counts) delete b.counts[removed.id]; });
      }
      state.selectedTtIdx = Math.min(state.selectedTtIdx, state.config.trial_types.length - 1);
      renderTrialTypesList();
      syncSelectedTrialTypeUI();
      syncKinematicsFromSelectedTT(true);
      renderBlocksList();
      syncSelectedBlockUI();
      markEdited();
    });

    dom.btnTtSweepToggle.addEventListener("click", () => {
      const open = dom.sweepDrawer.classList.toggle("hidden");
      dom.btnTtSweepToggle.textContent = open ? "Magnitude Sweep ▾" : "Magnitude Sweep ▴";
    });

    dom.btnSweepApply.addEventListener("click", () => {
      const axis = dom.selSweepAxis.value === "sway" ? "sway" : "surge";
      const spd = clamp(Number(dom.inpSweepSpeed.value) || 150, 1, MAX_SPEED_MM_S);
      const sym = dom.chkSweepSym.checked;
      const tokens = dom.inpSweepMags.value.split(/[\s,;]+/).filter(Boolean);
      const mags = [];
      for (const tok of tokens) {
        const v = Number(tok);
        if (!Number.isFinite(v)) continue;
        if (sym && v !== 0) mags.push(Math.abs(v), -Math.abs(v));
        else mags.push(v);
      }
      const unique = Array.from(new Set(mags.map((m) => Math.round(m * 10) / 10)));
      if (!unique.length) return;

      for (const d of unique) {
        const signStr = d > 0 ? "pos" : (d < 0 ? "neg" : "zero");
        const id = uniqueTrialTypeId(axis + "_" + signStr + "_" + Math.abs(d));
        state.config.trial_types.push({
          id,
          label: makeAutoLabel(axis, d),
          axis,
          distance_mm: d,
          peak_speed_mm_s: spd,
        });
      }
      state.selectedTtIdx = state.config.trial_types.length - 1;
      dom.sweepDrawer.classList.add("hidden");
      dom.btnTtSweepToggle.textContent = "Magnitude Sweep ▾";
      renderTrialTypesList();
      syncSelectedTrialTypeUI();
      syncKinematicsFromSelectedTT(true);
      syncSelectedBlockUI();
      markEdited();
    });

    dom.inpTtLabel.addEventListener("input", () => {
      const tt = getSelectedTrialType();
      if (!tt) return;
      tt.label = dom.inpTtLabel.value;
      dom.kinTtPill.textContent = tt.label || tt.id;
      renderTrialTypesList();
      syncSelectedBlockUI();
      markEdited();
    });

    dom.inpTtId.addEventListener("change", () => {
      const tt = getSelectedTrialType();
      if (!tt) return;
      const oldId = tt.id;
      const nextId = sanitizeId(dom.inpTtId.value, oldId);
      if (nextId === oldId) return;
      if (state.config.trial_types.some((t, i) => i !== state.selectedTtIdx && t.id === nextId)) {
        dom.inpTtId.value = oldId;
        showToast("Type ID already exists", true);
        return;
      }
      tt.id = nextId;
      dom.inpTtId.value = nextId;
      state.config.blocks.forEach((b) => {
        if (b.counts && Object.prototype.hasOwnProperty.call(b.counts, oldId)) {
          b.counts[nextId] = b.counts[oldId];
          delete b.counts[oldId];
        }
      });
      renderTrialTypesList();
      syncSelectedBlockUI();
      markEdited();
    });

    dom.inpTtQuietDur.addEventListener("input", () => {
      const tt = getSelectedTrialType();
      if (!tt) return;
      const dur = Math.max(1, Number(dom.inpTtQuietDur.value) || 30);
      tt.duration_s = dur;
      tt.thresh_seconds_cop_stable = dur;
      tt.max_wait_s = dur;
      tt.label = "Quiet Stance (" + dur + " s)";
      dom.inpTtLabel.value = tt.label;
      renderTrialTypesList();
      markEdited();
    });

    // Blocks Tab actions
    dom.btnBlkAdd.addEventListener("click", () => {
      const counts = {};
      if (state.config.trial_types.length > 0) {
        counts[state.config.trial_types[0].id] = 4;
        if (state.config.trial_types.length > 1) counts[state.config.trial_types[1].id] = 4;
      }
      const newBlk = {
        name: "Block " + (state.config.blocks.length + 1),
        condition: "",
        order_mode: "unpredictable_random",
        delay_mode: "random_uniform",
        delay_s: 0.5,
        delay_min_s: 1.0,
        delay_max_s: 3.0,
        _ui_return_mode: "default",
        return_mode: "return_always",
        counts,
      };
      newBlk.return_mode = effectiveBlockStationkeep(newBlk) ? "return_stationkeep" : "return_always";
      state.config.blocks.push(newBlk);
      state.selectedBlkIdx = state.config.blocks.length - 1;
      updateStationkeepVisibility();
      updateHomeReadoutAndOverlay();
      renderBlocksList();
      syncSelectedBlockUI();
      markEdited();
    });

    dom.btnBlkQuiet.addEventListener("click", () => {
      const dur = 30;
      let qtt = state.config.trial_types.find((t) => t.trial_kind === "quiet_stance" && t.duration_s === dur);
      if (!qtt) {
        qtt = {
          id: uniqueTrialTypeId("quiet_stance_30s"),
          label: "Quiet Stance (30 s)",
          axis: "surge",
          distance_mm: 0,
          peak_speed_mm_s: 100,
          thresh_seconds_cop_stable: dur,
          max_wait_s: dur,
          cop_radius_mm: 200,
          cop_sd_mm: 100,
          trial_kind: "quiet_stance",
          duration_s: dur,
        };
        state.config.trial_types.push(qtt);
        renderTrialTypesList();
      }
      const counts = {};
      counts[qtt.id] = 1;
      state.config.blocks.push({
        name: "Quiet Stance",
        condition: "30 s baseline recording",
        order_mode: "predictable_blocked",
        delay_mode: "none",
        delay_s: 0,
        delay_min_s: 0,
        delay_max_s: 0,
        _ui_return_mode: "default",
        return_mode: "return_always",
        counts,
      });
      state.selectedBlkIdx = state.config.blocks.length - 1;
      updateStationkeepVisibility();
      renderBlocksList();
      syncSelectedBlockUI();
      markEdited();
    });

    dom.btnBlkDup.addEventListener("click", () => {
      const blk = state.config.blocks[state.selectedBlkIdx];
      if (!blk) return;
      const clone = JSON.parse(JSON.stringify(blk));
      clone.name = (blk.name || "Block") + " Copy";
      state.config.blocks.splice(state.selectedBlkIdx + 1, 0, clone);
      state.selectedBlkIdx++;
      updateStationkeepVisibility();
      updateHomeReadoutAndOverlay();
      renderBlocksList();
      syncSelectedBlockUI();
      markEdited();
    });

    dom.btnBlkUp.addEventListener("click", () => {
      const i = state.selectedBlkIdx;
      if (i <= 0) return;
      const tmp = state.config.blocks[i - 1];
      state.config.blocks[i - 1] = state.config.blocks[i];
      state.config.blocks[i] = tmp;
      state.selectedBlkIdx = i - 1;
      renderBlocksList();
      markEdited();
    });

    dom.btnBlkDown.addEventListener("click", () => {
      const i = state.selectedBlkIdx;
      if (i >= state.config.blocks.length - 1) return;
      const tmp = state.config.blocks[i + 1];
      state.config.blocks[i + 1] = state.config.blocks[i];
      state.config.blocks[i] = tmp;
      state.selectedBlkIdx = i + 1;
      renderBlocksList();
      markEdited();
    });

    dom.btnBlkDel.addEventListener("click", () => {
      if (state.config.blocks.length <= 1) return;
      state.config.blocks.splice(state.selectedBlkIdx, 1);
      state.selectedBlkIdx = Math.min(state.selectedBlkIdx, state.config.blocks.length - 1);
      updateStationkeepVisibility();
      updateHomeReadoutAndOverlay();
      renderBlocksList();
      syncSelectedBlockUI();
      markEdited();
    });

    // Block editor fields
    const curBlk = () => state.config.blocks[state.selectedBlkIdx];

    dom.inpBlkName.addEventListener("input", () => {
      const b = curBlk(); if (!b) return;
      b.name = dom.inpBlkName.value;
      renderBlocksList();
      markEdited();
    });
    dom.inpBlkCond.addEventListener("input", () => {
      const b = curBlk(); if (!b) return;
      b.condition = dom.inpBlkCond.value;
      renderBlocksList();
      markEdited();
    });
    dom.selBlkOrder.addEventListener("change", () => {
      const b = curBlk(); if (!b) return;
      const nextMode = normalizeOrderMode(dom.selBlkOrder.value);
      b.order_mode = nextMode;
      // Blocked never stationkeeps; Alternating defaults OFF until explicitly opted in
      if (nextMode === "predictable_blocked" || nextMode === "alternating") {
        b._ui_return_mode = "default";
      }
      b.return_mode = effectiveBlockStationkeep(b) ? "return_stationkeep" : "return_always";
      syncBlockOrderAndStationkeepUI(b);
      updateStationkeepVisibility();
      updateHomeReadoutAndOverlay();
      renderBlocksList();
      markEdited();
    });
    dom.segBlkReturn.querySelectorAll(".mini-seg-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        const b = curBlk(); if (!b) return;
        const elig = blockStationkeepEligibility(b);
        const wantSk = btn.dataset.val === "return_stationkeep";
        if (wantSk && (elig === "blocked" || elig === "quiet")) return;
        if (elig === "alternating") {
          b._ui_return_mode = wantSk ? "return_stationkeep" : "default";
        } else {
          const protoSk = state.config.return_mode === "return_stationkeep";
          b._ui_return_mode = wantSk === protoSk ? "default" : (wantSk ? "return_stationkeep" : "return_always");
        }
        b.return_mode = effectiveBlockStationkeep(b) ? "return_stationkeep" : "return_always";
        syncBlockOrderAndStationkeepUI(b);
        updateStationkeepVisibility();
        updateHomeReadoutAndOverlay();
        renderBlocksList();
        markEdited();
      });
    });

    dom.selBlkDelayMode.addEventListener("change", () => {
      const b = curBlk(); if (!b) return;
      b.delay_mode = dom.selBlkDelayMode.value;
      updateDelayModeFieldsVisibility(b.delay_mode);
      updateBlockRhythmHint(b);
      renderBlocksList();
      markEdited();
    });

    dom.inpBlkDelayS.addEventListener("input", () => {
      const b = curBlk(); if (!b) return;
      b.delay_s = Math.max(0, Number(dom.inpBlkDelayS.value) || 0);
      updateBlockRhythmHint(b);
      renderBlocksList();
      markEdited();
    });

    const onUniformChange = () => {
      const b = curBlk(); if (!b) return;
      b.delay_min_s = Math.max(0, Number(dom.inpBlkUMin.value) || 0);
      b.delay_max_s = Math.max(b.delay_min_s, Number(dom.inpBlkUMax.value) || 0);
      updateBlockRhythmHint(b);
      renderBlocksList();
      markEdited();
    };
    dom.inpBlkUMin.addEventListener("input", onUniformChange);
    dom.inpBlkUMax.addEventListener("input", onUniformChange);

    // Exponential delay coupled Median <-> Lambda
    const onExpBoundsOrLam = () => {
      const b = curBlk(); if (!b) return;
      const lo = Math.max(0, Number(dom.inpBlkEMin.value) || 0);
      const hi = Math.max(lo + 0.05, Number(dom.inpBlkEMax.value) || (lo + 1));
      const lam = Math.max(0.001, Number(dom.inpBlkELam.value) || 0.5);
      const med = truncatedExpMedian(lo, hi, lam);
      b.delay_min_s = lo;
      b.delay_max_s = hi;
      b.delay_lambda = Number(lam.toFixed(6));
      b.delay_median_s = Number(med.toFixed(4));
      if (document.activeElement !== dom.inpBlkEMed) dom.inpBlkEMed.value = med.toFixed(2);
      updateBlockRhythmHint(b);
      renderBlocksList();
      markEdited();
    };
    dom.inpBlkEMin.addEventListener("input", onExpBoundsOrLam);
    dom.inpBlkEMax.addEventListener("input", onExpBoundsOrLam);
    dom.inpBlkELam.addEventListener("input", onExpBoundsOrLam);
    dom.inpBlkEMed.addEventListener("input", () => {
      const b = curBlk(); if (!b) return;
      const lo = Math.max(0, Number(dom.inpBlkEMin.value) || 0);
      const hi = Math.max(lo + 0.05, Number(dom.inpBlkEMax.value) || (lo + 1));
      const med = Number(dom.inpBlkEMed.value);
      const lam = truncatedExpLambdaFromMedian(med, lo, hi);
      if (lam != null && lam > 0) {
        b.delay_min_s = lo;
        b.delay_max_s = hi;
        b.delay_lambda = Number(lam.toFixed(6));
        b.delay_median_s = Number(med.toFixed(4));
        dom.inpBlkELam.value = lam.toFixed(4);
        updateBlockRhythmHint(b);
        renderBlocksList();
        markEdited();
      }
    });

    // Normal delay fields
    const onNormalChange = () => {
      const b = curBlk(); if (!b) return;
      b.delay_min_s = Math.max(0, Number(dom.inpBlkNMin.value) || 0);
      b.delay_max_s = Math.max(b.delay_min_s + 0.05, Number(dom.inpBlkNMax.value) || 4.0);
      b.delay_mean_s = Number(dom.inpBlkNMean.value) || 2.0;
      b.delay_sd_s = Math.max(0.05, Number(dom.inpBlkNSd.value) || 0.75);
      updateBlockRhythmHint(b);
      renderBlocksList();
      markEdited();
    };
    dom.inpBlkNMin.addEventListener("input", onNormalChange);
    dom.inpBlkNMax.addEventListener("input", onNormalChange);
    dom.inpBlkNMean.addEventListener("input", onNormalChange);
    dom.inpBlkNSd.addEventListener("input", onNormalChange);

    // Block audio cues & grade feedback
    dom.selBlkBeeps.addEventListener("change", () => {
      const b = curBlk(); if (!b) return;
      b.beeps = dom.selBlkBeeps.value === "" ? undefined : Number(dom.selBlkBeeps.value);
      updateBlockRhythmHint(b);
      markEdited();
    });
    dom.inpBlkBeepGap.addEventListener("input", () => {
      const b = curBlk(); if (!b) return;
      b.beep_gap_s = Math.max(0, Number(dom.inpBlkBeepGap.value) || 0);
      updateBlockRhythmHint(b);
      markEdited();
    });
    dom.selBlkVoice.addEventListener("change", () => {
      const b = curBlk(); if (!b) return;
      const v = dom.selBlkVoice.value;
      dom.rowBlkVoiceCustom.classList.toggle("hidden", v !== "custom");
      b.voice_cue = v === "custom" ? dom.inpBlkVoiceCustom.value.trim() : v;
      markEdited();
    });
    dom.inpBlkVoiceCustom.addEventListener("input", () => {
      const b = curBlk(); if (!b) return;
      b.voice_cue = dom.inpBlkVoiceCustom.value.trim();
      markEdited();
    });
    dom.chkBlkGrade.addEventListener("change", () => {
      const b = curBlk(); if (!b) return;
      b.grade_feedback = dom.chkBlkGrade.checked;
      updateStationkeepVisibility();
      markEdited();
    });

    // Build / Seed / Export
    dom.btnBuild.addEventListener("click", buildExperiment);
    dom.inpSeed.addEventListener("input", () => {
      state.config.seed = Math.max(0, Math.round(Number(dom.inpSeed.value) || 0));
      markEdited();
      persistBuilderState();
    });
    dom.btnRandSeed.addEventListener("click", () => {
      const s = Math.floor(Math.random() * 100000);
      state.config.seed = s;
      dom.inpSeed.value = String(s);
      markEdited();
      persistBuilderState();
    });
    dom.btnSaveJson.addEventListener("click", () => saveProtocol(false));
    dom.btnExportBlocks.addEventListener("click", () => saveProtocol(true));

    // 3D Overlay & Camera Buttons
    dom.btnOvReach.addEventListener("click", () => {
      scene3d.showReach = !scene3d.showReach;
      if (scene3d.reachGroup) scene3d.reachGroup.visible = scene3d.showReach;
      dom.btnOvReach.classList.toggle("active", scene3d.showReach);
      scene3d.markDirty();
      persistBuilderState();
    });
    dom.btnOvKite.addEventListener("click", () => {
      scene3d.showKite = !scene3d.showKite;
      if (scene3d.kiteGroup) scene3d.kiteGroup.visible = scene3d.showKite;
      dom.btnOvKite.classList.toggle("active", scene3d.showKite);
      scene3d.markDirty();
      persistBuilderState();
    });
    dom.btnOvWalk.addEventListener("click", () => {
      scene3d.showWalk = !scene3d.showWalk;
      if (scene3d.walkGroup) scene3d.walkGroup.visible = scene3d.showWalk;
      dom.btnOvWalk.classList.toggle("active", scene3d.showWalk);
      scene3d.markDirty();
      persistBuilderState();
    });

    const camBtns = [
      [dom.btnCam3d, "3d"],
      [dom.btnCamTop, "top"],
      [dom.btnCamSide, "side"],
    ];
    camBtns.forEach(([btn, mode]) => {
      btn.addEventListener("click", () => {
        _camPreset = mode;
        scene3d.setCameraPreset(mode);
        camBtns.forEach(([b, m]) => b.classList.toggle("active", m === mode));
        persistBuilderState();
      });
    });
    dom.btnCamReset.addEventListener("click", () => {
      _camPreset = "3d";
      scene3d.setCameraPreset("3d");
      camBtns.forEach(([b, m]) => b.classList.toggle("active", m === "3d"));
      persistBuilderState();
    });

    // Kinematics Panel: Subject Anthropometrics & Coupled Trial-Type Controls
    dom.inpSubjL.addEventListener("input", () => {
      state.subjLegCm = clamp(Number(dom.inpSubjL.value) || 90, 50, 130);
      syncKinematicsFromSelectedTT(false);
      persistBuilderState();
    });
    dom.inpSubjM.addEventListener("input", () => {
      state.subjMassKg = clamp(Number(dom.inpSubjM.value) || 75, 30, 180);
      syncKinematicsFromSelectedTT(false);
      persistBuilderState();
    });

    dom.kinAxisSeg.querySelectorAll(".mini-seg-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        const tt = getSelectedTrialType();
        if (!tt || tt.trial_kind === "quiet_stance") return;
        tt.axis = btn.dataset.val;
        if (/^(Anterior Surge|Posterior Surge|Sway Right|Sway Left)/.test(tt.label || "")) {
          tt.label = makeAutoLabel(tt.axis, tt.distance_mm);
          dom.inpTtLabel.value = tt.label;
        }
        renderTrialTypesList();
        syncKinematicsFromSelectedTT(true);
        markEdited();
      });
    });

    dom.kinDirSeg.querySelectorAll(".mini-seg-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        const tt = getSelectedTrialType();
        if (!tt || tt.trial_kind === "quiet_stance") return;
        const sign = Number(btn.dataset.val) < 0 ? -1 : 1;
        tt.distance_mm = sign * Math.abs(tt.distance_mm);
        if (/^(Anterior Surge|Posterior Surge|Sway Right|Sway Left)/.test(tt.label || "")) {
          tt.label = makeAutoLabel(tt.axis, tt.distance_mm);
          dom.inpTtLabel.value = tt.label;
        }
        renderTrialTypesList();
        syncKinematicsFromSelectedTT(true);
        markEdited();
      });
    });

    dom.kinDist.addEventListener("input", () => handleCoupledKinematicsEdit("dist"));
    dom.kinSpeed.addEventListener("input", () => handleCoupledKinematicsEdit("speed"));
    dom.kinAccel.addEventListener("input", () => handleCoupledKinematicsEdit("accel"));
    dom.kinDur.addEventListener("input", () => handleCoupledKinematicsEdit("dur"));

    [dom.kinDist, dom.kinSpeed, dom.kinAccel, dom.kinDur].forEach((inp) => {
      inp.addEventListener("change", () => syncKinematicsFromSelectedTT(true));
    });

    // Literature popover
    dom.btnLitDetails.addEventListener("click", () => {
      dom.litPopover.classList.toggle("hidden");
    });
    dom.btnLitClose.addEventListener("click", () => {
      dom.litPopover.classList.add("hidden");
    });

    // Bottom Timeline Scrubber Controls
    dom.btnTlPlay.addEventListener("click", () => {
      if (!state.builtTimeline) return;
      if (!state.playing && state.scrubT >= state.builtTimeline.total_s - 1e-3) {
        applyScrubTime(0);
      }
      state.playing = !state.playing;
      state.lastFrameMs = performance.now();
      updatePlayBtn();
      if (state.playing) scheduleFrame();
    });

    dom.btnTlPrev.addEventListener("click", () => {
      const tl = state.builtTimeline;
      if (!tl || !tl.trialStarts.length) return;
      state.playing = false;
      updatePlayBtn();
      let target = tl.trialStarts[0].t0;
      for (const ts of tl.trialStarts) {
        if (ts.t0 < state.scrubT - 0.05) target = ts.t0;
        else break;
      }
      applyScrubTime(target);
    });

    dom.btnTlNext.addEventListener("click", () => {
      const tl = state.builtTimeline;
      if (!tl || !tl.trialStarts.length) return;
      state.playing = false;
      updatePlayBtn();
      for (const ts of tl.trialStarts) {
        if (ts.t0 > state.scrubT + 0.05) {
          applyScrubTime(ts.t0);
          return;
        }
      }
      applyScrubTime(tl.total_s);
    });

    dom.tlSpeedSeg.querySelectorAll(".mini-seg-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        state.playSpeed = Number(btn.dataset.speed) || 1;
        dom.tlSpeedSeg.querySelectorAll(".mini-seg-btn").forEach((b) =>
          b.classList.toggle("active", Number(b.dataset.speed) === state.playSpeed)
        );
      });
    });

    dom.tlSlider.addEventListener("input", () => {
      if (!state.builtTimeline) return;
      state.playing = false;
      updatePlayBtn();
      const frac = Number(dom.tlSlider.value) / 10000.0;
      applyScrubTime(frac * state.builtTimeline.total_s);
    });

    // Click & drag directly on the proportional timeline canvas
    let draggingTl = false;
    const scrubFromPointer = (ev) => {
      const tl = state.builtTimeline;
      if (!tl) return;
      const rect = dom.tlCanvasWrap.getBoundingClientRect();
      const padX = 6;
      const frac = clamp((ev.clientX - rect.left - padX) / Math.max(10, rect.width - padX * 2), 0, 1);
      applyScrubTime(frac * tl.total_s);
    };

    dom.tlCanvasWrap.addEventListener("pointerdown", (ev) => {
      if (!state.builtTimeline) return;
      draggingTl = true;
      state.playing = false;
      updatePlayBtn();
      dom.tlCanvasWrap.setPointerCapture(ev.pointerId);
      scrubFromPointer(ev);
    });
    dom.tlCanvasWrap.addEventListener("pointermove", (ev) => {
      const tl = state.builtTimeline;
      if (!tl) return;
      if (draggingTl) {
        scrubFromPointer(ev);
      }
      const rect = dom.tlCanvasWrap.getBoundingClientRect();
      const padX = 6;
      const frac = clamp((ev.clientX - rect.left - padX) / Math.max(10, rect.width - padX * 2), 0, 1);
      const tHover = frac * tl.total_s;
      const res = evalTimelineAt(tl, tHover);
      if (res) {
        const tip = dom.tlHoverTip;
        const ph = res.seg.quietStance ? "QUIET" : res.seg.phase.toUpperCase();
        tip.textContent = fmtClock(tHover) + " · #" + (res.seg.trialIdx + 1) + " " + ph +
          (res.seg.label ? (" · " + res.seg.label) : "");
        tip.classList.remove("hidden");
        const tx = clamp(ev.clientX - rect.left + 8, 6, Math.max(6, rect.width - 210));
        tip.style.left = tx + "px";
      }
    });
    dom.tlCanvasWrap.addEventListener("pointerup", () => { draggingTl = false; });
    dom.tlCanvasWrap.addEventListener("pointerleave", () => {
      draggingTl = false;
      dom.tlHoverTip.classList.add("hidden");
    });

    // Built Delay Outcomes Modal bindings
    if (dom.btnDistExpand) dom.btnDistExpand.addEventListener("click", openDistModal);
    if (dom.cardDistDelay) dom.cardDistDelay.addEventListener("click", openDistModal);
    if (dom.cardDistRatio) dom.cardDistRatio.addEventListener("click", openDistModal);
    if (dom.btnDistModalClose) dom.btnDistModalClose.addEventListener("click", closeDistModal);
    if (dom.distModal) {
      dom.distModal.addEventListener("click", (ev) => {
        if (ev.target === dom.distModal) closeDistModal();
      });
    }

    // Inspect Modal bindings
    dom.btnModalClose.addEventListener("click", () => dom.inspectModal.classList.add("hidden"));
    dom.inspectModal.addEventListener("click", (ev) => {
      if (ev.target === dom.inspectModal) dom.inspectModal.classList.add("hidden");
    });
    dom.mtabTable.addEventListener("click", () => {
      dom.mtabTable.classList.add("active");
      dom.mtabJson.classList.remove("active");
      dom.modalPaneTable.classList.remove("hidden");
      dom.modalPaneJson.classList.add("hidden");
      dom.btnCopyJson.classList.add("hidden");
    });
    dom.mtabJson.addEventListener("click", () => {
      dom.mtabJson.classList.add("active");
      dom.mtabTable.classList.remove("active");
      dom.modalPaneJson.classList.remove("hidden");
      dom.modalPaneTable.classList.add("hidden");
      dom.btnCopyJson.classList.remove("hidden");
    });
    dom.btnCopyJson.addEventListener("click", () => {
      if (navigator.clipboard && dom.inspectJsonPre.textContent) {
        navigator.clipboard.writeText(dom.inspectJsonPre.textContent).then(() => {
          showToast("Copied JSON to clipboard", false);
        }).catch(() => {});
      }
    });

    // Global Keyboard Shortcuts
    window.addEventListener("keydown", (ev) => {
      const mod = ev.metaKey || ev.ctrlKey;
      const tag = (document.activeElement && document.activeElement.tagName || "").toUpperCase();
      const editing = tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT";

      if (ev.key === "Escape") {
        dom.inspectModal.classList.add("hidden");
        closeDistModal();
        dom.litPopover.classList.add("hidden");
        return;
      }
      if (mod && ev.key.toLowerCase() === "b") {
        ev.preventDefault();
        buildExperiment();
        return;
      }
      if (mod && ev.key.toLowerCase() === "s") {
        ev.preventDefault();
        saveProtocol(false);
        return;
      }
      if (mod && ev.key.toLowerCase() === "o") {
        ev.preventDefault();
        openProtocolFile();
        return;
      }
      if (ev.key === " " && !editing && state.builtTimeline) {
        ev.preventDefault();
        dom.btnTlPlay.click();
      }
    });
  }

  // ==================== On-Demand Animation Loop (0% CPU when idle!) ====================

  let _rafId = 0;

  function scheduleFrame() {
    if (_rafId) return;
    _rafId = requestAnimationFrame(tick);
  }

  scene3d._onDirty = scheduleFrame;

  function tick(nowMs) {
    _rafId = 0;
    if (state.playing && state.builtTimeline) {
      const dt = Math.min(0.1, Math.max(0, (nowMs - state.lastFrameMs) / 1000.0));
      state.lastFrameMs = nowMs;
      const nextT = state.scrubT + dt * state.playSpeed;
      if (nextT >= state.builtTimeline.total_s) {
        applyScrubTime(state.builtTimeline.total_s);
        state.playing = false;
        updatePlayBtn();
      } else {
        applyScrubTime(nextT);
      }
    } else {
      state.lastFrameMs = nowMs;
    }
    scene3d.render();
    if (state.playing || scene3d._dirty) {
      scheduleFrame();
    }
  }

  // ==================== Keepalive Presence Socket (auto-closes terminal when window closes) ====================

  let _aliveWs = null;
  let _aliveReconnectTimer = null;
  let _pageClosing = false;

  function connectAliveSocket() {
    if (_pageClosing || typeof WebSocket !== "function") return;
    try {
      const proto = location.protocol === "https:" ? "wss://" : "ws://";
      const ws = new WebSocket(proto + location.host + "/ws/alive");
      _aliveWs = ws;
      ws.onclose = () => {
        if (_aliveWs === ws) _aliveWs = null;
        if (!_pageClosing) {
          clearTimeout(_aliveReconnectTimer);
          _aliveReconnectTimer = setTimeout(connectAliveSocket, 1000);
        }
      };
      ws.onerror = () => { /* onclose handles reconnect */ };
    } catch (_err) { /* ignore */ }
  }

  function notifyBuilderClosing() {
    if (_pageClosing) return;
    _pageClosing = true;
    clearTimeout(_aliveReconnectTimer);
    try {
      if (_aliveWs && _aliveWs.readyState <= 1) _aliveWs.close(1000, "window closed");
    } catch (_err) { /* ignore */ }
    try {
      if (navigator.sendBeacon) navigator.sendBeacon("/api/closing", "");
    } catch (_err) { /* ignore */ }
  }
  window.addEventListener("pagehide", notifyBuilderClosing);
  window.addEventListener("beforeunload", notifyBuilderClosing);

  // ==================== Boot ====================

  bindEvents();
  connectAliveSocket();
  drawTimelineCanvas();
  drawMiniDistPlots();
  scheduleKinRedraw();
  initFromBackend();
  scheduleFrame();
})();
