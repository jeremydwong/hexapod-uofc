/* Hexapod Balance Rig — Unified 60 fps 2D + 3D + Controls Dashboard
 * Zero external CDNs; uses vendored /web/three.min.js + /web/OrbitControls.js + native 2D <canvas>.
 */
(function () {
  "use strict";

  // ==================== Default Geometry Fallback ====================

  const DEFAULT_GEOMETRY = {
    scene: null,
    plate_centers_mm: [[125.0, 0.0], [-125.0, 0.0]],
    plate_side_mm: 200.0,
    plate_names: ["right", "left"],
    force_ylim: { fz: [-50.0, 1200.0], fxy: [-300.0, 300.0], mom: [-150.0, 150.0] },
    states: { "0": "IDLE", "6": "PRE_COP", "1": "HOMED", "2": "MOVETGT", "3": "WAIT_COP", "4": "RETURN", "5": "DONE", "9": "FAULT" },
    state_order: [0, 6, 1, 2, 3, 4, 5, 9],
    state_colors: {
      "0": "#9e9e9e", "6": "#b58900", "1": "#2e86c1", "2": "#e67e22", "3": "#8e44ad",
      "4": "#16a085", "5": "#2c3e50", "9": "#c0392b",
    },
    controls_enabled: false,
    protocol_name: "",
    protocol_path: "",
    protocols: [],
    subject: { name: "", height_cm: null, leg_length_cm: null },
    scope_catalog: [],
    gui_state: null,
    home_xyz_mm: [0.0, 0.0, 0.0],
    window_s: 20.0,
  };

  const SCOPE_COLORS = ["#38bdf8", "#f59e0b", "#22c55e", "#e879f9"];
  const SCOPE_DEFAULTS = ["sg:ao1", "sg:ao2", "", ""];
  const ACCEL_SCOPE_COLORS = ["#38bdf8", "#22c55e", "#f59e0b"];

  // On the lab rig, when viewing from behind facing forward (+y up on screen),
  // AI 1..6 (plate 0) is physically on the LEFT and AI 7..12 (plate 1) is on the RIGHT.
  // Keep +y up = forward and mirror Left <-> Right consistently across CoP, 3D, and F/M plots.
  const SWAP_LR_GUI = true;
  const LR_X_SIGN = SWAP_LR_GUI ? -1 : 1;
  const ACCEL_DEFAULT_LABELS = ["Sway", "Surge", "Heave"];

  const FONT_MONO = "'JetBrains Mono', 'SF Mono', Menlo, Consolas, monospace";
  const FONT_SANS = "-apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif";

  // ==================== Helpers ====================

  function escapeHtml(str) {
    return String(str == null ? "" : str)
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;");
  }

  function isFiniteNum(v) {
    return typeof v === "number" && Number.isFinite(v);
  }

  function lastValid(arr) {
    if (!arr || !arr.length) return null;
    for (let i = arr.length - 1; i >= 0; i--) {
      if (isFiniteNum(arr[i])) return arr[i];
    }
    return null;
  }

  function fmtSigned(v, dec) {
    if (!isFiniteNum(v)) return "--";
    const s = v.toFixed(dec);
    return v >= 0 ? "+" + s : s;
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
    if (step >= 1) return Math.round(v).toString();
    const dec = Math.min(3, Math.max(1, Math.ceil(-Math.log10(step))));
    return v.toFixed(dec);
  }

  // ==================== DOM References ====================

  const dom = {
    protocolBadge: document.getElementById("protocol-badge"),
    exptControls: document.getElementById("expt-controls"),
    btnCop: document.getElementById("btn-cop"),
    btnStart: document.getElementById("btn-start"),
    btnStartLbl: document.getElementById("btn-start-lbl"),
    btnPause: document.getElementById("btn-pause"),
    btnPauseLbl: document.getElementById("btn-pause-lbl"),
    btnStop: document.getElementById("btn-stop"),
    btnKneel: document.getElementById("btn-kneel"),
    btnKneelLbl: document.getElementById("btn-kneel-lbl"),
    btnKneelPark: document.getElementById("btn-kneel-park"),
    btnQuit: document.getElementById("btn-quit"),
    pillState: document.getElementById("pill-state"),
    valT: document.getElementById("val-t"),
    valTrial: document.getElementById("val-trial"),
    valFz: document.getElementById("val-fz"),
    valCop: document.getElementById("val-cop"),
    valRx: document.getElementById("val-rx"),
    itemLost: document.getElementById("item-lost"),
    valLost: document.getElementById("val-lost"),
    pillHost: document.getElementById("pill-host"),
    statusText: document.getElementById("status-text"),
    pillConn: document.getElementById("pill-conn"),
    kneelBanner: document.getElementById("kneel-banner"),
    copHdrMeta: document.getElementById("cop-hdr-meta"),
    sceneWrap: document.getElementById("scene3d-wrap"),
    sceneHud: document.getElementById("scene-hud"),
    sceneKey: document.getElementById("scene-key"),
    btnResetCam: document.getElementById("btn-reset-cam"),
    btnToggleKey: document.getElementById("btn-toggle-key"),
    metaFz: document.getElementById("meta-fz"),
    metaFxy: document.getElementById("meta-fxy"),
    metaMom: document.getElementById("meta-mom"),
    metaState: document.getElementById("meta-state"),
    metaSp: document.getElementById("meta-sp"),
    metaCopt: document.getElementById("meta-copt"),
    metaSd: document.getElementById("meta-sd"),
    metaStable: document.getElementById("meta-stable"),
    sessionBarExpt: document.getElementById("session-bar-expt"),
    selectProtocol: document.getElementById("select-protocol"),
    btnBrowseProto: document.getElementById("btn-browse-proto"),
    btnReloadProto: document.getElementById("btn-reload-proto"),
    inpSubjName: document.getElementById("inp-subj-name"),
    inpSubjHeight: document.getElementById("inp-subj-height"),
    inpSubjLeg: document.getElementById("inp-subj-leg"),
    chkStartDelay: document.getElementById("chk-start-delay"),
    chkWakeMotion: document.getElementById("chk-wake-motion"),
    chkPauseBlocks: document.getElementById("chk-pause-blocks"),
    chkHoldDelsys: document.getElementById("chk-hold-delsys"),
    chkAudioCues: document.getElementById("chk-audio-cues"),
    chkGradeFeedback: document.getElementById("chk-grade-feedback"),
    chkCompForces: document.getElementById("chk-comp-forces"),
    badgeGrade: document.getElementById("badge-grade"),
    badgeCal: document.getElementById("badge-cal"),
    btnCalAccel: document.getElementById("btn-cal-accel"),
    btnCalAccelLbl: document.getElementById("btn-cal-accel-lbl"),
    btnToggleScope: document.getElementById("btn-toggle-scope"),
    btnToggleAccelScope: document.getElementById("btn-toggle-accel-scope"),
    scopesTray: document.getElementById("scopes-tray"),
    scopePanel: document.getElementById("scope-panel"),
    scopeSelects: [
      document.getElementById("scope-ch-0"),
      document.getElementById("scope-ch-1"),
      document.getElementById("scope-ch-2"),
      document.getElementById("scope-ch-3"),
    ],
    scopeColors: [
      document.getElementById("scope-col-0"),
      document.getElementById("scope-col-1"),
      document.getElementById("scope-col-2"),
      document.getElementById("scope-col-3"),
    ],
    scopeYlim: document.getElementById("scope-ylim"),
    scopeYmin: document.getElementById("scope-ymin"),
    scopeYmax: document.getElementById("scope-ymax"),
    btnScopeAutoscale: document.getElementById("btn-scope-autoscale"),
    btnScopeClear: document.getElementById("btn-scope-clear"),
    btnScopeClose: document.getElementById("btn-scope-close"),
    scopeReadouts: document.getElementById("scope-readouts"),
    cvScope: document.getElementById("cv-scope"),
    accelScopePanel: document.getElementById("accel-scope-panel"),
    accelScopeBadge: document.getElementById("accel-scope-badge"),
    accelColors: [
      document.getElementById("accel-col-0"),
      document.getElementById("accel-col-1"),
      document.getElementById("accel-col-2"),
    ],
    accelLabels: [
      document.getElementById("accel-lbl-0"),
      document.getElementById("accel-lbl-1"),
      document.getElementById("accel-lbl-2"),
    ],
    accelYlim: document.getElementById("accel-ylim"),
    accelYmin: document.getElementById("accel-ymin"),
    accelYmax: document.getElementById("accel-ymax"),
    btnAccelAutoscale: document.getElementById("btn-accel-autoscale"),
    btnAccelClose: document.getElementById("btn-accel-close"),
    accelScopeReadouts: document.getElementById("accel-scope-readouts"),
    cvAccelScope: document.getElementById("cv-accel-scope"),
  };

  // ==================== Global State ====================

  let geom = DEFAULT_GEOMETRY;
  let ws = null;
  let wsConnected = false;
  let reconnectDelayMs = 500;
  let reconnectTimer = null;

  let latestMsg = null;
  let lastScene = null;
  let lastSummary = null;
  let lastHistory = null;
  let lastScope = null;
  let lastAccelScope = null;
  let chartsDirty = true;

  let scopeOpen = false;
  let scopeSelected = SCOPE_DEFAULTS.slice();
  let scopeColors = SCOPE_COLORS.slice();
  try {
    const savedCols = JSON.parse(localStorage.getItem("hexapod_scope_colors") || "null");
    if (Array.isArray(savedCols) && savedCols.length === SCOPE_COLORS.length) {
      for (let i = 0; i < SCOPE_COLORS.length; i++) {
        if (typeof savedCols[i] === "string" && /^#[0-9a-fA-F]{6}$/.test(savedCols[i])) {
          scopeColors[i] = savedCols[i];
          if (dom.scopeColors[i]) dom.scopeColors[i].value = savedCols[i];
        }
      }
    }
  } catch (_err) { /* ignore storage restrictions */ }
  let scopeCatalogVer = -1;
  let scopeYlimMode = "-5.2,5.2";
  let scopeYMin = -5.2;
  let scopeYMax = 5.2;
  let scopeContinuousAuto = false;

  let accelScopeOpen = false;
  let accelScopeColors = ACCEL_SCOPE_COLORS.slice();
  let accelScopeYlimMode = "-0.5,0.5";
  let accelScopeYMin = -0.5;
  let accelScopeYMax = 0.5;
  let accelScopeContinuousAuto = false;

  let guiStateRestored = false;
  let guiStateSaveTimer = null;
  let pendingGuiStatePatch = {};
  let metaDebounceTimer = null;

  let frameCount = 0;
  let msgCount = 0;
  let tStat = performance.now();
  let fps = 0;
  let mps = 0;

  // ==================== HiDPI Canvas Wrapper ====================

  class HiDPICanvas {
    constructor(canvasEl, onResize) {
      this.canvas = canvasEl;
      this.ctx = canvasEl.getContext("2d", { alpha: false });
      this.w = 1;
      this.h = 1;
      this.dpr = window.devicePixelRatio || 1;
      this._onResize = onResize;
      this._parent = canvasEl.parentElement;

      this.syncSize();
      if (typeof ResizeObserver !== "undefined" && this._parent) {
        this._ro = new ResizeObserver(() => this.syncSize());
        this._ro.observe(this._parent);
      }
    }

    syncSize() {
      if (!this._parent) return;
      const rect = this._parent.getBoundingClientRect();
      const w = Math.max(1, Math.floor(rect.width));
      const h = Math.max(1, Math.floor(rect.height));
      const dpr = window.devicePixelRatio || 1;
      const pw = Math.max(1, Math.round(w * dpr));
      const ph = Math.max(1, Math.round(h * dpr));
      if (this.canvas.width !== pw || this.canvas.height !== ph || this.w !== w || this.h !== h || this.dpr !== dpr) {
        this.canvas.width = pw;
        this.canvas.height = ph;
        this.w = w;
        this.h = h;
        this.dpr = dpr;
        if (this._onResize) this._onResize();
      }
    }

    begin() {
      const ctx = this.ctx;
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      ctx.fillStyle = "#101720";
      ctx.fillRect(0, 0, this.w, this.h);
      return ctx;
    }
  }

  // ==================== 2D Top-Down CoP Plot ====================

  class CoPPlot {
    constructor(canvasEl) {
      this.surface = new HiDPICanvas(canvasEl, () => { chartsDirty = true; });
    }

    draw(summary, history) {
      const ctx = this.surface.begin();
      const w = this.surface.w;
      const h = this.surface.h;
      if (w < 20 || h < 20) return;

      // Margins leaving room for axis labels and bottom compact legend bar
      const padL = 40;
      const padR = 14;
      const padT = 14;
      const padB = 46;
      const plotW = Math.max(10, w - padL - padR);
      const plotH = Math.max(10, h - padT - padB);

      // Equal-aspect domain: x in [-240, 240], y in [-160, 160] mm
      const domW = 480;
      const domH = 320;
      const scale = Math.min(plotW / domW, plotH / domH);
      const cx0 = padL + plotW * 0.5;
      const cy0 = padT + plotH * 0.5;
      const px = (x) => cx0 + x * scale;
      const pxData = (x) => px(LR_X_SIGN * x);
      const py = (y) => cy0 - y * scale;

      const boxX = px(-240);
      const boxY = py(160);
      const boxW = domW * scale;
      const boxH = domH * scale;

      // Subtle plot frame background
      ctx.fillStyle = "#0e151e";
      ctx.fillRect(boxX, boxY, boxW, boxH);

      // Grid lines every 50 mm
      ctx.lineWidth = 1;
      for (let gx = -200; gx <= 200; gx += 50) {
        const x = Math.round(px(gx)) + 0.5;
        ctx.strokeStyle = gx === 0 ? "rgba(148, 163, 184, 0.28)" : "rgba(148, 163, 184, 0.10)";
        ctx.beginPath();
        ctx.moveTo(x, boxY);
        ctx.lineTo(x, boxY + boxH);
        ctx.stroke();
      }
      for (let gy = -150; gy <= 150; gy += 50) {
        const y = Math.round(py(gy)) + 0.5;
        ctx.strokeStyle = gy === 0 ? "rgba(148, 163, 184, 0.28)" : "rgba(148, 163, 184, 0.10)";
        ctx.beginPath();
        ctx.moveTo(boxX, y);
        ctx.lineTo(boxX + boxW, y);
        ctx.stroke();
      }

      // Plot border
      ctx.strokeStyle = "#263648";
      ctx.strokeRect(Math.round(boxX) + 0.5, Math.round(boxY) + 0.5, Math.round(boxW), Math.round(boxH));

      // Axis tick labels
      ctx.fillStyle = "#64748b";
      ctx.font = "10px " + FONT_MONO;
      ctx.textAlign = "center";
      ctx.textBaseline = "top";
      for (let gx = -200; gx <= 200; gx += 100) {
        ctx.fillText(String(gx), px(gx), boxY + boxH + 3);
      }
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      for (let gy = -100; gy <= 100; gy += 100) {
        ctx.fillText(String(gy), boxX - 5, py(gy));
      }

      // Axis titles
      ctx.fillStyle = "#64748b";
      ctx.font = "9.5px " + FONT_SANS;
      ctx.textAlign = "center";
      ctx.textBaseline = "top";
      ctx.fillText("x (mm, + right)", cx0, boxY + boxH + 14);

      ctx.save();
      ctx.translate(11, cy0);
      ctx.rotate(-Math.PI / 2);
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText("y (mm, + front)", 0, 0);
      ctx.restore();

      // Clip interior elements to plot box
      ctx.save();
      ctx.beginPath();
      ctx.rect(boxX, boxY, boxW, boxH);
      ctx.clip();

      // Force plates (from geometry)
      const centers = geom.plate_centers_mm || DEFAULT_GEOMETRY.plate_centers_mm;
      const side = geom.plate_side_mm || 200.0;
      const half = side * 0.5;
      const names = geom.plate_names || ["right", "left"];
      const plateCops = summary && summary.plate_cops_mm ? summary.plate_cops_mm : [null, null];

      for (let i = 0; i < centers.length; i++) {
        const dispIdx = SWAP_LR_GUI ? (1 - i) : i; // 0 = red right (+x), 1 = blue left (-x)
        const pcx = LR_X_SIGN * centers[i][0];
        const pcy = centers[i][1];
        const loaded = plateCops[i] != null;
        const rx = px(pcx - half);
        const ry = py(pcy + half);
        const rw = side * scale;
        const rh = side * scale;

        if (dispIdx === 0) {
          ctx.fillStyle = loaded ? "rgba(231, 76, 60, 0.14)" : "rgba(231, 76, 60, 0.05)";
          ctx.strokeStyle = loaded ? "rgba(239, 68, 68, 0.72)" : "rgba(148, 163, 184, 0.42)";
        } else {
          ctx.fillStyle = loaded ? "rgba(59, 130, 246, 0.15)" : "rgba(59, 130, 246, 0.05)";
          ctx.strokeStyle = loaded ? "rgba(59, 130, 246, 0.75)" : "rgba(148, 163, 184, 0.42)";
        }
        ctx.lineWidth = loaded ? 1.6 : 1.2;
        ctx.fillRect(rx, ry, rw, rh);
        ctx.strokeRect(rx, ry, rw, rh);

        ctx.fillStyle = loaded ? "#cbd5e1" : "#64748b";
        ctx.font = "600 10px -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif";
        ctx.textAlign = "center";
        ctx.textBaseline = "bottom";
        ctx.fillText(names[dispIdx] || (dispIdx === 0 ? "right" : "left"), px(pcx), ry - 3);
      }

      if (summary && summary.has_data) {
        // 5s blue CoP trail
        if (history && history.cop_trail_x && history.cop_trail_y) {
          const tx = history.cop_trail_x;
          const ty = history.cop_trail_y;
          const n = Math.min(tx.length, ty.length);
          ctx.strokeStyle = "rgba(56, 189, 248, 0.72)";
          ctx.lineWidth = 1.3;
          ctx.beginPath();
          let pen = false;
          for (let i = 0; i < n; i++) {
            const x = tx[i];
            const y = ty[i];
            if (isFiniteNum(x) && isFiniteNum(y)) {
              const sx = pxData(x);
              const sy = py(y);
              if (!pen) {
                ctx.moveTo(sx, sy);
                pen = true;
              } else {
                ctx.lineTo(sx, sy);
              }
            } else {
              pen = false;
            }
          }
          ctx.stroke();
        }

        // Target radius dashed green circle (centered at baseline if measured, else Speedgoat center)
        const baseMm = summary.cop_baseline_mm;
        const ctrMm = summary.center_mm || [0, 0];
        const rCenter = (baseMm && isFiniteNum(baseMm[0]) && isFiniteNum(baseMm[1])) ? baseMm : ctrMm;
        const radMm = isFiniteNum(summary.radius_mm) ? Math.max(summary.radius_mm, 0.1) : 0;
        if (radMm > 0.1 && isFiniteNum(rCenter[0]) && isFiniteNum(rCenter[1])) {
          const rPx = radMm * scale;
          ctx.save();
          ctx.beginPath();
          ctx.arc(pxData(rCenter[0]), py(rCenter[1]), rPx, 0, Math.PI * 2);
          ctx.fillStyle = "rgba(16, 185, 129, 0.06)";
          ctx.fill();
          ctx.setLineDash([5, 4]);
          ctx.strokeStyle = "#10b981";
          ctx.lineWidth = 1.6;
          ctx.stroke();
          ctx.restore();
        }

        // Shaded purple SD circle around current combined CoP
        const copNow = summary.cop_now_mm;
        if (copNow && isFiniteNum(copNow[0]) && isFiniteNum(copNow[1])) {
          const sdMm = isFiniteNum(summary.cop_sd) ? Math.max(summary.cop_sd, 0.1) : 0.1;
          const sdPx = sdMm * scale;
          ctx.beginPath();
          ctx.arc(pxData(copNow[0]), py(copNow[1]), sdPx, 0, Math.PI * 2);
          ctx.fillStyle = "rgba(168, 85, 247, 0.22)";
          ctx.fill();
          ctx.strokeStyle = "rgba(192, 132, 252, 0.65)";
          ctx.lineWidth = 1.1;
          ctx.stroke();
        }

        // Speedgoat centre '+'
        if (isFiniteNum(ctrMm[0]) && isFiniteNum(ctrMm[1])) {
          const sx = pxData(ctrMm[0]);
          const sy = py(ctrMm[1]);
          ctx.strokeStyle = "#e2e8f0";
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.moveTo(sx - 6, sy);
          ctx.lineTo(sx + 6, sy);
          ctx.moveTo(sx, sy - 6);
          ctx.lineTo(sx, sy + 6);
          ctx.stroke();
        }

        // Measured baseline CoP green star
        if (baseMm && isFiniteNum(baseMm[0]) && isFiniteNum(baseMm[1])) {
          drawStar(ctx, pxData(baseMm[0]), py(baseMm[1]), 5, 7.5, 3.4, "#10b981", "#052e16");
        }

        // Per-plate CoP 'x' markers
        for (let i = 0; i < plateCops.length; i++) {
          const pc = plateCops[i];
          if (pc && isFiniteNum(pc[0]) && isFiniteNum(pc[1])) {
            const dispIdx = SWAP_LR_GUI ? (1 - i) : i;
            const sx = pxData(pc[0]);
            const sy = py(pc[1]);
            ctx.strokeStyle = dispIdx === 0 ? "#fca5a5" : "#93c5fd";
            ctx.lineWidth = 1.8;
            ctx.beginPath();
            ctx.moveTo(sx - 4.5, sy - 4.5);
            ctx.lineTo(sx + 4.5, sy + 4.5);
            ctx.moveTo(sx + 4.5, sy - 4.5);
            ctx.lineTo(sx - 4.5, sy + 4.5);
            ctx.stroke();
          }
        }

        // Combined CoP current red dot
        if (copNow && isFiniteNum(copNow[0]) && isFiniteNum(copNow[1])) {
          const sx = pxData(copNow[0]);
          const sy = py(copNow[1]);
          ctx.beginPath();
          ctx.arc(sx, sy, 5.2, 0, Math.PI * 2);
          ctx.fillStyle = "#ef4444";
          ctx.fill();
          ctx.lineWidth = 1.4;
          ctx.strokeStyle = "#ffffff";
          ctx.stroke();
        }
      } else {
        ctx.fillStyle = "#64748b";
        ctx.font = "11px -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText("Waiting for Speedgoat stream...", cx0, cy0);
      }

      ctx.restore();
    }
  }

  function drawStar(ctx, cx, cy, spikes, outerR, innerR, fill, stroke) {
    let rot = -Math.PI / 2;
    const step = Math.PI / spikes;
    ctx.beginPath();
    for (let i = 0; i < spikes * 2; i++) {
      const r = i % 2 === 0 ? outerR : innerR;
      const x = cx + Math.cos(rot) * r;
      const y = cy + Math.sin(rot) * r;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
      rot += step;
    }
    ctx.closePath();
    ctx.fillStyle = fill;
    ctx.fill();
    ctx.lineWidth = 1.2;
    ctx.strokeStyle = stroke;
    ctx.stroke();
  }

  // ==================== 2D Time-Series Chart Engine ====================

  class TimeSeriesChart {
    /**
     * opts: {
     *   mode: 'force_ylim' | 'autoscale' | 'state',
     *   defaultYLim: [lo, hi],
     *   showXAxis: bool,
     *   series: [{ key, color, dash, width, step }]
     * }
     */
    constructor(canvasEl, opts) {
      this.surface = new HiDPICanvas(canvasEl, () => { chartsDirty = true; });
      this.mode = opts.mode || "autoscale";
      this.defaultYLim = opts.defaultYLim ? opts.defaultYLim.slice() : [-1, 1];
      this.customYLim = null;
      this.yMin = this.defaultYLim[0];
      this.yMax = this.defaultYLim[1];
      this.yInitialized = this.mode !== "autoscale";
      this.showXAxis = Boolean(opts.showXAxis);
      this.series = opts.series || [];
      this.padL = this.mode === "state" ? 64 : 48;
    }

    setDefaultYLim(lim) {
      if (!lim || lim.length !== 2) return;
      this.defaultYLim = [lim[0], lim[1]];
      if (this.mode === "force_ylim" && !this.customYLim) {
        this.yMin = lim[0];
        this.yMax = lim[1];
      }
    }

    setCustomYLim(lo, hi) {
      if (!isFiniteNum(lo) || !isFiniteNum(hi) || hi <= lo) return;
      this.customYLim = [lo, hi];
      this.yMin = lo;
      this.yMax = hi;
      this.yInitialized = true;
      chartsDirty = true;
    }

    clearCustomYLim() {
      this.customYLim = null;
      this.yMin = this.defaultYLim[0];
      this.yMax = this.defaultYLim[1];
      this.yInitialized = this.mode !== "autoscale";
      chartsDirty = true;
    }

    _updateYRange(history) {
      if (this.mode === "state") {
        const n = (geom.state_order && geom.state_order.length) || DEFAULT_GEOMETRY.state_order.length;
        this.yMin = -0.5;
        this.yMax = n - 0.5;
        return;
      }
      if (this.customYLim) {
        this.yMin = this.customYLim[0];
        this.yMax = this.customYLim[1];
        return;
      }
      if (!history) return;

      let lo = Infinity;
      let hi = -Infinity;
      for (let s = 0; s < this.series.length; s++) {
        const arr = history[this.series[s].key];
        if (!arr) continue;
        for (let i = 0; i < arr.length; i++) {
          const v = arr[i];
          if (isFiniteNum(v)) {
            if (v < lo) lo = v;
            if (v > hi) hi = v;
          }
        }
      }
      if (!Number.isFinite(lo)) return;

      if (this.mode === "force_ylim") {
        const d0 = this.defaultYLim[0];
        const d1 = this.defaultYLim[1];
        if (lo >= d0 && hi <= d1) {
          this.yMin = d0;
          this.yMax = d1;
        } else if (lo < this.yMin || hi > this.yMax) {
          this.yMin = lo < d0 ? 1.1 * lo : d0;
          this.yMax = hi > d1 ? 1.1 * hi : d1;
        }
      } else {
        // Autoscale with hysteresis (matches live_view.py _autoscale_y)
        const pad = Math.max(0.15 * (hi - lo), 0.5);
        if (
          !this.yInitialized ||
          lo < this.yMin ||
          hi > this.yMax ||
          (hi - lo + 2 * pad) < 0.4 * (this.yMax - this.yMin)
        ) {
          this.yMin = lo - pad;
          this.yMax = hi + pad;
          this.yInitialized = true;
        }
      }
    }

    draw(history, summary) {
      const ctx = this.surface.begin();
      const w = this.surface.w;
      const h = this.surface.h;
      if (w < 40 || h < 24) return;

      this._updateYRange(history);

      const padL = this.mode === "state" ? 64 : 48;
      const padR = 10;
      const padT = 6;
      const padB = this.showXAxis ? 20 : 6;
      const plotW = Math.max(10, w - padL - padR);
      const plotH = Math.max(10, h - padT - padB);

      const winS = (history && isFiniteNum(history.window_s) && history.window_s > 0)
        ? history.window_s
        : (isFiniteNum(geom.window_s) && geom.window_s > 0 ? geom.window_s : 20.0);
      const xMin = -winS;
      const xMax = 0.2;
      const xSpan = xMax - xMin;
      const ySpan = Math.max(1e-6, this.yMax - this.yMin);

      const mapX = (t) => padL + ((t - xMin) / xSpan) * plotW;
      const mapY = (y) => padT + (1 - (y - this.yMin) / ySpan) * plotH;

      // Plot background
      ctx.fillStyle = "#0e151e";
      ctx.fillRect(padL, padT, plotW, plotH);

      // Vertical time gridlines
      const xStep = niceStep(winS, Math.max(3, Math.floor(plotW / 75)));
      ctx.font = "10px " + FONT_MONO;
      ctx.lineWidth = 1;
      for (let gx = 0; gx >= xMin - 1e-6; gx -= xStep) {
        const px = Math.round(mapX(gx)) + 0.5;
        if (px < padL - 1 || px > padL + plotW + 1) continue;
        ctx.strokeStyle = Math.abs(gx) < 1e-6 ? "rgba(148, 163, 184, 0.24)" : "rgba(148, 163, 184, 0.09)";
        ctx.beginPath();
        ctx.moveTo(px, padT);
        ctx.lineTo(px, padT + plotH);
        ctx.stroke();

        if (this.showXAxis) {
          ctx.fillStyle = "#64748b";
          ctx.textAlign = "center";
          ctx.textBaseline = "top";
          ctx.fillText(fmtTick(gx, xStep) + "s", px, padT + plotH + 4);
        }
      }

      // Horizontal gridlines & Y-axis ticks
      if (this.mode === "state") {
        const order = geom.state_order || DEFAULT_GEOMETRY.state_order;
        const labels = geom.states || DEFAULT_GEOMETRY.states;
        const colors = geom.state_colors || DEFAULT_GEOMETRY.state_colors;
        const activeCode = summary && summary.has_data ? summary.state : null;

        ctx.font = "600 9px " + FONT_MONO;
        ctx.textAlign = "right";
        ctx.textBaseline = "middle";
        for (let r = 0; r < order.length; r++) {
          const code = order[r];
          const py = Math.round(mapY(r)) + 0.5;
          const isActive = activeCode !== null && Number(code) === Number(activeCode);
          ctx.strokeStyle = isActive ? "rgba(226, 232, 240, 0.22)" : "rgba(148, 163, 184, 0.09)";
          ctx.beginPath();
          ctx.moveTo(padL, py);
          ctx.lineTo(padL + plotW, py);
          ctx.stroke();

          ctx.fillStyle = isActive ? (colors[String(code)] || "#f8fafc") : "#64748b";
          ctx.fillText(labels[String(code)] || String(code), padL - 5, py);
        }
      } else {
        const maxYTicks = Math.max(2, Math.min(5, Math.floor(plotH / 24)));
        const yStep = niceStep(ySpan, maxYTicks);
        const yStart = Math.ceil(this.yMin / yStep) * yStep;

        ctx.font = "10px " + FONT_MONO;
        ctx.textAlign = "right";
        ctx.textBaseline = "middle";
        for (let gy = yStart; gy <= this.yMax + yStep * 1e-6; gy += yStep) {
          const py = Math.round(mapY(gy)) + 0.5;
          if (py < padT + 2 || py > padT + plotH - 2) continue;
          const isZero = Math.abs(gy) < yStep * 1e-6;
          ctx.strokeStyle = isZero ? "rgba(148, 163, 184, 0.28)" : "rgba(148, 163, 184, 0.09)";
          ctx.beginPath();
          ctx.moveTo(padL, py);
          ctx.lineTo(padL + plotW, py);
          ctx.stroke();

          ctx.fillStyle = this.customYLim ? "#7dd3fc" : (isZero ? "#94a3b8" : "#64748b");
          ctx.fillText(fmtTick(gy, yStep), padL - 5, py);
        }
      }

      // Plot frame border
      ctx.strokeStyle = "#243344";
      ctx.strokeRect(Math.round(padL) + 0.5, Math.round(padT) + 0.5, Math.round(plotW), Math.round(plotH));

      // Draw data series clipped to plot box
      if (history && history.t && history.t.length > 0) {
        const ts = history.t;
        const nT = ts.length;

        ctx.save();
        ctx.beginPath();
        ctx.rect(padL, padT, plotW, plotH);
        ctx.clip();

        for (let s = 0; s < this.series.length; s++) {
          const cfg = this.series[s];
          const ys = history[cfg.key];
          if (!ys || ys.length === 0) continue;
          const n = Math.min(nT, ys.length);

          let strokeColor = cfg.color;
          if (this.mode === "state" && summary && summary.has_data) {
            const colors = geom.state_colors || DEFAULT_GEOMETRY.state_colors;
            strokeColor = colors[String(summary.state)] || "#94a3b8";
          }

          ctx.strokeStyle = strokeColor;
          ctx.lineWidth = cfg.width || 1.3;
          ctx.setLineDash(cfg.dash || []);
          ctx.beginPath();

          let pen = false;
          let prevPy = 0;
          let lastPx = 0;
          let lastPy = 0;
          let segPts = 0;

          for (let i = 0; i < n; i++) {
            const tv = ts[i];
            const yv = ys[i];
            if (isFiniteNum(tv) && isFiniteNum(yv)) {
              const px = mapX(tv);
              const py = mapY(yv);
              if (!pen) {
                ctx.moveTo(px, py);
                pen = true;
                segPts = 1;
              } else {
                if (cfg.step) {
                  // steps-post: horizontal to current x at previous y, then vertical
                  ctx.lineTo(px, prevPy);
                }
                ctx.lineTo(px, py);
                segPts++;
              }
              prevPy = py;
              lastPx = px;
              lastPy = py;
            } else {
              if (pen && segPts === 1) {
                ctx.lineTo(lastPx + 0.5, lastPy);
              }
              pen = false;
              segPts = 0;
            }
          }
          if (pen && segPts === 1) {
            ctx.lineTo(lastPx + 0.5, lastPy);
          }
          ctx.stroke();

          // Subtle live dot on newest point for state chart
          if (this.mode === "state" && pen) {
            ctx.setLineDash([]);
            ctx.fillStyle = strokeColor;
            ctx.beginPath();
            ctx.arc(lastPx, lastPy, 3.0, 0, Math.PI * 2);
            ctx.fill();
          }
        }

        ctx.setLineDash([]);
        ctx.restore();
      }
    }
  }

  // ==================== 3D Hexapod Scene (Three.js + OrbitControls) ====================

  class HexapodScene3D {
    constructor(containerEl, hudEl, keyEl) {
      this.container = containerEl;
      this.hudEl = hudEl;
      this.keyEl = keyEl;
      this.ready = false;
      this.G = null;

      // Reusable math objects (zero per-frame GC churn)
      this._v0 = null;
      this._v1 = null;
      this._mT = null;
      this._dir = null;
      this._zAxis = null;
    }

    init(sceneGeom) {
      if (typeof window.THREE === "undefined") {
        this.hudEl.textContent = "Three.js failed to load";
        return;
      }
      if (!sceneGeom) {
        this.hudEl.textContent = "Waiting for 3D geometry...";
        return;
      }
      if (this.ready) return;

      const THREE = window.THREE;
      const G = sceneGeom;
      this.G = G;

      this._v0 = new THREE.Vector3();
      this._v1 = new THREE.Vector3();
      this._mT = new THREE.Matrix4();
      this._dir = new THREE.Vector3();
      this._zAxis = new THREE.Vector3(0, 0, 1);

      const rect = this.container.getBoundingClientRect();
      const w = Math.max(1, Math.floor(rect.width));
      const h = Math.max(1, Math.floor(rect.height));

      this.scene = new THREE.Scene();
      this.scene.background = new THREE.Color(0x141d26);

      this.camera = new THREE.PerspectiveCamera(45, w / h, 0.05, 50);
      this.camera.up.set(0, 0, 1);
      this.resetCamera();

      this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
      this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      this.renderer.setSize(w, h, false);
      this.renderer.domElement.style.width = "100%";
      this.renderer.domElement.style.height = "100%";
      this.container.appendChild(this.renderer.domElement);

      if (typeof THREE.OrbitControls !== "undefined") {
        this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
        this.controls.enableDamping = true;
        this.controls.dampingFactor = 0.08;
        this.controls.target.set(G.cam_target[0], G.cam_target[1], G.cam_target[2]);
        this.controls.update();
      } else {
        this.controls = null;
      }

      // Lights & floor grid (matching scene3d.py)
      this.scene.add(new THREE.HemisphereLight(0xffffff, 0x445566, 0.95));
      const sun = new THREE.DirectionalLight(0xffffff, 0.65);
      sun.position.set(2, -3, 4);
      this.scene.add(sun);

      const grid = new THREE.GridHelper(6, 24, 0x5a6a7a, 0x2a3642);
      grid.rotation.x = Math.PI / 2;
      this.scene.add(grid);

      const mat = (c) => new THREE.MeshLambertMaterial({ color: c });
      const box = (sx, sy, sz, c) => new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat(c));

      // Base footprint
      const base = box(G.foot[0], G.foot[1], G.base_t, 0x2b2e33);
      base.position.z = G.base_t / 2;
      this.scene.add(base);

      // RGB triad helper
      const triad = (parent, at, z, L) => {
        const specs = [
          [L, 0.015, 0.015, 0xff2020, [L / 2, 0, 0]],
          [0.015, L, 0.015, 0x20c020, [0, L / 2, 0]],
          [0.015, 0.015, L, 0x3060ff, [0, 0, L / 2]],
        ];
        for (let i = 0; i < specs.length; i++) {
          const [a, b, c, col, o] = specs[i];
          const m = box(a, b, c, col);
          m.position.set(at[0] + o[0], at[1] + o[1], z + o[2]);
          parent.add(m);
        }
      };

      triad(this.scene, [-G.foot[0] / 2, -G.foot[1] / 2], G.base_t + 0.005, G.triad_l);

      // Joints & top group
      const sph = new THREE.SphereGeometry(0.03, 12, 8);
      const jm = mat(0x6f737a);
      for (let j = 0; j < G.base_j.length; j++) {
        const p = G.base_j[j];
        const s = new THREE.Mesh(sph, jm);
        s.position.set(p[0], p[1], p[2]);
        this.scene.add(s);
      }

      this.topG = new THREE.Group();
      this.topG.matrixAutoUpdate = false;
      this.scene.add(this.topG);

      const slab = box(G.top_side, G.top_side, G.top_t, 0xd9a441);
      slab.position.z = -G.top_t / 2;
      this.topG.add(slab);

      for (let j = 0; j < G.top_j.length; j++) {
        const p = G.top_j[j];
        const s = new THREE.Mesh(sph, jm);
        s.position.set(p[0], p[1], p[2]);
        this.topG.add(s);
      }
      triad(this.topG, [0, 0], G.plate_t + 0.005, G.triad_l);

      // 6 legs (unit cylinder along z)
      const legGeo = new THREE.CylinderGeometry(0.02, 0.02, 1, 10);
      legGeo.rotateX(Math.PI / 2);
      const legMat = mat(0xc9ccd1);
      this.legs = G.base_j.map(() => {
        const m = new THREE.Mesh(legGeo, legMat);
        this.scene.add(m);
        return m;
      });

      // Right (0) & Left (1) force plates + GRF arrows
      this.plates = [];
      this.arrows = [];
      const shaftGeo = new THREE.CylinderGeometry(0.014, 0.014, 1, 12);
      shaftGeo.rotateX(Math.PI / 2);
      const headGeo = new THREE.ConeGeometry(0.035, 0.08, 16);
      headGeo.rotateX(Math.PI / 2);

      for (let i = 0; i < 2; i++) {
        const m = box(G.plate_side, G.plate_side, G.plate_t, G.colors[i][0]);
        m.position.set(i === 0 ? G.plate_x : -G.plate_x, 0, G.plate_t / 2);
        this.topG.add(m);
        this.plates.push(m);

        const a = new THREE.Group();
        const am = mat(G.colors[i][2]);
        const shaft = new THREE.Mesh(shaftGeo, am);
        const head = new THREE.Mesh(headGeo, am);
        a.add(shaft);
        a.add(head);
        a.userData = { shaft, head };
        a.visible = false;
        this.topG.add(a);
        this.arrows.push(a);
      }

      // Setpoint green wireframe ghost
      this.ghost = new THREE.LineSegments(
        new THREE.EdgesGeometry(new THREE.BoxGeometry(G.ghost_side, G.ghost_side, 0.006)),
        new THREE.LineBasicMaterial({ color: 0x2ecc71 })
      );
      this.ghost.visible = false;
      this.scene.add(this.ghost);

      // Legend text (matching scene3d.py)
      this.keyEl.textContent =
        "red = right (+sway)\n" +
        "green = front (+surge)\n" +
        "blue = up\n" +
        "plates: R red, L blue\n" +
        "rotation drawn x" + G.tilt_gain + "\n" +
        "top size est., legs schematic";

      // Initial home pose so the hexapod is visible even before the first WS packet
      this._mT.makeTranslation(0, 0, G.top_z0);
      this.topG.matrix.copy(this._mT);
      this.topG.matrixWorldNeedsUpdate = true;
      this._updateLegs();

      // ResizeObserver for crisp panel resizing
      if (typeof ResizeObserver !== "undefined") {
        this._ro = new ResizeObserver(() => this.resize());
        this._ro.observe(this.container);
      }

      this.ready = true;
    }

    resetCamera() {
      if (!this.G || !this.camera) return;
      const G = this.G;
      this.camera.position.set(
        G.cam_target[0] + G.cam_offset[0],
        G.cam_target[1] + G.cam_offset[1],
        G.cam_target[2] + G.cam_offset[2]
      );
      if (this.controls) {
        this.controls.target.set(G.cam_target[0], G.cam_target[1], G.cam_target[2]);
        this.controls.update();
      }
    }

    resize() {
      if (!this.ready) return;
      const rect = this.container.getBoundingClientRect();
      const w = Math.max(1, Math.floor(rect.width));
      const h = Math.max(1, Math.floor(rect.height));
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
      this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      this.renderer.setSize(w, h, false);
    }

    _updateLegs() {
      const G = this.G;
      const v0 = this._v0;
      const v1 = this._v1;
      for (let j = 0; j < 6; j++) {
        const bj = G.base_j[j];
        const tj = G.top_j[j];
        v0.set(bj[0], bj[1], bj[2]);
        v1.set(tj[0], tj[1], tj[2]).applyMatrix4(this._mT);
        const L = v0.distanceTo(v1);
        const m = this.legs[j];
        m.position.copy(v0).add(v1).multiplyScalar(0.5);
        m.scale.set(1, 1, L);
        m.lookAt(v1);
      }
    }

    apply(f) {
      if (!this.ready || !f) return;
      const G = this.G;

      if (f.T && f.T.length === 16) {
        this._mT.fromArray(f.T);
        this.topG.matrix.copy(this._mT);
        this.topG.matrixWorldNeedsUpdate = true;
        this._updateLegs();
      }

      const home = (Array.isArray(f.home) && f.home.length >= 3)
        ? f.home
        : ((lastSummary && Array.isArray(lastSummary.home_xyz_mm) && lastSummary.home_xyz_mm.length >= 3)
          ? lastSummary.home_xyz_mm
          : ((Array.isArray(geom.home_xyz_mm) && geom.home_xyz_mm.length >= 3) ? geom.home_xyz_mm : [0, 0, 0]));
      const h0 = isFiniteNum(home[0]) ? home[0] : 0;
      const h1 = isFiniteNum(home[1]) ? home[1] : 0;
      const h2 = isFiniteNum(home[2]) ? home[2] : 0;

      if (f.sp && f.sp.length >= 3) {
        this.ghost.visible = true;
        this.ghost.position.set(
          (f.sp[0] + h0) / 1000,
          (f.sp[1] + h1) / 1000,
          G.top_z0 + (f.sp[2] + h2) / 1000 + 0.003
        );
      } else {
        this.ghost.visible = false;
      }

      const lines = [];
      for (let i = 0; i < 2; i++) {
        const srcIdx = SWAP_LR_GUI ? (1 - i) : i;
        const p = f.plates ? f.plates[srcIdx] : null;
        const a = this.arrows[i];
        this.plates[i].material.color.setHex(G.colors[i][p && p.loaded ? 1 : 0]);
        const F = p && p.F;
        const n = F ? Math.hypot(F[0], F[1], F[2]) : 0;
        if (p && p.loaded && p.cop && n > 1e-3) {
          a.visible = true;
          a.position.set((LR_X_SIGN * p.cop[0]) / 1000, p.cop[1] / 1000, G.plate_t);
          const L = Math.max(Math.min(n * G.arrow_m_per_n, G.arrow_max), 0.09);
          const sl = L - 0.08;
          this._dir.set((LR_X_SIGN * F[0]) / n, F[1] / n, F[2] / n);
          a.quaternion.setFromUnitVectors(this._zAxis, this._dir);
          // shaftGeo was rotated X by +pi/2 so its length axis (local Y before rotate) maps to Z;
          // scaling Z scales its length after BufferGeometry.rotateX(pi/2). Wait: scene3d.py sets
          // shaft.rotation.x = Math.PI/2 (mesh rotation, not geometry), so mesh.scale.y scales length!
          // Here we rotated shaftGeo, so scaling Z scales along Z. Let's keep shaft.scale.set(1, 1, sl)!
          a.userData.shaft.scale.set(1, 1, sl);
          a.userData.shaft.position.z = sl / 2;
          a.userData.head.position.z = sl + 0.04;
        } else {
          a.visible = false;
        }
        const fTxt = F
          ? "F " + [LR_X_SIGN * F[0], F[1], F[2]].map((v) => v.toFixed(0).padStart(5)).join("") + " N"
          : "no force";
        const cTxt = p && p.cop
          ? "  CoP " + [LR_X_SIGN * p.cop[0], p.cop[1]].map((v) => v.toFixed(0).padStart(4)).join("") + " mm"
          : "";
        lines.push((i === 0 ? "R " : "L ") + fTxt + cTxt);
      }

      const st = f.state || 0;
      const stTag = f.state === 0xB2
        ? " [KNEEL!]"
        : (((st & 0xE0) >= 0x80 ? " [OP PARK]" : ((st & 0xE0) ? " PARKED" : "")) + ((st & 1) ? " PAUSED" : ""));
      const ps = f.pose
        ? "sway " + f.pose[0].toFixed(1) + "  surge " + f.pose[1].toFixed(1) + "  heave " + f.pose[2].toFixed(1) + " mm\n" +
          "roll " + f.pose[3].toFixed(2) + "  pitch " + f.pose[4].toFixed(2) + "  yaw " + f.pose[5].toFixed(2) + " deg" +
          "  0x" + st.toString(16) + stTag
        : "no pose (home)";
      const spTxt = f.sp ? "\nsp " + f.sp.map((v) => v.toFixed(1)).join(", ") + " mm" : "";
      this.hudEl.textContent = ps + spTxt + "\n" + lines.join("\n");
    }

    render() {
      if (!this.ready) return;
      if (this.controls) this.controls.update();
      this.renderer.render(this.scene, this.camera);
    }
  }

  // ==================== Instantiate Plots & 3D Scene ====================

  const copPlot = new CoPPlot(document.getElementById("cv-cop"));
  const scene3d = new HexapodScene3D(dom.sceneWrap, dom.sceneHud, dom.sceneKey);

  const _kR = (base) => base + (SWAP_LR_GUI ? "_l" : "_r");
  const _kL = (base) => base + (SWAP_LR_GUI ? "_r" : "_l");

  const charts = {
    fz: new TimeSeriesChart(document.getElementById("cv-fz"), {
      mode: "force_ylim",
      defaultYLim: DEFAULT_GEOMETRY.force_ylim.fz,
      showXAxis: false,
      series: [
        { key: _kR("fz"), color: "#3b9eff", width: 1.3 },
        { key: _kL("fz"), color: "#3b9eff", dash: [5, 3], width: 1.3 },
        { key: "fz_sum", color: "#f1f5f9", width: 1.8 },
      ],
    }),
    fxy: new TimeSeriesChart(document.getElementById("cv-fxy"), {
      mode: "force_ylim",
      defaultYLim: DEFAULT_GEOMETRY.force_ylim.fxy,
      showXAxis: false,
      series: [
        { key: _kR("fx"), color: "#f25c54", width: 1.25 },
        { key: _kL("fx"), color: "#f25c54", dash: [5, 3], width: 1.25 },
        { key: _kR("fy"), color: "#2ecc71", width: 1.25 },
        { key: _kL("fy"), color: "#2ecc71", dash: [5, 3], width: 1.25 },
      ],
    }),
    mom: new TimeSeriesChart(document.getElementById("cv-mom"), {
      mode: "force_ylim",
      defaultYLim: DEFAULT_GEOMETRY.force_ylim.mom,
      showXAxis: true,
      series: [
        { key: _kR("mx"), color: "#f59e0b", width: 1.2 },
        { key: _kL("mx"), color: "#f59e0b", dash: [5, 3], width: 1.2 },
        { key: _kR("my"), color: "#a855f7", width: 1.2 },
        { key: _kL("my"), color: "#a855f7", dash: [5, 3], width: 1.2 },
        { key: _kR("mz"), color: "#14b8a6", width: 1.2 },
        { key: _kL("mz"), color: "#14b8a6", dash: [5, 3], width: 1.2 },
      ],
    }),
    state: new TimeSeriesChart(document.getElementById("cv-state"), {
      mode: "state",
      showXAxis: false,
      series: [
        { key: "state_row", color: "#94a3b8", width: 1.8, step: true },
      ],
    }),
    sp: new TimeSeriesChart(document.getElementById("cv-sp"), {
      mode: "autoscale",
      defaultYLim: [-10, 10],
      showXAxis: false,
      series: [
        { key: "sp_surge", color: "#38bdf8", width: 1.5 },
        { key: "sp_sway", color: "#fb923c", width: 1.5 },
      ],
    }),
    copt: new TimeSeriesChart(document.getElementById("cv-copt"), {
      mode: "autoscale",
      defaultYLim: [-50, 50],
      showXAxis: false,
      series: [
        { key: "cop_x", color: "#38bdf8", width: 1.35 },
        { key: "cop_y", color: "#fb923c", width: 1.35 },
      ],
    }),
    sd: new TimeSeriesChart(document.getElementById("cv-sd"), {
      mode: "autoscale",
      defaultYLim: [0, 10],
      showXAxis: false,
      series: [
        { key: "cop_sd", color: "#c084fc", width: 1.5 },
        { key: "sd_thr", color: "rgba(192, 132, 252, 0.70)", dash: [5, 3], width: 1.2 },
      ],
    }),
    stable: new TimeSeriesChart(document.getElementById("cv-stable"), {
      mode: "autoscale",
      defaultYLim: [0, 3],
      showXAxis: true,
      series: [
        { key: "stable_s", color: "#2dd4bf", width: 1.5 },
        { key: "stable_need", color: "rgba(45, 212, 191, 0.70)", dash: [5, 3], width: 1.2 },
      ],
    }),
  };

  // ==================== Double-Click Y-Axis Live Limit Editor ====================

  const CHART_LABELS = {
    fz: "Vertical Force Fz (N)",
    fxy: "Shear Forces Fx / Fy (N)",
    mom: "Moments Mx / My / Mz (N·m)",
    sp: "Platform Setpoint (mm)",
    copt: "CoP X / Y (mm)",
    sd: "CoP SD (mm)",
    stable: "Stable Hold (s)",
  };

  function buildChartYlimsGuiState() {
    const out = {};
    for (const [k, ch] of Object.entries(charts)) {
      if (ch && ch.customYLim) out[k] = [ch.customYLim[0], ch.customYLim[1]];
    }
    return out;
  }

  let _ylimPop = null;
  let _ylimOnApply = null;
  let _ylimOnAuto = null;

  function closeYlimPopover() {
    if (_ylimPop) _ylimPop.classList.add("hidden");
    _ylimOnApply = null;
    _ylimOnAuto = null;
  }

  function ensureYlimPopover() {
    if (_ylimPop) return _ylimPop;
    const pop = document.createElement("div");
    pop.className = "ylim-popover hidden";
    pop.innerHTML =
      "<div class='ylim-pop-title' id='ylim-pop-title'>Y-Axis Range</div>" +
      "<div class='ylim-pop-row'>" +
        "<label>Min <input id='ylim-pop-min' class='ylim-pop-inp' type='number' step='any'></label>" +
        "<label>Max <input id='ylim-pop-max' class='ylim-pop-inp' type='number' step='any'></label>" +
      "</div>" +
      "<div class='ylim-pop-btns'>" +
        "<button type='button' class='ylim-pop-btn' id='ylim-pop-auto'>Auto</button>" +
        "<button type='button' class='ylim-pop-btn primary' id='ylim-pop-apply'>Apply</button>" +
      "</div>";
    document.body.appendChild(pop);

    const inpMin = pop.querySelector("#ylim-pop-min");
    const inpMax = pop.querySelector("#ylim-pop-max");
    const doApply = () => {
      const lo = Number(inpMin.value);
      const hi = Number(inpMax.value);
      if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo && _ylimOnApply) {
        _ylimOnApply(lo, hi);
        closeYlimPopover();
      }
    };
    pop.querySelector("#ylim-pop-apply").addEventListener("click", doApply);
    pop.querySelector("#ylim-pop-auto").addEventListener("click", () => {
      if (_ylimOnAuto) _ylimOnAuto();
      closeYlimPopover();
    });
    [inpMin, inpMax].forEach((inp) => {
      inp.addEventListener("keydown", (ev) => {
        if (ev.key === "Enter") { ev.preventDefault(); doApply(); }
        else if (ev.key === "Escape") { ev.preventDefault(); closeYlimPopover(); }
      });
    });
    document.addEventListener("mousedown", (ev) => {
      if (_ylimPop && !_ylimPop.classList.contains("hidden") && !_ylimPop.contains(ev.target)) {
        closeYlimPopover();
      }
    });
    _ylimPop = pop;
    return pop;
  }

  function openYlimPopover(clientX, clientY, title, curMin, curMax, onApply, onAuto) {
    const pop = ensureYlimPopover();
    pop.querySelector("#ylim-pop-title").textContent = title;
    const inpMin = pop.querySelector("#ylim-pop-min");
    const inpMax = pop.querySelector("#ylim-pop-max");
    const fmt = (v) => (Number.isFinite(v) ? String(Math.round(v * 1000) / 1000) : "0");
    inpMin.value = fmt(curMin);
    inpMax.value = fmt(curMax);
    _ylimOnApply = onApply;
    _ylimOnAuto = onAuto;
    pop.classList.remove("hidden");
    const left = Math.max(8, Math.min(window.innerWidth - 220, clientX + 8));
    const top = Math.max(8, Math.min(window.innerHeight - 105, clientY - 30));
    pop.style.left = left + "px";
    pop.style.top = top + "px";
    inpMin.focus();
    inpMin.select();
  }

  function bindChartYAxisEditing() {
    for (const [key, ch] of Object.entries(charts)) {
      if (!ch || ch.mode === "state" || !ch.surface || !ch.surface.canvas) continue;
      const cv = ch.surface.canvas;
      const gutterW = (ch.padL || 48) + 8;
      cv.addEventListener("mousemove", (ev) => {
        const overY = ev.offsetX <= gutterW;
        cv.style.cursor = overY ? "ns-resize" : "";
        cv.title = overY ? "Double-click Y-axis numbers to set min / max" : "";
      });
      cv.addEventListener("dblclick", (ev) => {
        if (ev.offsetX > gutterW) return;
        openYlimPopover(
          ev.clientX,
          ev.clientY,
          CHART_LABELS[key] || ("Y-Axis: " + key),
          ch.yMin,
          ch.yMax,
          (lo, hi) => {
            ch.setCustomYLim(lo, hi);
            queueGuiStateSave("chart_ylims", buildChartYlimsGuiState(), true);
          },
          () => {
            ch.clearCustomYLim();
            queueGuiStateSave("chart_ylims", buildChartYlimsGuiState(), true);
          }
        );
      });
    }
    const cvScope = document.getElementById("cv-scope");
    if (cvScope) {
      cvScope.addEventListener("mousemove", (ev) => {
        const overY = ev.offsetX <= 62;
        cvScope.style.cursor = overY ? "ns-resize" : "";
        cvScope.title = overY ? "Double-click Y-axis numbers to set Scope min / max" : "";
      });
      cvScope.addEventListener("dblclick", (ev) => {
        if (ev.offsetX > 62) return;
        openYlimPopover(
          ev.clientX, ev.clientY, "Live Scope Y-Axis (V)", scopeYMin, scopeYMax,
          (lo, hi) => setScopeFixedYRange(lo, hi, "custom", true),
          () => { if (dom.scopeYlim) { dom.scopeYlim.value = "auto"; dom.scopeYlim.dispatchEvent(new Event("change")); } }
        );
      });
    }
    const cvAccel = document.getElementById("cv-accel-scope");
    if (cvAccel) {
      cvAccel.addEventListener("mousemove", (ev) => {
        const overY = ev.offsetX <= 62;
        cvAccel.style.cursor = overY ? "ns-resize" : "";
        cvAccel.title = overY ? "Double-click Y-axis numbers to set Accel Scope min / max" : "";
      });
      cvAccel.addEventListener("dblclick", (ev) => {
        if (ev.offsetX > 62) return;
        openYlimPopover(
          ev.clientX, ev.clientY, "Accel Scope Y-Axis (g)", accelScopeYMin, accelScopeYMax,
          (lo, hi) => setAccelScopeFixedYRange(lo, hi, "custom", true),
          () => { if (dom.accelYlim) { dom.accelYlim.value = "auto"; dom.accelYlim.dispatchEvent(new Event("change")); } }
        );
      });
    }
  }
  bindChartYAxisEditing();

  // ==================== Persistent GUI State Helpers ====================

  function buildScopeGuiState() {
    return {
      open: Boolean(scopeOpen),
      channels: scopeSelected.slice(0, 4),
      colors: scopeColors.slice(0, 4),
      ylim_mode: String(scopeYlimMode),
      ymin: Number.isFinite(scopeYMin) ? Number(scopeYMin) : -5.2,
      ymax: Number.isFinite(scopeYMax) ? Number(scopeYMax) : 5.2,
    };
  }

  function buildAccelScopeGuiState() {
    return {
      open: Boolean(accelScopeOpen),
      colors: accelScopeColors.slice(0, 3),
      ylim_mode: String(accelScopeYlimMode),
      ymin: Number.isFinite(accelScopeYMin) ? Number(accelScopeYMin) : -0.5,
      ymax: Number.isFinite(accelScopeYMax) ? Number(accelScopeYMax) : 0.5,
    };
  }

  function flushGuiStateSave() {
    const keys = Object.keys(pendingGuiStatePatch);
    if (!keys.length) return;
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    const patch = pendingGuiStatePatch;
    pendingGuiStatePatch = {};
    ws.send(JSON.stringify({ cmd: "save_gui_state", patch: patch }));
  }

  function queueGuiStateSave(section, data, immediate) {
    pendingGuiStatePatch[section] = data;
    if (immediate) {
      if (guiStateSaveTimer) {
        clearTimeout(guiStateSaveTimer);
        guiStateSaveTimer = null;
      }
      flushGuiStateSave();
      return;
    }
    if (guiStateSaveTimer) clearTimeout(guiStateSaveTimer);
    guiStateSaveTimer = setTimeout(() => {
      guiStateSaveTimer = null;
      flushGuiStateSave();
    }, 250);
  }

  function saveScopeGuiState(immediate) {
    queueGuiStateSave("scope", buildScopeGuiState(), Boolean(immediate));
  }

  function saveAccelScopeGuiState(immediate) {
    queueGuiStateSave("accel_scope", buildAccelScopeGuiState(), Boolean(immediate));
  }

  function findMatchingYlimOption(selectEl, ylimMode, ymin, ymax) {
    if (!selectEl) return "custom";
    const opts = Array.from(selectEl.options || []);
    if (typeof ylimMode === "string") {
      for (let i = 0; i < opts.length; i++) {
        if (opts[i].value === ylimMode) return ylimMode;
      }
      if (ylimMode === "auto" || ylimMode === "custom") return ylimMode;
    }
    if (isFiniteNum(ymin) && isFiniteNum(ymax)) {
      for (let i = 0; i < opts.length; i++) {
        const val = opts[i].value;
        if (val === "auto" || val === "custom") continue;
        const parts = val.split(",").map(Number);
        if (parts.length === 2 && Math.abs(parts[0] - ymin) < 1e-6 && Math.abs(parts[1] - ymax) < 1e-6) {
          return val;
        }
      }
    }
    return "custom";
  }

  // ==================== Optional Live Signal Scope & Accel Scope Plots ====================

  function fmtScopeBound(v) {
    if (!Number.isFinite(v)) return "";
    const absV = Math.abs(v);
    const dec = absV >= 100 ? 1 : (absV >= 10 ? 2 : 3);
    return String(Number(v.toFixed(dec)));
  }

  function computeScopeAutoRange(traces, headroomFrac, minSpan) {
    if (!Array.isArray(traces) || traces.length === 0) return null;
    const hf = isFiniteNum(headroomFrac) ? headroomFrac : 0.14;
    const ms = isFiniteNum(minSpan) ? minSpan : 0.2;
    let lo = Infinity;
    let hi = -Infinity;
    for (let k = 0; k < traces.length; k++) {
      const arr = traces[k].v || [];
      for (let i = 0; i < arr.length; i++) {
        const v = arr[i];
        if (isFiniteNum(v)) {
          if (v < lo) lo = v;
          if (v > hi) hi = v;
        }
      }
    }
    if (!Number.isFinite(lo) || !Number.isFinite(hi)) return null;
    const rawSpan = hi - lo;
    const span = rawSpan > 1e-6 ? rawSpan : Math.max(ms, Math.abs(hi) * 0.1);
    const pad = span * hf;
    return [lo - pad, hi + pad];
  }

  function syncScopeYInputs(lo, hi) {
    if (dom.scopeYmin && document.activeElement !== dom.scopeYmin) {
      dom.scopeYmin.value = fmtScopeBound(lo);
    }
    if (dom.scopeYmax && document.activeElement !== dom.scopeYmax) {
      dom.scopeYmax.value = fmtScopeBound(hi);
    }
  }

  function setScopeFixedYRange(lo, hi, presetVal, persist) {
    if (!Number.isFinite(lo) || !Number.isFinite(hi) || hi <= lo) return false;
    scopeYMin = lo;
    scopeYMax = hi;
    scopeContinuousAuto = false;
    if (presetVal) {
      scopeYlimMode = presetVal;
      if (dom.scopeYlim) dom.scopeYlim.value = presetVal;
    }
    syncScopeYInputs(lo, hi);
    chartsDirty = true;
    if (persist) saveScopeGuiState(true);
    return true;
  }

  function applyScopeManualInputs(persistMode) {
    if (!dom.scopeYmin || !dom.scopeYmax) return;
    const lo = Number(dom.scopeYmin.value);
    const hi = Number(dom.scopeYmax.value);
    if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) {
      scopeYMin = lo;
      scopeYMax = hi;
      scopeContinuousAuto = false;
      scopeYlimMode = "custom";
      if (dom.scopeYlim) dom.scopeYlim.value = "custom";
      chartsDirty = true;
      if (persistMode === "immediate") saveScopeGuiState(true);
      else if (persistMode === "debounced") saveScopeGuiState(false);
    }
  }

  function autoscaleScopeOnce() {
    const traces = (lastScope && Array.isArray(lastScope.traces)) ? lastScope.traces : [];
    const fit = computeScopeAutoRange(traces, 0.14, 0.2);
    if (!fit) return;
    setScopeFixedYRange(fit[0], fit[1], "custom", true);
    if (dom.scopeYmin) dom.scopeYmin.value = fmtScopeBound(fit[0]);
    if (dom.scopeYmax) dom.scopeYmax.value = fmtScopeBound(fit[1]);
  }

  function syncAccelScopeYInputs(lo, hi) {
    if (dom.accelYmin && document.activeElement !== dom.accelYmin) {
      dom.accelYmin.value = fmtScopeBound(lo);
    }
    if (dom.accelYmax && document.activeElement !== dom.accelYmax) {
      dom.accelYmax.value = fmtScopeBound(hi);
    }
  }

  function setAccelScopeFixedYRange(lo, hi, presetVal, persist) {
    if (!Number.isFinite(lo) || !Number.isFinite(hi) || hi <= lo) return false;
    accelScopeYMin = lo;
    accelScopeYMax = hi;
    accelScopeContinuousAuto = false;
    if (presetVal) {
      accelScopeYlimMode = presetVal;
      if (dom.accelYlim) dom.accelYlim.value = presetVal;
    }
    syncAccelScopeYInputs(lo, hi);
    chartsDirty = true;
    if (persist) saveAccelScopeGuiState(true);
    return true;
  }

  function applyAccelScopeManualInputs(persistMode) {
    if (!dom.accelYmin || !dom.accelYmax) return;
    const lo = Number(dom.accelYmin.value);
    const hi = Number(dom.accelYmax.value);
    if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) {
      accelScopeYMin = lo;
      accelScopeYMax = hi;
      accelScopeContinuousAuto = false;
      accelScopeYlimMode = "custom";
      if (dom.accelYlim) dom.accelYlim.value = "custom";
      chartsDirty = true;
      if (persistMode === "immediate") saveAccelScopeGuiState(true);
      else if (persistMode === "debounced") saveAccelScopeGuiState(false);
    }
  }

  function autoscaleAccelScopeOnce() {
    const traces = (lastAccelScope && Array.isArray(lastAccelScope.traces)) ? lastAccelScope.traces : [];
    const fit = computeScopeAutoRange(traces, 0.10, 0.04);
    if (!fit) return;
    setAccelScopeFixedYRange(fit[0], fit[1], "custom", true);
    if (dom.accelYmin) dom.accelYmin.value = fmtScopeBound(fit[0]);
    if (dom.accelYmax) dom.accelYmax.value = fmtScopeBound(fit[1]);
  }

  class ScopePlot {
    constructor(canvasEl) {
      this.surface = new HiDPICanvas(canvasEl, () => { chartsDirty = true; });
    }

    draw(scopeData) {
      if (!scopeOpen) return;
      const ctx = this.surface.begin();
      const w = this.surface.w;
      const h = this.surface.h;
      if (w < 30 || h < 20) return;

      const padL = 52;
      const padR = 12;
      const padT = 8;
      const padB = 20;
      const plotW = Math.max(10, w - padL - padR);
      const plotH = Math.max(10, h - padT - padB);
      const winS = (scopeData && isFiniteNum(scopeData.window_s) && scopeData.window_s > 0)
        ? scopeData.window_s
        : (geom.window_s || 20.0);

      // Compute Y limits (fixed by default; optional Continuous Auto mode)
      let yLo = scopeYMin;
      let yHi = scopeYMax;
      const traces = (scopeData && Array.isArray(scopeData.traces)) ? scopeData.traces : [];
      if (scopeContinuousAuto) {
        const fit = computeScopeAutoRange(traces, 0.14, 0.2);
        if (fit) {
          yLo = fit[0];
          yHi = fit[1];
          scopeYMin = yLo;
          scopeYMax = yHi;
          syncScopeYInputs(yLo, yHi);
        }
      }
      if (!Number.isFinite(yLo) || !Number.isFinite(yHi) || yHi <= yLo) {
        yLo = -5.2;
        yHi = 5.2;
      }

      const px = (tRel) => padL + ((tRel + winS) / winS) * plotW;
      const py = (y) => padT + (1.0 - (y - yLo) / (yHi - yLo)) * plotH;

      ctx.fillStyle = "#0e151e";
      ctx.fillRect(padL, padT, plotW, plotH);

      // Grid lines
      const yStep = niceStep(yHi - yLo, 4);
      const yStart = Math.ceil(yLo / yStep) * yStep;
      ctx.font = "10px " + FONT_MONO;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.lineWidth = 1;
      for (let yv = yStart; yv <= yHi + yStep * 0.01; yv += yStep) {
        const yy = Math.round(py(yv)) + 0.5;
        if (yy < padT || yy > padT + plotH) continue;
        ctx.strokeStyle = Math.abs(yv) < yStep * 1e-6 ? "rgba(148, 163, 184, 0.28)" : "rgba(148, 163, 184, 0.11)";
        ctx.beginPath();
        ctx.moveTo(padL, yy);
        ctx.lineTo(padL + plotW, yy);
        ctx.stroke();
        ctx.fillStyle = "#64748b";
        ctx.fillText(fmtTick(yv, yStep), padL - 5, yy);
      }

      const xStep = niceStep(winS, 5);
      ctx.textAlign = "center";
      ctx.textBaseline = "top";
      for (let xv = -Math.floor(winS / xStep) * xStep; xv <= 0.001; xv += xStep) {
        const xx = Math.round(px(xv)) + 0.5;
        ctx.strokeStyle = "rgba(148, 163, 184, 0.09)";
        ctx.beginPath();
        ctx.moveTo(xx, padT);
        ctx.lineTo(xx, padT + plotH);
        ctx.stroke();
        ctx.fillStyle = "#64748b";
        ctx.fillText(xv === 0 ? "0s" : String(Math.round(xv)) + "s", xx, padT + plotH + 3);
      }

      ctx.strokeStyle = "#263648";
      ctx.strokeRect(padL + 0.5, padT + 0.5, plotW - 1, plotH - 1);

      // Clip & draw traces
      ctx.save();
      ctx.beginPath();
      ctx.rect(padL, padT, plotW, plotH);
      ctx.clip();

      if (traces.length === 0) {
        ctx.fillStyle = "#64748b";
        ctx.font = "11px " + FONT_SANS;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText("Select up to 4 Speedgoat or Python scope channels above", padL + plotW * 0.5, padT + plotH * 0.5);
      } else {
        for (let k = 0; k < traces.length; k++) {
          const tr = traces[k];
          const ts = tr.t || [];
          const vs = tr.v || [];
          const n = Math.min(ts.length, vs.length);
          const slotIdx = scopeSelected.indexOf(tr.id);
          const col = scopeColors[(slotIdx >= 0 ? slotIdx : k) % scopeColors.length];
          ctx.strokeStyle = col;
          ctx.lineWidth = 3.2;
          ctx.lineJoin = "round";
          ctx.lineCap = "round";
          ctx.beginPath();
          let pen = false;
          for (let i = 0; i < n; i++) {
            const tv = ts[i];
            const vv = vs[i];
            if (isFiniteNum(tv) && isFiniteNum(vv)) {
              const sx = px(tv);
              const sy = py(vv);
              if (!pen) {
                ctx.moveTo(sx, sy);
                pen = true;
              } else {
                ctx.lineTo(sx, sy);
              }
            } else {
              pen = false;
            }
          }
          ctx.stroke();
        }
      }
      ctx.restore();
    }
  }

  class AccelScopePlot {
    constructor(canvasEl) {
      this.surface = new HiDPICanvas(canvasEl, () => { chartsDirty = true; });
    }

    draw(accelData) {
      if (!accelScopeOpen) return;
      const ctx = this.surface.begin();
      const w = this.surface.w;
      const h = this.surface.h;
      if (w < 30 || h < 20) return;

      const padL = 52;
      const padR = 12;
      const padT = 8;
      const padB = 20;
      const plotW = Math.max(10, w - padL - padR);
      const plotH = Math.max(10, h - padT - padB);
      const winS = (accelData && isFiniteNum(accelData.window_s) && accelData.window_s > 0)
        ? accelData.window_s
        : ((lastHistory && isFiniteNum(lastHistory.window_s) && lastHistory.window_s > 0)
          ? lastHistory.window_s
          : (geom.window_s || 20.0));

      let yLo = accelScopeYMin;
      let yHi = accelScopeYMax;
      const traces = (accelData && Array.isArray(accelData.traces)) ? accelData.traces : [];
      if (accelScopeContinuousAuto) {
        const fit = computeScopeAutoRange(traces, 0.10, 0.04);
        if (fit) {
          yLo = fit[0];
          yHi = fit[1];
          accelScopeYMin = yLo;
          accelScopeYMax = yHi;
          syncAccelScopeYInputs(yLo, yHi);
        }
      }
      if (!Number.isFinite(yLo) || !Number.isFinite(yHi) || yHi <= yLo) {
        yLo = -0.5;
        yHi = 0.5;
      }

      const px = (tRel) => padL + ((tRel + winS) / winS) * plotW;
      const py = (y) => padT + (1.0 - (y - yLo) / (yHi - yLo)) * plotH;

      ctx.fillStyle = "#0e151e";
      ctx.fillRect(padL, padT, plotW, plotH);

      // Horizontal Y grid lines
      const yStep = niceStep(yHi - yLo, 4);
      const yStart = Math.ceil(yLo / yStep) * yStep;
      ctx.font = "10px " + FONT_MONO;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.lineWidth = 1;
      for (let yv = yStart; yv <= yHi + yStep * 0.01; yv += yStep) {
        const yy = Math.round(py(yv)) + 0.5;
        if (yy < padT || yy > padT + plotH) continue;
        const isZero = Math.abs(yv) < yStep * 1e-6;
        if (!isZero) {
          ctx.strokeStyle = "rgba(148, 163, 184, 0.11)";
          ctx.beginPath();
          ctx.moveTo(padL, yy);
          ctx.lineTo(padL + plotW, yy);
          ctx.stroke();
        }
        ctx.fillStyle = isZero ? "#cbd5e1" : "#64748b";
        ctx.fillText(fmtTick(yv, yStep), padL - 5, yy);
      }

      // Dedicated crisp 0 g horizontal reference line
      if (yLo <= 0 && yHi >= 0) {
        const y0 = Math.round(py(0)) + 0.5;
        if (y0 >= padT && y0 <= padT + plotH) {
          ctx.save();
          ctx.strokeStyle = "rgba(226, 232, 240, 0.36)";
          ctx.lineWidth = 1.2;
          ctx.setLineDash([5, 4]);
          ctx.beginPath();
          ctx.moveTo(padL, y0);
          ctx.lineTo(padL + plotW, y0);
          ctx.stroke();
          ctx.restore();
        }
      }

      // Vertical time grid lines
      const xStep = niceStep(winS, 5);
      ctx.textAlign = "center";
      ctx.textBaseline = "top";
      ctx.lineWidth = 1;
      for (let xv = -Math.floor(winS / xStep) * xStep; xv <= 0.001; xv += xStep) {
        const xx = Math.round(px(xv)) + 0.5;
        ctx.strokeStyle = "rgba(148, 163, 184, 0.09)";
        ctx.beginPath();
        ctx.moveTo(xx, padT);
        ctx.lineTo(xx, padT + plotH);
        ctx.stroke();
        ctx.fillStyle = "#64748b";
        ctx.fillText(xv === 0 ? "0s" : String(Math.round(xv)) + "s", xx, padT + plotH + 3);
      }

      ctx.strokeStyle = "#263648";
      ctx.strokeRect(padL + 0.5, padT + 0.5, plotW - 1, plotH - 1);

      // Clip & draw 3 accelerometer traces (thick 2.8 px)
      ctx.save();
      ctx.beginPath();
      ctx.rect(padL, padT, plotW, plotH);
      ctx.clip();

      if (traces.length === 0) {
        ctx.fillStyle = "#64748b";
        ctx.font = "11px " + FONT_SANS;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText("Waiting for accelerometer stream...", padL + plotW * 0.5, padT + plotH * 0.5);
      } else {
        const sharedT = Array.isArray(accelData && accelData.t) ? accelData.t : [];
        for (let k = 0; k < traces.length; k++) {
          const tr = traces[k];
          const ts = Array.isArray(tr.t) ? tr.t : sharedT;
          const vs = tr.v || [];
          const n = Math.min(ts.length, vs.length);
          const col = accelScopeColors[k % accelScopeColors.length];
          ctx.strokeStyle = col;
          ctx.lineWidth = 2.8;
          ctx.lineJoin = "round";
          ctx.lineCap = "round";
          ctx.beginPath();
          let pen = false;
          for (let i = 0; i < n; i++) {
            const tv = ts[i];
            const vv = vs[i];
            if (isFiniteNum(tv) && isFiniteNum(vv)) {
              const sx = px(tv);
              const sy = py(vv);
              if (!pen) {
                ctx.moveTo(sx, sy);
                pen = true;
              } else {
                ctx.lineTo(sx, sy);
              }
            } else {
              pen = false;
            }
          }
          ctx.stroke();
        }
      }
      ctx.restore();
    }
  }

  const scopePlot = new ScopePlot(dom.cvScope);
  const accelScopePlot = new AccelScopePlot(dom.cvAccelScope);

  // ==================== Protocol Picker, Subject Metadata & Scope Helpers ====================

  const PROTOCOL_BROWSE_VALUE = "__browse__";
  let protocolBrowsePending = false;

  function populateProtocolSelect(list, activePath) {
    const sel = dom.selectProtocol;
    if (!sel) return;
    sel.innerHTML = "";
    const items = Array.isArray(list) ? list : [];
    let matched = false;

    const groups = [];
    const byGroup = new Map();
    for (let i = 0; i < items.length; i++) {
      const it = items[i];
      const grp = it.group || (it.source === "user" ? "Documents/hexapod" : (it.source === "builtin" ? "experiments" : "Other"));
      if (!byGroup.has(grp)) {
        byGroup.set(grp, []);
        groups.push(grp);
      }
      byGroup.get(grp).push(it);
    }

    for (let g = 0; g < groups.length; g++) {
      const grpName = groups[g];
      const og = document.createElement("optgroup");
      og.label = grpName;
      const arr = byGroup.get(grpName);
      for (let i = 0; i < arr.length; i++) {
        const it = arr[i];
        const opt = document.createElement("option");
        opt.value = it.path;
        const fname = it.filename || it.name || it.path;
        opt.textContent = (typeof it.n_trials === "number")
          ? (fname + " (" + it.n_trials + " trials)")
          : (it.label || fname);
        opt.title = it.path;
        if (activePath && it.path === activePath) {
          opt.selected = true;
          matched = true;
        }
        og.appendChild(opt);
      }
      sel.appendChild(og);
    }

    if (activePath && !matched) {
      const ogCur = document.createElement("optgroup");
      ogCur.label = "Active protocol";
      const opt = document.createElement("option");
      opt.value = activePath;
      opt.textContent = geom.protocol_name ? (geom.protocol_name + " (current)") : activePath;
      opt.title = activePath;
      opt.selected = true;
      ogCur.appendChild(opt);
      sel.insertBefore(ogCur, sel.firstChild);
    }

    const ogBrowse = document.createElement("optgroup");
    ogBrowse.label = "Other location";
    const browseOpt = document.createElement("option");
    browseOpt.value = PROTOCOL_BROWSE_VALUE;
    browseOpt.textContent = "Browse... (Open File Explorer)";
    ogBrowse.appendChild(browseOpt);
    sel.appendChild(ogBrowse);
  }

  async function refreshProtocols() {
    if (!geom.controls_enabled) return;
    try {
      const resp = await fetch("/api/protocols", { cache: "no-store" });
      if (!resp.ok) return;
      const data = await resp.json();
      geom.protocols = data.protocols || [];
      if (data.protocol_path) geom.protocol_path = data.protocol_path;
      if (data.protocol_name) geom.protocol_name = data.protocol_name;
      populateProtocolSelect(geom.protocols, geom.protocol_path);
    } catch (_err) {
      // ignore transient error
    }
  }

  async function browseForProtocol() {
    if (!geom.controls_enabled || protocolBrowsePending) return;
    // Restore dropdown immediately so it never stays stuck on the Browse sentinel if cancelled.
    if (dom.selectProtocol && geom.protocol_path) {
      dom.selectProtocol.value = geom.protocol_path;
    }
    protocolBrowsePending = true;
    if (dom.selectProtocol) dom.selectProtocol.disabled = true;
    if (dom.btnBrowseProto) dom.btnBrowseProto.disabled = true;
    if (dom.btnReloadProto) dom.btnReloadProto.disabled = true;
    setTextIfChanged(dom.statusText, "Opening File Explorer for protocol JSON...");
    try {
      const resp = await fetch("/api/protocols/browse", { method: "POST", cache: "no-store" });
      let data = {};
      try { data = await resp.json(); } catch (_err) { /* ignore */ }
      if (Array.isArray(data.protocols)) {
        geom.protocols = data.protocols;
      }
      if (!resp.ok || data.error) {
        if (data.error) setTextIfChanged(dom.statusText, data.error);
        populateProtocolSelect(geom.protocols, geom.protocol_path);
        return;
      }
      if (!data.cancelled && data.path) {
        geom.protocol_path = data.path;
        if (data.name) geom.protocol_name = data.name;
      }
      populateProtocolSelect(geom.protocols, geom.protocol_path);
    } catch (_err) {
      setTextIfChanged(dom.statusText, "Could not open File Explorer");
      populateProtocolSelect(geom.protocols, geom.protocol_path);
    } finally {
      protocolBrowsePending = false;
    }
  }

  function syncSubjectInputs(subj) {
    if (!subj || typeof subj !== "object") return;
    if (dom.inpSubjName && document.activeElement !== dom.inpSubjName) {
      const nv = subj.name || "";
      if (dom.inpSubjName.value !== nv) dom.inpSubjName.value = nv;
    }
    if (dom.inpSubjHeight && document.activeElement !== dom.inpSubjHeight) {
      const hv = isFiniteNum(subj.height_cm) ? String(subj.height_cm) : "";
      if (dom.inpSubjHeight.value !== hv) dom.inpSubjHeight.value = hv;
    }
    if (dom.inpSubjLeg && document.activeElement !== dom.inpSubjLeg) {
      const lv = isFiniteNum(subj.leg_length_cm) ? String(subj.leg_length_cm) : "";
      if (dom.inpSubjLeg.value !== lv) dom.inpSubjLeg.value = lv;
    }
  }

  function sendSubjectMetadata() {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    const hRaw = dom.inpSubjHeight ? dom.inpSubjHeight.value.trim() : "";
    const lRaw = dom.inpSubjLeg ? dom.inpSubjLeg.value.trim() : "";
    const hVal = hRaw === "" ? null : Number(hRaw);
    const lVal = lRaw === "" ? null : Number(lRaw);
    ws.send(JSON.stringify({
      cmd: "set_metadata",
      subject: {
        name: dom.inpSubjName ? dom.inpSubjName.value.trim() : "",
        height_cm: Number.isFinite(hVal) && hVal > 0 ? hVal : null,
        leg_length_cm: Number.isFinite(lVal) && lVal > 0 ? lVal : null,
      },
    }));
  }

  function scheduleSubjectMetadata() {
    if (metaDebounceTimer) clearTimeout(metaDebounceTimer);
    metaDebounceTimer = setTimeout(() => {
      metaDebounceTimer = null;
      sendSubjectMetadata();
    }, 200);
  }

  function populateScopeSelects(catalog) {
    const items = Array.isArray(catalog) ? catalog : [];
    const groups = [];
    const byGroup = new Map();
    for (let i = 0; i < items.length; i++) {
      const it = items[i];
      const g = it.group || "Signals";
      if (!byGroup.has(g)) {
        byGroup.set(g, []);
        groups.push(g);
      }
      byGroup.get(g).push(it);
    }

    for (let s = 0; s < dom.scopeSelects.length; s++) {
      const sel = dom.scopeSelects[s];
      if (!sel) continue;
      const wanted = scopeSelected[s] || "";
      sel.innerHTML = "";
      const offOpt = document.createElement("option");
      offOpt.value = "";
      offOpt.textContent = "Ch " + (s + 1) + ": off";
      sel.appendChild(offOpt);
      for (let gi = 0; gi < groups.length; gi++) {
        const og = document.createElement("optgroup");
        og.label = groups[gi];
        const arr = byGroup.get(groups[gi]);
        for (let j = 0; j < arr.length; j++) {
          const it = arr[j];
          const opt = document.createElement("option");
          opt.value = it.id;
          opt.textContent = it.label + (it.unit ? " (" + it.unit + ")" : "");
          if (it.id === wanted) opt.selected = true;
          og.appendChild(opt);
        }
        sel.appendChild(og);
      }
      if (items.length > 0 && sel.value !== wanted) {
        scopeSelected[s] = sel.value;
      }
    }
  }

  async function refreshScopeCatalog() {
    try {
      const resp = await fetch("/api/scope", { cache: "no-store" });
      if (!resp.ok) return;
      const data = await resp.json();
      geom.scope_catalog = data.catalog || [];
      scopeCatalogVer = geom.scope_catalog.length;
      populateScopeSelects(geom.scope_catalog);
    } catch (_err) {
      // ignore
    }
  }

  function sendScopeSelection() {
    const active = scopeOpen ? scopeSelected.filter((id) => Boolean(id)) : [];
    if (!active.length) {
      lastScope = null;
      if (scopeOpen) updateScopeReadouts(null);
      chartsDirty = true;
    }
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    ws.send(JSON.stringify({ cmd: "scope_set", channels: active }));
  }

  function sendAccelScopeToggle() {
    if (!accelScopeOpen) {
      lastAccelScope = null;
      chartsDirty = true;
    }
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    ws.send(JSON.stringify({ cmd: "accel_scope_toggle", open: Boolean(accelScopeOpen) }));
  }

  function fmtMonoNum2(v) {
    if (!isFiniteNum(v)) return "   -- ";
    const s = (v >= 0 ? "+" : "") + v.toFixed(2);
    return s.length < 6 ? " ".repeat(6 - s.length) + s : s;
  }

  function updateScopeReadouts(scopeData) {
    if (!dom.scopeReadouts || !scopeOpen) return;
    const traces = (scopeData && Array.isArray(scopeData.traces)) ? scopeData.traces : [];
    if (!traces.length) {
      dom.scopeReadouts.innerHTML = "<span style='color:#64748b'>No channels active</span>";
      return;
    }
    const byId = new Map();
    for (let i = 0; i < traces.length; i++) {
      byId.set(traces[i].id, traces[i]);
    }
    const slots = ["", "", "", ""];
    for (let slotIdx = 0; slotIdx < 4; slotIdx++) {
      const chId = scopeSelected[slotIdx];
      const tr = chId ? byId.get(chId) : null;
      if (!tr) {
        slots[slotIdx] = "<span class='scope-ro-item'></span>";
        continue;
      }
      const col = scopeColors[slotIdx % scopeColors.length];
      const unit = tr.unit ? " " + escapeHtml(tr.unit) : "";
      const curStr = fmtMonoNum2(tr.last) + unit;
      const rngStr = "[" + fmtMonoNum2(tr.min) + ".." + fmtMonoNum2(tr.max) + "]";
      slots[slotIdx] =
        "<span class='scope-ro-item'>" +
        "<i class='scope-ro-sw' style='border-color:" + col + "'></i>" +
        "<strong style='color:" + col + "'>" + escapeHtml(tr.id) + "</strong> " +
        "<span class='scope-ro-val'>" + curStr + "</span> " +
        "<span class='scope-ro-range'>" + rngStr + "</span>" +
        "</span>";
    }
    dom.scopeReadouts.innerHTML = slots.join("");
  }

  function updateAccelScopeReadouts(accelData) {
    if (!accelScopeOpen) return;

    // Update calibration mode badge
    if (dom.accelScopeBadge && accelData) {
      const mode = String(accelData.cal_mode || "uncalibrated").toLowerCase();
      const note = String(accelData.scale_note || "");
      let badgeTxt = "Uncal 0.40 V/g";
      let badgeCls = "badge accel-cal-badge cal-uncal";
      if (mode === "calibrated") {
        badgeTxt = "Calibrated 3×3";
        badgeCls = "badge accel-cal-badge cal-ok";
      } else if (mode === "calibrated_2d") {
        badgeTxt = "Calibrated 2D";
        badgeCls = "badge accel-cal-badge cal-2d";
      }
      setTextIfChanged(dom.accelScopeBadge, badgeTxt);
      if (dom.accelScopeBadge.className !== badgeCls) dom.accelScopeBadge.className = badgeCls;
      const tip = note || badgeTxt;
      if (dom.accelScopeBadge.title !== tip) dom.accelScopeBadge.title = tip;
    }

    const traces = (accelData && Array.isArray(accelData.traces)) ? accelData.traces : [];

    // Update color-picker axis labels live from trace labels
    for (let i = 0; i < dom.accelLabels.length; i++) {
      const tr = traces[i];
      const lbl = (tr && tr.label) ? String(tr.label) : ACCEL_DEFAULT_LABELS[i];
      if (dom.accelLabels[i]) setTextIfChanged(dom.accelLabels[i], lbl);
      if (dom.accelColors[i]) {
        const tip = "Pick " + lbl + " trace color";
        if (dom.accelColors[i].title !== tip) dom.accelColors[i].title = tip;
      }
    }

    if (!dom.accelScopeReadouts) return;
    if (!traces.length) {
      dom.accelScopeReadouts.innerHTML = "<span style='color:#64748b'>Waiting for accelerometer data...</span>";
      return;
    }

    const slots = ["", "", ""];
    for (let i = 0; i < 3; i++) {
      const tr = traces[i];
      if (!tr) {
        slots[i] = "<span class='scope-ro-item'></span>";
        continue;
      }
      const col = accelScopeColors[i % accelScopeColors.length];
      const lbl = tr.label || tr.id || ACCEL_DEFAULT_LABELS[i];
      const unit = tr.unit ? " " + escapeHtml(tr.unit) : " g";
      const curStr = fmtMonoNum2(tr.last) + unit;
      const rngStr = "[" + fmtMonoNum2(tr.min) + ".." + fmtMonoNum2(tr.max) + "]";
      slots[i] =
        "<span class='scope-ro-item'>" +
        "<i class='scope-ro-sw' style='border-color:" + col + "'></i>" +
        "<strong style='color:" + col + "'>" + escapeHtml(lbl) + "</strong> " +
        "<span class='scope-ro-val'>" + curStr + "</span> " +
        "<span class='scope-ro-range'>" + rngStr + "</span>" +
        "</span>";
    }
    dom.accelScopeReadouts.innerHTML = slots.join("");
  }

  function syncScopesTrayLayout() {
    const anyOpen = scopeOpen || accelScopeOpen;
    const bothOpen = scopeOpen && accelScopeOpen;
    if (dom.scopesTray) {
      dom.scopesTray.classList.toggle("hidden", !anyOpen);
      dom.scopesTray.classList.toggle("both-open", bothOpen);
    }
  }

  function syncAllCanvasSizes() {
    copPlot.surface.syncSize();
    Object.values(charts).forEach((c) => c.surface.syncSize());
    if (scopeOpen) scopePlot.surface.syncSize();
    if (accelScopeOpen) accelScopePlot.surface.syncSize();
    scene3d.resize();
    chartsDirty = true;
  }

  function setScopeOpen(open, persist) {
    scopeOpen = Boolean(open);
    if (dom.scopePanel) dom.scopePanel.classList.toggle("hidden", !scopeOpen);
    if (dom.btnToggleScope) dom.btnToggleScope.classList.toggle("active", scopeOpen);
    syncScopesTrayLayout();
    sendScopeSelection();
    if (scopeOpen) updateScopeReadouts(lastScope);
    if (persist !== false) saveScopeGuiState(true);
    requestAnimationFrame(syncAllCanvasSizes);
  }

  function setAccelScopeOpen(open, persist) {
    accelScopeOpen = Boolean(open);
    if (dom.accelScopePanel) dom.accelScopePanel.classList.toggle("hidden", !accelScopeOpen);
    if (dom.btnToggleAccelScope) dom.btnToggleAccelScope.classList.toggle("active", accelScopeOpen);
    syncScopesTrayLayout();
    sendAccelScopeToggle();
    if (accelScopeOpen) updateAccelScopeReadouts(lastAccelScope);
    if (persist !== false) saveAccelScopeGuiState(true);
    requestAnimationFrame(syncAllCanvasSizes);
  }

  function restoreGuiState(gs) {
    if (!gs || typeof gs !== "object") return { hasScopeOpen: false, hasAccelOpen: false };
    let restoredScopeOpen = false;
    let restoredAccelOpen = false;
    let hasScopeOpen = false;
    let hasAccelOpen = false;

    const sc = gs.scope;
    if (sc && typeof sc === "object") {
      if (Array.isArray(sc.channels)) {
        for (let i = 0; i < 4; i++) {
          scopeSelected[i] = typeof sc.channels[i] === "string" ? sc.channels[i] : "";
        }
      }
      if (Array.isArray(sc.colors)) {
        for (let i = 0; i < SCOPE_COLORS.length; i++) {
          const c = sc.colors[i];
          if (typeof c === "string" && /^#[0-9a-fA-F]{6}$/.test(c)) {
            scopeColors[i] = c;
            if (dom.scopeColors[i]) dom.scopeColors[i].value = c;
          }
        }
        try { localStorage.setItem("hexapod_scope_colors", JSON.stringify(scopeColors)); } catch (_err) { /* ignore */ }
      }
      const lo = Number(sc.ymin);
      const hi = Number(sc.ymax);
      const mode = findMatchingYlimOption(dom.scopeYlim, sc.ylim_mode, lo, hi);
      scopeYlimMode = mode;
      if (mode === "auto") {
        scopeContinuousAuto = true;
        if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) {
          scopeYMin = lo;
          scopeYMax = hi;
        }
        syncScopeYInputs(scopeYMin, scopeYMax);
        if (dom.scopeYlim) dom.scopeYlim.value = "auto";
      } else if (mode === "custom") {
        scopeContinuousAuto = false;
        if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) {
          scopeYMin = lo;
          scopeYMax = hi;
        }
        syncScopeYInputs(scopeYMin, scopeYMax);
        if (dom.scopeYlim) dom.scopeYlim.value = "custom";
      } else {
        const parts = mode.split(",").map(Number);
        if (parts.length === 2 && Number.isFinite(parts[0]) && Number.isFinite(parts[1]) && parts[1] > parts[0]) {
          setScopeFixedYRange(parts[0], parts[1], mode, false);
        } else if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) {
          setScopeFixedYRange(lo, hi, "custom", false);
        }
      }
      if (typeof sc.open === "boolean") {
        restoredScopeOpen = sc.open;
        hasScopeOpen = true;
      }
    }

    const ac = gs.accel_scope;
    if (ac && typeof ac === "object") {
      if (Array.isArray(ac.colors)) {
        for (let i = 0; i < ACCEL_SCOPE_COLORS.length; i++) {
          const c = ac.colors[i];
          if (typeof c === "string" && /^#[0-9a-fA-F]{6}$/.test(c)) {
            accelScopeColors[i] = c;
            if (dom.accelColors[i]) dom.accelColors[i].value = c;
          }
        }
      }
      const lo = Number(ac.ymin);
      const hi = Number(ac.ymax);
      const mode = findMatchingYlimOption(dom.accelYlim, ac.ylim_mode, lo, hi);
      accelScopeYlimMode = mode;
      if (mode === "auto") {
        accelScopeContinuousAuto = true;
        if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) {
          accelScopeYMin = lo;
          accelScopeYMax = hi;
        }
        syncAccelScopeYInputs(accelScopeYMin, accelScopeYMax);
        if (dom.accelYlim) dom.accelYlim.value = "auto";
      } else if (mode === "custom") {
        accelScopeContinuousAuto = false;
        if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) {
          accelScopeYMin = lo;
          accelScopeYMax = hi;
        }
        syncAccelScopeYInputs(accelScopeYMin, accelScopeYMax);
        if (dom.accelYlim) dom.accelYlim.value = "custom";
      } else {
        const parts = mode.split(",").map(Number);
        if (parts.length === 2 && Number.isFinite(parts[0]) && Number.isFinite(parts[1]) && parts[1] > parts[0]) {
          setAccelScopeFixedYRange(parts[0], parts[1], mode, false);
        } else if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) {
          setAccelScopeFixedYRange(lo, hi, "custom", false);
        }
      }
      if (typeof ac.open === "boolean") {
        restoredAccelOpen = ac.open;
        hasAccelOpen = true;
      }
    }

    const cyl = gs.chart_ylims;
    if (cyl && typeof cyl === "object") {
      for (const [k, lim] of Object.entries(cyl)) {
        if (charts[k] && Array.isArray(lim) && lim.length === 2) {
          const lo = Number(lim[0]);
          const hi = Number(lim[1]);
          if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) {
            charts[k].setCustomYLim(lo, hi);
          }
        }
      }
    }

    return { hasScopeOpen, restoredScopeOpen, hasAccelOpen, restoredAccelOpen };
  }

  // ==================== UI & Telemetry Updates ====================

  function setTextIfChanged(el, txt) {
    if (el && el.textContent !== txt) el.textContent = txt;
  }

  function updateUI(summary, scene, history) {
    // KNEEL alert banner: prominent whenever kneel_pressed or controller state 0xB2
    const kneel = Boolean((summary && summary.kneel_pressed) || (scene && scene.state === 0xB2));
    dom.kneelBanner.classList.toggle("hidden", !kneel);

    if (!summary) return;

    // Status text
    const statusStr = summary.status || (summary.has_data ? "streaming" : "waiting for packets...");
    setTextIfChanged(dom.statusText, statusStr);
    if (dom.statusText.title !== statusStr) dom.statusText.title = statusStr;

    // Live protocol name & reload lock (strictly disabled while running or measuring CoP)
    if (summary.protocol_name && summary.protocol_name !== geom.protocol_name) {
      geom.protocol_name = summary.protocol_name;
      dom.protocolBadge.textContent = summary.protocol_name;
      dom.protocolBadge.title = summary.protocol_name;
      document.title = summary.protocol_name + " — Hexapod Dashboard";
    }
    if (summary.protocol_path && summary.protocol_path !== geom.protocol_path) {
      geom.protocol_path = summary.protocol_path;
      populateProtocolSelect(geom.protocols, geom.protocol_path);
    }
    if (Array.isArray(summary.home_xyz_mm) && summary.home_xyz_mm.length === 3) {
      geom.home_xyz_mm = summary.home_xyz_mm;
    }
    const pm = String(summary.platform_mode || "ready");
    const pmLocked = pm === "kneeling" || pm === "knelt" || pm === "lifting" || pm === "held";
    const pmLoadLocked = pm === "kneeling" || pm === "lifting" || pm === "held";
    const pmTransitioning = pm === "kneeling" || pm === "lifting";

    if (geom.controls_enabled) {
      const canLoad = Boolean(
        summary.can_load_protocol && !summary.running && !summary.cop_measuring && !pmLoadLocked && !protocolBrowsePending
      );
      if (dom.selectProtocol) dom.selectProtocol.disabled = !canLoad;
      if (dom.btnBrowseProto) dom.btnBrowseProto.disabled = !canLoad;
      if (dom.btnReloadProto) dom.btnReloadProto.disabled = !canLoad;
      if (summary.subject) syncSubjectInputs(summary.subject);
    }
    if (isFiniteNum(summary.scope_catalog_ver) && summary.scope_catalog_ver !== scopeCatalogVer) {
      scopeCatalogVer = summary.scope_catalog_ver;
      refreshScopeCatalog();
    }

    // Button states & strict platform lockout rules (when controls enabled)
    if (geom.controls_enabled) {
      const pausedAny = Boolean(summary.paused_between_blocks || summary.paused_mid_run);
      const waking = Boolean(summary.wake_active);
      const countdownS = Number(summary.start_countdown_s || 0);
      const countingDown = Number.isFinite(countdownS) && countdownS > 0.01;
      const pausing = Boolean(summary.pausing);
      const canMeasure = !pmLocked && (typeof summary.can_measure_cop === "boolean"
        ? summary.can_measure_cop
        : (!summary.running && !summary.cop_measuring));
      const canStartBtn = !pmLocked && Boolean(summary.can_start && !summary.running && !summary.cop_measuring);
      const canPauseBtn = !pmLocked && Boolean(summary.can_pause);

      dom.btnCop.disabled = !canMeasure && !summary.cop_measuring;
      dom.btnCop.classList.toggle("active", Boolean(summary.cop_measuring));
      dom.btnCop.classList.toggle("stale", Boolean(summary.cop_baseline_stale && !summary.cop_measuring && !pmLocked));

      dom.btnStart.disabled = !canStartBtn;
      dom.btnStart.classList.toggle("ready", Boolean(canStartBtn && !pausedAny));
      dom.btnStart.classList.toggle("resume", Boolean(canStartBtn && pausedAny));
      dom.btnStart.classList.toggle("waking", waking || countingDown);
      dom.btnStart.classList.toggle("dim", Boolean((summary.running && !waking && !countingDown) || summary.cop_measuring || pmLocked));
      if (dom.btnStartLbl) {
        const lbl = countingDown
          ? ("In " + Math.max(1, Math.ceil(countdownS)) + "s...")
          : (waking ? "Waking..." : (pausedAny ? "Resume" : "Start"));
        setTextIfChanged(dom.btnStartLbl, lbl);
      }

      if (dom.btnPause) {
        dom.btnPause.disabled = !canPauseBtn;
        dom.btnPause.classList.toggle("pausing", pausing);
        if (dom.btnPauseLbl) {
          setTextIfChanged(dom.btnPauseLbl, pausing ? "Pausing..." : "Pause");
        }
      }

      dom.btnStop.disabled = false;
      dom.btnStop.classList.toggle("active", Boolean(summary.running || summary.cop_measuring || pmTransitioning));

      if (dom.btnQuit) {
        dom.btnQuit.disabled = summary.can_quit === false || pmTransitioning;
      }

      // Kneel <-> Ready Position button (plus secondary Kneel button when HELD mid-height)
      const hasRelay = summary.has_relay === true;
      if (dom.btnKneel) {
        dom.btnKneel.classList.toggle("hidden", !hasRelay);
        if (hasRelay) {
          let kLbl = "Kneel";
          let kDisabled = !summary.can_kneel;
          let isReadyAction = false;
          if (pm === "kneeling") {
            kLbl = "Kneeling...";
            kDisabled = true;
          } else if (pm === "knelt" || pm === "held") {
            kLbl = "Ready Position";
            kDisabled = !summary.can_ready_position;
            isReadyAction = true;
          } else if (pm === "lifting") {
            kLbl = "Lifting...";
            kDisabled = true;
          }
          dom.btnKneel.disabled = kDisabled;
          dom.btnKneel.classList.toggle("knelt-ready", isReadyAction);
          dom.btnKneel.classList.toggle("transitioning", pmTransitioning);
          if (dom.btnKneelLbl) setTextIfChanged(dom.btnKneelLbl, kLbl);
        }
      }
      if (dom.btnKneelPark) {
        const showHoldPark = hasRelay && pm === "held";
        dom.btnKneelPark.classList.toggle("hidden", !showHoldPark);
        dom.btnKneelPark.disabled = !showHoldPark || !summary.can_kneel;
      }

      if (dom.chkStartDelay && document.activeElement !== dom.chkStartDelay && typeof summary.start_delay_s === "number") {
        dom.chkStartDelay.checked = summary.start_delay_s > 0;
      }
      if (dom.chkWakeMotion && document.activeElement !== dom.chkWakeMotion && typeof summary.wake_motion === "boolean") {
        dom.chkWakeMotion.checked = summary.wake_motion;
      }
      if (dom.chkPauseBlocks && document.activeElement !== dom.chkPauseBlocks && typeof summary.pause_between_blocks === "boolean") {
        dom.chkPauseBlocks.checked = summary.pause_between_blocks;
      }
      if (dom.chkHoldDelsys && document.activeElement !== dom.chkHoldDelsys && typeof summary.hold_delsys_on_pause === "boolean") {
        dom.chkHoldDelsys.checked = summary.hold_delsys_on_pause;
      }
      if (dom.chkAudioCues && document.activeElement !== dom.chkAudioCues && typeof summary.audio_cues === "boolean") {
        dom.chkAudioCues.checked = summary.audio_cues;
      }
      if (dom.chkGradeFeedback && document.activeElement !== dom.chkGradeFeedback && typeof summary.grade_feedback === "boolean") {
        dom.chkGradeFeedback.checked = summary.grade_feedback;
      }
      if (dom.chkCompForces) {
        const hasCal = Boolean(summary.accel_cal && summary.accel_cal.path);
        dom.chkCompForces.disabled = !hasCal;
        if (document.activeElement !== dom.chkCompForces && typeof summary.compensate_forces === "boolean") {
          dom.chkCompForces.checked = summary.compensate_forces;
        }
      }

      if (dom.btnCalAccel) {
        const calRun = Boolean(summary.accel_cal_running);
        const canCal = Boolean(
          summary.can_cal_accel && !pmLocked && !summary.running && !summary.cop_measuring && !calRun
        );
        dom.btnCalAccel.disabled = !canCal;
        dom.btnCalAccel.classList.toggle("running", calRun);
        if (dom.btnCalAccelLbl) {
          setTextIfChanged(dom.btnCalAccelLbl, calRun ? "Calibrating..." : "Cal Accel");
        }
      }
    }

    // Compact accelerometer calibration badge
    if (dom.badgeCal) {
      const ac = summary.accel_cal;
      if (ac && (ac.label || ac.status)) {
        const txt = ac.label || ("Cal: " + ac.status);
        setTextIfChanged(dom.badgeCal, txt);
        const stLow = String(ac.status || "").toLowerCase();
        const cls =
          stLow === "pass" ? " cal-pass" :
          stLow === "ok" ? " cal-ok" :
          stLow === "warn" ? " cal-warn" :
          stLow === "running" ? " cal-running" :
          (stLow === "fail" || stLow === "error") ? " cal-fail" : "";
        dom.badgeCal.className = "badge badge-cal" + cls;
        dom.badgeCal.title = ac.detail || txt;
      } else {
        dom.badgeCal.classList.add("hidden");
      }
    }

    // Compact last-grade badge
    if (dom.badgeGrade) {
      const lg = summary.last_grade;
      if (lg && lg.grade) {
        const avgPart = (isFiniteNum(lg.mean_score) && lg.n_graded > 1) ? (" | Avg " + Math.round(lg.mean_score)) : "";
        const gText = "Grade: " + lg.grade + (isFiniteNum(lg.score) ? " (" + lg.score + ")" : "") + avgPart;
        setTextIfChanged(dom.badgeGrade, gText);
        const low = String(lg.grade).toLowerCase();
        dom.badgeGrade.className = "badge badge-grade" + (
          low === "excellent" ? " grade-excellent" :
          low === "good" ? " grade-good" :
          low === "fair" ? " grade-fair" :
          (low === "stepped" || low === "poor") ? " grade-stepped" : ""
        );
        const sumTip = (isFiniteNum(lg.sum_cop_mm) && isFiniteNum(lg.sum_return_s))
          ? (" | Session sum (" + (lg.n_graded || 1) + " trials): CoP " + lg.sum_cop_mm.toFixed(1) + " mm, Return " + lg.sum_return_s.toFixed(2) + " s")
          : "";
        dom.badgeGrade.title = "Trial " + (lg.trial || "?") + " — " + gText + sumTip;
      } else {
        dom.badgeGrade.classList.add("hidden");
      }
    }

    if (!summary.has_data) {
      setTextIfChanged(dom.pillState, "WAIT");
      dom.pillState.style.backgroundColor = "#475569";
      setTextIfChanged(dom.valRx, (summary.rx_rate_hz || 0).toFixed(0) + " Hz");
      setTextIfChanged(dom.valLost, String(summary.rx_lost || 0));
      dom.pillHost.className = "pill pill-host-bad";
      setTextIfChanged(dom.pillHost, "NO HOST");
      return;
    }

    // FSM State pill
    const stName = summary.state_name || (geom.states && geom.states[String(summary.state)]) || String(summary.state);
    const stColor = (geom.state_colors && geom.state_colors[String(summary.state)]) || "#475569";
    const tStateStr = isFiniteNum(summary.t_state) ? " " + summary.t_state.toFixed(1) + "s" : "";
    setTextIfChanged(dom.pillState, stName + tStateStr);
    dom.pillState.style.backgroundColor = stColor;

    // Top bar telemetry numbers
    setTextIfChanged(dom.valT, isFiniteNum(summary.t) ? summary.t.toFixed(1) + " s" : "--.- s");
    setTextIfChanged(dom.valTrial, (summary.trial || 0) + "/" + (summary.n_trials || 0));
    setTextIfChanged(dom.valFz, isFiniteNum(summary.fz_total_N) ? summary.fz_total_N.toFixed(0) + " N" : "--- N");
    if (summary.cop_now_mm && isFiniteNum(summary.cop_now_mm[0]) && isFiniteNum(summary.cop_now_mm[1])) {
      setTextIfChanged(dom.valCop, fmtSigned(LR_X_SIGN * summary.cop_now_mm[0], 0) + "," + fmtSigned(summary.cop_now_mm[1], 0) + " mm");
    } else {
      setTextIfChanged(dom.valCop, "--");
    }
    setTextIfChanged(dom.valRx, isFiniteNum(summary.rx_rate_hz) ? summary.rx_rate_hz.toFixed(0) + " Hz" : "0 Hz");

    const lost = summary.rx_lost || 0;
    setTextIfChanged(dom.valLost, String(lost));
    dom.itemLost.classList.toggle("warn", lost > 0 && lost < 50);
    dom.itemLost.classList.toggle("err", lost >= 50);

    // Host OK pill
    if (summary.host_ok) {
      if (!dom.pillHost.classList.contains("pill-host-ok")) {
        dom.pillHost.className = "pill pill-host-ok";
      }
      setTextIfChanged(dom.pillHost, "HOST OK");
    } else {
      if (!dom.pillHost.classList.contains("pill-host-bad")) {
        dom.pillHost.className = "pill pill-host-bad";
      }
      setTextIfChanged(dom.pillHost, "NO HOST");
    }

    // Compact per-panel live numeric readouts in headers
    const sdStr = isFiniteNum(summary.cop_sd) && isFiniteNum(summary.sd_thr)
      ? "SD " + summary.cop_sd.toFixed(1) + "/" + summary.sd_thr.toFixed(1) + " mm"
      : "SD --";
    setTextIfChanged(dom.copHdrMeta, sdStr);
    setTextIfChanged(dom.metaState, stName + (isFiniteNum(summary.t_state) ? " (" + summary.t_state.toFixed(1) + "s)" : ""));
    setTextIfChanged(dom.metaSd, isFiniteNum(summary.cop_sd) ? summary.cop_sd.toFixed(1) + " / " + (summary.sd_thr || 0).toFixed(1) : "");
    setTextIfChanged(
      dom.metaStable,
      isFiniteNum(summary.stable_s) ? summary.stable_s.toFixed(1) + " / " + (summary.stable_need || 0).toFixed(1) + " s" : ""
    );

    if (history) {
      const fzR = lastValid(history[_kR("fz")]);
      const fzL = lastValid(history[_kL("fz")]);
      const fzSum = lastValid(history.fz_sum);
      if (isFiniteNum(fzSum)) {
        setTextIfChanged(
          dom.metaFz,
          "R " + (isFiniteNum(fzR) ? fzR.toFixed(0) : "-") +
          "  L " + (isFiniteNum(fzL) ? fzL.toFixed(0) : "-") +
          "  Σ " + fzSum.toFixed(0) + " N"
        );
      }
      const spSu = lastValid(history.sp_surge);
      const spSw = lastValid(history.sp_sway);
      if (isFiniteNum(spSu) || isFiniteNum(spSw)) {
        setTextIfChanged(dom.metaSp, "su " + fmtSigned(spSu, 1) + "  sw " + fmtSigned(spSw, 1));
      }
      const cx = lastValid(history.cop_x);
      const cy = lastValid(history.cop_y);
      if (isFiniteNum(cx) && isFiniteNum(cy)) {
        setTextIfChanged(dom.metaCopt, fmtSigned(cx, 1) + ", " + fmtSigned(cy, 1) + " mm");
      } else {
        setTextIfChanged(dom.metaCopt, "unloaded");
      }
    }
  }

  function updateConnBadge() {
    if (wsConnected) {
      dom.pillConn.classList.remove("connecting");
      setTextIfChanged(dom.pillConn, Math.round(fps) + " fps");
      dom.pillConn.title = Math.round(fps) + " render fps, " + Math.round(mps) + " WS msg/s";
    } else {
      dom.pillConn.classList.add("connecting");
      setTextIfChanged(dom.pillConn, "reconnecting...");
      dom.pillConn.title = "WebSocket disconnected — attempting automatic reconnect";
    }
  }

  // ==================== Commands & Keyboard Shortcuts ====================

  function flashButton(btn) {
    if (!btn) return;
    btn.classList.add("flash");
    setTimeout(() => btn.classList.remove("flash"), 130);
  }

  function sendCmd(cmd, btn) {
    flashButton(btn);
    if (btn && typeof btn.blur === "function") btn.blur();
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: cmd }));
    }
    if (cmd === "close") {
      setTextIfChanged(dom.statusText, "closing session...");
      setTimeout(() => { try { window.close(); } catch (_err) { /* ignore */ } }, 150);
    }
  }

  dom.btnCop.addEventListener("click", () => { if (!dom.btnCop.disabled) sendCmd("measure_cop", dom.btnCop); });
  dom.btnStart.addEventListener("click", () => { if (!dom.btnStart.disabled) sendCmd("start", dom.btnStart); });
  if (dom.btnPause) {
    dom.btnPause.addEventListener("click", () => { if (!dom.btnPause.disabled) sendCmd("pause", dom.btnPause); });
  }
  dom.btnStop.addEventListener("click", () => sendCmd("stop", dom.btnStop));
  if (dom.btnKneel) {
    dom.btnKneel.addEventListener("click", () => {
      if (dom.btnKneel.disabled) return;
      const pm = String((lastSummary && lastSummary.platform_mode) || "ready");
      sendCmd((pm === "knelt" || pm === "held") ? "ready_position" : "kneel", dom.btnKneel);
    });
  }
  if (dom.btnKneelPark) {
    dom.btnKneelPark.addEventListener("click", () => {
      if (!dom.btnKneelPark.disabled) sendCmd("kneel", dom.btnKneelPark);
    });
  }
  dom.btnQuit.addEventListener("click", () => { if (!dom.btnQuit.disabled) sendCmd("close", dom.btnQuit); });
  if (dom.btnCalAccel) {
    dom.btnCalAccel.addEventListener("click", () => {
      if (!dom.btnCalAccel.disabled) sendCmd("cal_accel", dom.btnCalAccel);
    });
  }

  dom.btnResetCam.addEventListener("click", () => {
    scene3d.resetCamera();
    dom.btnResetCam.blur();
  });

  dom.btnToggleKey.addEventListener("click", () => {
    const nowHidden = dom.sceneKey.classList.toggle("hidden");
    dom.btnToggleKey.classList.toggle("active", !nowHidden);
    dom.btnToggleKey.blur();
  });

  // Protocol selector, native File Explorer browse, & force reload
  if (dom.selectProtocol) {
    dom.selectProtocol.addEventListener("focus", () => { refreshProtocols(); });
    dom.selectProtocol.addEventListener("change", () => {
      const path = dom.selectProtocol.value;
      dom.selectProtocol.blur();
      if (path === PROTOCOL_BROWSE_VALUE) {
        browseForProtocol();
        return;
      }
      if (path && ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ cmd: "load_protocol", path: path }));
      }
    });
  }
  if (dom.btnBrowseProto) {
    dom.btnBrowseProto.addEventListener("click", () => {
      flashButton(dom.btnBrowseProto);
      dom.btnBrowseProto.blur();
      browseForProtocol();
    });
  }
  if (dom.btnReloadProto) {
    dom.btnReloadProto.addEventListener("click", () => {
      const selVal = dom.selectProtocol && dom.selectProtocol.value;
      const path = (selVal && selVal !== PROTOCOL_BROWSE_VALUE) ? selVal : geom.protocol_path;
      flashButton(dom.btnReloadProto);
      if (path && ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ cmd: "load_protocol", path: path }));
      }
      dom.btnReloadProto.blur();
    });
  }

  // Subject metadata inputs
  [dom.inpSubjName, dom.inpSubjHeight, dom.inpSubjLeg].forEach((inp) => {
    if (!inp) return;
    inp.addEventListener("input", scheduleSubjectMetadata);
    inp.addEventListener("change", sendSubjectMetadata);
    inp.addEventListener("blur", sendSubjectMetadata);
  });

  // Wake motion, Pause between blocks, Audio cues, & Trial grades toggles
  function sendRuntimeOptions() {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    ws.send(JSON.stringify({
      cmd: "set_options",
      options: {
        start_delay_s: (dom.chkStartDelay && dom.chkStartDelay.checked) ? 5.0 : 0.0,
        wake_motion: Boolean(dom.chkWakeMotion && dom.chkWakeMotion.checked),
        pause_between_blocks: Boolean(dom.chkPauseBlocks && dom.chkPauseBlocks.checked),
        hold_delsys_on_pause: Boolean(dom.chkHoldDelsys && dom.chkHoldDelsys.checked),
        audio_cues: Boolean(dom.chkAudioCues && dom.chkAudioCues.checked),
        grade_feedback: Boolean(dom.chkGradeFeedback && dom.chkGradeFeedback.checked),
        compensate_forces: Boolean(dom.chkCompForces && dom.chkCompForces.checked),
      },
    }));
  }
  if (dom.chkCompForces) {
    dom.chkCompForces.addEventListener("change", () => { sendRuntimeOptions(); dom.chkCompForces.blur(); });
  }
  if (dom.chkStartDelay) {
    dom.chkStartDelay.addEventListener("change", () => { sendRuntimeOptions(); dom.chkStartDelay.blur(); });
  }
  if (dom.chkWakeMotion) {
    dom.chkWakeMotion.addEventListener("change", () => { sendRuntimeOptions(); dom.chkWakeMotion.blur(); });
  }
  if (dom.chkPauseBlocks) {
    dom.chkPauseBlocks.addEventListener("change", () => { sendRuntimeOptions(); dom.chkPauseBlocks.blur(); });
  }
  if (dom.chkHoldDelsys) {
    dom.chkHoldDelsys.addEventListener("change", () => { sendRuntimeOptions(); dom.chkHoldDelsys.blur(); });
  }
  if (dom.chkAudioCues) {
    dom.chkAudioCues.addEventListener("change", () => { sendRuntimeOptions(); dom.chkAudioCues.blur(); });
  }
  if (dom.chkGradeFeedback) {
    dom.chkGradeFeedback.addEventListener("change", () => { sendRuntimeOptions(); dom.chkGradeFeedback.blur(); });
  }

  // Optional Scope controls
  dom.btnToggleScope.addEventListener("click", () => {
    setScopeOpen(!scopeOpen, true);
    dom.btnToggleScope.blur();
  });
  dom.btnScopeClose.addEventListener("click", () => {
    setScopeOpen(false, true);
    dom.btnScopeClose.blur();
  });
  dom.btnScopeClear.addEventListener("click", () => {
    flashButton(dom.btnScopeClear);
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "scope_clear" }));
    }
    dom.btnScopeClear.blur();
  });
  dom.scopeYlim.addEventListener("change", () => {
    const val = dom.scopeYlim.value;
    if (val === "auto") {
      scopeContinuousAuto = true;
      scopeYlimMode = "auto";
      chartsDirty = true;
      saveScopeGuiState(true);
    } else if (val === "custom") {
      scopeContinuousAuto = false;
      scopeYlimMode = "custom";
      applyScopeManualInputs("immediate");
    } else {
      const parts = val.split(",").map(Number);
      if (parts.length === 2 && Number.isFinite(parts[0]) && Number.isFinite(parts[1]) && parts[1] > parts[0]) {
        setScopeFixedYRange(parts[0], parts[1], val, true);
      }
    }
    dom.scopeYlim.blur();
  });
  if (dom.btnScopeAutoscale) {
    dom.btnScopeAutoscale.addEventListener("click", () => {
      flashButton(dom.btnScopeAutoscale);
      autoscaleScopeOnce();
      dom.btnScopeAutoscale.blur();
    });
  }
  [dom.scopeYmin, dom.scopeYmax].forEach((inp) => {
    if (!inp) return;
    inp.addEventListener("input", () => applyScopeManualInputs("debounced"));
    inp.addEventListener("change", () => {
      applyScopeManualInputs("immediate");
      inp.blur();
    });
  });
  dom.scopeSelects.forEach((sel, idx) => {
    if (!sel) return;
    sel.addEventListener("change", () => {
      scopeSelected[idx] = sel.value;
      sendScopeSelection();
      saveScopeGuiState(true);
      chartsDirty = true;
      sel.blur();
    });
  });
  dom.scopeColors.forEach((inp, idx) => {
    if (!inp) return;
    const onColor = (immediate) => {
      scopeColors[idx] = inp.value;
      try { localStorage.setItem("hexapod_scope_colors", JSON.stringify(scopeColors)); } catch (_err) { /* ignore */ }
      if (lastScope) updateScopeReadouts(lastScope);
      chartsDirty = true;
      saveScopeGuiState(immediate);
    };
    inp.addEventListener("input", () => onColor(false));
    inp.addEventListener("change", () => { onColor(true); inp.blur(); });
  });

  // Dedicated Accelerometer Scope (g) controls
  if (dom.btnToggleAccelScope) {
    dom.btnToggleAccelScope.addEventListener("click", () => {
      setAccelScopeOpen(!accelScopeOpen, true);
      dom.btnToggleAccelScope.blur();
    });
  }
  if (dom.btnAccelClose) {
    dom.btnAccelClose.addEventListener("click", () => {
      setAccelScopeOpen(false, true);
      dom.btnAccelClose.blur();
    });
  }
  if (dom.accelYlim) {
    dom.accelYlim.addEventListener("change", () => {
      const val = dom.accelYlim.value;
      if (val === "auto") {
        accelScopeContinuousAuto = true;
        accelScopeYlimMode = "auto";
        chartsDirty = true;
        saveAccelScopeGuiState(true);
      } else if (val === "custom") {
        accelScopeContinuousAuto = false;
        accelScopeYlimMode = "custom";
        applyAccelScopeManualInputs("immediate");
      } else {
        const parts = val.split(",").map(Number);
        if (parts.length === 2 && Number.isFinite(parts[0]) && Number.isFinite(parts[1]) && parts[1] > parts[0]) {
          setAccelScopeFixedYRange(parts[0], parts[1], val, true);
        }
      }
      dom.accelYlim.blur();
    });
  }
  if (dom.btnAccelAutoscale) {
    dom.btnAccelAutoscale.addEventListener("click", () => {
      flashButton(dom.btnAccelAutoscale);
      autoscaleAccelScopeOnce();
      dom.btnAccelAutoscale.blur();
    });
  }
  [dom.accelYmin, dom.accelYmax].forEach((inp) => {
    if (!inp) return;
    inp.addEventListener("input", () => applyAccelScopeManualInputs("debounced"));
    inp.addEventListener("change", () => {
      applyAccelScopeManualInputs("immediate");
      inp.blur();
    });
  });
  dom.accelColors.forEach((inp, idx) => {
    if (!inp) return;
    const onColor = (immediate) => {
      accelScopeColors[idx] = inp.value;
      if (lastAccelScope) updateAccelScopeReadouts(lastAccelScope);
      chartsDirty = true;
      saveAccelScopeGuiState(immediate);
    };
    inp.addEventListener("input", () => onColor(false));
    inp.addEventListener("change", () => { onColor(true); inp.blur(); });
  });

  window.addEventListener("keydown", (ev) => {
    if (!geom.controls_enabled) return;
    if (ev.ctrlKey || ev.metaKey || ev.altKey || ev.repeat) return;
    const tag = ev.target && ev.target.tagName ? ev.target.tagName.toLowerCase() : "";
    if (tag === "input" || tag === "textarea" || tag === "select") return;

    if (ev.code === "KeyM") {
      ev.preventDefault();
      if (!dom.btnCop.disabled) sendCmd("measure_cop", dom.btnCop);
    } else if (ev.code === "KeyP") {
      ev.preventDefault();
      if (dom.btnPause && !dom.btnPause.disabled) sendCmd("pause", dom.btnPause);
    } else if (ev.code === "Space") {
      ev.preventDefault();
      const pm = String((lastSummary && lastSummary.platform_mode) || "ready");
      const pmTrans = pm === "kneeling" || pm === "lifting";
      const isActive = Boolean(pmTrans || (lastSummary && (lastSummary.running || lastSummary.cop_measuring)));
      if (isActive) {
        sendCmd("stop", dom.btnStop);
      } else if (!dom.btnStart.disabled) {
        sendCmd("start", dom.btnStart);
      }
    }
  });

  // Handle DPR / display switch cleanly
  window.addEventListener("resize", syncAllCanvasSizes);

  // ==================== Geometry Bootstrap & WebSocket ====================

  function applyGeometry(g) {
    geom = Object.assign({}, DEFAULT_GEOMETRY, g || {});
    if (geom.force_ylim) {
      charts.fz.setDefaultYLim(geom.force_ylim.fz);
      charts.fxy.setDefaultYLim(geom.force_ylim.fxy);
      charts.mom.setDefaultYLim(geom.force_ylim.mom);
    }

    const protoLabel = geom.protocol_name ? geom.protocol_name : (geom.controls_enabled ? "EXPERIMENT" : "LIVE MONITOR");
    dom.protocolBadge.textContent = protoLabel;
    dom.protocolBadge.title = protoLabel;
    document.title = protoLabel + " — Hexapod Dashboard";

    dom.exptControls.classList.toggle("hidden", !geom.controls_enabled);
    if (dom.sessionBarExpt) {
      dom.sessionBarExpt.classList.toggle("hidden", !geom.controls_enabled);
    }
    if (dom.btnCalAccel) {
      dom.btnCalAccel.classList.toggle("hidden", !geom.controls_enabled);
    }
    if (geom.controls_enabled) {
      populateProtocolSelect(geom.protocols, geom.protocol_path);
      syncSubjectInputs(geom.subject);
    }

    let restored = null;
    if (!guiStateRestored && geom.gui_state && typeof geom.gui_state === "object") {
      restored = restoreGuiState(geom.gui_state);
      guiStateRestored = true;
    }

    scopeCatalogVer = Array.isArray(geom.scope_catalog) ? geom.scope_catalog.length : 0;
    populateScopeSelects(geom.scope_catalog);

    if (restored) {
      if (restored.hasScopeOpen) setScopeOpen(restored.restoredScopeOpen, false);
      if (restored.hasAccelOpen) setAccelScopeOpen(restored.restoredAccelOpen, false);
    }

    if (geom.scene) {
      scene3d.init(geom.scene);
      if (lastScene) scene3d.apply(lastScene);
    }
    if (lastSummary) {
      updateUI(lastSummary, lastScene, lastHistory);
    }
    chartsDirty = true;
  }

  async function fetchGeometry() {
    try {
      const resp = await fetch("/api/geometry", { cache: "no-store" });
      if (!resp.ok) throw new Error("HTTP " + resp.status);
      const data = await resp.json();
      applyGeometry(data);
    } catch (_err) {
      // Retry quickly on startup race, while keeping defaults active
      setTimeout(fetchGeometry, 1000);
    }
  }

  function connectWS() {
    if (reconnectTimer) {
      clearTimeout(reconnectTimer);
      reconnectTimer = null;
    }
    const proto = location.protocol === "https:" ? "wss://" : "ws://";
    const sock = new WebSocket(proto + location.host + "/ws");
    ws = sock;

    sock.onopen = () => {
      wsConnected = true;
      reconnectDelayMs = 500;
      updateConnBadge();
      if (scopeOpen) {
        sendScopeSelection();
      }
      sendAccelScopeToggle();
      flushGuiStateSave();
    };

    // Never block onmessage — keep only the newest message!
    sock.onmessage = (ev) => {
      try {
        latestMsg = JSON.parse(ev.data);
        msgCount++;
      } catch (_err) {
        // Ignore malformed frame
      }
    };

    sock.onclose = () => {
      if (ws === sock) {
        wsConnected = false;
        updateConnBadge();
        reconnectTimer = setTimeout(connectWS, reconnectDelayMs);
        reconnectDelayMs = Math.min(2000, Math.round(reconnectDelayMs * 1.4));
      }
    };

    sock.onerror = () => {
      try { sock.close(); } catch (_err) { /* ignore */ }
    };
  }

  // ==================== Single 60 fps Render Loop ====================

  function tick(now) {
    requestAnimationFrame(tick);
    frameCount++;

    if (now - tStat >= 1000) {
      const dt = (now - tStat) / 1000;
      fps = frameCount / dt;
      mps = msgCount / dt;
      frameCount = 0;
      msgCount = 0;
      tStat = now;
      updateConnBadge();
    }

    if (latestMsg !== null) {
      const msg = latestMsg;
      latestMsg = null;

      if (msg.scene !== undefined) lastScene = msg.scene;
      if (msg.summary !== undefined) lastSummary = msg.summary;
      if (msg.history !== undefined && msg.history !== null) lastHistory = msg.history;
      if (msg.scope !== undefined && msg.scope !== null) {
        lastScope = msg.scope;
        if (scopeOpen) updateScopeReadouts(lastScope);
      }
      if (msg.accel_scope !== undefined && msg.accel_scope !== null) {
        lastAccelScope = msg.accel_scope;
        if (accelScopeOpen) updateAccelScopeReadouts(lastAccelScope);
      }

      updateUI(lastSummary, lastScene, lastHistory);
      if (lastScene) scene3d.apply(lastScene);
      chartsDirty = true;
    }

    if (chartsDirty) {
      chartsDirty = false;
      copPlot.draw(lastSummary, lastHistory);
      charts.fz.draw(lastHistory, lastSummary);
      charts.fxy.draw(lastHistory, lastSummary);
      charts.mom.draw(lastHistory, lastSummary);
      charts.state.draw(lastHistory, lastSummary);
      charts.sp.draw(lastHistory, lastSummary);
      charts.copt.draw(lastHistory, lastSummary);
      charts.sd.draw(lastHistory, lastSummary);
      charts.stable.draw(lastHistory, lastSummary);
      if (scopeOpen) scopePlot.draw(lastScope);
      if (accelScopeOpen) accelScopePlot.draw(lastAccelScope);
    }

    // Always render 3D scene so OrbitControls stay silky 60 fps
    scene3d.render();
  }

  // ==================== Start ====================

  fetchGeometry().then(() => {
    connectWS();
  });
  requestAnimationFrame(tick);
})();
