/* Interactive plates: setup and frame loops. Every route and crowd step is computed by the compiled MoonBit engine. */
(function () {
  "use strict";

  const P = window.MoonpathDemoPrimitives;
  const { COLS, ROWS, START, PRESETS, CROWD_STONES, DEFAULT_GOAL, reduceMotion, LIGHT, DARK, fitCanvas, mapRect, blockedSetOf, nearestWalkable, pathLength, samplePath, setReadout, drawAnt, drawSugar, drawRegMarks, drawGridCells, drawStonesLight, drawReticle, drawRadarBase, drawHazardDark, tracePoly, drawCorridor, drawBrackets, drawFieldOn } = P;
  let engine = null;

  /* ---------------- field demo ---------------- */
  function setupField(canvas) {
    const root = canvas.closest("[data-demo-root]") || canvas.parentElement;
    const ctx = canvas.getContext("2d");
    const state = {
      blockedKey: "wall",
      blockedStr: PRESETS.wall,
      blockedSet: blockedSetOf(PRESETS.wall),
      goal: { x: DEFAULT_GOAL.x, z: DEFAULT_GOAL.z },
      start: START,
      layers: { rings: true, grid: true, tags: true },
      route: null,
      error: "",
      hover: null,
      last: performance.now(),
    };
    function worldFromEvent(ev) {
      const dims = fitCanvas(canvas);
      const rect = canvas.getBoundingClientRect();
      const x = (ev.clientX - rect.left) * (canvas.width / rect.width);
      const y = (ev.clientY - rect.top) * (canvas.height / rect.height);
      const m = mapRect(dims.w, dims.h);
      return { x: (x - m.ox) / m.s, z: (y - m.oy) / m.s };
    }
    function updateCoords(p) {
      setReadout(root, "x", Math.max(0, Math.min(COLS, p.x)).toFixed(1));
      setReadout(root, "z", Math.max(0, Math.min(ROWS, p.z)).toFixed(1));
    }
    function recompute() {
      if (!engine) { drawFieldOn(ctx, canvas, state, performance.now()); return; }
      const t0 = performance.now();
      const raw = engine.moonpath_route(COLS, ROWS, 1.0, state.blockedStr, state.start.x, state.start.z, state.goal.x, state.goal.z);
      const ms = performance.now() - t0;
      try {
        const data = JSON.parse(raw);
        state.route = data;
        state.error = data.ok ? "" : "route failed";
        setReadout(root, "polys", String(data.polys ? data.polys.length : 0));
        setReadout(root, "waypoints", String(data.path ? data.path.length : 0));
        setReadout(root, "distance", pathLength(data.path || []).toFixed(1));
        setReadout(root, "ms", ms.toFixed(2));
        setReadout(root, "corridor", String(data.corridor ? data.corridor.length : 0));
        const jsonOut = root.querySelector("[data-json-out]");
        if (jsonOut) {
          jsonOut.textContent = JSON.stringify({
            ok: data.ok,
            polys: data.polys ? data.polys.length : 0,
            start_poly: data.start_poly,
            goal_poly: data.goal_poly,
            corridor: data.corridor,
            path: data.path,
          }, null, 2);
        }
      } catch (err) {
        state.route = null;
        state.error = "engine response error";
      }
      if (reduceMotion) drawFieldOn(ctx, canvas, state, performance.now());
    }
    canvas.addEventListener("pointermove", function (ev) {
      const p = worldFromEvent(ev);
      state.hover = { x: p.x, z: p.z };
      updateCoords(p);
    });
    canvas.addEventListener("pointerleave", function () {
      state.hover = null;
      if (reduceMotion) drawFieldOn(ctx, canvas, state, performance.now());
    });
    canvas.addEventListener("pointerdown", function (ev) {
      const p = worldFromEvent(ev);
      updateCoords(p);
      const cell = nearestWalkable(state, Math.floor(p.x), Math.floor(p.z));
      state.goal = { x: cell.x + 0.5, z: cell.z + 0.5 };
      recompute();
    });
    canvas.addEventListener("contextmenu", function (ev) { ev.preventDefault(); });
    root.querySelectorAll("[data-layer]").forEach(function (btn) {
      btn.addEventListener("click", function () {
        const k = btn.getAttribute("data-layer");
        if (!(k in state.layers)) return;
        state.layers[k] = !state.layers[k];
        btn.setAttribute("aria-pressed", String(state.layers[k]));
        if (reduceMotion) drawFieldOn(ctx, canvas, state, performance.now());
      });
    });
    root.querySelectorAll("[data-preset]").forEach(function (btn) {
      btn.addEventListener("click", function () {
        const name = btn.getAttribute("data-preset");
        if (!(name in PRESETS)) return;
        state.blockedKey = name;
        state.blockedStr = PRESETS[name];
        state.blockedSet = blockedSetOf(state.blockedStr);
        root.querySelectorAll("[data-preset]").forEach(function (b) {
          b.classList.toggle("is-active", b === btn);
          b.setAttribute("aria-pressed", String(b === btn));
        });
        const cell = nearestWalkable(state, Math.floor(state.goal.x), Math.floor(state.goal.z));
        state.goal = { x: cell.x + 0.5, z: cell.z + 0.5 };
        recompute();
      });
    });
    root.querySelectorAll('[data-action="reset-goal"]').forEach(function (btn) {
      btn.addEventListener("click", function () {
        state.goal = { x: DEFAULT_GOAL.x, z: DEFAULT_GOAL.z };
        recompute();
      });
    });
    canvas.__demoState = state;
    canvas.__demoRecompute = recompute;
    function loop(now) {
      const dt = (now - state.last) / 1000;
      state.last = now;
      drawFieldOn(ctx, canvas, state, now);
      if (!reduceMotion) requestAnimationFrame(loop);
    }
    if (reduceMotion) drawFieldOn(ctx, canvas, state, performance.now());
    else requestAnimationFrame(loop);
    document.addEventListener("moonpath:theme", function () {
      if (reduceMotion) drawFieldOn(ctx, canvas, state, performance.now());
    });
    return state;
  }

  /* ---------------- crowd demo ---------------- */
  function drawCrowdOn(ctx, canvas, state, now, dt) {
    const dims = fitCanvas(canvas);
    const w = dims.w, h = dims.h;
    const m = mapRect(w, h);
    const s = m.s, ox = m.ox, oy = m.oy;
    const theme = document.documentElement.getAttribute("data-theme");
    const agents = state.agents;
    if (theme === "dark") {
      drawRadarBase(ctx, w, h, m, now, { rings: true, grid: true, tags: false });
      drawHazardDark(ctx, m, state.blockedSet);
      const target = state.target;
      drawReticle(ctx, ox + Math.max(0.4, Math.min(COLS - 0.4, target.x)) * s, oy + Math.max(0.4, Math.min(ROWS - 0.4, target.z)) * s, s * 0.23, now, DARK.amber);
      // closest pair annotation
      if (state.closest && state.closest.gap < 1.4 && agents[state.closest.i] && agents[state.closest.j]) {
        const a = agents[state.closest.i], b = agents[state.closest.j];
        const ax = ox + a.x * s, ay = oy + a.z * s, bx = ox + b.x * s, by = oy + b.z * s;
        ctx.strokeStyle = "rgba(255,194,74,.7)"; ctx.lineWidth = 1;
        ctx.setLineDash([4, 4]);
        ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = "rgba(255,194,74,.85)";
        ctx.font = '500 ' + Math.max(7, Math.min(9, s * 0.22)) + 'px "IBM Plex Mono", monospace';
        ctx.textAlign = "left"; ctx.textBaseline = "bottom";
        ctx.fillText("CPA " + state.closest.gap.toFixed(2), (ax + bx) / 2 + 6, (ay + by) / 2 - 4);
      }
      agents.forEach(function (a) {
        if (!a.trail || a.trail.length < 2) return;
        ctx.lineCap = "round";
        for (let j = 1; j < a.trail.length; j++) {
          ctx.strokeStyle = DARK.ink;
          ctx.globalAlpha = (j / a.trail.length) * 0.38;
          ctx.lineWidth = Math.max(1, s * 0.03);
          ctx.beginPath();
          ctx.moveTo(ox + a.trail[j - 1].x * s, oy + a.trail[j - 1].z * s);
          ctx.lineTo(ox + a.trail[j].x * s, oy + a.trail[j].z * s);
          ctx.stroke();
        }
        ctx.globalAlpha = 1;
      });
      const a0 = agents[0];
      if (a0 && state.sep) {
        const near = agents.slice(1).map(function (b) { return { b: b, d: Math.hypot(a0.x - b.x, a0.z - b.z) }; }).sort(function (p, q) { return p.d - q.d; }).slice(0, 2);
        near.forEach(function (item) {
          const b = item.b;
          const dx = b.x - a0.x, dz = b.z - a0.z;
          const d = Math.hypot(dx, dz) || 0.001;
          const r = a0.r + b.r + 0.28;
          if (d > 6.5) return;
          const ux = dx / d, uz = dz / d, nx = -uz, nz = ux;
          const lx = d * Math.cos(Math.asin(Math.min(1, r / d))) * ux;
          const lz = d * Math.cos(Math.asin(Math.min(1, r / d))) * uz;
          const ax = ox + a0.x * s, ay = oy + a0.z * s;
          ctx.strokeStyle = DARK.red; ctx.globalAlpha = 0.32; ctx.lineWidth = 1.1;
          ctx.beginPath();
          ctx.moveTo(ax, ay); ctx.lineTo(ax + (lx + nx * r * 2.2) * s, ay + (lz + nz * r * 2.2) * s);
          ctx.moveTo(ax, ay); ctx.lineTo(ax + (lx - nx * r * 2.2) * s, ay + (lz - nz * r * 2.2) * s);
          ctx.stroke();
          const hx = a0.x + ux * (d - r * 0.75), hz = a0.z + uz * (d - r * 0.75);
          ctx.strokeStyle = DARK.amber; ctx.globalAlpha = 0.95;
          ctx.setLineDash([Math.max(5, s * 0.22), Math.max(4, s * 0.18)]);
          ctx.lineWidth = Math.max(1.4, s * 0.045);
          ctx.beginPath();
          ctx.moveTo(ox + (hx + nx * 1.15) * s, oy + (hz + nz * 1.15) * s);
          ctx.lineTo(ox + (hx - nx * 1.15) * s, oy + (hz - nz * 1.15) * s);
          ctx.stroke();
          ctx.setLineDash([]); ctx.globalAlpha = 1;
        });
      }
      agents.forEach(function (a, i) {
        const px = ox + a.x * s, py = oy + a.z * s;
        const r = Math.max(3.2, a.r * s);
        const col = i === 0 ? DARK.amber : (i % 4 === 0 ? DARK.amber : DARK.bright);
        ctx.save();
        ctx.shadowColor = col; ctx.shadowBlur = reduceMotion ? 0 : 10;
        ctx.fillStyle = col;
        ctx.beginPath(); ctx.arc(px, py, r, 0, Math.PI * 2); ctx.fill();
        ctx.restore();
        const sp = Math.hypot(a.vx, a.vz);
        if (sp > 0.05) {
          const len = Math.min(1.25, 0.45 + sp * 0.25) * s;
          ctx.strokeStyle = col; ctx.globalAlpha = 0.75; ctx.lineWidth = Math.max(1, s * 0.028);
          ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(px + a.vx / sp * len, py + a.vz / sp * len); ctx.stroke();
          ctx.globalAlpha = 1;
        }
        if (i === 0) {
          ctx.strokeStyle = DARK.amber; ctx.lineWidth = 1.2;
          ctx.beginPath(); ctx.arc(px, py, r * 2.3, 0, Math.PI * 2); ctx.stroke();
          ctx.fillStyle = DARK.amber;
          ctx.font = '600 ' + Math.max(8, Math.min(10, s * 0.24)) + 'px "IBM Plex Mono", monospace';
          ctx.textAlign = "left"; ctx.textBaseline = "bottom";
          ctx.fillText("T01", px + r * 2.6, py - r * 1.2);
        }
      });
      drawBrackets(ctx, m, DARK.dim);
      return;
    }
    // Light colony plate
    ctx.fillStyle = LIGHT.bg; ctx.fillRect(0, 0, w, h);
    drawGridCells(ctx, m);
    drawStonesLight(ctx, m, state.blockedSet);
    const target = state.target;
    const pulse = reduceMotion ? 0.5 : (Math.sin(now * 0.004) + 1) / 2;
    drawSugar(ctx, ox + Math.max(0.4, Math.min(COLS - 0.4, target.x)) * s, oy + Math.max(0.4, Math.min(ROWS - 0.4, target.z)) * s, Math.max(4.6, s * 0.14), pulse);
    agents.forEach(function (a) {
      if (!a.trail || a.trail.length < 2) return;
      ctx.lineCap = "round";
      for (let j = 1; j < a.trail.length; j++) {
        const ratio = j / a.trail.length;
        ctx.strokeStyle = LIGHT.fluoro;
        ctx.globalAlpha = ratio * 0.42;
        ctx.lineWidth = Math.max(1, s * 0.045) * ratio;
        ctx.beginPath();
        ctx.moveTo(ox + a.trail[j - 1].x * s, oy + a.trail[j - 1].z * s);
        ctx.lineTo(ox + a.trail[j].x * s, oy + a.trail[j].z * s);
        ctx.stroke();
      }
      ctx.globalAlpha = 1;
    });
    const a0 = agents[0];
    if (a0 && state.sep) {
      const near = agents.slice(1).map(function (b) { return { b: b, d: Math.hypot(a0.x - b.x, a0.z - b.z) }; }).sort(function (p, q) { return p.d - q.d; }).slice(0, 2);
      near.forEach(function (item) {
        const b = item.b;
        const dx = b.x - a0.x, dz = b.z - a0.z;
        const d = Math.hypot(dx, dz) || 0.001;
        const r = a0.r + b.r + 0.28;
        if (d > 6.5) return;
        const ux = dx / d, uz = dz / d, nx = -uz, nz = ux;
        const lx = d * Math.cos(Math.asin(Math.min(1, r / d))) * ux;
        const lz = d * Math.cos(Math.asin(Math.min(1, r / d))) * uz;
        const ax = ox + a0.x * s, ay = oy + a0.z * s;
        ctx.strokeStyle = LIGHT.red; ctx.globalAlpha = 0.28; ctx.lineWidth = 1.1;
        ctx.beginPath();
        ctx.moveTo(ax, ay); ctx.lineTo(ax + (lx + nx * r * 2.2) * s, ay + (lz + nz * r * 2.2) * s);
        ctx.moveTo(ax, ay); ctx.lineTo(ax + (lx - nx * r * 2.2) * s, ay + (lz - nz * r * 2.2) * s);
        ctx.stroke();
        const hx = a0.x + ux * (d - r * 0.75), hz = a0.z + uz * (d - r * 0.75);
        ctx.strokeStyle = LIGHT.red; ctx.globalAlpha = 0.9;
        ctx.setLineDash([Math.max(5, s * 0.22), Math.max(4, s * 0.18)]);
        ctx.lineWidth = Math.max(1.4, s * 0.045);
        ctx.beginPath();
        ctx.moveTo(ox + (hx + nx * 1.15) * s, oy + (hz + nz * 1.15) * s);
        ctx.lineTo(ox + (hx - nx * 1.15) * s, oy + (hz - nz * 1.15) * s);
        ctx.stroke();
        ctx.setLineDash([]); ctx.globalAlpha = 1;
      });
    }
    agents.forEach(function (a, i) {
      const px = ox + a.x * s, py = oy + a.z * s;
      const ang = Math.hypot(a.vx, a.vz) > 0.02 ? Math.atan2(a.vz, a.vx) : 0;
      const phase = reduceMotion ? 0 : now * 0.02 + i * 1.3;
      if (i === 0) {
        ctx.fillStyle = LIGHT.fluoro;
        ctx.beginPath(); ctx.arc(px, py, Math.max(7, s * 0.21), 0, Math.PI * 2); ctx.fill();
        ctx.fillStyle = LIGHT.red;
        ctx.beginPath(); ctx.arc(px, py, Math.max(6, s * 0.18), 0, Math.PI * 2); ctx.fill();
      }
      drawAnt(ctx, px, py, ang, Math.max(6.5, s * 0.205), i === 0 ? LIGHT.bg : LIGHT.ink, LIGHT.bg, phase);
    });
    ctx.strokeStyle = LIGHT.ink; ctx.lineWidth = 1.5;
    ctx.strokeRect(ox + 0.5, oy + 0.5, COLS * s - 1, ROWS * s - 1);
    drawRegMarks(ctx, m);
  }

  function setupCrowd(canvas) {
    const root = canvas.closest("[data-demo-root]") || canvas.parentElement;
    const ctx = canvas.getContext("2d");
    const state = {
      agents: [],
      sep: true,
      gap: 0,
      avg: 0,
      steps: 0,
      blockedSet: blockedSetOf(CROWD_STONES),
      obstacles: CROWD_STONES.split(";").map(function (k) {
        const p = k.split(",").map(Number);
        return (p[0] + 0.5).toFixed(1) + "," + (p[1] + 0.5).toFixed(1) + ",1.5";
      }).join(";"),
      target: { x: 7.5, z: 4.5 },
      pointerActive: false,
      pointerX: 7.5,
      pointerZ: 4.5,
      pointerUntil: 0,
      closest: null,
      hover: null,
      last: performance.now(),
      lastReadout: 0,
    };
    const n = 9;
    for (let i = 0; i < n; i++) {
      const angle = (i / n) * Math.PI * 2 + 0.4;
      const rad = 3.1 + (i % 3) * 0.45;
      state.agents.push({
        id: i,
        x: Math.max(1, Math.min(COLS - 1, 7.5 + Math.cos(angle) * rad)),
        z: Math.max(1, Math.min(ROWS - 1, 4.5 + Math.sin(angle) * rad * 0.72)),
        vx: 0, vz: 0,
        r: 0.34 + (i % 4) * 0.02,
        maxSpeed: 2.1 + (i % 5) * 0.18,
        trail: [],
      });
    }
    function worldFromEvent(ev) {
      const dims = fitCanvas(canvas);
      const rect = canvas.getBoundingClientRect();
      const x = (ev.clientX - rect.left) * (canvas.width / rect.width);
      const y = (ev.clientY - rect.top) * (canvas.height / rect.height);
      const m = mapRect(dims.w, dims.h);
      return { x: (x - m.ox) / m.s, z: (y - m.oy) / m.s };
    }
    function keepClear(p) {
      const cx = Math.max(0, Math.min(COLS - 1, Math.floor(p.x)));
      const cz = Math.max(0, Math.min(ROWS - 1, Math.floor(p.z)));
      if (!state.blockedSet.has(cx + "," + cz)) return p;
      const w = nearestWalkable(state, cx, cz);
      return { x: w.x + 0.5, z: w.z + 0.5 };
    }
    function chooseTarget(now) {
      if (state.pointerActive && now < state.pointerUntil) {
        return keepClear({ x: state.pointerX, z: state.pointerZ });
      }
      return keepClear({
        x: 7.5 + 4.2 * Math.sin(now * 0.00035),
        z: 4.5 + 2.6 * Math.cos(now * 0.00052),
      });
    }
    function step(now, dt) {
      state.target = chooseTarget(now);
      if (!engine) return;
      const records = [];
      const tx = Math.max(2.1, Math.min(COLS - 2.1, state.target.x));
      const tz = Math.max(2.0, Math.min(ROWS - 2.0, state.target.z));
      state.agents.forEach(function (a, i) {
        const angle = (i / n) * Math.PI * 2 + 0.25;
        const gx = Math.max(0.7, Math.min(COLS - 0.7, tx + Math.cos(angle) * 1.85));
        const gz = Math.max(0.7, Math.min(ROWS - 0.7, tz + Math.sin(angle) * 1.85));
        records.push([a.id, a.x.toFixed(3), a.z.toFixed(3), gx.toFixed(3), gz.toFixed(3), a.r.toFixed(3), a.maxSpeed.toFixed(3)].join(","));
      });
      let out = "";
      try {
        out = engine.moonpath_crowd_step(records.join(";"), dt, 2.0, state.obstacles);
      } catch (err) {
        return;
      }
      if (!out) return;
      const parts = out.split(";");
      let minGap = 99, ci = 0, cj = 1, speedSum = 0;
      parts.forEach(function (rec, idx) {
        const f = rec.split(",");
        if (f.length < 5) return;
        const a = state.agents[idx];
        if (!a) return;
        a.x = parseFloat(f[1]); a.z = parseFloat(f[2]); a.vx = parseFloat(f[3]); a.vz = parseFloat(f[4]);
        a.trail.push({ x: a.x, z: a.z });
        if (a.trail.length > 18) a.trail.shift();
        speedSum += Math.hypot(a.vx, a.vz);
      });
      state.steps += 1;
      state.agents.forEach(function (a, i) {
        for (let j = i + 1; j < state.agents.length; j++) {
          const b = state.agents[j];
          const g = Math.hypot(a.x - b.x, a.z - b.z) - a.r - b.r;
          if (g < minGap) { minGap = g; ci = i; cj = j; }
        }
      });
      state.gap = minGap;
      state.closest = { i: ci, j: cj, gap: minGap };
      state.avg = speedSum / state.agents.length;
      if (now - state.lastReadout > 120) {
        state.lastReadout = now;
        setReadout(root, "gap", minGap.toFixed(2));
        setReadout(root, "avg", state.avg.toFixed(1));
        setReadout(root, "steps", String(state.steps));
      }
    }
    canvas.addEventListener("pointermove", function (ev) {
      const p = worldFromEvent(ev);
      state.pointerX = Math.max(0.6, Math.min(COLS - 0.6, p.x));
      state.pointerZ = Math.max(0.6, Math.min(ROWS - 0.6, p.z));
      state.pointerActive = true;
      state.pointerUntil = performance.now() + 2600;
      setReadout(root, "x", Math.max(0, Math.min(COLS, p.x)).toFixed(1));
      setReadout(root, "z", Math.max(0, Math.min(ROWS, p.z)).toFixed(1));
    });
    canvas.addEventListener("pointerdown", function (ev) {
      const p = worldFromEvent(ev);
      state.pointerX = Math.max(0.6, Math.min(COLS - 0.6, p.x));
      state.pointerZ = Math.max(0.6, Math.min(ROWS - 0.6, p.z));
      state.pointerActive = true;
      state.pointerUntil = performance.now() + 2600;
    });
    canvas.addEventListener("pointerleave", function () { state.pointerActive = false; });
    canvas.addEventListener("contextmenu", function (ev) { ev.preventDefault(); });
    root.querySelectorAll('[data-demo-toggle="sep"]').forEach(function (btn) {
      btn.addEventListener("click", function () {
        state.sep = !state.sep;
        btn.setAttribute("aria-pressed", String(state.sep));
        if (reduceMotion) drawCrowdOn(ctx, canvas, state, performance.now(), 0.016);
      });
    });
    function loop(now) {
      const dt = Math.min(0.033, Math.max(0.001, (now - state.last) / 1000));
      state.last = now;
      if (!reduceMotion) step(now, dt);
      drawCrowdOn(ctx, canvas, state, now, dt);
      if (!reduceMotion) requestAnimationFrame(loop);
    }
    if (reduceMotion) {
      state.target = chooseTarget(performance.now());
      drawCrowdOn(ctx, canvas, state, performance.now(), 0.016);
    } else {
      requestAnimationFrame(loop);
    }
    document.addEventListener("moonpath:theme", function () {
      if (reduceMotion) drawCrowdOn(ctx, canvas, state, performance.now(), 0.016);
    });
    canvas.__demoState = state;
  }

  /* ---------------- boot ---------------- */
  function setEngineState(ok, err) {
    const zh = document.documentElement.lang && document.documentElement.lang.indexOf("zh") === 0;
    document.querySelectorAll("[data-engine-state]").forEach(function (el) {
      el.classList.toggle("is-ready", ok);
      el.classList.toggle("is-error", !ok);
      el.textContent = ok ? (zh ? "引擎已就绪" : "Engine ready") : (zh ? "引擎产物未生成" : "Engine bundle missing");
    });
    if (!ok && err) {
      document.querySelectorAll("[data-demo-root]").forEach(function (root) {
        const msg = root.querySelector(".engine-msg");
        if (msg) msg.textContent = zh ? "请先构建 docs/engine/moonpath.js。" : "Build docs/engine/moonpath.js first.";
      });
    }
  }

  function boot() {
    const fieldCanvases = Array.from(document.querySelectorAll('[data-demo="field"]'));
    const crowdCanvases = Array.from(document.querySelectorAll('[data-demo="crowd"]'));
    fieldCanvases.forEach(setupField);
    crowdCanvases.forEach(setupCrowd);
    const site = window.MoonpathSite;
    if (!site || !site.loadEngine) { setEngineState(false); return; }
    site.loadEngine().then(function (mod) {
      engine = mod;
      setEngineState(true);
      fieldCanvases.forEach(function (c) { if (c.__demoRecompute) c.__demoRecompute(); });
    }).catch(function (err) {
      setEngineState(false, err);
      fieldCanvases.forEach(function (c) {
        const state = c.__demoState;
        if (state) { state.error = "Engine bundle missing"; }
        if (reduceMotion) drawFieldOn(c.getContext("2d"), c, state, performance.now());
      });
    });
    document.addEventListener("moonpath:lang", function () {
      setEngineState(Boolean(engine));
    });
  }

  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", boot);
  else boot();
})();
