/* Shared drawing primitives for the interactive plates: canvas sizing, palettes, ants, sugar cubes and radar layers. */
(function () {
  "use strict";


  const COLS = 15;
  const ROWS = 9;
  const START = { x: 1.5, z: 1.5 };
  const PRESETS = {
    wall: "5,0;5,1;5,2;5,3;5,4;5,5;9,3;9,4;9,5;9,6;9,7;9,8;3,4;11,2;11,3;7,6",
    slalom: "3,0;3,1;3,2;3,3;3,4;3,5;7,3;7,4;7,5;7,6;7,7;7,8;11,0;11,1;11,2;11,3;11,4;11,5",
    pillars: "4,2;4,3;4,6;4,7;8,0;8,1;8,4;8,5;8,6;11,6;11,7;12,2;12,3",
  };
  const CROWD_STONES = "3,0;11,0;2,4;12,4;4,8;10,8";
  const DEFAULT_GOAL = { x: 13.5, z: 7.5 };
  const reduceMotion = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;

  const LIGHT = {
    bg: "#f8f4e8", rule: "rgba(19,22,15,.11)", ink: "#13160f", ink2: "#5b6053",
    fluoro: "#b9f23c", red: "#ee4a28", blocked: "rgba(19,22,15,.07)", hatch: "rgba(19,22,15,.42)",
    corridor: "rgba(185,242,60,.36)", corridorEdge: "rgba(86,122,14,.55)", trail: "rgba(185,242,60,.62)",
    stipple: "rgba(74,104,16,.55)", paper: "#f1ecdf", sugarTop: "#fff8e7", sugarLeft: "#ee4a28", sugarRight: "#f39a83",
  };
  const DARK = {
    bg: "#05110c", grid: "rgba(125,243,180,.085)", dim: "rgba(125,243,180,.30)", ink: "#7df3b4",
    bright: "#c4ffdf", amber: "#ffc24a", red: "#ff7a5f", blockedFill: "rgba(255,194,74,.075)",
    blockedHatch: "rgba(255,194,74,.42)", corridor: "rgba(125,243,180,.085)",
  };

  let engine = null;

  /* ---------------- geometry and canvas helpers ---------------- */
  function fitCanvas(canvas) {
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(1, Math.round((rect.width || 300) * dpr));
    const h = Math.max(1, Math.round((rect.height || 200) * dpr));
    if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
    return { w: w, h: h };
  }
  function mapRect(w, h) {
    const padX = Math.max(18, w * 0.045), padY = Math.max(16, h * 0.06);
    const s = Math.min((w - padX * 2) / COLS, (h - padY * 2) / ROWS);
    return { s: s, ox: (w - COLS * s) / 2, oy: (h - ROWS * s) / 2 };
  }
  function blockedSetOf(str) {
    const set = new Set();
    if (!str) return set;
    str.split(";").forEach(function (part) { if (part) set.add(part); });
    return set;
  }
  function nearestWalkable(state, cx, cz) {
    cx = Math.max(0, Math.min(COLS - 1, cx));
    cz = Math.max(0, Math.min(ROWS - 1, cz));
    if (!state.blockedSet.has(cx + "," + cz)) return { x: cx, z: cz };
    for (let r = 1; r < 12; r++) {
      for (let dz = -r; dz <= r; dz++) {
        for (let dx = -r; dx <= r; dx++) {
          if (Math.max(Math.abs(dx), Math.abs(dz)) !== r) continue;
          const nx = cx + dx, nz = cz + dz;
          if (nx >= 0 && nx < COLS && nz >= 0 && nz < ROWS && !state.blockedSet.has(nx + "," + nz)) {
            return { x: nx, z: nz };
          }
        }
      }
    }
    return { x: 0, z: 0 };
  }
  function pathLength(path) {
    let total = 0;
    for (let i = 1; i < path.length; i++) {
      total += Math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
    }
    return total;
  }
  function samplePath(path, t) {
    if (!path || path.length < 2) {
      return { x: path && path[0] ? path[0][0] : 0, z: path && path[0] ? path[0][1] : 0, ang: 0 };
    }
    let total = 0;
    const segs = [];
    for (let i = 1; i < path.length; i++) {
      const d = Math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
      segs.push(d); total += d;
    }
    let want = (((t % 1) + 1) % 1) * total;
    for (let i = 0; i < segs.length; i++) {
      if (want <= segs[i] || i === segs.length - 1) {
        const u = segs[i] > 0 ? Math.min(1, want / segs[i]) : 0;
        const a = path[i], b = path[i + 1];
        return {
          x: a[0] + (b[0] - a[0]) * u,
          z: a[1] + (b[1] - a[1]) * u,
          ang: Math.atan2(b[1] - a[1], b[0] - a[0]),
        };
      }
      want -= segs[i];
    }
    return { x: path[0][0], z: path[0][1], ang: 0 };
  }
  function setReadout(root, key, value) {
    if (!root) return;
    root.querySelectorAll('[data-readout="' + key + '"]').forEach(function (el) { el.textContent = value; });
  }

  /* ---------------- drawing primitives ---------------- */
  function drawAnt(ctx, x, y, angle, r, color, paper, phase) {
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(angle);
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.lineWidth = Math.max(0.9, r * 0.14);
    ctx.beginPath();
    for (const side of [-1, 1]) {
      for (let k = 0; k < 3; k++) {
        const bx = (0.2 - k * 0.19) * r, by = side * r * 0.18;
        const wig = phase ? Math.sin(phase + k * 1.9 + (side > 0 ? 0 : Math.PI)) * r * 0.26 : 0;
        const mx = bx + (k === 1 ? 0 : (k === 0 ? r * 0.1 : -r * 0.1)) + wig * 0.6;
        const my = side * r * 0.62;
        const fx = bx + (k === 0 ? r * 0.24 : k === 1 ? 0 : -r * 0.24) + wig;
        const fy = side * r * 0.98;
        ctx.moveTo(bx, by); ctx.lineTo(mx, my); ctx.lineTo(fx, fy);
      }
    }
    ctx.stroke();
    ctx.lineWidth = Math.max(0.8, r * 0.12);
    ctx.beginPath();
    ctx.moveTo(r * 0.55, -r * 0.1);
    ctx.quadraticCurveTo(r * 0.95, -r * 0.32, r * 1.15, -r * 0.52);
    ctx.moveTo(r * 0.55, r * 0.1);
    ctx.quadraticCurveTo(r * 0.95, r * 0.32, r * 1.15, r * 0.52);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(r * 1.15, -r * 0.52, Math.max(0.5, r * 0.08), 0, Math.PI * 2);
    ctx.arc(r * 1.15, r * 0.52, Math.max(0.5, r * 0.08), 0, Math.PI * 2);
    ctx.fill();
    ctx.beginPath(); ctx.ellipse(-r * 0.44, 0, r * 0.47, r * 0.35, 0, 0, Math.PI * 2); ctx.fill();
    ctx.strokeStyle = paper;
    ctx.globalAlpha = 0.35;
    ctx.lineWidth = Math.max(0.6, r * 0.09);
    ctx.beginPath(); ctx.ellipse(-r * 0.44, 0, r * 0.26, r * 0.35, 0, -Math.PI * 0.34, Math.PI * 0.34); ctx.stroke();
    ctx.globalAlpha = 1;
    ctx.strokeStyle = color;
    ctx.beginPath(); ctx.ellipse(0, 0, r * 0.3, r * 0.24, 0, 0, Math.PI * 2); ctx.fill();
    ctx.beginPath(); ctx.ellipse(r * 0.42, 0, r * 0.26, r * 0.23, 0, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = paper;
    ctx.globalAlpha = 0.55;
    ctx.beginPath(); ctx.arc(r * 0.52, -r * 0.09, Math.max(0.5, r * 0.06), 0, Math.PI * 2); ctx.fill();
    ctx.globalAlpha = 1;
    ctx.restore();
  }
  function drawSugar(ctx, x, y, r, pulse) {
    ctx.save();
    ctx.translate(x, y);
    ctx.strokeStyle = LIGHT.red;
    ctx.globalAlpha = 0.55 - pulse * 0.3;
    ctx.lineWidth = Math.max(1.3, r * 0.16);
    ctx.setLineDash([Math.max(3, r * 0.5), Math.max(3, r * 0.5)]);
    ctx.beginPath(); ctx.arc(0, 0, r * (1.85 + pulse * 0.35), 0, Math.PI * 2); ctx.stroke();
    ctx.setLineDash([]); ctx.globalAlpha = 1;
    const w = r * 0.95;
    ctx.lineJoin = "round";
    ctx.lineWidth = Math.max(1.1, r * 0.13);
    ctx.strokeStyle = LIGHT.ink;
    ctx.beginPath();
    ctx.moveTo(0, -w); ctx.lineTo(w * 0.86, -w * 0.42); ctx.lineTo(0, -w * 0.02); ctx.lineTo(-w * 0.86, -w * 0.42); ctx.closePath();
    ctx.fillStyle = LIGHT.sugarTop; ctx.fill(); ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(-w * 0.86, -w * 0.42); ctx.lineTo(0, -w * 0.02); ctx.lineTo(0, w * 0.78); ctx.lineTo(-w * 0.86, w * 0.4); ctx.closePath();
    ctx.fillStyle = LIGHT.sugarLeft; ctx.fill(); ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(w * 0.86, -w * 0.42); ctx.lineTo(0, -w * 0.02); ctx.lineTo(0, w * 0.78); ctx.lineTo(w * 0.86, w * 0.4); ctx.closePath();
    ctx.fillStyle = LIGHT.sugarRight; ctx.fill(); ctx.stroke();
    ctx.fillStyle = "rgba(255,255,255,.7)";
    ctx.beginPath(); ctx.moveTo(-w * 0.1, -w * 0.62); ctx.lineTo(w * 0.22, -w * 0.46); ctx.lineTo(-w * 0.02, -w * 0.34); ctx.closePath(); ctx.fill();
    ctx.restore();
  }
  function drawRegMarks(ctx, m) {
    const s = m.s, ox = m.ox, oy = m.oy;
    ctx.strokeStyle = LIGHT.ink2; ctx.globalAlpha = 0.45; ctx.lineWidth = 1;
    [[ox - 8, oy - 8], [ox + COLS * s + 8, oy - 8], [ox - 8, oy + ROWS * s + 8], [ox + COLS * s + 8, oy + ROWS * s + 8]].forEach(function (pt) {
      ctx.beginPath(); ctx.arc(pt[0], pt[1], 3, 0, Math.PI * 2); ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(pt[0] - 5, pt[1]); ctx.lineTo(pt[0] + 5, pt[1]);
      ctx.moveTo(pt[0], pt[1] - 5); ctx.lineTo(pt[0], pt[1] + 5);
      ctx.stroke();
    });
    ctx.globalAlpha = 1;
  }
  function drawGridCells(ctx, m) {
    const s = m.s, ox = m.ox, oy = m.oy;
    ctx.strokeStyle = LIGHT.rule; ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = 0; x <= COLS; x++) { ctx.moveTo(ox + x * s, oy); ctx.lineTo(ox + x * s, oy + ROWS * s); }
    for (let z = 0; z <= ROWS; z++) { ctx.moveTo(ox, oy + z * s); ctx.lineTo(ox + COLS * s, oy + z * s); }
    ctx.stroke();
  }
  function drawStonesLight(ctx, m, blockedSet) {
    const s = m.s, ox = m.ox, oy = m.oy;
    blockedSet.forEach(function (k) {
      const p = k.split(",").map(Number);
      const x = p[0], z = p[1];
      const px = ox + x * s, py = oy + z * s;
      ctx.fillStyle = LIGHT.blocked; ctx.fillRect(px, py, s, s);
      ctx.fillStyle = LIGHT.hatch;
      for (let gy = 0; gy < 3; gy++) for (let gx = 0; gx < 3; gx++) {
        ctx.globalAlpha = 0.28;
        ctx.beginPath(); ctx.arc(px + (gx + 0.5) * s / 3, py + (gy + 0.5) * s / 3, Math.max(0.7, s * 0.032), 0, Math.PI * 2); ctx.fill();
      }
      ctx.globalAlpha = 1;
      ctx.save(); ctx.beginPath(); ctx.rect(px + 1, py + 1, s - 2, s - 2); ctx.clip();
      ctx.strokeStyle = LIGHT.hatch; ctx.lineWidth = Math.max(1, s * 0.038);
      ctx.beginPath();
      for (let d = -s; d < s * 2; d += Math.max(5, s * 0.25)) { ctx.moveTo(px + d, py); ctx.lineTo(px + d - s, py + s); }
      ctx.stroke(); ctx.restore();
      ctx.strokeStyle = LIGHT.ink; ctx.lineWidth = Math.max(1.5, s * 0.045);
      ctx.strokeRect(px + 0.5, py + 0.5, s - 1, s - 1);
    });
  }
  function drawReticle(ctx, x, y, r, now, color) {
    const spin = reduceMotion ? 0 : now * 0.0014;
    ctx.strokeStyle = color; ctx.lineWidth = Math.max(1.4, r * 0.22);
    ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); ctx.stroke();
    ctx.globalAlpha = 0.75;
    ctx.beginPath(); ctx.arc(x, y, r * 0.55, 0, Math.PI * 2); ctx.stroke();
    ctx.globalAlpha = 1;
    ctx.beginPath();
    for (let i = 0; i < 4; i++) {
      const a = spin + i * Math.PI / 2;
      ctx.moveTo(x + Math.cos(a) * r * 1.25, y + Math.sin(a) * r * 1.25);
      ctx.lineTo(x + Math.cos(a) * r * 1.9, y + Math.sin(a) * r * 1.9);
    }
    ctx.stroke();
    ctx.fillStyle = color;
    ctx.beginPath(); ctx.arc(x, y, Math.max(1.6, r * 0.28), 0, Math.PI * 2); ctx.fill();
  }
  function drawRadarBase(ctx, w, h, m, now, layers) {
    const s = m.s, ox = m.ox, oy = m.oy;
    const cx = ox + COLS * s / 2, cy = oy + ROWS * s / 2;
    const R = Math.hypot(COLS * s / 2, ROWS * s / 2);
    const fontPx = Math.max(7, Math.min(10, s * 0.24));
    ctx.fillStyle = DARK.bg; ctx.fillRect(0, 0, w, h);
    const g = ctx.createRadialGradient(cx, cy, 0, cx, cy, R);
    g.addColorStop(0, "rgba(28,88,62,.5)");
    g.addColorStop(.62, "rgba(13,46,32,.35)");
    g.addColorStop(1, "rgba(5,17,12,0)");
    ctx.fillStyle = g; ctx.fillRect(0, 0, w, h);
    if (layers.rings) {
      ctx.strokeStyle = DARK.grid; ctx.lineWidth = 1;
      for (let i = 1; i <= 5; i++) { ctx.beginPath(); ctx.arc(cx, cy, R * i / 5, 0, Math.PI * 2); ctx.stroke(); }
      for (let a = 0; a < 12; a++) {
        const ang = a * Math.PI / 6;
        ctx.globalAlpha = a % 3 === 0 ? 1 : 0.55;
        ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + Math.cos(ang) * R, cy + Math.sin(ang) * R); ctx.stroke();
      }
      ctx.globalAlpha = 1;
      ctx.strokeStyle = "rgba(125,243,180,.38)"; ctx.lineWidth = 1;
      ctx.beginPath();
      for (let deg = 0; deg < 360; deg += 10) {
        const a = deg * Math.PI / 180;
        const r0 = R * (deg % 30 === 0 ? 0.955 : 0.975);
        ctx.moveTo(cx + Math.cos(a) * r0, cy + Math.sin(a) * r0);
        ctx.lineTo(cx + Math.cos(a) * R, cy + Math.sin(a) * R);
      }
      ctx.stroke();
      ctx.fillStyle = "rgba(125,243,180,.52)";
      ctx.font = "500 " + fontPx + 'px "IBM Plex Mono", monospace';
      ctx.textAlign = "center"; ctx.textBaseline = "middle";
      [["000", -Math.PI / 2], ["090", 0], ["180", Math.PI / 2], ["270", Math.PI]].forEach(function (pair) {
        ctx.fillText(pair[0], cx + Math.cos(pair[1]) * R * 0.895, cy + Math.sin(pair[1]) * R * 0.895);
      });
      ctx.textAlign = "left"; ctx.textBaseline = "bottom";
      ctx.fillStyle = "rgba(125,243,180,.36)";
      for (let i = 1; i <= 5; i++) {
        const lx = cx + Math.cos(-Math.PI / 4) * R * i / 5;
        const ly = cy + Math.sin(-Math.PI / 4) * R * i / 5;
        ctx.fillText(String(i * 2), lx + 3, ly - 2);
      }
    }
    if (!reduceMotion) {
      const sweep = (now * 0.00036) % (Math.PI * 2);
      for (let k = 0; k < 12; k++) {
        const a1 = sweep - k * 0.045, a0 = a1 - 0.045;
        ctx.fillStyle = "rgba(125,243,180," + (0.035 * (1 - k / 12)) + ")";
        ctx.beginPath(); ctx.moveTo(cx, cy); ctx.arc(cx, cy, R, a0, a1); ctx.closePath(); ctx.fill();
      }
      ctx.strokeStyle = "rgba(125,243,180,.55)"; ctx.lineWidth = 1.2;
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + Math.cos(sweep) * R, cy + Math.sin(sweep) * R); ctx.stroke();
    }
    if (layers.grid) {
      ctx.strokeStyle = "rgba(125,243,180,.08)"; ctx.lineWidth = 1;
      ctx.beginPath();
      for (let x = 0; x <= COLS; x++) { ctx.moveTo(ox + x * s, oy); ctx.lineTo(ox + x * s, oy + ROWS * s); }
      for (let z = 0; z <= ROWS; z++) { ctx.moveTo(ox, oy + z * s); ctx.lineTo(ox + COLS * s, oy + z * s); }
      ctx.stroke();
    }
  }
  function drawHazardDark(ctx, m, blockedSet) {
    const s = m.s, ox = m.ox, oy = m.oy;
    blockedSet.forEach(function (k) {
      const p = k.split(",").map(Number);
      const x = p[0], z = p[1];
      const px = ox + x * s, py = oy + z * s;
      ctx.fillStyle = DARK.blockedFill; ctx.fillRect(px, py, s, s);
      ctx.save(); ctx.beginPath(); ctx.rect(px + 1, py + 1, s - 2, s - 2); ctx.clip();
      ctx.strokeStyle = DARK.blockedHatch; ctx.lineWidth = Math.max(0.9, s * 0.035);
      ctx.beginPath();
      for (let d = -s; d < s * 2; d += Math.max(6, s * 0.26)) { ctx.moveTo(px + d, py); ctx.lineTo(px + d - s, py + s); }
      ctx.stroke(); ctx.restore();
      ctx.strokeStyle = "rgba(255,194,74,.68)"; ctx.lineWidth = Math.max(1, s * 0.03);
      ctx.strokeRect(px + 0.5, py + 0.5, s - 1, s - 1);
      ctx.strokeStyle = "rgba(255,194,74,.9)";
      ctx.beginPath();
      const tick = s * 0.16;
      ctx.moveTo(px, py + tick); ctx.lineTo(px, py); ctx.lineTo(px + tick, py);
      ctx.moveTo(px + s - tick, py); ctx.lineTo(px + s, py); ctx.lineTo(px + s, py + tick);
      ctx.moveTo(px + s, py + s - tick); ctx.lineTo(px + s, py + s); ctx.lineTo(px + s - tick, py + s);
      ctx.moveTo(px + tick, py + s); ctx.lineTo(px, py + s); ctx.lineTo(px, py + s - tick);
      ctx.stroke();
    });
  }
  function tracePoly(ctx, m, poly) {
    const s = m.s, ox = m.ox, oy = m.oy;
    if (!poly.verts || !poly.verts.length) return;
    ctx.beginPath();
    ctx.moveTo(ox + poly.verts[0][0] * s, oy + poly.verts[0][1] * s);
    for (let i = 1; i < poly.verts.length; i++) ctx.lineTo(ox + poly.verts[i][0] * s, oy + poly.verts[i][1] * s);
    ctx.closePath();
  }
  function drawCorridor(ctx, m, route, fill, edge) {
    if (!route || !route.polys) return;
    const ids = new Set(route.corridor || []);
    route.polys.forEach(function (poly) {
      if (!ids.has(poly.id)) return;
      tracePoly(ctx, m, poly);
      ctx.fillStyle = fill; ctx.fill();
      if (edge) { ctx.strokeStyle = edge; ctx.lineWidth = Math.max(1, m.s * 0.03); ctx.stroke(); }
    });
  }
  function drawBrackets(ctx, m, color) {
    const s = m.s, ox = m.ox, oy = m.oy;
    const bx = ox, by = oy, bw = COLS * s, bh = ROWS * s, L = Math.min(18, s * 0.55);
    ctx.strokeStyle = color; ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(bx, by + L); ctx.lineTo(bx, by); ctx.lineTo(bx + L, by);
    ctx.moveTo(bx + bw - L, by); ctx.lineTo(bx + bw, by); ctx.lineTo(bx + bw, by + L);
    ctx.moveTo(bx + bw, by + bh - L); ctx.lineTo(bx + bw, by + bh); ctx.lineTo(bx + bw - L, by + bh);
    ctx.moveTo(bx + L, by + bh); ctx.lineTo(bx, by + bh); ctx.lineTo(bx, by + bh - L);
    ctx.stroke();
  }
  function drawFieldOn(ctx, canvas, state, now) {
    const dims = fitCanvas(canvas);
    const w = dims.w, h = dims.h;
    const m = mapRect(w, h);
    const s = m.s, ox = m.ox, oy = m.oy;
    const theme = document.documentElement.getAttribute("data-theme");
    const route = state.route;
    if (theme === "dark") {
      drawRadarBase(ctx, w, h, m, now, state.layers);
      drawHazardDark(ctx, m, state.blockedSet);
      if (route) drawCorridor(ctx, m, route, DARK.corridor, "rgba(125,243,180,.35)");
      if (route && route.path && route.path.length > 1) {
        const path = route.path;
        const trace = function () {
          ctx.beginPath();
          ctx.moveTo(ox + path[0][0] * s, oy + path[0][1] * s);
          for (let i = 1; i < path.length; i++) ctx.lineTo(ox + path[i][0] * s, oy + path[i][1] * s);
        };
        ctx.save();
        ctx.lineJoin = "round"; ctx.lineCap = "round";
        ctx.strokeStyle = "rgba(125,243,180,.22)"; ctx.lineWidth = Math.max(7, s * 0.24);
        trace(); ctx.stroke();
        ctx.restore();
        ctx.save();
        ctx.shadowColor = DARK.ink; ctx.shadowBlur = reduceMotion ? 0 : 12;
        ctx.lineJoin = "round"; ctx.lineCap = "round";
        ctx.strokeStyle = DARK.ink; ctx.lineWidth = Math.max(2.4, s * 0.085);
        trace(); ctx.stroke();
        ctx.restore();
        ctx.save();
        ctx.strokeStyle = DARK.bright; ctx.globalAlpha = 0.8; ctx.lineWidth = Math.max(0.9, s * 0.026);
        trace(); ctx.stroke();
        ctx.restore();
        for (let i = 1; i < path.length - 1; i++) {
          const px = ox + path[i][0] * s, py = oy + path[i][1] * s;
          const q = Math.max(3.2, s * 0.11);
          ctx.fillStyle = DARK.bg; ctx.fillRect(px - q, py - q, q * 2, q * 2);
          ctx.strokeStyle = DARK.bright; ctx.lineWidth = Math.max(1.2, s * 0.032);
          ctx.strokeRect(px - q, py - q, q * 2, q * 2);
          ctx.fillStyle = DARK.amber; ctx.fillRect(px - 1.2, py - 1.2, 2.4, 2.4);
        }
        const trackColors = [DARK.amber, DARK.bright, DARK.bright, DARK.amber, DARK.bright];
        const n = reduceMotion ? 2 : Math.min(5, window.innerWidth < 500 ? 3 : 5);
        for (let i = 0; i < n; i++) {
          const base = i / n + (reduceMotion ? 0 : now * 0.00003);
          for (let k = 4; k >= 1; k--) {
            const p = samplePath(path, base - k * 0.014);
            ctx.fillStyle = trackColors[i % trackColors.length];
            ctx.globalAlpha = 0.3 * (1 - k / 5);
            ctx.beginPath(); ctx.arc(ox + p.x * s, oy + p.z * s, Math.max(1.2, s * 0.032), 0, Math.PI * 2); ctx.fill();
          }
          ctx.globalAlpha = 1;
          const p = samplePath(path, base);
          const px = ox + p.x * s, py = oy + p.z * s;
          ctx.save();
          ctx.shadowColor = trackColors[i % trackColors.length]; ctx.shadowBlur = reduceMotion ? 0 : 10;
          ctx.fillStyle = trackColors[i % trackColors.length];
          ctx.beginPath(); ctx.arc(px, py, Math.max(2.6, s * 0.085), 0, Math.PI * 2); ctx.fill();
          ctx.restore();
          ctx.strokeStyle = trackColors[i % trackColors.length];
          ctx.globalAlpha = 0.45; ctx.lineWidth = 1;
          ctx.beginPath(); ctx.arc(px, py, Math.max(5, s * 0.17), 0, Math.PI * 2); ctx.stroke();
          ctx.globalAlpha = 1;
          if (state.layers.tags && i < (s < 26 ? 1 : 3)) {
            const up = i % 2 === 0;
            const ty = py + (up ? -14 - i * 2 : 16 + i * 2);
            const tx = px + 14;
            ctx.strokeStyle = "rgba(185,255,217,.5)"; ctx.lineWidth = 1;
            ctx.beginPath(); ctx.moveTo(px + 4, py); ctx.lineTo(tx - 3, ty); ctx.lineTo(tx + 36, ty); ctx.stroke();
            ctx.fillStyle = i === 0 ? DARK.amber : DARK.bright;
            ctx.font = '600 ' + Math.max(8, Math.min(10, s * 0.25)) + 'px "IBM Plex Mono", monospace';
            ctx.textAlign = "left"; ctx.textBaseline = "bottom";
            ctx.fillText("D0" + (i + 1), tx, ty - 2);
            ctx.fillStyle = "rgba(135,199,163,.8)";
            ctx.font = '400 ' + Math.max(7, Math.min(9, s * 0.21)) + 'px "IBM Plex Mono", monospace';
            ctx.fillText(["120 / 04", "110 / 05", "090 / 06"][i], tx + 13, ty - 2);
          }
        }
      }
      {
        const px = ox + state.start.x * s, py = oy + state.start.z * s;
        ctx.strokeStyle = DARK.ink; ctx.lineWidth = 1.6;
        ctx.strokeRect(px - s * 0.12, py - s * 0.12, s * 0.24, s * 0.24);
        ctx.fillStyle = DARK.ink;
        ctx.fillRect(px - s * 0.035, py - s * 0.035, s * 0.07, s * 0.07);
        ctx.strokeStyle = "rgba(125,243,180,.55)"; ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(px - 12, py + 14); ctx.lineTo(px - 26, py + 14); ctx.stroke();
        ctx.fillStyle = "rgba(185,255,217,.75)";
        ctx.font = '500 ' + Math.max(7, Math.min(9, s * 0.22)) + 'px "IBM Plex Mono", monospace';
        ctx.textAlign = "right"; ctx.textBaseline = "top";
        ctx.fillText("DEP", px - 12, py + 16);
      }
      {
        const px = ox + state.goal.x * s, py = oy + state.goal.z * s;
        const pulse = reduceMotion ? 0.5 : (Math.sin(now * 0.004) + 1) / 2;
        ctx.strokeStyle = DARK.amber; ctx.globalAlpha = 0.3 + pulse * 0.3;
        ctx.beginPath(); ctx.arc(px, py, s * (0.48 + pulse * 0.12), 0, Math.PI * 2); ctx.stroke();
        ctx.globalAlpha = 1;
        drawReticle(ctx, px, py, s * 0.21, now, DARK.amber);
        ctx.fillStyle = "rgba(255,194,74,.8)";
        ctx.font = '500 ' + Math.max(7, Math.min(9, s * 0.22)) + 'px "IBM Plex Mono", monospace';
        ctx.textAlign = "left"; ctx.textBaseline = "bottom";
        ctx.fillText("FIX", px + s * 0.34, py - s * 0.26);
      }
      if (state.hover) {
        const px = ox + Math.max(0, Math.min(COLS, state.hover.x)) * s;
        const py = oy + Math.max(0, Math.min(ROWS, state.hover.z)) * s;
        ctx.strokeStyle = DARK.ink; ctx.globalAlpha = 0.45; ctx.lineWidth = 1;
        ctx.setLineDash([3, 5]);
        ctx.beginPath();
        ctx.moveTo(ox, py); ctx.lineTo(ox + COLS * s, py);
        ctx.moveTo(px, oy); ctx.lineTo(px, oy + ROWS * s);
        ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
      }
      drawBrackets(ctx, m, DARK.dim);
      const sy = Math.min(h - 10, oy + ROWS * s + 14);
      ctx.strokeStyle = "rgba(125,243,180,.55)"; ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(ox, sy); ctx.lineTo(ox + s * 2, sy);
      ctx.moveTo(ox, sy - 3); ctx.lineTo(ox, sy + 3);
      ctx.moveTo(ox + s, sy - 2); ctx.lineTo(ox + s, sy + 2);
      ctx.moveTo(ox + s * 2, sy - 3); ctx.lineTo(ox + s * 2, sy + 3);
      ctx.stroke();
      ctx.fillStyle = "rgba(125,243,180,.55)";
      ctx.font = '500 ' + Math.max(7, Math.min(9, s * 0.21)) + 'px "IBM Plex Mono", monospace';
      ctx.textAlign = "left"; ctx.textBaseline = "bottom";
      ctx.fillText("2 NM", ox + s * 2 + 6, sy + 3);
      if (state.error) {
        ctx.fillStyle = DARK.amber;
        ctx.font = '500 11px "IBM Plex Mono", monospace';
        ctx.textAlign = "center"; ctx.textBaseline = "middle";
        ctx.fillText(state.error, w / 2, h / 2);
      }
      return;
    }
    // Light paper plate
    ctx.fillStyle = LIGHT.bg; ctx.fillRect(0, 0, w, h);
    drawGridCells(ctx, m);
    drawStonesLight(ctx, m, state.blockedSet);
    drawCorridor(ctx, m, route, LIGHT.corridor, null);
    drawGridCells(ctx, m);
    if (route && route.path && route.path.length > 1) {
      const path = route.path;
      const trace = function () {
        ctx.beginPath();
        ctx.moveTo(ox + path[0][0] * s, oy + path[0][1] * s);
        for (let i = 1; i < path.length; i++) ctx.lineTo(ox + path[i][0] * s, oy + path[i][1] * s);
      };
      ctx.save();
      ctx.lineJoin = "round"; ctx.lineCap = "round";
      ctx.strokeStyle = LIGHT.trail; ctx.lineWidth = Math.max(3.8, s * 0.14);
      trace(); ctx.stroke();
      ctx.restore();
      for (let i = 0; i < 46; i++) {
        const p = samplePath(path, i / 46);
        const seed = (i * 9301 + 49297) % 233280 / 233280;
        const ly = (seed - 0.5) * s * 0.11;
        ctx.fillStyle = LIGHT.stipple; ctx.globalAlpha = 0.5;
        ctx.beginPath();
        ctx.arc(ox + p.x * s - Math.sin(p.ang) * ly, oy + p.z * s + Math.cos(p.ang) * ly, Math.max(0.7, s * 0.018), 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.globalAlpha = 1;
      ctx.save();
      ctx.lineJoin = "round"; ctx.lineCap = "round";
      ctx.strokeStyle = LIGHT.fluoro; ctx.lineWidth = Math.max(2.6, s * 0.1);
      trace(); ctx.stroke();
      ctx.restore();
      ctx.save();
      ctx.strokeStyle = LIGHT.ink; ctx.globalAlpha = 0.72;
      ctx.lineWidth = Math.max(1.1, s * 0.028);
      ctx.setLineDash([Math.max(2, s * 0.06), Math.max(4, s * 0.14)]);
      trace(); ctx.stroke();
      ctx.restore();
      for (let i = 1; i < path.length - 1; i++) {
        const px = ox + path[i][0] * s, py = oy + path[i][1] * s;
        ctx.fillStyle = LIGHT.red;
        ctx.beginPath(); ctx.arc(px, py, Math.max(2.8, s * 0.075), 0, Math.PI * 2); ctx.fill();
        ctx.strokeStyle = LIGHT.ink; ctx.lineWidth = Math.max(1, s * 0.025); ctx.stroke();
        ctx.fillStyle = "rgba(255,255,255,.5)";
        ctx.beginPath(); ctx.arc(px - s * 0.02, py - s * 0.02, Math.max(0.6, s * 0.017), 0, Math.PI * 2); ctx.fill();
      }
      const n = reduceMotion ? 2 : Math.min(5, window.innerWidth < 500 ? 3 : 5);
      for (let i = 0; i < n; i++) {
        const t = i / n + (reduceMotion ? 0 : now * 0.00003);
        const p = samplePath(path, t);
        const phase = reduceMotion ? 0 : now * 0.02 + i * 1.7;
        drawAnt(ctx, ox + p.x * s, oy + p.z * s, p.ang, Math.max(6.2, s * 0.19), LIGHT.ink, LIGHT.bg, phase);
      }
    }
    {
      const px = ox + state.start.x * s, py = oy + state.start.z * s;
      ctx.fillStyle = LIGHT.ink;
      ctx.beginPath(); ctx.arc(px, py, Math.max(5, s * 0.15), 0, Math.PI * 2); ctx.fill();
      ctx.strokeStyle = LIGHT.ink; ctx.globalAlpha = 0.55; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.arc(px, py, Math.max(8, s * 0.24), 0, Math.PI * 2); ctx.stroke();
      ctx.globalAlpha = 1;
      ctx.fillStyle = LIGHT.bg;
      ctx.beginPath(); ctx.arc(px, py, Math.max(2.2, s * 0.065), 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = LIGHT.ink2;
      ctx.font = '400 ' + Math.max(7, Math.min(9, s * 0.2)) + 'px "Courier Prime", monospace';
      ctx.textAlign = "left"; ctx.textBaseline = "bottom";
      ctx.fillText("nest", px + s * 0.28, py - s * 0.24);
    }
    {
      const px = ox + state.goal.x * s, py = oy + state.goal.z * s;
      const pulse = reduceMotion ? 0.5 : (Math.sin(now * 0.004) + 1) / 2;
      drawSugar(ctx, px, py, Math.max(4.6, s * 0.14), pulse);
    }
    if (state.hover) {
      const px = ox + Math.max(0, Math.min(COLS, state.hover.x)) * s;
      const py = oy + Math.max(0, Math.min(ROWS, state.hover.z)) * s;
      ctx.strokeStyle = LIGHT.ink; ctx.globalAlpha = 0.35; ctx.lineWidth = 1;
      ctx.setLineDash([3, 5]);
      ctx.beginPath();
      ctx.moveTo(ox, py); ctx.lineTo(ox + COLS * s, py);
      ctx.moveTo(px, oy); ctx.lineTo(px, oy + ROWS * s);
      ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
    }
    ctx.strokeStyle = LIGHT.ink; ctx.lineWidth = 1.5;
    ctx.strokeRect(ox + 0.5, oy + 0.5, COLS * s - 1, ROWS * s - 1);
    drawRegMarks(ctx, m);
    if (state.error) {
      ctx.fillStyle = LIGHT.red;
      ctx.font = '700 11px "Courier Prime", monospace';
      ctx.textAlign = "center"; ctx.textBaseline = "middle";
      ctx.fillText(state.error, w / 2, h / 2);
    }
  }


  window.MoonpathDemoPrimitives = {
    CROWD_STONES: CROWD_STONES,
    COLS: COLS,
    ROWS: ROWS,
    START: START,
    PRESETS: PRESETS,
    DEFAULT_GOAL: DEFAULT_GOAL,
    reduceMotion: reduceMotion,
    LIGHT: LIGHT,
    DARK: DARK,
    fitCanvas: fitCanvas,
    mapRect: mapRect,
    blockedSetOf: blockedSetOf,
    nearestWalkable: nearestWalkable,
    pathLength: pathLength,
    samplePath: samplePath,
    setReadout: setReadout,
    drawAnt: drawAnt,
    drawSugar: drawSugar,
    drawRegMarks: drawRegMarks,
    drawGridCells: drawGridCells,
    drawStonesLight: drawStonesLight,
    drawReticle: drawReticle,
    drawRadarBase: drawRadarBase,
    drawHazardDark: drawHazardDark,
    tracePoly: tracePoly,
    drawCorridor: drawCorridor,
    drawBrackets: drawBrackets,
    drawFieldOn: drawFieldOn,
  };
})();
