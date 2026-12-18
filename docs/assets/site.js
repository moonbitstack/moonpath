(function () {
  "use strict";

  const root = document.documentElement;
  const KEY_THEME = "moonpath:theme";
  const KEY_TZ = "moonpath:tz";
  const KEY_LANG = "moonpath:lang";
  const store = {
    get(key) {
      try { return sessionStorage.getItem(key); } catch (err) { return null; }
    },
    set(key, value) {
      try { sessionStorage.setItem(key, value); } catch (err) { /* storage may be unavailable */ }
    },
  };

  const media = window.matchMedia ? window.matchMedia("(prefers-color-scheme: dark)") : null;
  const defaultZone = function () {
    try { return Intl.DateTimeFormat().resolvedOptions().timeZone || "UTC"; } catch (err) { return "UTC"; }
  };
  const validZone = function (zone) {
    if (!zone) return false;
    try {
      new Intl.DateTimeFormat("en-GB", { timeZone: zone, hour: "2-digit" }).format(new Date());
      return true;
    } catch (err) {
      return false;
    }
  };

  let state = {
    theme: store.get(KEY_THEME) || "system",
    tz: store.get(KEY_TZ) || defaultZone(),
  };
  if (["system", "light", "dark", "scheduled"].indexOf(state.theme) < 0) state.theme = "system";
  if (!validZone(state.tz)) state.tz = defaultZone();
  let resolvedTheme = "light";
  let scheduledTimer = 0;

  const isScheduledDark = function (tz) {
    try {
      const parts = new Intl.DateTimeFormat("en-GB", {
        timeZone: tz,
        hour: "2-digit",
        hour12: false,
      }).formatToParts(new Date());
      const hour = Number((parts.find(function (p) { return p.type === "hour"; }) || {}).value || "12");
      return hour < 7 || hour >= 19;
    } catch (err) {
      const hour = new Date().getHours();
      return hour < 7 || hour >= 19;
    }
  };
  const resolveTheme = function () {
    if (state.theme === "light") return "light";
    if (state.theme === "dark") return "dark";
    if (state.theme === "scheduled") return isScheduledDark(state.tz) ? "dark" : "light";
    return media && media.matches ? "dark" : "light";
  };
  const applyTheme = function () {
    resolvedTheme = resolveTheme();
    root.setAttribute("data-theme", resolvedTheme);
    root.dataset.themeChoice = state.theme;
    document.querySelectorAll("[data-theme-opt]").forEach(function (btn) {
      btn.setAttribute("aria-checked", String(btn.getAttribute("data-theme-opt") === state.theme));
    });
    if (window.clearInterval) {
      if (scheduledTimer) {
        window.clearInterval(scheduledTimer);
        scheduledTimer = 0;
      }
      if (state.theme === "scheduled") {
        scheduledTimer = window.setInterval(applyTheme, 30000);
      }
    }
    document.dispatchEvent(new CustomEvent("moonpath:theme", { detail: { theme: resolvedTheme, choice: state.theme } }));
  };
  // Apply the attribute before first paint; DOM wiring waits for DOMContentLoaded.
  root.setAttribute("data-theme", resolveTheme());

  /* ---------------- language ---------------- */
  const zhPattern = /^zh/i;
  const detectLang = function () {
    const saved = store.get(KEY_LANG);
    if (saved === "zh" || saved === "en") return saved;
    const list = navigator.languages && navigator.languages.length ? navigator.languages : [navigator.language || "en"];
    return zhPattern.test(list[0] || "en") ? "zh" : "en";
  };
  let currentLang = "en";
  const applyLang = function (lang) {
    currentLang = lang;
    root.setAttribute("lang", lang === "zh" ? "zh-CN" : "en");
    document.querySelectorAll("[data-zh]").forEach(function (el) {
      if (!("en" in el.dataset)) el.dataset.en = el.innerHTML;
      el.innerHTML = lang === "zh" ? el.dataset.zh : el.dataset.en;
    });
    const attrPairs = [
      ["data-zh-aria-label", "aria-label", "enAriaLabel"],
      ["data-zh-placeholder", "placeholder", "enPlaceholder"],
      ["data-zh-title", "title", "enTitle"],
    ];
    attrPairs.forEach(function (pair) {
      document.querySelectorAll("[" + pair[0] + "]").forEach(function (el) {
        if (!(pair[2] in el.dataset)) el.dataset[pair[2]] = el.getAttribute(pair[1]) || "";
        el.setAttribute(pair[1], lang === "zh" ? el.getAttribute(pair[0]) : el.dataset[pair[2]]);
      });
    });
    document.querySelectorAll("[data-lang-set]").forEach(function (btn) {
      btn.setAttribute("aria-pressed", String(btn.getAttribute("data-lang-set") === lang));
    });
    document.dispatchEvent(new CustomEvent("moonpath:lang", { detail: { lang: lang } }));
  };

  /* ---------------- engine bundle ---------------- */
  let enginePromise = null;
  const loadEngine = function () {
    if (!enginePromise) {
      enginePromise = import(new URL("engine/moonpath.js", document.baseURI).href).then(function (mod) {
        document.dispatchEvent(new CustomEvent("moonpath:engine", { detail: { ok: true } }));
        return mod;
      }).catch(function (err) {
        enginePromise = null;
        document.dispatchEvent(new CustomEvent("moonpath:engine", { detail: { ok: false, error: String(err) } }));
        throw err;
      });
    }
    return enginePromise;
  };
  window.MoonpathSite = {
    store: store,
    loadEngine: loadEngine,
    resolvedTheme: function () { return resolvedTheme; },
    currentLang: function () { return currentLang; },
    applyThemeChoice: function (choice) {
      state.theme = ["system", "light", "dark", "scheduled"].indexOf(choice) >= 0 ? choice : "system";
      store.set(KEY_THEME, state.theme);
      applyTheme();
    },
  };

  const init = function () {
    /* ---------- theme panel ---------- */
    const themeBtn = document.getElementById("theme-button");
    const themePanel = document.getElementById("theme-panel");
    const closePanel = function () {
      if (!themePanel) return;
      themePanel.hidden = true;
      if (themeBtn) themeBtn.setAttribute("aria-expanded", "false");
      const tzList = document.getElementById("tz-list");
      if (tzList) tzList.hidden = true;
    };
    if (themeBtn && themePanel) {
      themeBtn.addEventListener("click", function (ev) {
        ev.stopPropagation();
        const open = themePanel.hidden;
        themePanel.hidden = !open;
        themeBtn.setAttribute("aria-expanded", String(open));
      });
      themePanel.addEventListener("click", function (ev) { ev.stopPropagation(); });
      document.addEventListener("click", closePanel);
      document.addEventListener("keydown", function (ev) {
        if (ev.key === "Escape") closePanel();
      });
      document.querySelectorAll("[data-theme-opt]").forEach(function (btn) {
        btn.addEventListener("click", function () {
          state.theme = btn.getAttribute("data-theme-opt");
          store.set(KEY_THEME, state.theme);
          applyTheme();
          closePanel();
        });
      });
    }

    /* ---------- timezone picker ---------- */
    const tzInput = document.getElementById("tz-input");
    const tzList = document.getElementById("tz-list");
    let allZones = ["UTC"];
    try {
      if (Intl.supportedValuesOf) {
        allZones = ["UTC"].concat(Intl.supportedValuesOf("timeZone"));
      }
    } catch (err) { /* fall back to UTC */ }
    let zoneMatches = [];
    const renderZones = function (query) {
      if (!tzList) return;
      const q = String(query || "").trim().toLowerCase();
      if (!q) { tzList.hidden = true; tzList.innerHTML = ""; return; }
      zoneMatches = allZones.filter(function (z) { return z.toLowerCase().indexOf(q) >= 0; }).slice(0, 40);
      tzList.innerHTML = zoneMatches.map(function (z) {
        return '<li role="option" data-zone="' + z + '" aria-selected="' + (z === state.tz) + '">' + z + "</li>";
      }).join("");
      tzList.hidden = zoneMatches.length === 0;
      if (tzInput) tzInput.setAttribute("aria-expanded", String(!tzList.hidden));
    };
    const chooseZone = function (zone) {
      if (!validZone(zone)) return false;
      state.tz = zone;
      store.set(KEY_TZ, zone);
      if (tzInput) tzInput.value = zone;
      if (tzList) tzList.hidden = true;
      applyTheme();
      return true;
    };
    if (tzInput) {
      tzInput.value = state.tz;
      tzInput.addEventListener("focus", function () { renderZones(tzInput.value); });
      tzInput.addEventListener("input", function () { renderZones(tzInput.value); });
      tzInput.addEventListener("keydown", function (ev) {
        if (ev.key === "Enter") {
          const value = tzInput.value.trim();
          if (chooseZone(value) || (zoneMatches.length && chooseZone(zoneMatches[0]))) {
            ev.preventDefault();
            if (tzList) tzList.hidden = true;
          }
        } else if (ev.key === "Escape") {
          if (tzList) tzList.hidden = true;
        }
      });
      tzInput.addEventListener("blur", function () {
        window.setTimeout(function () {
          if (tzList) tzList.hidden = true;
          if (validZone(tzInput.value.trim())) chooseZone(tzInput.value.trim());
          else tzInput.value = state.tz;
        }, 160);
      });
    }
    if (tzList) {
      tzList.addEventListener("mousedown", function (ev) {
        const li = ev.target && ev.target.closest ? ev.target.closest("[data-zone]") : null;
        if (li) {
          ev.preventDefault();
          chooseZone(li.getAttribute("data-zone"));
        }
      });
    }

    /* ---------- language buttons ---------- */
    document.querySelectorAll("[data-lang-set]").forEach(function (btn) {
      btn.addEventListener("click", function () {
        const lang = btn.getAttribute("data-lang-set");
        store.set(KEY_LANG, lang);
        applyLang(lang);
      });
    });
    applyLang(detectLang());

    /* ---------- UTC clock ---------- */
    const clockEl = document.getElementById("utc-clock");
    if (clockEl) {
      const tick = function () {
        const d = new Date();
        const p = function (n) { return String(n).padStart(2, "0"); };
        clockEl.textContent = p(d.getUTCHours()) + ":" + p(d.getUTCMinutes()) + ":" + p(d.getUTCSeconds());
      };
      tick();
      window.setInterval(tick, 1000);
    }

    /* ---------- overlay page scrollbar ---------- */
    const pagebar = document.createElement("div");
    pagebar.className = "pagebar";
    pagebar.setAttribute("aria-hidden", "true");
    const rail = document.createElement("div");
    rail.className = "pagebar__rail";
    const thumb = document.createElement("div");
    thumb.className = "pagebar__thumb";
    pagebar.appendChild(rail);
    pagebar.appendChild(thumb);
    document.body.appendChild(pagebar);
    let dragState = null;
    const metrics = function () {
      const doc = document.documentElement;
      const view = window.innerHeight;
      const scrollH = Math.max(doc.scrollHeight, document.body ? document.body.scrollHeight : 0);
      const max = Math.max(0, scrollH - view);
      const track = Math.max(0, view - 20);
      const thumbH = Math.max(36, Math.min(track, track * (view / Math.max(view, scrollH))));
      return { max: max, track: track, thumbH: thumbH, y: window.scrollY || window.pageYOffset || 0 };
    };
    const updateBar = function () {
      const m = metrics();
      if (m.max <= 1 || m.track <= m.thumbH) {
        pagebar.classList.remove("is-visible");
        return;
      }
      const offset = 10 + (Math.min(m.y, m.max) / m.max) * (m.track - m.thumbH);
      thumb.style.height = m.thumbH + "px";
      thumb.style.transform = "translateY(" + offset.toFixed(2) + "px)";
      pagebar.classList.add("is-visible");
    };
    const markScroll = function () {
      const y = window.scrollY || window.pageYOffset || 0;
      root.classList.toggle("at-top", y <= 2);
      const header = document.querySelector(".masthead");
      if (header) header.classList.toggle("is-stuck", y > 26);
      updateBar();
    };
    window.addEventListener("scroll", markScroll, { passive: true });
    window.addEventListener("resize", markScroll, { passive: true });
    window.addEventListener("load", markScroll, { passive: true });
    if (window.ResizeObserver) {
      try { new ResizeObserver(updateBar).observe(document.body); } catch (err) { /* ignore */ }
    }
    thumb.addEventListener("pointerdown", function (ev) {
      const m = metrics();
      if (m.max <= 1 || m.track <= m.thumbH) return;
      dragState = {
        pointerId: ev.pointerId,
        startY: ev.clientY,
        startScroll: m.y,
        ratio: m.max / (m.track - m.thumbH),
      };
      try { thumb.setPointerCapture(ev.pointerId); } catch (err) { /* ignore */ }
      thumb.classList.add("is-dragging");
      ev.preventDefault();
    });
    thumb.addEventListener("pointermove", function (ev) {
      if (!dragState || ev.pointerId !== dragState.pointerId) return;
      const m = metrics();
      const next = dragState.startScroll + (ev.clientY - dragState.startY) * dragState.ratio;
      window.scrollTo(0, Math.max(0, Math.min(m.max, next)));
    });
    const endDrag = function (ev) {
      if (!dragState || ev.pointerId !== dragState.pointerId) return;
      dragState = null;
      thumb.classList.remove("is-dragging");
    };
    thumb.addEventListener("pointerup", endDrag);
    thumb.addEventListener("pointercancel", endDrag);
    markScroll();

    /* ---------- selection, drag and Ctrl+A guards ---------- */
    document.addEventListener("dragstart", function (ev) {
      const t = ev.target;
      if (t && t.closest && t.closest("img, svg, canvas, a")) ev.preventDefault();
    });
    document.addEventListener("keydown", function (ev) {
      const isSelectAll = (ev.ctrlKey || ev.metaKey) && !ev.altKey && ev.key.toLowerCase() === "a";
      if (!isSelectAll) return;
      const active = document.activeElement;
      const tag = active && active.tagName ? active.tagName.toLowerCase() : "";
      if (tag === "input" || tag === "textarea") return;
      const pre = active && active.closest ? active.closest("pre") : null;
      if (pre) {
        const range = document.createRange();
        range.selectNodeContents(pre);
        const sel = window.getSelection();
        if (sel) {
          sel.removeAllRanges();
          sel.addRange(range);
        }
      }
      ev.preventDefault();
    });

    /* ---------- copy buttons ---------- */
    document.querySelectorAll("[data-copy-target]").forEach(function (btn) {
      btn.addEventListener("click", async function () {
        const target = document.querySelector(btn.getAttribute("data-copy-target"));
        if (!target) return;
        const text = target.innerText;
        let ok = false;
        try {
          await navigator.clipboard.writeText(text);
          ok = true;
        } catch (err) {
          const area = document.createElement("textarea");
          area.value = text;
          area.setAttribute("readonly", "");
          area.style.position = "fixed";
          area.style.opacity = "0";
          document.body.appendChild(area);
          area.select();
          try { ok = document.execCommand("copy"); } catch (copyErr) { ok = false; }
          area.remove();
        }
        const zh = currentLang === "zh";
        const old = btn.textContent;
        btn.textContent = ok ? (zh ? "已复制" : "Copied") : (zh ? "请选中代码" : "Select code");
        window.setTimeout(function () { btn.textContent = old; }, 1400);
      });
    });

    /* ---------- MoonBit syntax highlighting for static listings ---------- */
    const escapeHtml = function (s) {
      return s.replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;");
    };
    const KEYWORDS = "let|fn|pub|priv|test|if|else|for|in|match|guard|try|catch|raise|type|struct|enum|trait|impl|return|true|false|async|mut|extern|suberror|using";
    const TOKEN = new RegExp("(\\/\\/[^\\n]*)|(\"(?:\\\\.|[^\"\\\\])*\")|\\b(" + KEYWORDS + ")\\b|\\b(\\d+(?:\\.\\d+)?)\\b", "g");
    document.querySelectorAll("pre[data-lang='mbt']").forEach(function (pre) {
      if (pre.dataset.highlighted === "1") return;
      const source = pre.textContent;
      let out = "";
      let last = 0;
      TOKEN.lastIndex = 0;
      let m;
      while ((m = TOKEN.exec(source)) !== null) {
        if (m.index > last) out += escapeHtml(source.slice(last, m.index));
        if (m[1]) out += '<span class="tok-cm">' + escapeHtml(m[1]) + "</span>";
        else if (m[2]) out += '<span class="tok-str">' + escapeHtml(m[2]) + "</span>";
        else if (m[3]) out += '<span class="tok-kw">' + escapeHtml(m[3]) + "</span>";
        else out += '<span class="tok-num">' + escapeHtml(m[4]) + "</span>";
        last = m.index + m[0].length;
      }
      if (last < source.length) out += escapeHtml(source.slice(last));
      pre.innerHTML = out;
      pre.dataset.highlighted = "1";
    });

    if (media && media.addEventListener) {
      media.addEventListener("change", function () {
        if (state.theme === "system") applyTheme();
      });
    }
    applyTheme();
  };

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", init);
  } else {
    init();
  }
})();
