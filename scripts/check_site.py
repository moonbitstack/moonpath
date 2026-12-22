#!/usr/bin/env python3
"""Static and artifact checks for the moonpath documentation site.

Usage: python3 scripts/check_site.py [--engine docs/engine/moonpath.js]
"""

import argparse
import html
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DOCS = ROOT / "docs"
PAGES = ["index.html", "guide.html", "playground.html", "api.html"]
PACKAGES = ["moonpath", "spec", "build", "query", "crowd", "octree", "laws"]
problems = []


def check(condition, message):
    if not condition:
        problems.append(message)


def read(path):
    return Path(path).read_text(encoding="utf-8")


def strip_tags(text):
    return html.unescape(re.sub(r"<[^>]+>", "", text))


def normalize(text):
    return re.sub(r"\s+", " ", text).strip()


def braced_range(text, start):
    depth = 0
    i = start
    while i < len(text):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return start, i + 1
        i += 1
    return start, len(text)


def check_css():
    css = "\n".join(read(DOCS / "assets" / name) for name in ("base.css", "pages.css", "layout.css"))
    check("::-webkit-scrollbar" in css, "theme.css: missing custom webkit scrollbar rules")
    check("scrollbar-width" in css and "scrollbar-color" in css, "theme.css: missing standard scrollbar fallback")
    guard = re.search(r"@supports\s+not\s+selector\(::-webkit-scrollbar\)\s*\{", css)
    check(bool(guard), "theme.css: standard scrollbar props need an @supports not selector(::-webkit-scrollbar) block")
    if guard:
        start, end = braced_range(css, guard.start())
        for prop in ("scrollbar-width", "scrollbar-color"):
            for m in re.finditer(prop + r"\s*:", css):
                check(start <= m.start() < end, f"theme.css: {prop} used outside the @supports not guard at offset {m.start()}")
    check("@supports selector(::-webkit-scrollbar)" in css, "theme.css: missing @supports selector(::-webkit-scrollbar) block")
    for token in ("user-select: none", "user-select: text", "font-variant-ligatures: no-contextual", "-webkit-user-drag: none"):
        check(token in css, f"theme.css: missing rule `{token}`")
    check("prefers-reduced-motion" in css, "theme.css: missing prefers-reduced-motion handling")
    check("data-theme=\"dark\"" in css or 'data-theme="dark"' in css, "theme.css: missing dark theme token block")
    check(".only-dark" in css and ".only-light" in css, "theme.css: missing dual-theme content switches")
    for selector, body in re.findall(r"([^{}]+)\{([^{}]*)\}", css):
        has_side = ("border-left:" in body or "border-top:" in body or "border-left-color:" in body or "border-top-color:" in body)
        if has_side and "border-radius" in body:
            problems.append(f"theme.css: single-side colour bar combined with border-radius in `{selector.strip()[:70]}`")


def check_logo():
    path = DOCS / "assets" / "logo.svg"
    check(path.exists(), "docs/assets/logo.svg missing")
    if not path.exists():
        return
    svg = read(path)
    check(svg.lstrip().startswith("<svg") or svg.lstrip().startswith("<?xml"), "logo.svg: unexpected root")
    check('xmlns="http://www.w3.org/2000/svg"' in svg, "logo.svg: missing SVG namespace")
    check("<rect" not in svg, "logo.svg: the mark must not sit inside a rectangle container")
    check(svg.count("C") >= 3, "logo.svg: expected smooth cubic curve segments")
    check("linearGradient" in svg and "circle" in svg, "logo.svg: expected gradient trail and circular accents")
    check("url(#mp-trail)" in svg and svg.count("stroke=\"#f8f4e8\" stroke-width=\"3.8\"") == 1, "logo.svg: only the first link fades from green; the other links stay plain cream")
    check("brightness(0) invert(1)" not in read(DOCS / "assets" / "base.css"), "base.css: the dark header must keep the logo colours, not invert it to a white silhouette")


def check_common_page(name):
    path = DOCS / name
    check(path.exists(), f"docs/{name} missing")
    if not path.exists():
        return
    text = read(path)
    check('<html lang="en"' in text, f"{name}: static HTML must default to <html lang=\"en\">")
    check('name="viewport"' in text, f"{name}: missing viewport meta")
    icon = re.search(r'<link rel="icon" href="([^"]+)"', text)
    check(icon is not None and "data:image/svg+xml," in (icon.group(1) if icon else ""), f"{name}: missing favicon data URI")
    if icon:
        href = icon.group(1)
        check("xmlns='http://www.w3.org/2000/svg'" in href, f"{name}: favicon data URI must carry single-quoted xmlns")
        check('"' not in href, f"{name}: favicon data URI must not use double quotes internally")
    check("assets/logo.svg" in text, f"{name}: header logo is not wired to assets/logo.svg")
    check(text.count('href="https://github.com/moonbitstack/moonpath"') >= 2, f"{name}: expected Repository / GitHub links at top and bottom")
    for href in ("./index.html", "./guide.html", "./api.html", "./playground.html"):
        check(href in text, f"{name}: missing navigation target {href}")
    check(text.count('aria-current="page"') == 1, f"{name}: expected exactly one current-page nav marker")
    check(text.count('data-theme-opt=') == 4, f"{name}: expected four theme options")
    for opt in ("system", "light", "dark", "scheduled"):
        check(f'data-theme-opt="{opt}"' in text, f"{name}: missing theme option {opt}")
    check('id="tz-input"' in text and 'id="tz-list"' in text, f"{name}: missing IANA timezone picker")
    check('data-lang-set="en"' in text and 'data-lang-set="zh"' in text, f"{name}: missing language switch")
    check("assets/base.css" in text and "assets/site.js" in text, f"{name}: missing shared assets")
    check("<!--gen:version-->" in text, f"{name}: missing generated version marker")
    emoji = re.findall(r"[\U0001F300-\U0001FAFF\u2600-\u27BF]", text)
    check(not emoji, f"{name}: unexpected emoji characters {emoji[:3]}")
    for m in re.finditer(r'(?:href|src)="([^"#][^"]*)"', text):
        target = m.group(1)
        if re.match(r"^(https?:|mailto:|data:|javascript:)", target):
            continue
        base = target.split("#")[0].split("?")[0]
        if not base:
            continue
        resolved = (DOCS / base).resolve()
        check(resolved.exists(), f"{name}: broken local reference {target}")


def check_assets_js():
    js = read(DOCS / "assets" / "site.js")
    for token in ("navigator.languages", "navigator.language", "sessionStorage", "moonpath:theme", "moonpath:lang",
                  "moonpath:tz", "Intl.DateTimeFormat", "timeZone", "prefers-color-scheme", "scheduled",
                  "at-top", "dragstart", "keydown", "navigator.clipboard", "hour < 7 || hour >= 19",
                  "engine/moonpath.js", "data-theme-opt", "data-lang-set", "ResizeObserver"):
        check(token in js, f"site.js: missing behaviour token {token}")
    demo = read(DOCS / "assets" / "demo.js")
    prims = read(DOCS / "assets" / "demo-primitives.js")
    for token in ("moonpath_route", "moonpath_crowd_step", "loadEngine", "moonpath:theme", "requestAnimationFrame"):
        check(token in demo, f"demo.js: missing engine or canvas token {token}")
    check("moonpath_route" not in prims and "moonpath_crowd_step" not in prims, "demo-primitives.js: engine calls belong in demo.js")
    check("CROWD_STONES" in prims and "drawStonesLight" in prims and "drawHazardDark" in prims, "demo-primitives.js: missing colony stones preset or stone renderer")
    check("CROWD_STONES" in demo and "state.obstacles" in demo and "drawStonesLight(ctx, m, state.blockedSet)" in demo and "drawHazardDark(ctx, m, state.blockedSet)" in demo, "demo.js: colony plate must draw its stones and pass them to the engine")
    check("astar" not in (demo + prims).lower() and "funnel" not in (demo + prims).lower(), "demo: pathfinding logic must live in the compiled engine")
    check('new URL("engine/moonpath.js"' not in demo + prims, "demo: engine URL must be resolved by site.js")
    api_js = read(DOCS / "assets" / "api.js")
    check("api-search" in api_js and ".api-item" in api_js, "api.js: missing search filter")
    check("moonpath:lang" in api_js, "api.js: search count should follow the language switch")


def check_pages_content():
    index = read(DOCS / "index.html")
    guide = read(DOCS / "guide.html")
    playground = read(DOCS / "playground.html")
    api = read(DOCS / "api.html")
    check('id="field-canvas"' in index and 'id="crowd-canvas"' in index, "index.html: missing live field or crowd plate")
    check('data-demo="field"' in index and 'data-demo="crowd"' in index, "index.html: missing engine-backed demo canvases")
    check(index.count("only-light") >= 20 and index.count("only-dark") >= 20, "index.html: expected both light and dark art direction blocks")
    check("Field record 01" in index and "Flight plan 01" in index, "index.html: missing dual code bar labels")
    check('data-lang="mbt"' in index, "index.html: missing MoonBit listing")
    check(guide.count('data-lang="mbt"') >= 6, f"guide.html: expected at least 6 MoonBit listings, found {guide.count('data-lang=\"mbt\"')}")
    check(guide.count('class="output-block"') >= 5, "guide.html: every step needs an actual output block")
    check(guide.count('class="callout"') >= 4, "guide.html: missing explanatory callouts")
    check('id="step-install"' in guide and 'id="step-laws"' in guide, "guide.html: missing guide sections")
    check(playground.count('data-demo="field"') == 1 and playground.count('data-demo="crowd"') == 1, "playground.html: expected one field and one crowd canvas")
    check('data-preset="wall"' in playground and 'data-preset="slalom"' in playground and 'data-preset="pillars"' in playground, "playground.html: missing field presets")
    check('data-layer="rings"' in playground and 'data-demo-toggle="sep"' in playground, "playground.html: missing radar layer toggles")
    check('data-json-out' in playground and 'data-engine-state' in playground, "playground.html: missing live engine response or status")
    check('id="api-search"' in api, "api.html: missing search field")
    check('id="api-empty"' in api, "api.html: missing empty state")
    for short in PACKAGES:
        check(f'id="pkg-{short}"' in api, f"api.html: missing package section {short}")
    entries = re.findall(r'<article class="api-item[^>]*>.*?</article>', api, re.S)
    check(len(entries) >= 27, f"api.html: expected at least 27 API entries, found {len(entries)}")
    for entry in entries:
        if 'class="api-desc"' not in entry:
            heading = re.search(r"<code>([^<]+)</code>", entry)
            problems.append(f"api.html: entry without description: {heading.group(1) if heading else entry[:60]}")
            break


def check_api_completeness():
    api_html = read(DOCS / "api.html")
    api_norm = normalize(strip_tags(api_html))
    missing = []
    total = 0
    dirs = [ROOT / "src"] + sorted(p for p in (ROOT / "src").iterdir() if p.is_dir() and (p / "pkg.generated.mbti").exists())
    for directory in dirs:
        mbti = directory / "pkg.generated.mbti"
        if not mbti.exists():
            continue
        for raw in read(mbti).splitlines():
            line = raw.strip()
            if not line or line.startswith("//") or line.startswith("package") or line in ("import {", "}"):
                continue
            if not re.match(r"pub(?:\([a-z]+\))?\s", line):
                continue
            total += 1
            if normalize(line) not in api_norm:
                missing.append(f"{mbti.relative_to(ROOT).as_posix()}: {line[:90]}")
    check(not missing, "api.html: missing public declarations: " + "; ".join(missing[:5]))
    entries = len(re.findall(r'<article class="api-item', api_html))
    check(entries == total, f"api.html: {entries} entries generated for {total} public mbti declarations")
    ids = re.findall(r'<article class="api-item[^>]*id="([^"]+)"', api_html)
    check(len(ids) == len(set(ids)), "api.html: duplicate anchors")
    for field in ("id", "verts", "neighbors", "area", "center", "polys", "pos", "vel", "pref_vel", "radius", "max_speed", "time_horizon"):
        check(f"<td><code>{field}</code></td>" in api_html, f"api.html: missing field row {field}")
    check("Parameter" in api_html and "Notes" in api_html, "api.html: missing parameter tables")


def check_generated_markers():
    mod = read(ROOT / "moon.mod")
    version = re.search(r'^version\s*=\s*"([^"]+)"', mod, re.M).group(1)
    api = read(DOCS / "api.html")
    count_items = len(re.findall(r'<article class="api-item', api))
    pkg_count = 1 + sum(1 for p in (ROOT / "src").iterdir() if p.is_dir() and (p / "pkg.generated.mbti").exists())
    laws = sum(1 for line in read(ROOT / "src" / "laws" / "pkg.generated.mbti").splitlines() if line.startswith("pub fn law_"))
    expected = {
        "version": version,
        "packages": str(pkg_count),
        "targets": "4",
        "laws": str(laws),
        "api_items": str(count_items),
    }
    for name in PAGES:
        text = read(DOCS / name)
        for key, value in expected.items():
            for m in re.finditer(r"<!--gen:" + key + r"-->([^<]*)<!--/gen-->", text):
                check(m.group(1) == value, f"{name}: stale generated marker {key}={m.group(1)!r}, expected {value!r}")
    index = read(DOCS / "index.html")
    for key in ("version", "packages", "targets", "laws", "api_items"):
        check(re.search(r"<!--gen:" + key + r"-->", index) is not None, f"index.html: missing generated marker {key}")
    check(re.search(r"<!--gen:api_items-->", api) is not None, "api.html: missing api_items marker")


def check_readme():
    text = read(ROOT / "README.md")
    head = text[:5000]
    for url in ("https://moonbitstack.github.io/moonpath/", "https://moonbitstack.github.io/moonpath/guide.html",
                "https://moonbitstack.github.io/moonpath/api.html", "https://moonbitstack.github.io/moonpath/playground.html",
                "https://mooncakes.io/docs/moonbitstack/moonpath"):
        check(url in head, f"README.md: missing top entry {url}")
    check("docs/assets/logo.svg" in head, "README.md: logo not placed at the top")
    check(text.find("https://moonbitstack.github.io/moonpath/") < text.find("## Install") or "## Install" not in text, "README.md: four entries must sit at the top")
    check("What's new" not in text and "CHANGELOG" not in text, "README.md: avoid release-note sections")


def check_repo_wiring():
    check((ROOT / ".moonignore").exists() and "src/examples/" in read(ROOT / ".moonignore"), ".moonignore must exclude src/examples/")
    gitignore = read(ROOT / ".gitignore")
    check("docs/engine/" in gitignore, ".gitignore must ignore docs/engine/")
    browser = ROOT / "src" / "examples" / "browser"
    check((browser / "moon.pkg").exists() and (browser / "main.mbt" if (browser / "main.mbt").exists() else True), "src/examples/browser package missing")
    pkg_text = read(browser / "moon.pkg") + "\n" + "\n".join(read(p) for p in browser.glob("*.mbt"))
    check('pkgtype(kind: "foreign_library")' in pkg_text, "browser example must be a foreign_library package")
    check('#export_name("moonpath_route")' in pkg_text and '#export_name("moonpath_crowd_step")' in pkg_text, "browser exports missing")
    core = "\n".join(read(p) for p in (ROOT / "src").rglob("*.mbt") if "examples" not in p.parts)
    check("moonpath_route" not in core and "moonpath_crowd_step" not in core, "browser glue must not leak into the library")
    check("obstacles : String" in pkg_text and "max_speed: 0.0" in pkg_text, "browser glue must accept static obstacle records for the crowd step")
    workflow = read(ROOT / ".github" / "workflows" / "docs.yml") if (ROOT / ".github" / "workflows" / "docs.yml").exists() else ""
    check(bool(workflow), ".github/workflows/docs.yml missing")
    for token in ("name: Docs", "ubuntu-26.04", "actions/configure-pages@v6", "actions/upload-pages-artifact@v5", "actions/deploy-pages@v5",
                  "scripts/gen_api.py", "scripts/check_snippets.py", "scripts/check_site.py", "src/examples/browser", "docs/engine/moonpath.js"):
        check(token in workflow, f"docs.yml: missing {token}")
    check("gh-pages" not in workflow, "docs.yml: must not push a gh-pages branch")
    check("git diff --exit-code" in workflow, "docs.yml: must verify generated docs are up to date")
    ci = read(ROOT / ".github" / "workflows" / "ci.yml")
    for token in ("scripts/gen_api.py", "scripts/check_site.py", "scripts/check_snippets.py"):
        check(token in ci, f"ci.yml: missing machine check {token}")


def check_engine(path):
    if not path:
        return
    engine = Path(path)
    check(engine.exists(), f"compiled engine missing: {path}")
    if not engine.exists():
        return
    text = read(engine)
    check("moonpath_route" in text and "moonpath_crowd_step" in text, "compiled engine lacks expected exports")
    check("export" in text, "compiled engine is not an ES module")
    check(len(text) > 20000, "compiled engine looks too small to contain the library")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--engine", default="")
    args = ap.parse_args()
    check_css()
    check_logo()
    for name in PAGES:
        check_common_page(name)
    check_assets_js()
    check_pages_content()
    check_api_completeness()
    check_generated_markers()
    check_readme()
    check_repo_wiring()
    check_engine(args.engine)
    if problems:
        print("site checks failed:")
        for item in problems:
            print(" - " + item)
        return 1
    print(f"site checks passed: {len(PAGES)} pages, {len(PACKAGES)} packages, API completeness verified")
    return 0


if __name__ == "__main__":
    sys.exit(main())
