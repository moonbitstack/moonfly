#!/usr/bin/env python3
"""Generate docs/api.html from the six pkg.generated.mbti files and the /// doc
comments in each package's sources.

Deterministic: fixed package order, sorted members, LF endings, no timestamps.
CI re-runs this script and requires `git diff --exit-code docs/api.html` empty.
Every public function, method, type, field and trait implementation declared in
an interface file must be rendered, or the script fails.
"""
import html
import pathlib
import re
import urllib.parse

ROOT = pathlib.Path(__file__).resolve().parents[1]
OUT = ROOT / "docs" / "api.html"

# (package path, directory, one-line introduction)
PACKAGES = [
    ("moonfly", "src", "Root facade: ISA, hover thrust, contract stepping, FlightParams, FlightLoop, and deterministic SIL runner."),
    ("moonfly/frame", "src/frame", "WGS-84/ECEF/NED/ENU/ECI transforms, EGM J2-J4 gravity, NORAD TLE/SGP4 propagator, Lambert solver, and IGRF geomagnetic field."),
    ("moonfly/aero", "src/aero", "7-layer 1976 ISA atmosphere, WGS-84 gravity, Viterna polar, AeroTable, Dryden/von Karman wind turbulence, and Fossen hydrodynamics."),
    ("moonfly/mixer", "src/mixer", "Quad-X, fixed-wing, sequential desaturation, tiltrotor decomposition, and QP-based priority control allocation with motor-failure masking."),
    ("moonfly/nav", "src/nav", "Dual-sample Bortz coning/sculling strapdown INS, 15-state manifold ES-EKF with Joseph update, open NavMeasurement, and chi-squared gating."),
    ("moonfly/vehicle", "src/vehicle", "6-DoF quadrotor, N-rotor, fixed-wing with trim, tilt VTOL, flapping, multi-stage TVC rocket, and Fossen marine vehicle models."),
    ("moonfly/guidance", "src/guidance", "Quaternion, SO(3), and INDI attitude controllers, TECS, L1, 3D proportional navigation, DubinsAirplane, Clothoid3D, GeoFence, and mission runner."),
    ("moonfly/mavlink", "src/mavlink", "Sans-I/O MAVLink v1/v2 binary framing, zero-trimming, CRC-16/MCRF4XX, MavSigner hook, and core microservice state machine."),
    ("moonfly/laws", "src/laws", "Twelve substantive Z3-proved invariants over clamping, quaternion sign, desaturation, ISA lapse, chi-squared gating, and MAVLink framing."),
]

DERIVED = {"equal", "not_equal", "to_repr", "output", "compare", "hash"}


def esc(text):
    return html.escape(text, quote=True)


# ----------------------------------------------------------------- comments
def parse_comments(pkg_dir):
    docs = {}
    for path in sorted(pkg_dir.glob("*.mbt")):
        if path.name.endswith(("_test.mbt", "_wbtest.mbt")) or path.name.startswith("_"):
            continue
        buf = []
        for raw in path.read_text(encoding="utf-8").splitlines():
            line = raw.rstrip()
            stripped = line.strip()
            if stripped.startswith("///"):
                buf.append(re.sub(r"^\s*///\|?\s?", "", line))
                continue
            if not stripped or stripped.startswith("#") or stripped.startswith("//"):
                continue
            key = None
            m = re.match(r"pub fn (\w+)::(\w+)", stripped)
            if m:
                key = f"{m.group(1)}::{m.group(2)}"
            else:
                m = re.match(r"pub fn (\w+)\s*\(", stripped)
                if m:
                    key = m.group(1)
                else:
                    m = re.match(r"pub let (\w+)\s*:", stripped)
                    if m:
                        key = m.group(1)
                    else:
                        m = re.match(r"pub impl [^=]+ for (\w+)", stripped)
                        if m:
                            key = f"impl:{m.group(1)}"
                        else:
                            m = re.match(r"pub(?:\([a-z]+\))?\s+(?:struct|enum|trait|type)\s+(\w+)", stripped)
                            if m:
                                key = m.group(1)
                            else:
                                m = re.match(r"type\s+(\w+)\s*$", stripped)
                                if m:
                                    key = m.group(1)
            if key and buf:
                text = "\n".join(buf).strip()
                if text:
                    docs[key] = text
            buf = []
    return docs


# -------------------------------------------------------------------- mbti
def parse_mbti(mbti_path):
    values, types, impls = [], [], []
    cur = None
    in_block = False
    for raw in mbti_path.read_text(encoding="utf-8").splitlines():
        s = raw.strip()
        if in_block:
            if s == "}":
                in_block = False
                continue
            if s and cur is not None:
                cur["members"].append(s)
            continue
        if not s or s.startswith("//"):
            continue
        m = re.match(r"(pub(?:\(all\))?)\s+(struct|enum)\s+(\w+)\s*\{", s)
        if m:
            cur = {"vis": m.group(1), "kind": m.group(2), "name": m.group(3), "members": [], "methods": []}
            types.append(cur)
            in_block = True
            continue
        m = re.match(r"(pub(?:\(all\))?)\s+struct\s+(\w+)\s*$", s)
        if m:
            cur = {"vis": m.group(1), "kind": "struct", "name": m.group(2), "members": [], "methods": []}
            types.append(cur)
            continue
        m = re.match(r"(pub(?:\(all\))?)\s+(enum|type)\s+(\w+)", s)
        if m:
            cur = {"vis": m.group(1), "kind": m.group(2), "name": m.group(3), "members": [], "methods": []}
            types.append(cur)
            continue
        m = re.match(r"pub fn (\w+)::(\w+)\((.*)$", s)
        if m:
            owner = next((t for t in types if t["name"] == m.group(1)), None)
            if owner is not None:
                owner["methods"].append({"name": m.group(2), "sig": s})
            else:
                values.append({"kind": "fn", "name": f"{m.group(1)}::{m.group(2)}", "sig": s})
            continue
        m = re.match(r"pub fn (\w+)\((.*)$", s)
        if m:
            values.append({"kind": "fn", "name": m.group(1), "sig": s})
            continue
        m = re.match(r"pub let (\w+)\s*:", s)
        if m:
            values.append({"kind": "let", "name": m.group(1), "sig": s})
            continue
        m = re.match(r"pub impl (.+) for (\w+)\s*$", s)
        if m:
            impls.append({"trait": m.group(1), "for": m.group(2), "sig": s})
            continue
    for t in types:
        t["methods"] = sorted([m for m in t["methods"] if m["name"] not in DERIVED], key=lambda m: m["name"])
        t["members"] = sorted(t["members"])
    values.sort(key=lambda v: v["name"])
    types.sort(key=lambda t: t["name"])
    impls.sort(key=lambda i: (i["for"], i["trait"]))
    return values, types, impls


def declared_names(mbti_path):
    """Every name the interface publishes, so the page cannot quietly drop one."""
    names = set()
    in_block = False
    for raw in mbti_path.read_text(encoding="utf-8").splitlines():
        s = raw.strip()
        if in_block:
            if s == "}":
                in_block = False
            continue
        if not s or s.startswith("//"):
            continue
        m = re.match(r"pub(?:\(all\))?\s+(?:struct|enum)\s+(\w+)", s)
        if m:
            names.add("t:" + m.group(1))
            if s.endswith("{"):
                in_block = True
            continue
        m = re.match(r"pub(?:\(all\))?\s+type\s+(\w+)", s)
        if m:
            names.add("t:" + m.group(1))
            continue
        m = re.match(r"pub fn (\w+)::(\w+)", s)
        if m:
            names.add(f"m:{m.group(1)}::{m.group(2)}")
            continue
        m = re.match(r"pub fn (\w+)\s*\(", s)
        if m:
            names.add("v:" + m.group(1))
            continue
        m = re.match(r"pub let (\w+)\s*:", s)
        if m:
            names.add("v:" + m.group(1))
            continue
        m = re.match(r"pub impl (.+) for (\w+)\s*$", s)
        if m:
            names.add(f"i:{m.group(2)}")
    return names


def rendered_names(values, types, impls):
    names = set()
    for v in values:
        if v["name"].endswith("::" + v["name"].split("::")[-1]) and "::" in v["name"]:
            names.add("m:" + v["name"])
        else:
            names.add("v:" + v["name"])
    for t in types:
        names.add("t:" + t["name"])
        for m in t["methods"]:
            names.add(f"m:{t['name']}::{m['name']}")
    for i in impls:
        names.add("i:" + i["for"])
    return names


# ------------------------------------------------------------------ render
def sig_html(sig, fn_name=None):
    s = esc(sig)
    s = s.replace("-&gt;", '<span class="kw">-&gt;</span>')
    if fn_name:
        target = esc(fn_name)
        s = s.replace(target + "(", f'<span class="fn">{target}</span>(', 1) if (target + "(") in s else s.replace(target, f'<span class="fn">{target}</span>', 1)
    s = re.sub(r"^(pub\(all\)|pub\(open\)|pub)\s+(struct|enum|trait|fn|impl|let)\b",
               r'<span class="kw">\1 \2</span>', s)
    return s


def render_desc(text):
    if not text:
        return ""
    out = []
    for chunk in re.split(r"\n\s*\n", text.strip()):
        chunk = re.sub(r"\s*\n\s*", " ", chunk)
        chunk = esc(chunk)
        chunk = re.sub(r"`([^`]+)`", r"<code>\1</code>", chunk)
        out.append(f'<p class="api-desc">{chunk}</p>')
    return "\n".join(out)


def format_asset_svg(path):
    """Compact inline brand mark from docs/assets/logo.svg (mark path + sun dot)."""
    text = path.read_text(encoding="utf-8")
    m = re.search(r'<path[^>]*\sd="([^"]+)"', text)
    c = re.search(r'<circle[^>]*\scx="([^"]+)"[^>]*\scy="([^"]+)"[^>]*\sr="([^"]+)"', text)
    if not m or not c:
        raise SystemExit("logo.svg no longer has a path and a circle")
    return (f'<svg viewBox="0 0 120 120" aria-hidden="true"><path class="mark" d="{m.group(1)}"/>'
            f'<circle class="sun" cx="{c.group(1)}" cy="{c.group(2)}" r="{c.group(3)}"/></svg>')


def favicon_uri():
    svg = (ROOT / "docs" / "assets" / "favicon.svg").read_text(encoding="utf-8").strip()
    return "data:image/svg+xml," + urllib.parse.quote(svg, safe="':/=,.()-_")


def build():
    brand = format_asset_svg(ROOT / "docs" / "assets" / "logo.svg")
    favicon = favicon_uri()

    # Gather subpackage /// docs so root `pub using` re-exports inherit them
    sub_docs = {}
    for pkg, rel_dir, _ in PACKAGES:
        if rel_dir != "src":
            for k, v in parse_comments(ROOT / rel_dir).items():
                sub_docs.setdefault(k, v)

    toc_parts = []
    body_parts = []
    summary = []
    for pkg, rel_dir, intro in PACKAGES:
        pkg_dir = ROOT / rel_dir
        mbti = pkg_dir / "pkg.generated.mbti"
        docs = parse_comments(pkg_dir)
        if rel_dir == "src":
            for k, v in sub_docs.items():
                docs.setdefault(k, v)
        values, types, impls = parse_mbti(mbti)
        missing = declared_names(mbti) - rendered_names(values, types, impls)
        if missing:
            raise SystemExit(f"{mbti}: not in the page: {', '.join(sorted(missing))}")
        short = pkg.rsplit("/", 1)[-1]
        slug = "pkg-" + short
        toc_parts.append(f'<a class="toc-pkg" href="#{slug}">{esc(pkg)}</a>')
        sec = [f'<section class="api-pkg" id="{slug}">',
               f"<h2>{esc(pkg)}</h2>",
               f'<p class="api-intro">{esc(intro)}</p>']
        impl_by_type = {}
        for i in impls:
            impl_by_type.setdefault(i["for"], []).append(i)

        if values:
            sec.append('<div class="api-group-title">Values</div>')
            for v in values:
                anchor = f"{short}-v-{v['name'].replace('::', '-')}"
                toc_parts.append(f'<a href="#{anchor}">{esc(v["name"])}</a>')
                doc_key = v["name"]
                sig = sig_html(v["sig"], v["name"])
                sec.append(f'<div class="api-item" id="{anchor}"><div class="api-sig">{sig}</div>'
                           f'{render_desc(docs.get(doc_key, ""))}'
                           f'<a class="api-back" href="#main">&uarr; top</a></div>')

        if types:
            sec.append('<div class="api-group-title">Types</div>')
            for t in types:
                anchor = f"{short}-t-{t['name']}"
                toc_parts.append(f'<a href="#{anchor}">{esc(t["name"])}</a>')
                kindword = f"{t.get('vis', 'pub(all)')} {t['kind']}"
                sec.append(f'<div class="api-item" id="{anchor}"><div class="api-sig">'
                           f'<span class="kw">{kindword}</span> <span class="fn">{esc(t["name"])}</span></div>')
                sec.append(render_desc(docs.get(t["name"], "")))
                if t["members"]:
                    sec.append('<div class="api-members">')
                    for mbr in t["members"]:
                        sec.append(f'<div class="api-sig api-sig--member">{esc(mbr)}</div>')
                    sec.append("</div>")
                for imp in impl_by_type.get(t["name"], []):
                    doc = docs.get(f"impl:{t['name']}", "")
                    line = sig_html(imp["sig"])
                    sec.append(f'<div class="api-impl"><div class="api-impl-sig">{line}</div>{render_desc(doc)}</div>')
                for m in t["methods"]:
                    manchor = f"{short}-m-{t['name']}-{m['name']}"
                    toc_parts.append(f'<a class="toc-sub" href="#{manchor}">{esc(t["name"])}.{esc(m["name"])}</a>')
                    sig = sig_html(m["sig"], m["name"])
                    sec.append(f'<div class="api-item" id="{manchor}"><div class="api-sig">{sig}</div>'
                               f'{render_desc(docs.get(f"{t["name"]}::{m["name"]}", ""))}'
                               f'<a class="api-back" href="#main">&uarr; top</a></div>')
                sec.append("</div>")
        sec.append("</section>")
        body_parts.append("\n".join(sec))
        summary.append(f"{pkg}: {len(values)} values, {len(types)} types, {len(impls)} impls")

    page = TEMPLATE.replace("{{FAVICON}}", favicon).replace("{{BRAND_SVG}}", brand)
    page = page.replace("{{TOC}}", "\n".join(toc_parts)).replace("{{BODY}}", "\n".join(body_parts))
    OUT.write_text(page, encoding="utf-8", newline="\n")
    print(f"wrote {OUT.relative_to(ROOT).as_posix()}")
    for line in summary:
        print("  " + line)


TEMPLATE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>API reference — moonfly</title>
<meta name="description" content="Every public value, type, field, method and trait implementation in moonfly, generated from the package interfaces and documentation comments.">
<link rel="icon" href="{{FAVICON}}">
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Archivo:wght@300;500;700&family=Cormorant+Garamond:ital,wght@0,300;0,400;0,500;1,300;1,400&family=IBM+Plex+Mono:wght@400;500&family=Italiana&family=Jost:wght@200;300;400;500&family=Manrope:wght@300;400;500;600&display=swap" rel="stylesheet">
<link rel="stylesheet" href="assets/site.css">
<script src="assets/site.js"></script>
</head>
<body>
<a class="skip" href="#main" data-zh="跳到正文">Skip to content</a>

<header class="nav solid" id="nav">
  <a class="brand" href="index.html" aria-label="moonfly home">
    <span class="brand-mark" data-logo>{{BRAND_SVG}}</span>
    <span><b>moon<i>fly</i></b><small>MoonBit flight dynamics</small></span>
  </a>
  <nav class="nav-links" aria-label="Primary">
    <a href="index.html#openness" data-zh="开阔">Openness</a>
    <a href="index.html#ascent" data-zh="爬升">Ascent</a>
    <a href="index.html#packages" data-zh="六个包">Packages</a>
    <a href="index.html#airframe" data-zh="图纸">Airframe</a>
    <a href="index.html#mixer" data-zh="分配">Mixer</a>
    <a href="index.html#studio" data-zh="棚拍">Studio</a>
    <a href="index.html#log" data-zh="飞行日志">Flight log</a>
    <a href="guide.html" data-zh="指南">Guide</a>
    <a href="api.html" aria-current="page" data-zh="API">API</a>
    <a href="lab.html" data-zh="实验室">Lab</a>
  </nav>
  <div class="nav-tools">
    <button class="tool-btn" id="langBtn" type="button" aria-label="Switch language" title="Switch language"><span class="lang-label">中文</span></button>
    <button class="tool-btn" id="themeBtn" type="button" aria-label="Theme" aria-expanded="false" aria-controls="themeMenu" title="Theme">
      <svg class="ico-sun" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.5" aria-hidden="true"><circle cx="12" cy="12" r="4"/><path d="M12 2.5v2.2M12 19.3v2.2M2.5 12h2.2M19.3 12h2.2M5.3 5.3l1.6 1.6M17.1 17.1l1.6 1.6M18.7 5.3l-1.6 1.6M6.9 17.1l-1.6 1.6"/></svg>
      <svg class="ico-moon" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.5" aria-hidden="true"><path d="M20.5 14.2A8.6 8.6 0 0 1 9.8 3.5a8.6 8.6 0 1 0 10.7 10.7Z"/></svg>
    </button>
    <a class="nav-gh" href="https://github.com/moonbitstack/moonfly" target="_blank" rel="noopener" aria-label="GitHub repository">
      <svg viewBox="0 0 24 24" fill="currentColor" aria-hidden="true"><path d="M12 .5C5.73.5.5 5.73.5 12a11.5 11.5 0 0 0 7.86 10.92c.58.1.79-.25.79-.56v-2c-3.2.7-3.88-1.37-3.88-1.37-.53-1.34-1.3-1.7-1.3-1.7-1.06-.72.08-.71.08-.71 1.17.08 1.79 1.2 1.79 1.2 1.04 1.79 2.73 1.27 3.4.97.1-.76.41-1.27.74-1.56-2.55-.29-5.23-1.28-5.23-5.7 0-1.26.45-2.29 1.19-3.1-.12-.29-.52-1.46.11-3.05 0 0 .97-.31 3.18 1.18a11 11 0 0 1 5.8 0c2.2-1.49 3.17-1.18 3.17-1.18.63 1.59.23 2.76.11 3.05.74.81 1.19 1.84 1.19 3.1 0 4.43-2.69 5.41-5.25 5.69.42.36.79 1.08.79 2.18v3.23c0 .31.21.67.8.56A11.5 11.5 0 0 0 23.5 12C23.5 5.73 18.27.5 12 .5Z"/></svg>
      <span>GitHub</span>
    </a>
    <div class="theme-menu" id="themeMenu" hidden>
      <h4 data-zh="外观模式">Appearance</h4>
      <label class="theme-opt"><input type="radio" name="theme-mode" value="system" checked><span><b data-zh="跟随系统">System</b><span data-zh="首次访问默认，跟随系统深浅色">Follows the operating system (default)</span></span></label>
      <label class="theme-opt"><input type="radio" name="theme-mode" value="light"><span><b data-zh="白昼 · Open Sky">Open Sky — light</b><span data-zh="日光纸面与开阔天空">Daylight paper and open sky</span></span></label>
      <label class="theme-opt"><input type="radio" name="theme-mode" value="dark"><span><b data-zh="暗夜 · Golden Hour">Golden Hour — dark</b><span data-zh="暮色天空与暖金强调">Dusk palette and amber accents</span></span></label>
      <label class="theme-opt"><input type="radio" name="theme-mode" value="scheduled"><span><b data-zh="定时切换">Scheduled</b><span data-zh="所选时区 07:00–19:00 为白昼，其余为暗夜">Light 07:00–19:00 in the chosen zone, dark otherwise</span></span></label>
      <div class="tz-row">
        <label for="tzSelect" data-zh="时区（IANA）">Time zone (IANA)</label>
        <select class="tz-select" id="tzSelect" aria-label="IANA time zone"></select>
      </div>
    </div>
  </div>
</header>

<main id="main">
<header class="page-head">
  <div class="wrap">
    <p class="crumb"><a href="index.html">Home</a> / <span data-zh="API 参考">API reference</span></p>
    <p class="eyebrow"><span data-zh="由接口文件生成">Generated from the interface files</span></p>
    <h1>The whole surface.</h1>
    <p class="lead" data-zh="七个包的每一个公开值、类型、字段、方法与 trait 实现，按包分组并附上默认参数与语义说明。本页由 <code>scripts/gen_api.py</code> 从各包 <code>pkg.generated.mbti</code> 与源码注释生成。">Every public value, type, field, method and trait implementation across the seven packages, grouped by package with defaults and semantics. Generated by <code>scripts/gen_api.py</code> from each package's <code>pkg.generated.mbti</code> and source comments.</p>
  </div>
</header>

<div class="wrap api-layout">
  <aside class="api-toc" aria-label="API contents">
{{TOC}}
  </aside>
  <div class="api-content">
{{BODY}}
  </div>
</div>
</main>

<footer class="site-foot">
  <div class="wrap foot">
    <span>moonbitstack/moonfly &nbsp;·&nbsp; Apache-2.0</span>
    <nav aria-label="Footer">
      <a href="index.html" data-zh="主页">Home</a>
      <a href="guide.html" data-zh="指南">Guide</a>
      <a href="api.html" data-zh="API 参考">API</a>
      <a href="lab.html" data-zh="飞行实验室">Flight lab</a>
      <a href="https://github.com/moonbitstack/moonfly">GitHub</a>
    </nav>
    <span data-zh="由接口文件生成">Generated from pkg.generated.mbti</span>
  </div>
</footer>

<!-- back to top -->
<button class="to-top" id="toTop" type="button" aria-label="Back to top" title="Back to top">
  <svg viewBox="0 0 28 30" aria-hidden="true" focusable="false">
    <path class="climb-path" d="M5 25 C 12.5 25 18.5 20 19.5 9.5"/>
    <path class="climb-path" d="M15.8 13.3 L 19.5 9.5 L 23.2 13.3"/>
    <circle class="climb-origin" cx="5" cy="25" r="1.5"/>
    <circle class="climb-sun" cx="19.8" cy="4.6" r="2.5"/>
  </svg>
  <span class="to-top-label">TOP</span>
  <span class="to-top-rail" aria-hidden="true"><i></i></span>
</button>
</body>
</html>
"""


if __name__ == "__main__":
    build()
