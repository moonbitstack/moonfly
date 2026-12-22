#!/usr/bin/env python3
"""Static checks for the moonfly site (docs/) and README.

Verifies the rules that are easy to break by hand:
  * the five-piece set exists and every page links every other page;
  * default language, first-visit i18n hooks, favicon data URI (xmlns, single quotes);
  * GitHub entry at the top and bottom of every page;
  * every relative asset referenced by a page exists;
  * custom scrollbars: standard scrollbar-* properties only inside
    `@supports not selector(::-webkit-scrollbar)`, no single-sided border with radius;
  * theme controls (system / light / dark / scheduled + IANA timezone), no top-level
    selected text, drag guards and reduced-motion support;
  * api.html renders every public name from the six package interfaces and has
    unique anchors;
  * README carries the four entry links, the logo and no template leftovers.

Exit code 0 when every check passes.
"""
import html
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
SITE = "https://moonbitstack.github.io/moonfly/"
MOONCAKES = "https://mooncakes.io/docs/moonbitstack/moonfly"
GITHUB = "https://github.com/moonbitstack/moonfly"
PAGES = ["index.html", "guide.html", "api.html", "lab.html"]
ASSETS = [
    "assets/site.css", "assets/site.js", "assets/logo.svg", "assets/logo-swift.svg",
    "assets/logo-crosswind.svg", "assets/favicon.svg", "assets/sky-open.jpg",
    "assets/sky-dusk.jpg", "assets/render-quad.jpg",
]
PKGS = [
    ("moonfly", "src"),
    ("moonfly/aero", "src/aero"),
    ("moonfly/mixer", "src/mixer"),
    ("moonfly/nav", "src/nav"),
    ("moonfly/vehicle", "src/vehicle"),
    ("moonfly/guidance", "src/guidance"),
    ("moonfly/laws", "src/laws"),
]

failures = []
checks = [0]


def ok(cond, message):
    checks[0] += 1
    if not cond:
        failures.append(message)


def strip_css_comments(css):
    return re.sub(r"/\*.*?\*/", "", css, flags=re.S)


def check_assets():
    for rel in ASSETS:
        path = DOCS / rel
        ok(path.is_file() and path.stat().st_size > 0, f"missing asset docs/{rel}")
    for page in PAGES:
        ok((DOCS / page).is_file(), f"missing page docs/{page}")


def local_targets(text):
    refs = set()
    for attr in ("href", "src"):
        for m in re.finditer(rf'\b{attr}="([^"]+)"', text):
            value = m.group(1)
            if value.startswith(("http://", "https://", "data:", "mailto:", "#")):
                continue
            value = value.split("#", 1)[0]
            if value:
                refs.add(value)
    return refs


def check_pages():
    for page in PAGES:
        path = DOCS / page
        text = path.read_text(encoding="utf-8")
        name = f"docs/{page}"
        ok(text.startswith("<!DOCTYPE html>"), f"{name}: missing doctype")
        ok('<html lang="en">' in text, f"{name}: default lang must be en")
        ok('charset="utf-8"' in text, f"{name}: missing meta charset")
        ok('name="viewport"' in text, f"{name}: missing viewport meta")
        title = re.search(r"<title>([^<]+)</title>", text)
        ok(bool(title and title.group(1).strip()), f"{name}: missing title")
        ok('data-zh=' in text, f"{name}: no language hooks (data-zh)")
        ok('id="langBtn"' in text and 'id="themeBtn"' in text and 'id="themeMenu"' in text,
           f"{name}: missing language or theme controls")
        fav = re.search(r'<link rel="icon" href="(data:image/svg\+xml,[^"]+)">', text)
        ok(bool(fav), f"{name}: favicon must be a data URI")
        if fav:
            uri = fav.group(1)
            ok("xmlns%3D%27" in uri or "xmlns='" in uri, f"{name}: favicon data URI lacks xmlns")
            ok("%22" not in uri and '"' not in uri[len("data:image/svg+xml,"):], f"{name}: favicon data URI must use single quotes")
        head_html = text[: text.find("</header>")] if "</header>" in text else ""
        foot_html = text[text.rfind("<footer") :] if "<footer" in text else ""
        ok(GITHUB in head_html and GITHUB in foot_html, f"{name}: needs a GitHub entry in both the header and the footer")
        for target in ("index.html", "guide.html", "api.html", "lab.html"):
            ok(target in text, f"{name}: does not link {target}")
        for asset in local_targets(text):
            if asset.startswith(("engine/", "assets/")) or "assets/" in asset or asset.startswith("guide") or asset.startswith("index") or asset.startswith("api") or asset.startswith("lab"):
                if asset.startswith("engine/"):
                    continue  # compiled in CI into docs/engine/ (gitignored)
                ok((DOCS / asset).is_file(), f"{name}: references missing local file {asset}")
        for mode in ("system", "light", "dark", "scheduled"):
            ok(f'name="theme-mode" value="{mode}"' in text, f"{name}: theme option {mode} missing")
        ok('id="tzSelect"' in text, f"{name}: timezone selector missing")
        ok('data-logo' in text, f"{name}: logo slot missing")
        ok('id="toTop"' in text and 'class="to-top"' in text, f"{name}: back-to-top button missing")
        ok('class="climb-path"' in text and 'class="climb-sun"' in text, f"{name}: back-to-top mark missing")
        ok('id="toTop"' in text and text.rfind('id="toTop"') > text.rfind("<footer"),
           f"{name}: back-to-top button should follow the footer")
        ok("site.css" in text and "site.js" in text, f"{name}: shared CSS/JS not linked")
        for bad in ("CHANGE-ME", "lorem ipsum", "TODO"):
            ok(bad.lower() not in text.lower(), f"{name}: leftover marker {bad!r}")
        if page in ("index.html", "lab.html"):
            ok('"./engine/moonfly.js"' in text, f"{name}: does not load the compiled engine")
        # duplicate ids
        ids = re.findall(r'\bid="([^"]+)"', text)
        dup = sorted({i for i in ids if ids.count(i) > 1})
        ok(not dup, f"{name}: duplicate ids {dup}")


def check_css():
    css = (DOCS / "assets" / "site.css").read_text(encoding="utf-8")
    bare = strip_css_comments(css)
    ok("font-variant-ligatures: no-contextual" in css or "font-variant-ligatures:no-contextual" in css,
       "site.css: ligatures must be disabled")
    # Standard scrollbar properties may only live inside @supports not selector(::-webkit-scrollbar).
    outside = re.sub(r"@supports\s+not\s+selector\(::-webkit-scrollbar\)\s*\{(?:[^{}]|\{[^{}]*\})*\}", "", bare, flags=re.S)
    ok("scrollbar-width" not in outside, "site.css: scrollbar-width outside @supports not selector(::-webkit-scrollbar)")
    ok("scrollbar-color" not in outside, "site.css: scrollbar-color outside @supports not selector(::-webkit-scrollbar)")
    inside = re.search(r"@supports\s+not\s+selector\(::-webkit-scrollbar\)\s*\{(?:[^{}]|\{[^{}]*\})*\}", bare, flags=re.S)
    ok(bool(inside and "scrollbar-width" in inside.group(0)), "site.css: standard scrollbar fallback missing")
    ok("::-webkit-scrollbar" in bare, "site.css: custom webkit scrollbar missing")
    ok("html.at-top::-webkit-scrollbar-thumb" in css, "site.css: top-hidden thumb rule missing")
    ok("-webkit-user-select: none" in css and "user-select: none" in css, "site.css: selection guard missing")
    ok("prefers-reduced-motion: reduce" in css, "site.css: reduced-motion rule missing")
    ok(".to-top {" in css and ".to-top.show {" in css, "site.css: back-to-top styles missing")
    ok(".to-top-rail i" in css and "transform-origin" in css, "site.css: back-to-top progress rail missing")
    ok("position: fixed" in css and ".to-top" in css, "site.css: back-to-top must be fixed")
    ok("clip-path: polygon(0 0, 100% 8%, 100% 92%, 0 100%)" in css or "clip-path" in css,
       "site.css: hairline trapezoid rule missing")
    # No rule that combines a single-sided border with a border-radius.
    for block in re.finditer(r"([^{}]+)\{([^{}]*)\}", bare):
        sel, decl = block.group(1).strip(), block.group(2)
        if re.search(r"border-(left|top)\s*:", decl) and re.search(r"border-radius\s*:\s*[^0]", decl):
            failures.append(f"site.css: single-sided border with radius in rule {sel[:60]!r}")
        checks[0] += 1


def check_js():
    js = (DOCS / "assets" / "site.js").read_text(encoding="utf-8")
    for needle, label in [
        ("moonfly.theme", "theme storage key"),
        ("moonfly.tz", "timezone storage key"),
        ("moonfly.lang", "language storage key"),
        ("sessionStorage", "sessionStorage persistence"),
        ("Intl.supportedValuesOf", "IANA timezone list"),
        ("0.02", "2% logo easter egg chance"),
        ('kind = Math.random() < 0.5 ? "swift" : "wind"', "easter egg picks Swift or Crosswind"),
        ("dragstart", "drag guard"),
        ("closest(\"pre\")", "code-only Ctrl+A guard"),
        ("moonfly:lang", "language change event"),
        ('getElementById("toTop")', "back-to-top wiring"),
        ('.querySelector(".to-top-rail i")', "back-to-top progress bar"),
        ("window.scrollTo({ top: 0", "back-to-top scroll"),
        ("prefers-reduced-motion: reduce", "reduced-motion handling"),
        ("scaleX(", "back-to-top progress update"),
    ]:
        ok(needle in js, f"site.js: missing {label} ({needle})")
    ok("data-logo-kind" in js or "dataset.logoKind" in js, "site.js: logo kind marker missing")
    for key in ("loop", "swift", "wind"):
        ok(f'"{key}":' in js or f'"{key}":{{' in js, f"site.js: logo mark {key} missing")


def public_names(mbti_path):
    names = []
    for raw in mbti_path.read_text(encoding="utf-8").splitlines():
        s = raw.strip()
        m = re.match(r"pub fn (\w+)::(\w+)", s) or re.match(r"pub fn (\w+)\s*\(", s)
        if m:
            names.append(m.group(1))
            continue
        m = re.match(r"pub\(all\)\s+(?:struct|enum)\s+(\w+)", s)
        if m:
            names.append(m.group(1))
            continue
        m = re.match(r"pub impl .+ for (\w+)", s)
        if m:
            names.append(m.group(1))
    return names


def check_api():
    api = (DOCS / "api.html").read_text(encoding="utf-8")
    for pkg, rel in PKGS:
        mbti = ROOT / rel / "pkg.generated.mbti"
        ok(mbti.is_file(), f"missing interface {rel}/pkg.generated.mbti")
        if not mbti.is_file():
            continue
        short = pkg.rsplit("/", 1)[-1]
        ok(f'id="pkg-{short}"' in api, f"api.html: package section {pkg} missing")
        for name in public_names(mbti):
            ok(name in api, f"api.html: public name {name} from {pkg} missing")
        ok(pkg in api, f"api.html: package path {pkg} missing")
    ids = re.findall(r'\bid="([^"]+)"', api)
    dup = sorted({i for i in ids if ids.count(i) > 1})
    ok(not dup, f"api.html: duplicate ids {dup}")
    ok("generated" in api.lower(), "api.html: should state it is generated")


def check_readme():
    path = ROOT / "README.md"
    ok(path.is_file(), "README.md missing")
    if not path.is_file():
        return
    text = path.read_text(encoding="utf-8")
    for link, label in [
        (SITE, "homepage"), (SITE + "guide.html", "guide"), (SITE + "api.html", "API"), (MOONCAKES, "mooncakes"),
    ]:
        ok(link in text, f"README.md: missing {label} link {link}")
    ok("docs/assets/logo.svg" in text, "README.md: logo not linked at the top")
    ok("```mbt" in text, "README.md: no MoonBit example")
    ok(text.index("docs/assets/logo.svg") < 1200, "README.md: logo should sit at the top")
    for bad in ("CHANGE-ME", "TODO", "Generated with", "Co-Authored-By"):
        ok(bad.lower() not in text.lower(), f"README.md: leftover {bad!r}")


def main():
    check_assets()
    check_pages()
    check_css()
    check_js()
    check_api()
    check_readme()
    if failures:
        print(f"check_site: {len(failures)} failure(s) out of {checks[0]} checks")
        for f in failures:
            print("  -", f)
        return 1
    print(f"check_site: {checks[0]} checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
