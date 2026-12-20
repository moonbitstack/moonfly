import fs from "node:fs";
import path from "node:path";
import { execFileSync } from "node:child_process";
import { fileURLToPath } from "node:url";
import { expect, test } from "@playwright/test";
import { PlaywrightAgent } from "@midscene/web/playwright";

const HERE = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(HERE, "..");
const DOCS = path.join(ROOT, "docs");
const ENGINE = path.join(DOCS, "engine", "moonfly.js");
const CACHE_DIR = path.join(HERE, "cache");
const ORIGIN = "http://moonstack.local";

const MIME = {
  ".html": "text/html; charset=utf-8",
  ".js": "text/javascript; charset=utf-8",
  ".mjs": "text/javascript; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".svg": "image/svg+xml",
  ".json": "application/json; charset=utf-8",
  ".txt": "text/plain; charset=utf-8",
  ".wasm": "application/wasm",
  ".png": "image/png",
  ".jpg": "image/jpeg",
  ".jpeg": "image/jpeg",
};

function ensureEngine() {
  if (fs.existsSync(ENGINE) && fs.statSync(ENGINE).size > 0) return;
  execFileSync("moon", ["build", "--target", "js", "--release", "src/examples/browser"], {
    cwd: ROOT,
    stdio: "inherit",
  });
  fs.mkdirSync(path.dirname(ENGINE), { recursive: true });
  fs.copyFileSync(
    path.join(ROOT, "_build", "js", "release", "build", "examples", "browser", "browser.js"),
    ENGINE
  );
}

async function mountStaticDocs(page) {
  await page.route(`${ORIGIN}/**`, async (route) => {
    const u = new URL(route.request().url());
    let rel = decodeURIComponent(u.pathname);
    if (rel === "/") rel = "/index.html";
    const full = path.resolve(DOCS, "." + rel);
    if (!full.startsWith(DOCS) || !fs.existsSync(full) || fs.statSync(full).isDirectory()) {
      await route.fulfill({ status: 404, body: "Not found" });
      return;
    }
    const ext = path.extname(full).toLowerCase();
    await route.fulfill({
      status: 200,
      contentType: MIME[ext] || "application/octet-stream",
      body: fs.readFileSync(full),
    });
  });
}

test("black-box user inspects CAD drawing, mixer, studio plate and flight lab", async ({ page }) => {
  ensureEngine();
  fs.mkdirSync(CACHE_DIR, { recursive: true });
  await mountStaticDocs(page);

  const errors = [];
  page.on("pageerror", (e) => errors.push(`pageerror: ${e.message}`));
  page.on("console", (m) => {
    if (m.type() === "error") errors.push(`console.error: ${m.text()}`);
  });

  await page.goto(`${ORIGIN}/index.html`);
  await page.waitForLoadState("networkidle");
  await expect(page.locator("#sumT")).not.toHaveText("0.0 N");

  const hasKey = Boolean(process.env.MIDSCENE_MODEL_API_KEY);
  const agent = new PlaywrightAgent(page, {
    cache: {
      id: "moonfly-site",
      cacheDir: CACHE_DIR,
      strategy: hasKey ? "read-write" : "read-only",
    },
    generateReport: false,
    autoPrintReportMsg: false,
  });

  // Switch CAD plate from Plan view to Section A-A
  await page.locator("#airframe").scrollIntoViewIfNeeded();
  await page.waitForTimeout(300);
  await agent.aiAct('Click the "Section A–A" tab');
  await page.waitForTimeout(250);
  if (hasKey) {
    await agent.aiAssert(
      "The technical CAD drawing shows SECTION A–A — AIRFRAME STACK with two symmetric propellers, upward ROTOR THRUST arrows above both rotor shafts, a downward weight arrow labeled mg · 14.71 N, and a 102 mm STACK dimension on the left"
    );
  } else {
    await expect(page.locator("#viewSection")).toBeVisible();
  }

  // Push Roll torque into saturation on the live allocation console
  await page.locator("#mixer").scrollIntoViewIfNeeded();
  await page.waitForTimeout(300);
  await page.locator("#cR").fill("3");
  await page.locator("#cR").dispatchEvent("input");
  await page.waitForTimeout(200);
  if (hasKey) {
    await agent.aiAssert(
      "The allocation console indicates SATURATED — CLAMPED or SATURATED because at least one motor throttle reached 0 or 1"
    );
  } else {
    await expect(page.locator("#stTag")).toContainText("SATURATED");
  }

  // Inspect the Studio render callouts visually for clean rings and leader lines
  await page.locator("#studio").scrollIntoViewIfNeeded();
  await page.waitForTimeout(300);
  if (hasKey) {
    await agent.aiAssert(
      "The quadcopter studio plate displays four numbered callout labels (01 ROTOR MODEL, 02 MIXER, 03 PLANT, 04 GUIDANCE) with thin white leader lines terminating in small hollow orange rings with orange center dots on the quadcopter, with no large solid black circles covering the hardware and no text overlapping the left heading"
    );
  } else {
    await expect(page.locator(".studio-callouts .ring")).toHaveCount(4);
    await expect(page.locator(".studio-callouts .lead-line")).toHaveCount(4);
  }

  // Navigate to Flight lab via visible header link and switch to Rocket flight
  await page.evaluate(() => window.scrollTo(0, 0));
  await page.waitForTimeout(250);
  await agent.aiAct('Click the "Lab" navigation link');
  await page.waitForURL("**/lab.html");
  await page.waitForLoadState("networkidle");
  await page.waitForTimeout(300);
  await agent.aiAct('Click the "Rocket flight" tab');
  await page.waitForTimeout(300);
  if (hasKey) {
    await agent.aiAssert(
      "The Trajectory bench displays the rocket flight altitude and vertical speed plot up to 7000 m with ROCKET FLIGHT selected"
    );
    await page.locator("#air").scrollIntoViewIfNeeded();
    await page.waitForTimeout(250);
    await agent.aiAssert(
      "The Allocation panel displays clearly legible dark numeric throttle values beside the four motor bars, and the Atmosphere column panel shows an ISA 0–20 KM curve with subtle grid lines and a dashed tropopause line"
    );
  } else {
    await expect(page.locator("#traceNote")).toContainText("400 N");
    await expect(page.locator("#isaCurve")).toBeVisible();
  }

  // Mobile 390px horizontal overflow checks on both pages
  await page.setViewportSize({ width: 390, height: 844 });
  for (const p of ["index.html", "lab.html"]) {
    await page.goto(`${ORIGIN}/${p}`);
    await page.waitForLoadState("networkidle");
    const overflow = await page.evaluate(() => document.documentElement.scrollWidth > window.innerWidth + 1);
    expect(overflow, `${p} overflows horizontally at 390px`).toBe(false);
  }

  expect(errors).toEqual([]);
});
