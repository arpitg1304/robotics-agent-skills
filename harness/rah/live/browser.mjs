// Open the rah live page in Chrome through the Playwright that ships with the ARMATURE checkout.
// Usage: node browser.mjs <url> <armature_home> <headed|headless> [record_dir] [fps]
// With record_dir, screenshots of the page are written there as numbered PNGs.
// Runs until its stdin closes (the harness exits) or the window is closed.
import path from "node:path";
import { pathToFileURL } from "node:url";

const [url, home, mode = "headed", recordDir = "", recordFps = "6"] = process.argv.slice(2);
const { chromium } = await import(pathToFileURL(path.join(home, "node_modules", "playwright", "index.mjs")).href);

const headless = mode === "headless";
const browser = await chromium.launch({
  channel: process.env.RAH_BROWSER_CHANNEL || "chrome",
  headless,
  // Chrome slows timers to one per second in pages it treats as hidden or occluded, which a
  // headless page, or a window behind other windows, is. The run must not depend on that.
  args: [
    "--disable-background-timer-throttling",
    "--disable-renderer-backgrounding",
    "--disable-backgrounding-occluded-windows",
    ...(headless ? [] : ["--window-size=1600,960"]),
  ],
});
const page = await browser.newPage({ viewport: headless ? { width: 1600, height: 960 } : null });
page.on("pageerror", (error) => process.stderr.write(`page error: ${error.message}\n`));
await page.goto(url);

if (recordDir) {
  const { mkdirSync } = await import("node:fs");
  mkdirSync(recordDir, { recursive: true });
  const period = 1000 / Number(recordFps);
  let index = 0;
  (async () => {
    for (;;) {
      const started = Date.now();
      try {
        await page.screenshot({ path: path.join(recordDir, String(index++).padStart(5, "0") + ".png") });
      } catch {
        return; // page closed
      }
      await new Promise((r) => setTimeout(r, Math.max(0, period - (Date.now() - started))));
    }
  })();
}

let closing = false;
async function close() {
  if (closing) return;
  closing = true;
  await browser.close().catch(() => {});
  process.exit(0);
}
process.stdin.on("end", close);
process.stdin.resume();
page.on("close", close);
browser.on("disconnected", () => process.exit(0));
