// Run from the repository root after scoring the demo. Pass its printed URL.
const assert = require("node:assert/strict");
const path = require("node:path");
const { chromium } = require(
  require.resolve("playwright", {
    paths: [process.env.ARMATURE_HOME || path.resolve("../ARMATURE")],
  }),
);
(async () => {
  const browser = await chromium.launch({
    channel: process.env.ARMATURE_BROWSER_CHANNEL || "chrome",
  });
  try {
    const page = await browser.newPage({
      viewport: { width: 1440, height: 880 },
    });
    const errors = [];
    page.setDefaultTimeout(15000);
    page.on("pageerror", (e) => {
      errors.push(e.message);
      console.error(e.message);
    });
    await page.emulateMedia({ reducedMotion: "no-preference" });
    await page.goto(process.argv[2]);
    await page.waitForSelector("#play:enabled");
    const text = (id) => page.locator("#" + id).innerText();
    assert.equal(await text("play"), "Pause");
    for (const [name, title] of [
      ["baseline", "The jaws stopped"],
      ["edit", "Codex added"],
      ["lift", "Same block"],
      ["sort", "Both blocks"],
      ["error", "Just outside"],
      ["clearance", "Codex raised"],
      ["final", "One last"],
      ["result", "All four"],
    ]) {
      await page
        .locator("#title")
        .filter({ hasText: title })
        .waitFor({ timeout: 30000 });
      console.log(name, await text("time"));
      await page.screenshot({ path: "runs/story-" + name + ".png" });
    }
    await page.getByRole("button", { name: "Replay", exact: true }).waitFor();
    assert.equal(await text("time"), "0:50 / 0:50");
    assert.match(await text("scores"), /0\/4[\s\S]*3\/4[\s\S]*4\/4/);
    await page.click("#play");
    await page.click("#play");
    assert.equal(await text("play"), "Play");
    await page.emulateMedia({ reducedMotion: "reduce" });
    await page.setViewportSize({ width: 390, height: 844 });
    await page.reload();
    await page.waitForSelector("#play:enabled");
    assert.equal(await text("play"), "Play");
    await page.getByRole("button", { name: "Edit 1" }).click();
    assert.match(await text("code"), /grip_width_m/);
    await page.screenshot({ path: "runs/story-mobile.png" });
    assert(
      await page.evaluate(
        () => document.documentElement.scrollWidth <= innerWidth,
      ),
    );
    await page.goto(new URL("trials", process.argv[2]).href);
    await page.waitForSelector("#compareToggle:enabled");
    assert.deepEqual(errors, []);
    console.log(
      "PASS uninterrupted story, replay, mobile reduced motion and inspection",
    );
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
