// Opening a model that uses another file, with the file window of the browser. Started by run.jl.
import assert from "node:assert/strict";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const load = name => { try { return require(name); } catch { return null; } };
const { chromium } = load("playwright-core") ?? require("playwright");
const [url, found, lost] = process.argv.slice(2);
const executablePath = process.env.BROWSER_PATH;
const browser = await chromium.launch(executablePath ? { executablePath } : process.env.CI ? { channel: "chrome" } : {});
const page = await browser.newPage({ viewport: { width: 1400, height: 900 } });
const errors = [];
page.on("pageerror", error => errors.push(error.message));
// A test cannot use the file window of the system, so take the way for browsers without it.
await page.addInitScript(() => { delete window.showOpenFilePicker; delete Window.prototype.showOpenFilePicker; });
await page.goto(url);
await page.waitForSelector(".library-item");
await page.waitForTimeout(500);

const state = () => page.evaluate(async () => {
  const { app } = await import("./model.js");
  return { name: app.root.name, place: app.place, path: app.modelPath, problems: app.problems.map(p => p.message) };
});
async function open(file, name) {
  await page.setInputFiles("#file-input", file);
  for (let k = 0; k < 100 && (await state()).name !== name; k++) await page.waitForTimeout(200);
  await page.waitForTimeout(1000);                     // for the check of the new model
  const now = await state();
  assert.equal(now.name, name);
  return now;
}

const first = await open(found, "autopilot_modes");
assert.equal(first.place, "file");
assert.deepEqual(first.problems, []);
// The first run also compiles. A later one can be over before this test could see the button disabled.
const answer = page.waitForResponse(response => response.url().endsWith("/api/simulate"), { timeout: 180000 });
await page.click("#run");
assert.equal((await answer).status(), 200);
await page.waitForFunction(() => !document.querySelector("#run").disabled);
assert.equal(await page.textContent("#state"), "Ready");
assert.deepEqual((await state()).problems, []);
console.log("  ✓ a model opened in the browser finds the files beside it");

const second = await open(lost, "lost");
assert.equal(second.place, "unknown");
assert.match(second.problems[0], /there is no file/);
assert.match(await page.textContent("#problems"), /open_editor\("path\/to\/lost\.toml"\)/);
if (process.env.PICTURE_OPEN) await page.screenshot({ path: process.env.PICTURE_OPEN });
console.log("  ✓ and otherwise the page says how to open it");

assert.deepEqual(errors, []);
await browser.close();
