// One plot or several in the window of a scope: kept in the model, and all of them visible. Started by run.jl.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const load = name => { try { return require(name); } catch { return null; } };
const { chromium } = load("playwright-core") ?? require("playwright");
const [url, file] = process.argv.slice(2);
const executablePath = process.env.BROWSER_PATH;
const browser = await chromium.launch(executablePath ? { executablePath } : process.env.CI ? { channel: "chrome" } : {});
const page = await browser.newPage({ viewport: { width: 1400, height: 900 } });
page.setDefaultTimeout(10000);
const errors = [];
page.on("pageerror", error => errors.push(error.message));
await page.goto(url);
await page.waitForSelector("path.wire", { state: "attached" });
// The first run also compiles. A later one can be over before this test could see the button disabled.
const answer = page.waitForResponse(response => response.url().endsWith("/api/simulate"), { timeout: 180000 });
await page.click("#run");
assert.equal((await answer).status(), 200);
await page.waitForFunction(() => !document.querySelector("#run").disabled);
await page.evaluate(async () => { const scopes = await import("./scopes.js"); scopes.openScope("few"); });

const scope = name => page.getByRole("dialog", { name: `Scope ${name}` });
const choose = (name, layout) => scope(name).getByLabel("Plots").selectOption(layout);
const stored = name => page.evaluate(async name => (await import("./model.js")).app.root.blocks.find(b => b.name === name).layout, name);
const height = async name => (await scope(name).boundingBox()).height;
const plotCount = (name, count) => page.waitForFunction(([name, count]) =>
  document.querySelector(`[aria-label="Scope ${name}"]`).querySelectorAll(".pane .curve").length >= count
  && document.querySelector(`[aria-label="Scope ${name}"]`).querySelectorAll(".pane").length === count, [name, count]);
// Every plot is drawn, and lies within the place for plots, which does not scroll.
const allVisible = name => scope(name).evaluate(node => {
  const place = node.querySelector(".panes"), area = place.getBoundingClientRect(), layer = document.querySelector("#scopes").getBoundingClientRect();
  return place.scrollHeight <= place.clientHeight + 1 && node.getBoundingClientRect().bottom <= layer.bottom + 1 && node.getBoundingClientRect().top >= layer.top - 1
    && [...node.querySelectorAll(".pane")].every(pane => { const box = pane.getBoundingClientRect(); return pane.querySelector(".curve") && box.top >= area.top - 1 && box.bottom <= area.bottom + 1; });
});

async function check(name, action) {
  await action();
  assert.deepEqual(errors, [], name);
  console.log("  ✓ " + name);
}

await check("separate plots are kept in the model, and the window gets higher", async () => {
  await plotCount("few", 1);
  const before = await height("few");
  await choose("few", "separate");
  await plotCount("few", 4);
  assert.equal(await stored("few"), "separate");
  assert.ok(await height("few") > before);
  assert.ok(await allVisible("few"));
  // The results of the run are still those of this model.
  assert.ok(!(await scope("few").locator("footer").textContent()).includes("has changed"));
  await choose("few", "overlay");
  await plotCount("few", 1);
  assert.equal(await stored("few"), undefined);
  assert.equal(await height("few"), before);
});

await check("undo and redo also change the window", async () => {
  await page.locator("#undo").click();
  await plotCount("few", 4);
  assert.equal(await scope("few").getByLabel("Plots").inputValue(), "separate");
  await page.locator("#redo").click();
  await plotCount("few", 1);
});

await check("a height chosen by the user stays", async () => {
  await scope("few").evaluate(node => { node.style.height = "650px"; });
  await choose("few", "separate");
  await plotCount("few", 4);
  assert.ok(await height("few") >= 650 && await allVisible("few"));
  await scope("few").evaluate(node => { node.style.height = "500px"; });
  await choose("few", "overlay");
  await plotCount("few", 1);
  assert.equal(await height("few"), 500);
  await choose("few", "separate");
  await plotCount("few", 4);
});

await check("many plots stand in columns", async () => {
  await page.evaluate(async () => (await import("./scopes.js")).openScope("many"));
  await plotCount("many", 1);
  await choose("many", "separate");
  await plotCount("many", 12);
  assert.ok(await allVisible("many"));
  // Also after the window was made smaller.
  await scope("many").evaluate(node => { node.style.height = "560px"; });
  await page.waitForTimeout(300);
  assert.ok(await allVisible("many"));
  if (process.env.PICTURE) await page.screenshot({ path: process.env.PICTURE });
});

await check("the file keeps it, and a new run too", async () => {
  await page.click("#run");
  await page.waitForFunction(() => !document.querySelector("#run").disabled);
  await plotCount("few", 4);
  await page.keyboard.press("Control+s");
  await page.waitForFunction(() => document.body.innerText.includes("Saved."));
  assert.equal(readFileSync(file, "utf8").match(/layout = "separate"/g).length, 2);
});
await browser.close();
