// The spectrum of a signal in a scope, also in dB. Started by run.jl.
import assert from "node:assert/strict";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const load = name => { try { return require(name); } catch { return null; } };
const { chromium } = load("playwright-core") ?? require("playwright");
const executablePath = process.env.BROWSER_PATH;
const browser = await chromium.launch(executablePath ? { executablePath } : process.env.CI ? { channel: "chrome" } : {});
const page = await browser.newPage({ viewport: { width: 1400, height: 900 } });
page.setDefaultTimeout(10000);
const errors = [];
page.on("pageerror", error => errors.push(error.message));
await page.goto(process.argv[2]);
await page.waitForSelector(".library-item");
// The first run also compiles. A later one can be over before this test could see the button disabled.
const answer = page.waitForResponse(response => response.url().endsWith("/api/simulate"), { timeout: 180000 });
await page.click("#run");
assert.equal((await answer).status(), 200);
await page.waitForFunction(() => !document.querySelector("#run").disabled);
await page.evaluate(async () => (await import("./scopes.js")).openScope("view"));

const scope = page.locator(".scope-window"), chart = scope.locator(".plot-svg");
const button = name => scope.getByRole("button", { name, exact: true });
const axis = name => scope.locator(".plot-svg text").getByText(name, { exact: true });

async function check(name, action) {
  await action();
  assert.deepEqual(errors, [], name);
  console.log("  ✓ " + name);
}

// The highest value near a frequency, read by moving the pointer over the plot.
async function peakNear(frequency) {
  const box = await chart.boundingBox();
  let best = -Infinity;
  for (let x = 70; x < box.width - 16; x += 1) {
    await page.mouse.move(box.x + x, box.y + box.height / 2);
    const [at, value] = await scope.evaluate(node => [node.querySelector("footer span:last-child").textContent, node.querySelector(".legend strong").textContent]);
    if (Math.abs(parseFloat(at) - frequency) < 0.4) best = Math.max(best, parseFloat(value));
  }
  return best;
}
const near = (value, wanted, most) => assert.ok(Math.abs(value - wanted) < most, `${value} is not near ${wanted}`);

await check("dB is offered only for a spectrum", async () => {
  await axis("Time (s)").waitFor();
  assert.equal(await button("dB").isVisible(), false);
  await button("Spectrum").click();
  await axis("Amplitude").waitFor();
  assert.equal(await button("dB").isVisible(), true);
});

await check("in dB, a weak frequency shows beside a strong one", async () => {
  await button("dB").click();
  await axis("Amplitude (dB)").waitFor();
  assert.equal(await button("dB").getAttribute("aria-pressed"), "true");
  // A pixel is up to half the way to the next frequency, where the peak is 3 dB lower.
  near(await peakNear(1), 20 * Math.log10(2), 3);
  near(await peakNear(5), 20 * Math.log10(0.002), 3);
  // The peaks are narrow, so there is next to nothing between them.
  assert.ok(await peakNear(5.7) < -100);
  if (process.env.PICTURE_SPECTRUM) await page.screenshot({ path: process.env.PICTURE_SPECTRUM });
});

const labels = () => chart.evaluate(node => [...node.querySelectorAll('text[text-anchor="middle"]')].map(t => t.textContent).filter(t => t !== "" && !isNaN(t)).map(Number));
// Where a frequency is on the plot.
const placeOf = frequency => chart.evaluate((node, f) => Number([...node.querySelectorAll('text[text-anchor="middle"]')].find(t => t.textContent === String(f)).getAttribute("x")), frequency);

await check("the frequency axis is logarithmic, also when zoomed", async () => {
  const [a, b, c] = [await placeOf(0.1), await placeOf(1), await placeOf(0.2)];
  near((c - a) / (b - a), Math.log10(2), 0.01);
  const box = await chart.boundingBox(), y = box.y + box.height / 2;
  await page.mouse.move(box.x + b - 20, y);
  await page.mouse.down();
  await page.mouse.move(box.x + b + 40, y, { steps: 5 });
  await page.mouse.up();
  const seen = await labels();
  assert.ok(seen.length >= 3 && seen.every(f => f > 0.7 && f < 1.5), `the labels are ${seen}`);
  near(await peakNear(1), 20 * Math.log10(2), 0.3);
  if (process.env.PICTURE_SPECTRUM) await page.screenshot({ path: process.env.PICTURE_SPECTRUM + ".zoom.png" });
  await button("Fit").click();
});

await check("it stays 120 dB or less below the highest peak", async () => {
  const lowest = await chart.evaluate(node => Math.min(...[...node.querySelectorAll('text[text-anchor="end"]')].map(t => Number(t.textContent))));
  assert.ok(lowest >= 6 - 140, `the axis goes down to ${lowest} dB`);
});

await check("pressing it again gives the amplitudes back", async () => {
  await button("dB").click();
  await axis("Amplitude").waitFor();
  near(await peakNear(1), 2, 0.2);
  await button("Time").click();
  await axis("Time (s)").waitFor();
  assert.equal(await button("dB").isVisible(), false);
});
await browser.close();
