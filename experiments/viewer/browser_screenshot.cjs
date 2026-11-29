// Screenshot the live viewer page after its latest Cycles frame arrives.
// node browser_screenshot.cjs <playwright-package-dir> <viewer-url> <output-prefix>
// Playwright and its Firefox build are external; set PLAYWRIGHT_BROWSERS_PATH.
// VIEWER_HEIGHT (default 900) makes the page taller, e.g. to show the whole sidebar.
const fs = require('node:fs');
const path = require('node:path');

const [playwrightDir, viewerUrl, prefix] = process.argv.slice(2);
const {firefox} = require(path.resolve(playwrightDir));

(async () => {
  const browser = await firefox.launch({headless: true});
  try {
    // #scene is the viewport minus the 370 px side panel: a 1600 x 900 frame.
    const height = Number(process.env.VIEWER_HEIGHT ?? 900);
    const page = await browser.newPage({viewport: {width: 1970, height}});
    const errors = [];
    page.on('pageerror', error => errors.push(error.message));
    const url = new URL(viewerUrl);
    url.searchParams.set('debug', '1');
    await page.goto(url.href);
    await page.waitForFunction(() => {
      if (document.body.dataset.error) return true;
      const debug = window.__xboxViewerDebug;
      if (!debug) return false;
      const state = debug.inspect();
      return state.ready && state.cycles.frame > 0 && state.cycles.frame === state.cycles.request
        && !state.cycles.running;
    }, null, {timeout: 1_200_000, polling: 1000});
    const state = await page.evaluate(() => {
      const debug = window.__xboxViewerDebug;
      const inspected = debug.inspect();
      let shellPick;
      try {
        shellPick = debug.findVisiblePick('05_Controller_Body_VISUAL_UNCALIBRATED');
      } catch (error) {
        shellPick = String(error);
      }
      return {error: document.body.dataset.error ?? null, verifiedBindings: inspected.verifiedBindings,
        materialStats: inspected.materialStats, cycles: inspected.cycles, shellPick};
    });
    await page.screenshot({path: `${prefix}_page.png`});
    await page.locator('#scene img').screenshot({path: `${prefix}_cycles_frame.png`});
    fs.writeFileSync(`${prefix}_state.json`, JSON.stringify({...state, errors}, null, 2) + '\n');
    console.log(JSON.stringify({error: state.error, errors, cycles: state.cycles}));
  } finally {
    await browser.close();
  }
})().catch(error => {
  console.error(error);
  process.exit(1);
});
