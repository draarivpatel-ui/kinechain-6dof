import { createRequire } from 'node:module';
import { execFileSync } from 'node:child_process';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { homedir, tmpdir } from 'node:os';
import path from 'node:path';
import fs from 'node:fs';

let chromium;
try {
  ({ chromium } = await import('playwright'));
} catch {
  const candidates = [];
  const npmCmd = process.platform === 'win32' ? 'npm.cmd' : 'npm';
  try { candidates.push(execFileSync(npmCmd, ['root', '-g'], { encoding: 'utf8' }).trim() + '/package.json'); } catch {}
  candidates.push(path.join(homedir(), '.npm-global/lib/node_modules/omniroute/package.json'));
  let loaded = false;
  for (const anchor of candidates) {
    try {
      const req = createRequire(anchor);
      ({ chromium } = req('playwright'));
      loaded = true;
      break;
    } catch {}
  }
  if (!loaded) throw new Error('Playwright not found');
}

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const pageUrl = pathToFileURL(path.join(root, 'index.html')).href;
const shotDir = path.join(tmpdir(), 'kinechain-browser-smoke');
fs.rmSync(shotDir, { recursive: true, force: true });
fs.mkdirSync(shotDir, { recursive: true });

const results = [];
const check = (name, ok, detail = '') => {
  results.push({ name, ok, detail });
  console.log(`${ok ? 'PASS' : 'FAIL'} ${name}${detail ? ' - ' + detail : ''}`);
};

const canvasPainted = id => {
  const c = document.getElementById(id);
  if (!c) return -1;
  const g = c.getContext('2d');
  if (!g || !c.width || !c.height) return 0;
  const data = g.getImageData(0, 0, c.width, c.height).data;
  const base = data[0] + ',' + data[1] + ',' + data[2] + ',' + data[3];
  let diff = 0;
  for (let i = 0; i < data.length; i += 4 * 17) {
    const px = data[i] + ',' + data[i + 1] + ',' + data[i + 2] + ',' + data[i + 3];
    if (px !== base) diff++;
  }
  return diff;
};

async function overflowState(page) {
  return page.evaluate(() => {
    const width = window.innerWidth;
    const scroll = Math.max(document.documentElement.scrollWidth, document.body.scrollWidth);
    const insideScroller = el => {
      for (let node = el.parentElement; node && node !== document.body; node = node.parentElement) {
        const cs = getComputedStyle(node);
        if ((cs.overflowX === 'auto' || cs.overflowX === 'scroll') && node.scrollWidth > node.clientWidth) return true;
      }
      return false;
    };
    const offenders = [...document.querySelectorAll('body *')]
      .filter(el => {
        const r = el.getBoundingClientRect();
        const cs = getComputedStyle(el);
        return cs.display !== 'none' && cs.visibility !== 'hidden' && !insideScroller(el) && (r.right > width + 0.5 || r.left < -0.5);
      })
      .slice(0, 6)
      .map(el => {
        const r = el.getBoundingClientRect();
        return `${el.tagName.toLowerCase()}${el.id ? '#' + el.id : ''}.${String(el.className || '').split(' ')[0]}@${Math.round(r.left)}..${Math.round(r.right)}`;
      });
    return { overflow: scroll - width, offenders };
  });
}

async function checkNoOverflow(page, tag, label) {
  const s = await overflowState(page);
  check(`${tag} ${label} zero horizontal overflow`, s.overflow <= 0 && s.offenders.length === 0, `${s.overflow}px${s.offenders.length ? '; ' + s.offenders.join(', ') : ''}`);
}

async function auditViewport(browser, width, height) {
  const tag = `${width}x${height}`;
  const context = await browser.newContext({
    viewport: { width, height },
    colorScheme: 'dark'
  });
  const page = await context.newPage();
  const consoleErrors = [];
  const pageErrors = [];
  const requests = [];
  page.on('console', m => { if (m.type() === 'error') consoleErrors.push(m.text()); });
  page.on('pageerror', e => pageErrors.push(String(e)));
  page.on('request', r => requests.push(r.url()));
  page.on('requestfailed', r => consoleErrors.push('requestfailed ' + r.url()));

  await page.goto(pageUrl, { waitUntil: 'load' });
  await page.waitForFunction(() => window.KineChain && document.getElementById('engineBadge').textContent.includes('engine ready'));
  check(`${tag} engine boots`, true, await page.textContent('#engineBadge'));
  await checkNoOverflow(page, tag, 'initial');

  for (const id of ['sideCanvas', 'topCanvas']) {
    const painted = await page.evaluate(canvasPainted, id);
    check(`${tag} ${id} painted`, painted > 80, `diff px=${painted}`);
  }

  await page.click('#solveIkBtn');
  await page.waitForFunction(() => /IK (converged|stalled)/.test(document.getElementById('statusLine').textContent));
  const ikStatus = await page.textContent('#statusLine');
  check(`${tag} default IK target converges`, ikStatus.includes('IK converged'), ikStatus.slice(0, 90));

  await page.fill('#seqX', '0.50');
  await page.fill('#seqY', '0.00');
  await page.fill('#seqZ', '0.30');
  await page.fill('#seqDwell', '0.7');
  await page.click('#seqAddBtn');
  await page.fill('#seqX', '0.50');
  await page.fill('#seqY', '-0.20');
  await page.fill('#seqZ', '0.40');
  await page.fill('#seqDwell', '0');
  await page.click('#seqAddBtn');
  await page.click('#seqPlanBtn');
  await page.waitForFunction(() => document.getElementById('seqStatus').textContent.includes('segments over'));
  const seqStatus = await page.textContent('#seqStatus');
  check(`${tag} cubic sequencer plan completes`, /segments over .* via cubic/.test(seqStatus), seqStatus.slice(0, 100));
  check(`${tag} sequencer reports sampled joint-limit state`, seqStatus.includes('Sampled trajectory joint'), seqStatus.slice(0, 160));
  const riskPaint = await page.evaluate(canvasPainted, 'riskStrip');
  check(`${tag} risk strip painted`, riskPaint > 20, `diff px=${riskPaint}`);

  await page.click('#selfTestBtn');
  await page.waitForFunction(() => !document.getElementById('selfTestOut').hidden && document.getElementById('selfTestOut').textContent.includes('passed'));
  const selfText = await page.textContent('#selfTestOut');
  const match = selfText.match(/Self tests on [^:]+: (\d+)\/(\d+) passed/);
  check(`${tag} in-page self-tests all pass`, !!match && match[1] === match[2], match ? `${match[1]}/${match[2]}` : 'summary missing');
  await checkNoOverflow(page, tag, 'final');
  await page.screenshot({ path: path.join(shotDir, `kinechain-${tag}.png`), fullPage: true });

  const external = requests.filter(u =>
    !u.startsWith('file:') && !u.startsWith('data:') && !u.startsWith('blob:') &&
    !u.startsWith('about:') && !u.startsWith('chrome:'));
  check(`${tag} zero external network requests`, external.length === 0, external.slice(0, 3).join(', ') || 'clean');
  check(`${tag} zero console errors`, consoleErrors.length === 0, consoleErrors.slice(0, 3).join(' | ') || 'clean');
  check(`${tag} zero uncaught page errors`, pageErrors.length === 0, pageErrors.slice(0, 3).join(' | ') || 'clean');
  await context.close();
}

const browserArgs = ['--mute-audio'];
if (process.env.KINECHAIN_BROWSER_NO_SANDBOX === '1') browserArgs.push('--no-sandbox');
let browser;
try {
  browser = await chromium.launch({ channel: 'chrome', headless: true, args: browserArgs });
} catch {
  console.log('Chrome channel unavailable; using bundled Chromium.');
  browser = await chromium.launch({ headless: true, args: browserArgs });
}
for (const [w, h] of [[1440, 900], [390, 844]]) {
  try {
    await auditViewport(browser, w, h);
  } catch (e) {
    check(`${w}x${h} fatal`, false, String(e).slice(0, 300));
  }
}
await browser.close();
const failed = results.filter(r => !r.ok).length;
console.log(`\nBrowser smoke: ${results.length} checks, ${results.length - failed} passed, ${failed} failed.`);
console.log(`Screenshots: ${shotDir}`);
process.exit(failed ? 1 : 0);
