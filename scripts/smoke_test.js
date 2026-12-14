const { chromium } = require('playwright');

const BASE = process.env.SMOKE_BASE || 'http://127.0.0.1:8080';
const results = [];
function check(name, ok, detail = '') {
  results.push(`${ok ? 'PASS' : 'FAIL'}  ${name}${detail ? '  — ' + detail : ''}`);
  return ok;
}

(async () => {
  const browser = await chromium.launch({ channel: 'chrome' });
  const errors = [];
  const ctx = await browser.newContext({ viewport: { width: 1440, height: 900 } });
  const page = await ctx.newPage();
  page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()); });
  page.on('pageerror', (e) => errors.push('pageerror: ' + e.message));

  await page.goto(BASE + '/', { waitUntil: 'networkidle' });
  check('home: no horizontal overflow',
    await page.evaluate(() => document.documentElement.scrollWidth <= window.innerWidth + 1),
    await page.evaluate(() => `${document.documentElement.scrollWidth} vs ${window.innerWidth}`));
  check('home: theme attribute set', !!(await page.getAttribute('html', 'data-theme')));
  check('home: hero canvas sized', await page.evaluate(() => {
    const c = document.querySelector('[data-shader]');
    return !!c && c.width > 100 && c.height > 100;
  }));
  check('home: featured cards', (await page.locator('.card').count()) >= 3,
    String(await page.locator('.card').count()));
  check('home: no raw LaTeX in excerpts', await page.evaluate(() =>
    !/\\begin\{|\\phi|\$\$/.test(document.querySelector('main, body').innerText)));
  check('home: note rows', (await page.locator('.row').count()) > 5);
  await page.screenshot({ path: '/tmp/shot-home-dark.png', fullPage: false });

  // theme toggle
  const initial = await page.getAttribute('html', 'data-theme');
  await page.click('[data-theme-toggle]');
  const toggled = await page.getAttribute('html', 'data-theme');
  check('theme toggle flips theme', toggled !== initial, `${initial} -> ${toggled}`);
  await page.screenshot({ path: '/tmp/shot-home-light.png' });
  // persistence
  await page.reload({ waitUntil: 'networkidle' });
  check('theme persists after reload', (await page.getAttribute('html', 'data-theme')) === toggled);
  await page.click('[data-theme-toggle]');

  // search
  await page.keyboard.press('Meta+k');
  await page.waitForSelector('[data-search-dialog][open]');
  await page.fill('[data-search-dialog] input', '手机壳');
  await page.waitForTimeout(1200);
  const hits = await page.locator('[data-search-results] a').count();
  check('search returns results', hits > 0, String(hits));
  const box = await page.locator('[data-search-dialog]').boundingBox();
  const cx = box.x + box.width / 2;
  const cy = box.y + box.height / 2;
  check('search dialog is centred',
    Math.abs(cx - 720) < 2 && Math.abs(cy - 450) < 2,
    `centre ${Math.round(cx)},${Math.round(cy)}`);
  await page.keyboard.press('Escape');

  // post page
  const post = '/2020/11/29/Rotation/';
  await page.goto(BASE + post, { waitUntil: 'networkidle' });
  check('post: no horizontal overflow',
    await page.evaluate(() => document.documentElement.scrollWidth <= window.innerWidth + 1),
    await page.evaluate(() => `${document.documentElement.scrollWidth} vs ${window.innerWidth}`));
  const katex = await page.evaluate(() => ({
    display: document.querySelectorAll('.katex-display').length,
    errors: document.querySelectorAll('.katex-error').length,
    inline: document.querySelectorAll('.katex').length,
    raw: (document.querySelector('.prose').innerText.match(/\\begin\{|\\phi/g) || []).length
  }));
  check('post: KaTeX rendered', katex.display > 3 && katex.errors === 0,
    JSON.stringify(katex));
  check('post: no raw LaTeX left', katex.raw === 0, String(katex.raw));
  check('post: code blocks decorated', (await page.locator('.code-block').count()) > 0,
    String(await page.locator('.code-block').count()));
  check('post: tables wrapped', await page.evaluate(() =>
    [...document.querySelectorAll('.prose table')].every((t) => t.closest('.table-wrap'))));
  check('post: TOC built', (await page.locator('[data-toc] a').count()) > 3,
    String(await page.locator('[data-toc] a').count()));
  check('post: series nav shown', (await page.locator('.series-nav').count()) === 1);
  check('post: related posts', (await page.locator('.related .card').count()) >= 1);
  await page.screenshot({ path: '/tmp/shot-post.png' });

  // scroll sync of TOC
  await page.evaluate(() => window.scrollTo(0, document.body.scrollHeight * 0.55));
  await page.waitForTimeout(500);
  check('post: TOC scroll spy active', (await page.locator('[data-toc] a.is-active').count()) > 0);
  check('post: progress bar moved', await page.evaluate(() =>
    parseFloat(getComputedStyle(document.querySelector('.progress')).transform.split(',')[0].replace(/[^0-9.]/g, '')) > 0.1));
  const pill = await page.evaluate(() => {
    const el = document.querySelector('[data-toc-pill]');
    const active = document.querySelector('[data-toc] a.is-active');
    if (!el) return null;
    return {
      on: el.classList.contains('is-on'),
      visibility: getComputedStyle(el).visibility,
      label: el.querySelector('[data-toc-label]').textContent.trim(),
      active: active ? active.textContent.trim() : '',
    };
  });
  check('post: section pill visible after header',
    !!pill && pill.on && pill.visibility === 'visible', JSON.stringify(pill));
  check('post: section pill tracks active heading',
    !!pill && !!pill.active && pill.label === pill.active, JSON.stringify(pill));
  check('post: sidebar toc stays in view', await page.evaluate(() => {
    const r = document.querySelector('aside#post-toc .toc').getBoundingClientRect();
    return r.top >= 0 && r.top < window.innerHeight && r.bottom > 0;
  }));
  await page.click('[data-toc-pill]');
  check('post: section pill focuses the sidebar toc',
    await page.evaluate(() => !!document.activeElement.closest('[data-toc]')));

  // copy button
  const copyLabel = await page.locator('.copy-btn').first().textContent();
  check('post: copy button present', copyLabel.trim() === 'copy');

  // AI compute article: rich post, three charts, series 3/6
  const compute = '/2026/12/13/ai-compute-chain-research-notes/';
  await page.goto(BASE + compute, { waitUntil: 'networkidle' });
  check('compute: title', (await page.locator('h1').innerText()).includes('AI 算力'));
  check('compute: three charts ready', (await page.locator('[data-chart-ready="true"]').count()) === 3,
    String(await page.locator('[data-chart-ready="true"]').count()));
  check('compute: chart status clean', (await page.locator('[data-chart-status].is-error').count()) === 0);
  check('compute: TOC built', (await page.locator('[data-toc] a').count()) > 8,
    String(await page.locator('[data-toc] a').count()));
  check('compute: series nav 3/7', (await page.locator('.series-nav__count').innerText()).trim() === '3 / 7');
  check('compute: AI badge', (await page.locator('.badge--ai').count()) >= 1);

  // Semiconductor article: rich post, three charts, series 4/6
  const semi = '/2026/12/13/semiconductor-chain-research-notes/';
  await page.goto(BASE + semi, { waitUntil: 'networkidle' });
  check('semi: title', (await page.locator('h1').innerText()).includes('半导体'));
  check('semi: three charts ready', (await page.locator('[data-chart-ready="true"]').count()) === 3,
    String(await page.locator('[data-chart-ready="true"]').count()));
  check('semi: chart status clean', (await page.locator('[data-chart-status].is-error').count()) === 0);
  check('semi: TOC built', (await page.locator('[data-toc] a').count()) > 8,
    String(await page.locator('[data-toc] a').count()));
  check('semi: series nav 4/7', (await page.locator('.series-nav__count').innerText()).trim() === '4 / 7');

  // AI Berkshire checklist article: no charts, five gates, series 5/6
  const berkshire = '/2026/12/13/ai-berkshire-compute-semi-checklist/';
  await page.goto(BASE + berkshire, { waitUntil: 'networkidle' });
  check('berkshire: title', (await page.locator('h1').innerText()).includes('AI Berkshire'));
  check('berkshire: TOC built', (await page.locator('[data-toc] a').count()) > 10,
    String(await page.locator('[data-toc] a').count()));
  check('berkshire: series nav 5/7', (await page.locator('.series-nav__count').innerText()).trim() === '5 / 7');
  check('berkshire: AI badge', (await page.locator('.badge--ai').count()) >= 1);
  check('berkshire: no chart markup', (await page.locator('[data-chart]').count()) === 0);
  check('semi: AI badge', (await page.locator('.badge--ai').count()) >= 1);

  // Phone-case article: rich post, four charts, series 6/6
  const phone = '/2026/12/13/phone-case-chain-research-notes/';
  await page.goto(BASE + phone, { waitUntil: 'networkidle' });
  check('phone: title', (await page.locator('h1').innerText()).includes('手机壳'));
  check('phone: four charts ready', (await page.locator('[data-chart-ready="true"]').count()) === 4,
    String(await page.locator('[data-chart-ready="true"]').count()));
  check('phone: chart status clean', (await page.locator('[data-chart-status].is-error').count()) === 0);
  check('phone: TOC built', (await page.locator('[data-toc] a').count()) > 10,
    String(await page.locator('[data-toc] a').count()));
  check('phone: series nav 6/7', (await page.locator('.series-nav__count').innerText()).trim() === '6 / 7');
  check('phone: AI badge', (await page.locator('.badge--ai').count()) >= 1);

  // Beverage article: rich post, three charts, series 7/7
  const beverage = '/2026/12/13/milk-tea-coffee-sector-research-notes/';
  await page.goto(BASE + beverage, { waitUntil: 'networkidle' });
  check('beverage: title', (await page.locator('h1').innerText()).includes('奶茶'));
  check('beverage: three charts ready', (await page.locator('[data-chart-ready="true"]').count()) === 3,
    String(await page.locator('[data-chart-ready="true"]').count()));
  check('beverage: chart status clean', (await page.locator('[data-chart-status].is-error').count()) === 0);
  check('beverage: TOC built', (await page.locator('[data-toc] a').count()) > 8,
    String(await page.locator('[data-toc] a').count()));
  check('beverage: series nav 7/7', (await page.locator('.series-nav__count').innerText()).trim() === '7 / 7');
  check('beverage: AI badge', (await page.locator('.badge--ai').count()) >= 1);

  // Agent evaluation + Skill evaluation article: rich post, three charts, series Agent 评测笔记 1/2
  const agentEval = '/2026/12/13/agent-eval-dumatebench/';
  await page.goto(BASE + agentEval, { waitUntil: 'networkidle' });
  check('agent-eval: title', (await page.locator('h1').innerText()).includes('DuMateBench'));
  check('agent-eval: three charts ready', (await page.locator('[data-chart-ready="true"]').count()) === 3,
    String(await page.locator('[data-chart-ready="true"]').count()));
  check('agent-eval: chart status clean', (await page.locator('[data-chart-status].is-error').count()) === 0);
  check('agent-eval: TOC built', (await page.locator('[data-toc] a').count()) > 12,
    String(await page.locator('[data-toc] a').count()));
  check('agent-eval: series nav 1/2', (await page.locator('.series-nav__count').innerText()).trim() === '1 / 2');
  check('agent-eval: AI badge', (await page.locator('.badge--ai').count()) >= 1);

  // Agent memory evaluation article: rich post, three charts, series Agent 评测笔记 2/2
  const agentMemory = '/2026/12/13/agent-memory-evaluation/';
  await page.goto(BASE + agentMemory, { waitUntil: 'networkidle' });
  check('agent-memory: title', (await page.locator('h1').innerText()).includes('记忆'));
  check('agent-memory: three charts ready', (await page.locator('[data-chart-ready="true"]').count()) === 3,
    String(await page.locator('[data-chart-ready="true"]').count()));
  check('agent-memory: chart status clean', (await page.locator('[data-chart-status].is-error').count()) === 0);
  check('agent-memory: TOC built', (await page.locator('[data-toc] a').count()) > 10,
    String(await page.locator('[data-toc] a').count()));
  check('agent-memory: series nav 2/2', (await page.locator('.series-nav__count').innerText()).trim() === '2 / 2');
  check('agent-memory: AI badge', (await page.locator('.badge--ai').count()) >= 1);

  // mobile
  const mob = await ctx.newPage();
  await mob.setViewportSize({ width: 390, height: 844 });
  mob.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()); });
  await mob.goto(BASE + '/', { waitUntil: 'networkidle' });
  check('mobile: no horizontal overflow', await mob.evaluate(() =>
    document.documentElement.scrollWidth <= window.innerWidth + 1),
    await mob.evaluate(() => `${document.documentElement.scrollWidth} vs ${window.innerWidth}`));
  await mob.click('[data-nav-toggle]');
  check('mobile: menu opens', await mob.evaluate(() => document.querySelector('.nav').classList.contains('is-open')));
  await mob.screenshot({ path: '/tmp/shot-mobile.png' });
  await mob.goto(BASE + post, { waitUntil: 'networkidle' });
  check('mobile post: no horizontal overflow', await mob.evaluate(() =>
    document.documentElement.scrollWidth <= window.innerWidth + 1),
    await mob.evaluate(() => `${document.documentElement.scrollWidth} vs ${window.innerWidth}`));
  await mob.evaluate(() => window.scrollTo({ top: document.body.scrollHeight * 0.5, behavior: 'instant' }));
  await mob.waitForTimeout(350);
  const capsule = await mob.evaluate(() => {
    const b = document.querySelector('[data-toc-toggle]');
    if (!b) return null;
    const r = b.getBoundingClientRect();
    const active = document.querySelector('[data-toc] a.is-active');
    return {
      visible: !b.hidden && getComputedStyle(b).visibility === 'visible',
      inside: r.left >= 0 && r.right <= window.innerWidth + 1,
      label: b.querySelector('[data-toc-label]').textContent.trim(),
      active: active ? active.textContent.trim() : '',
    };
  });
  check('mobile post: capsule visible and inside viewport',
    !!capsule && capsule.visible && capsule.inside, JSON.stringify(capsule));
  check('mobile post: capsule tracks active section',
    !!capsule && !!capsule.active && capsule.label === capsule.active, JSON.stringify(capsule));
  await mob.click('[data-toc-toggle]');
  await mob.waitForTimeout(350);
  check('mobile post: sheet opens and capsule hides', await mob.evaluate(() =>
    document.querySelector('#post-toc').classList.contains('is-open') &&
    getComputedStyle(document.querySelector('[data-toc-toggle]')).visibility === 'hidden'));
  await mob.keyboard.press('Escape');
  await mob.waitForTimeout(350);
  check('mobile post: Escape returns focus to capsule', await mob.evaluate(() =>
    document.activeElement === document.querySelector('[data-toc-toggle]')));
  await mob.goto(BASE + compute, { waitUntil: 'networkidle' });
  check('mobile compute: no horizontal overflow', await mob.evaluate(() =>
    document.documentElement.scrollWidth <= window.innerWidth + 1),
    await mob.evaluate(() => `${document.documentElement.scrollWidth} vs ${window.innerWidth}`));
  check('mobile compute: charts ready', (await mob.locator('[data-chart-ready="true"]').count()) === 3,
    String(await mob.locator('[data-chart-ready="true"]').count()));
  await mob.goto(BASE + semi, { waitUntil: 'networkidle' });
  check('mobile semi: no horizontal overflow', await mob.evaluate(() =>
    document.documentElement.scrollWidth <= window.innerWidth + 1),
    await mob.evaluate(() => `${document.documentElement.scrollWidth} vs ${window.innerWidth}`));
  check('mobile semi: charts ready', (await mob.locator('[data-chart-ready="true"]').count()) === 3,
    String(await mob.locator('[data-chart-ready="true"]').count()));
  await mob.goto(BASE + berkshire, { waitUntil: 'networkidle' });
  check('mobile berkshire: no horizontal overflow', await mob.evaluate(() =>
    document.documentElement.scrollWidth <= window.innerWidth + 1),
    await mob.evaluate(() => `${document.documentElement.scrollWidth} vs ${window.innerWidth}`));
  await mob.goto(BASE + phone, { waitUntil: 'networkidle' });
  check('mobile phone: no horizontal overflow', await mob.evaluate(() =>
    document.documentElement.scrollWidth <= window.innerWidth + 1),
    await mob.evaluate(() => `${document.documentElement.scrollWidth} vs ${window.innerWidth}`));
  check('mobile phone: charts ready', (await mob.locator('[data-chart-ready="true"]').count()) === 4,
    String(await mob.locator('[data-chart-ready="true"]').count()));
  await mob.goto(BASE + beverage, { waitUntil: 'networkidle' });
  check('mobile beverage: no horizontal overflow', await mob.evaluate(() =>
    document.documentElement.scrollWidth <= window.innerWidth + 1),
    await mob.evaluate(() => `${document.documentElement.scrollWidth} vs ${window.innerWidth}`));
  check('mobile beverage: charts ready', (await mob.locator('[data-chart-ready="true"]').count()) === 3,
    String(await mob.locator('[data-chart-ready="true"]').count()));
  await mob.goto(BASE + agentEval, { waitUntil: 'networkidle' });
  check('mobile agent-eval: no horizontal overflow', await mob.evaluate(() =>
    document.documentElement.scrollWidth <= window.innerWidth + 1),
    await mob.evaluate(() => `${document.documentElement.scrollWidth} vs ${window.innerWidth}`));
  check('mobile agent-eval: charts ready', (await mob.locator('[data-chart-ready="true"]').count()) === 3,
    String(await mob.locator('[data-chart-ready="true"]').count()));
  const evalTables = await mob.evaluate(() => [...document.querySelectorAll('.prose .table-wrap')].map((wrap) => {
    const table = wrap.querySelector('table');
    const cols = Math.max(...[...table.rows].map((row) =>
      [...row.cells].reduce((n, cell) => n + (cell.colSpan || 1), 0)));
    return {
      cols,
      wide: table.classList.contains('table-wide'),
      scrollable: wrap.scrollWidth > wrap.clientWidth + 2
    };
  }));
  const wideEvalTables = evalTables.filter((t) => t.cols >= 4);
  const narrowEvalTables = evalTables.filter((t) => t.cols <= 3);
  check('mobile agent-eval: 4+ col tables wide and scrollable',
    wideEvalTables.length > 0 && wideEvalTables.every((t) => t.wide && t.scrollable),
    JSON.stringify(evalTables));
  check('mobile agent-eval: <=3 col tables fit',
    narrowEvalTables.every((t) => !t.scrollable), JSON.stringify(narrowEvalTables));
  await mob.goto(BASE + agentMemory, { waitUntil: 'networkidle' });
  check('mobile agent-memory: no horizontal overflow', await mob.evaluate(() =>
    document.documentElement.scrollWidth <= window.innerWidth + 1),
    await mob.evaluate(() => `${document.documentElement.scrollWidth} vs ${window.innerWidth}`));
  check('mobile agent-memory: charts ready', (await mob.locator('[data-chart-ready="true"]').count()) === 3,
    String(await mob.locator('[data-chart-ready="true"]').count()));

  // tags
  await page.goto(BASE + '/tags/', { waitUntil: 'networkidle' });
  const totalGroups = await page.locator('[data-tag-group]').count();
  await page.fill('[data-tag-filter]', 'slam');
  await page.waitForTimeout(400);
  const visibleGroups = await page.evaluate(() =>
    [...document.querySelectorAll('[data-tag-group]')].filter((g) => !g.hidden).length);
  check('tags: filter narrows groups', visibleGroups > 0 && visibleGroups < totalGroups,
    `${visibleGroups}/${totalGroups}`);

  // archive
  await page.goto(BASE + '/archive/', { waitUntil: 'networkidle' });
  check('archive: active rows', (await page.locator('.row').count()) >= 9,
    String(await page.locator('.row').count()));

  // series
  await page.goto(BASE + '/series/', { waitUntil: 'networkidle' });
  check('series: grouped lists', (await page.locator('.row').count()) >= 6,
    String(await page.locator('.row').count()));
  check('series: no horizontal overflow', await page.evaluate(() =>
    document.documentElement.scrollWidth <= window.innerWidth + 1));

  // crawl every note at phone width
  const notes = await page.evaluate(async () => (await (await fetch('/search.json')).json()).notes);
  const bad = [];
  const mathErrors = [];
  const wideBad = [];
  const crawl = await ctx.newPage();
  crawl.on('pageerror', (e) => errors.push('crawl: ' + e.message));
  for (const note of notes) {
    await crawl.setViewportSize({ width: 390, height: 844 });
    await crawl.goto(BASE + note.url, { waitUntil: 'domcontentloaded' });
    const row = await crawl.evaluate(() => ({
      sw: document.documentElement.scrollWidth,
      iw: window.innerWidth,
      kerr: document.querySelectorAll('.katex-error').length,
      pending: document.querySelectorAll('.kdmath:not(.is-rendered)').length,
      rendered: document.querySelectorAll('.katex').length,
      wideMisses: [...document.querySelectorAll('.prose table')].filter((t) => {
        const cols = Math.max(...[...t.rows].map((r) =>
          [...r.cells].reduce((n, c) => n + (c.colSpan || 1), 0)));
        return cols >= 4 && !t.classList.contains('table-wide');
      }).length
    }));
    if (row.sw > row.iw + 1) bad.push(note.url + ' ' + row.sw + '>' + row.iw);
    if (row.kerr || row.pending) mathErrors.push(note.url + ' err=' + row.kerr + ' pending=' + row.pending);
    if (row.wideMisses) wideBad.push(note.url + ' ' + row.wideMisses);
  }
  check('all notes: no mobile overflow', bad.length === 0, bad.slice(0, 4).join(' | '));
  check('all notes: no KaTeX errors', mathErrors.length === 0, mathErrors.slice(0, 4).join(' | '));
  check('all notes: 4+ col tables classified wide', wideBad.length === 0, wideBad.slice(0, 4).join(' | '));

  // Chinese edition
  const zh = await ctx.newPage();
  zh.on('console', (m) => { if (m.type() === 'error') errors.push('zh: ' + m.text()); });
  await zh.goto(BASE + '/zh/', { waitUntil: 'networkidle' });
  check('zh: html lang', (await zh.getAttribute('html', 'lang')) === 'zh');
  check('zh: nav labels translated', (await zh.locator('.nav__links').innerText()).includes('归档'));
  check('zh: archive rows', (await zh.locator('.row').count()) >= 6,
    String(await zh.locator('.row').count()));
  check('zh: no horizontal overflow', await zh.evaluate(() =>
    document.documentElement.scrollWidth <= window.innerWidth + 1));
  await zh.goto(BASE + '/zh/archive/', { waitUntil: 'networkidle' });
  check('zh archive: active rows', (await zh.locator('.row').count()) >= 9,
    String(await zh.locator('.row').count()));
  await zh.goto(BASE + '/zh/tags/', { waitUntil: 'networkidle' });
  const zhTotalGroups = await zh.locator('[data-tag-group]').count();
  await zh.fill('[data-tag-filter]', 'slam');
  await zh.waitForTimeout(400);
  check('zh tags: filter works', await zh.evaluate((total) =>
    [...document.querySelectorAll('[data-tag-group]')].filter((g) => !g.hidden).length > 0
    && [...document.querySelectorAll('[data-tag-group]')].filter((g) => !g.hidden).length < total,
    zhTotalGroups));
  await zh.goto(BASE + '/zh/about/', { waitUntil: 'networkidle' });
  check('zh about: renders', (await zh.locator('h1').innerText()) === '关于');

  // language switch round-trip
  await zh.goto(BASE + '/', { waitUntil: 'networkidle' });
  await page.goto(BASE + '/', { waitUntil: 'networkidle' });
  await page.click('.lang-switch');
  await page.waitForLoadState('networkidle');
  check('lang switch: goes to /en/', new URL(page.url()).pathname === '/en/');
  await page.click('.lang-switch');
  await page.waitForLoadState('networkidle');
  check('lang switch: returns to /', new URL(page.url()).pathname === '/');

  check('no console errors', errors.length === 0, errors.slice(0, 3).join(' | '));

  await browser.close();
  console.log(results.join('\n'));
  const failed = results.filter((r) => r.startsWith('FAIL')).length;
  console.log(`\n${results.length - failed}/${results.length} passed`);
  process.exit(failed ? 1 : 0);
})();