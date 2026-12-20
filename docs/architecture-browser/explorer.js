'use strict';

// Folder tree and C/C++ API (class / function prototype) browser.
// app.js owns routing; this module only renders into `content`.
window.SkyExplorer = ctx => {
  const {esc, content} = ctx;
  const enc = encodeURIComponent;
  const fileRoute = (path, line) => `#source/${path.split('/').map(enc).join('/')}${line ? `?line=${line}` : ''}`;
  const readRoute = path => `#read/${path.split('/').map(enc).join('/')}`;
  const kindName = {
    class: '类', struct: '结构体', union: '联合体', enum: '枚举', typedef: '类型别名',
    function: '函数', method: '成员函数', ctor: '构造函数', dtor: '析构函数',
    field: '成员变量', var: '变量 / 常量', macro: '宏',
  };
  const kindBadge = {class: 'C', struct: 'S', union: 'U', enum: 'E', typedef: 'T', function: 'ƒ', method: 'm', ctor: '+', dtor: '~', field: 'v', var: 'V', macro: '#'};
  const typeKinds = new Set(['class', 'struct', 'union', 'enum', 'typedef']);
  const funcKinds = new Set(['function', 'method', 'ctor', 'dtor']);
  const categories = [
    ['all', '全部', () => true],
    ['types', '类 / 结构体', s => ['class', 'struct', 'union'].includes(s.k)],
    ['enum', '枚举 / 别名', s => s.k === 'enum' || s.k === 'typedef'],
    ['func', '函数 / 方法', s => funcKinds.has(s.k)],
    ['data', '变量 / 成员', s => s.k === 'field' || s.k === 'var'],
    ['macro', '宏', s => s.k === 'macro'],
  ];
  const areaName = {include: 'include · 公共接口', lib: 'lib', drivers: 'drivers', applications: 'applications', samples: 'samples'};
  const regexEscape = value => value.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');

  // ---------- symbol data
  let prep = null, loading = null;
  async function loadSymbols() {
    if (prep) return prep;
    loading ||= (async () => {
      const response = await fetch(new URL('symbols.json', window.location.href), {cache: 'no-store'});
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      prep = build(await response.json());
    })().finally(() => { loading = null; });
    await loading;
    return prep;
  }

  function signature(s) {
    const tp = s.tp ? s.tp + ' ' : '';
    const tail = (s.t ? ' ' + s.t : '') + (s.fl?.includes('pure') ? ' = 0' : '') + (s.fl?.includes('deleted') ? ' = delete' : '') + (s.fl?.includes('defaulted') ? ' = default' : '');
    if (funcKinds.has(s.k)) return `${tp}${s.r ? s.r + ' ' : ''}${s.n}${s.p || '()'}${tail}`;
    if (s.k === 'field' || s.k === 'var') return `${s.r || ''} ${s.n}${s.v ? ' = ' + s.v : ''}`.trim();
    if (s.k === 'typedef') return `using ${s.n} = ${s.r || ''}`;
    if (s.k === 'macro') return `#define ${s.n}${s.p || ''}`;
    if (s.k === 'enum') return `enum ${s.fl?.includes('scoped') ? 'class ' : ''}${s.n}${s.bs ? ' : ' + s.bs : ''}`;
    return `${tp}${s.k} ${s.n}${s.bs ? ' : ' + s.bs : ''}`;
  }

  function build(data) {
    const files = data.files, namespaces = data.namespaces;
    const types = new Map(), members = new Map(), fileCount = new Map();
    data.symbols.forEach((s, i) => {
      s.i = i;
      s.file = files[s.f];
      s.scope = s.c || namespaces[s.ns] || '';
      s.sn = s.n.split('::').pop();
      s.sig = signature(s);
      s.hay = `${s.k} ${s.q} ${s.sig} ${s.b || ''} ${s.file}`.toLowerCase();
      s.hayc = s.hay.replace(/\s+/g, '');
      s.area = s.file.split('/')[0];
      fileCount.set(s.f, (fileCount.get(s.f) || 0) + 1);
      if (typeKinds.has(s.k) && !types.has(s.q)) types.set(s.q, s);
      if (s.c) {
        if (!members.has(s.c)) members.set(s.c, []);
        members.get(s.c).push(s);
      }
    });
    return {files, namespaces, symbols: data.symbols, types, members, fileCount};
  }

  const failure = error => `<div class="notice warn" role="status">无法加载接口索引：${esc(error.message)}。请通过仓库 <code>run.sh</code> 打开，或等待 Pages 重新部署。</div>`;

  function href(s) {
    if (typeKinds.has(s.k)) return `#api/${enc(s.q)}`;
    if (s.c && prep.types.has(s.c)) return `#api/${enc(s.c)}?m=${s.i}`;
    return fileRoute(s.file, s.l);
  }

  function highlighter(terms) {
    if (!terms.length) return value => esc(value);
    const pattern = new RegExp('(' + terms.map(regexEscape).join('|') + ')', 'gi');
    return value => String(value).split(pattern).map((part, index) => index % 2 ? `<mark>${esc(part)}</mark>` : esc(part)).join('');
  }

  const badge = s => `<span class="api-badge k-${s.k}" title="${esc(kindName[s.k])}">${kindBadge[s.k]}</span>`;
  const flagChips = s => (s.fl || []).filter(f => ['static', 'virtual', 'pure', 'override', 'deleted', 'scoped', 'constexpr', 'explicit'].includes(f))
    .map(f => `<em class="api-flag">${esc({pure: '纯虚', deleted: 'delete', scoped: 'enum class'}[f] || f)}</em>`).join('');

  function resultRow(s, hl) {
    const scope = s.scope ? `<span class="api-scope">${esc(s.scope)}::</span>` : '';
    return `<li class="api-row"><a class="api-main" href="${esc(href(s))}">${badge(s)}
      <span class="api-text"><code class="api-sig">${scope}${hl(s.sig)}</code>${flagChips(s)}${s.b ? `<span class="api-brief">${hl(s.b)}</span>` : ''}</span></a>
      <a class="api-src" href="${esc(fileRoute(s.file, s.l))}" title="打开源码">${esc(s.file.split('/').slice(-2).join('/'))}:${s.l} ↗</a></li>`;
  }

  // ---------- query
  function parseQuery(text) {
    const q = {terms: [], kind: null, file: [], ns: []};
    for (const token of text.trim().split(/\s+/).filter(Boolean)) {
      const m = /^(kind|file|in|ns):(.*)$/i.exec(token);
      if (!m) { q.terms.push(token.toLowerCase()); continue; }
      const value = m[2].toLowerCase();
      if (!value) continue;
      if (m[1].toLowerCase() === 'kind') q.kind = value;
      else if (m[1].toLowerCase() === 'ns') q.ns.push(value);
      else q.file.push(value);
    }
    return q;
  }
  const kindAlias = {fn: 'function', func: 'function', member: 'method', var: 'field', const: 'var', def: 'macro', type: 'class'};

  function search(query, cat, area) {
    const accept = categories.find(item => item[0] === cat)?.[2] || (() => true);
    const parsed = parseQuery(query);
    const wantKind = parsed.kind && (kindAlias[parsed.kind] || parsed.kind);
    const scored = [];
    for (const s of prep.symbols) {
      if (area && s.area !== area) continue;
      if (!accept(s)) continue;
      if (wantKind && s.k !== wantKind) continue;
      if (parsed.file.some(value => !s.file.toLowerCase().includes(value))) continue;
      if (parsed.ns.some(value => !s.q.toLowerCase().includes(value))) continue;
      let score = 0, ok = true;
      const name = s.sn.toLowerCase(), qual = s.q.toLowerCase();
      for (const term of parsed.terms) {
        const compact = term.replace(/\s+/g, '');
        if (name === term || qual === term) score += 120;
        else if (name.startsWith(term)) score += 70;
        else if (name.includes(term)) score += 45;
        else if (qual.includes(term)) score += 30;
        else if (s.hay.includes(term) || s.hayc.includes(compact)) score += 8;
        else { ok = false; break; }
      }
      if (!ok) continue;
      if (typeKinds.has(s.k)) score += 12;
      else if (s.k === 'field' || s.k === 'macro') score -= 3;
      scored.push([score, s]);
    }
    scored.sort((a, b) => b[0] - a[0] || a[1].q.length - b[1].q.length || a[1].i - b[1].i);
    return {list: scored.map(item => item[1]), terms: parsed.terms.filter(term => term.length > 0)};
  }

  // ---------- API index page
  const typeCard = (s, withScope = false) => `<a class="api-type" href="${esc(href(s))}">${badge(s)}<span><strong>${esc(s.sn)}</strong>${withScope && s.scope ? `<small class="api-scope">${esc(s.scope)}</small>` : ''}${s.b ? `<small>${esc(s.b)}</small>` : ''}</span></a>`;

  function groupedIndex(view, area) {
    const topTypes = [...prep.types.values()].filter(s => !s.c && (!area || s.area === area));
    if (view === 'az') {
      const letters = new Map();
      topTypes.sort((a, b) => a.sn.localeCompare(b.sn, 'en', {sensitivity: 'base'}));
      for (const s of topTypes) {
        const letter = (s.sn[0] || '#').toUpperCase();
        if (!letters.has(letter)) letters.set(letter, []);
        letters.get(letter).push(s);
      }
      return `<nav class="api-letters" aria-label="首字母">${[...letters.keys()].map(l => `<a href="#api" data-letter="${l}">${l}</a>`).join('')}</nav>` +
        [...letters].map(([letter, list]) => `<section class="panel api-group" id="api-letter-${letter}"><h2>${letter}<small>${list.length}</small></h2>
          <div class="api-type-grid">${list.map(s => typeCard(s, true)).join('')}</div></section>`).join('');
    }
    const groups = new Map();
    for (const s of topTypes) {
      const key = view === 'file' ? s.file : (s.scope || '(global)');
      if (!groups.has(key)) groups.set(key, []);
      groups.get(key).push(s);
    }
    const keys = [...groups.keys()].sort((a, b) => a.localeCompare(b));
    return keys.map(key => {
      const list = groups.get(key).sort((a, b) => a.sn.localeCompare(b.sn));
      const title = view === 'file'
        ? `<a href="${esc(fileRoute(key))}">${esc(key)}</a>`
        : `<a href="#api/${enc(key)}">${esc(key)}</a>`;
      return `<details class="panel api-group" ${keys.length < 12 ? 'open' : ''}><summary><span class="api-group-title">${title}</span><small>${list.length} 个类型</small></summary>
        <div class="api-type-grid">${list.map(s => typeCard(s)).join('')}</div></details>`;
    }).join('') || '<div class="empty-state">没有可显示的类型。</div>';
  }

  async function api(id, params, version) {
    content.innerHTML = '<div class="loading" role="status">正在加载接口索引…</div>';
    if (id) ctx.setBreadcrumb(id.split('::').pop(), '类与函数', '#api');
    else ctx.setBreadcrumb('类与函数', '系统', '#overview');
    try { await loadSymbols(); } catch (error) {
      if (ctx.isCurrent(version)) content.innerHTML = ctx.heading('07 / API reference', '类与函数', '按类、命名空间和函数原型查找接口。') + failure(error);
      return;
    }
    if (!ctx.isCurrent(version)) return;
    if (id) {
      if (prep.types.has(id)) return typePage(prep.types.get(id), params);
      if (id === '(global)' || prep.namespaces.includes(id) || prep.symbols.some(s => s.scope === id)) return namespacePage(id);
      content.innerHTML = ctx.heading('07 / API reference', '未找到该符号', id) + `<a class="secondary-button" href="#api">← 返回索引</a>`;
      return;
    }
    indexPage(params);
  }

  function indexPage(params) {
    const state = {q: params.get('q') || '', cat: params.get('cat') || 'all', area: params.get('area') || '', view: params.get('view') || 'ns', shown: 120};
    const counts = [...prep.types.values()].length;
    content.innerHTML = ctx.heading('07 / API reference', '类与函数', '像 Qt 文档一样：按类浏览，或直接搜索函数原型、类名、枚举和宏。',
        `<span class="pill neutral">${prep.types.size} 个类型</span><span class="pill neutral">${prep.symbols.filter(s => funcKinds.has(s.k)).length} 个函数</span>`) +
      `<div class="panel api-bar">
        <label class="api-search"><svg class="ui-icon" viewBox="0 0 24 24" aria-hidden="true"><circle cx="10.5" cy="10.5" r="7"/><path d="m16 16 5 5"/></svg>
          <input id="api-q" type="search" autocomplete="off" spellcheck="false" placeholder="类名、函数原型，如 float update(  /  PositionMotor::  /  kind:enum Mode" value="${esc(state.q)}"></label>
        <div class="filter-buttons" id="api-cats">${categories.map(([key, label]) => `<button type="button" data-cat="${key}" class="${key === state.cat ? 'active' : ''}">${label}</button>`).join('')}</div>
        <div class="api-bar-row"><label>范围 <select id="api-area"><option value="">全部目录</option>${Object.entries(areaName).map(([key, label]) => `<option value="${key}" ${key === state.area ? 'selected' : ''}>${esc(label)}</option>`).join('')}</select></label>
          <span class="api-views" id="api-views">${[['ns', '按命名空间'], ['az', 'A–Z'], ['file', '按头文件']].map(([key, label]) => `<button type="button" data-view="${key}" class="${key === state.view ? 'active' : ''}">${label}</button>`).join('')}</span></div>
        <p class="api-tip">语法：多个词取交集；<code>kind:method</code> <code>kind:enum</code> <code>file:motor</code> <code>ns:robotics</code> 可组合过滤。</p></div>
      <div id="api-out"></div>`;
    const out = document.getElementById('api-out'), field = document.getElementById('api-q');
    const sync = () => {
      const next = new URLSearchParams();
      if (state.q) next.set('q', state.q);
      if (state.cat !== 'all') next.set('cat', state.cat);
      if (state.area) next.set('area', state.area);
      if (state.view !== 'ns') next.set('view', state.view);
      const text = next.toString();
      history.replaceState(null, '', '#api' + (text ? '?' + text : ''));
    };
    const draw = () => {
      document.getElementById('api-views').hidden = !!state.q.trim() || state.cat !== 'all';
      if (!state.q.trim() && state.cat === 'all') {
        out.innerHTML = groupedIndex(state.view, state.area);
        return;
      }
      const {list, terms} = search(state.q, state.cat, state.area);
      const hl = highlighter(terms.filter(term => !term.includes(':')));
      out.innerHTML = `<p class="count-note api-count">${list.length} 条结果${list.length > state.shown ? `，显示前 ${state.shown} 条` : ''}</p>` +
        (list.length ? `<ul class="panel api-list">${list.slice(0, state.shown).map(s => resultRow(s, hl)).join('')}</ul>` : '<div class="empty-state">没有匹配的接口。试试更短的关键字，或去掉 kind: / file: 过滤。</div>') +
        (list.length > state.shown ? `<button type="button" class="secondary-button api-more">显示更多</button>` : '');
    };
    let timer;
    field.addEventListener('input', () => {
      clearTimeout(timer);
      timer = setTimeout(() => { state.q = field.value; state.shown = 120; sync(); draw(); }, 90);
    });
    document.getElementById('api-area').addEventListener('change', event => { state.area = event.target.value; state.shown = 120; sync(); draw(); });
    content.querySelector('#api-cats').addEventListener('click', event => {
      const button = event.target.closest('[data-cat]');
      if (!button) return;
      state.cat = button.dataset.cat; state.shown = 120;
      content.querySelectorAll('#api-cats button').forEach(item => item.classList.toggle('active', item === button));
      sync(); draw();
    });
    document.getElementById('api-views').addEventListener('click', event => {
      const button = event.target.closest('[data-view]');
      if (!button) return;
      state.view = button.dataset.view;
      content.querySelectorAll('#api-views button').forEach(item => item.classList.toggle('active', item === button));
      sync(); draw();
    });
    out.addEventListener('click', event => {
      if (event.target.closest('.api-more')) { state.shown += 200; draw(); return; }
      const letter = event.target.closest('[data-letter]');
      if (letter) { event.preventDefault(); document.getElementById('api-letter-' + letter.dataset.letter)?.scrollIntoView({behavior: 'smooth', block: 'start'}); }
    });
    draw();
    if (!params.has('q')) field.focus({preventScroll: true});
  }

  // ---------- class page
  function memberRow(s, hl) {
    const left = s.k === 'ctor' || s.k === 'dtor' ? '' : s.r || '';
    const name = `<a class="api-name" href="${esc(fileRoute(s.file, s.l))}" title="${esc(s.file)}:${s.l}">${hl(s.n)}</a>`;
    let right;
    if (funcKinds.has(s.k)) right = `${name}<span class="api-params">${hl(s.p || '()')}</span>${s.t ? ` <span class="api-tail">${esc(s.t)}</span>` : ''}`;
    else if (s.k === 'typedef') right = `${name} = <span class="api-tail">${esc(s.r || '')}</span>`;
    else right = `${name}${s.v ? ` <span class="api-tail">= ${esc(s.v)}</span>` : ''}`;
    return `<tr id="m-${s.i}" data-hay="${esc(s.hay)}"><td class="api-ret"><code>${esc(s.k === 'typedef' ? 'using' : left)}</code></td>
      <td><code class="api-decl">${right}</code>${flagChips(s)}${s.b ? `<span class="api-brief">${esc(s.b)}</span>` : ''}</td>
      <td class="api-line"><a href="${esc(fileRoute(s.file, s.l))}">:${s.l}</a></td></tr>`;
  }

  function memberTable(title, list, open = true) {
    if (!list.length) return '';
    const hl = highlighter([]);
    return `<details class="api-section" ${open ? 'open' : ''}><summary><h2>${esc(title)}</h2><small>${list.length}</small></summary>
      <div class="table-scroll"><table class="api-table"><tbody>${list.map(s => memberRow(s, hl)).join('')}</tbody></table></div></details>`;
  }

  function relatedDocs(s) {
    const docs = (s.d || []).map(path => `<a class="relation-chip" href="${esc(readRoute(path))}">${esc(path.replace(/^docs\//, ''))}</a>`).join('');
    return docs ? `<div class="relation-label">相关文档</div><div class="relation-chips">${docs}</div>` : '';
  }

  function typePage(s, params) {
    const list = prep.members.get(s.q) || [];
    const by = (kind, access) => list.filter(m => (!kind || kind(m)) && (!access || m.a === access));
    const pub = m => m.a === 'pub';
    const isStatic = m => m.fl?.includes('static');
    const nested = list.filter(m => typeKinds.has(m.k));
    const enumRows = s.k === 'enum' ? `<details class="api-section" open><summary><h2>枚举值</h2><small>${(s.e || []).length}</small></summary>
      <div class="table-scroll"><table class="api-table"><tbody>${(s.e || []).map(value => {
        const [name, ...rest] = value.split('=');
        return `<tr><td class="api-ret"><code>${esc(name.trim())}</code></td><td><code class="api-decl">${rest.length ? '= ' + esc(rest.join('=').trim()) : ''}</code></td><td></td></tr>`;
      }).join('')}</tbody></table></div></details>` : '';
    const sections = [
      memberTable('嵌套类型与别名', nested.filter(pub)),
      memberTable('构造 / 析构函数', by(m => m.k === 'ctor' || m.k === 'dtor', 'pub')),
      memberTable('公有成员函数', by(m => m.k === 'method' && !isStatic(m), 'pub')),
      memberTable('静态成员函数', by(m => m.k === 'method' && isStatic(m), 'pub')),
      memberTable('公有数据成员', by(m => m.k === 'field' || m.k === 'var', 'pub')),
      memberTable('受保护成员', list.filter(m => m.a === 'pro' && !typeKinds.has(m.k)), false),
      memberTable('私有成员（实现细节）', list.filter(m => m.a === 'pri'), false),
    ].join('');
    const bases = s.bs ? `<div class="api-meta"><strong>${s.k === 'enum' ? '底层类型' : '继承'}</strong><code>${esc(s.bs)}</code></div>` : '';
    const parent = s.c && prep.types.has(s.c) ? `<a href="#api/${enc(s.c)}">${esc(s.c)}</a>` : (s.scope ? `<a href="#api/${enc(s.scope)}">${esc(s.scope)}</a>` : '');
    ctx.setBreadcrumb(s.sn, '类与函数', '#api');
    content.innerHTML = `<div class="page-heading"><div><p class="eyebrow">${esc(kindName[s.k])} · API reference</p>
        <h1>${esc(s.sn)}</h1><p class="lead">${esc(s.b || '头文件中尚无说明注释，下方成员来自声明本身。')}</p></div>
        <div class="heading-aside"><a class="secondary-button" href="${esc(fileRoute(s.file, s.l))}">查看源码 ${esc(s.file.split('/').pop())}:${s.l} ↗</a>
        <a class="quiet-link" href="#search?q=${enc(s.sn)}">在文档中搜索 ↗</a></div></div>
      <div class="panel api-summary"><code class="api-sig">${esc(s.sig)}</code>
        <div class="api-meta"><strong>全名</strong><code>${esc(s.q)}</code></div>${bases}
        <div class="api-meta"><strong>位置</strong><a href="${esc(fileRoute(s.file, s.l))}"><code>${esc(s.file)}:${s.l}</code></a></div>
        ${parent ? `<div class="api-meta"><strong>所在</strong>${parent}</div>` : ''}${relatedDocs(s)}</div>
      ${list.length > 12 ? `<label class="api-filter"><span class="sr-only">筛选成员</span><input id="api-member-filter" type="search" placeholder="筛选成员（名称或原型）" autocomplete="off"></label>` : ''}
      ${enumRows}${sections || (s.k === 'enum' ? '' : '<div class="empty-state">该类型没有可索引的成员。</div>')}
      <p><a class="secondary-button" href="#api">← 返回类与函数索引</a></p>`;
    const filter = document.getElementById('api-member-filter');
    filter?.addEventListener('input', () => {
      const terms = filter.value.toLowerCase().split(/\s+/).filter(Boolean);
      content.querySelectorAll('.api-table tr').forEach(row => { row.hidden = !terms.every(term => row.dataset.hay?.includes(term)); });
      content.querySelectorAll('.api-section').forEach(section => {
        if (terms.length) section.open = true;
        section.hidden = terms.length > 0 && ![...section.querySelectorAll('tr')].some(row => !row.hidden);
      });
    });
    const target = params.has('m') ? document.getElementById(`m-${params.get('m')}`) : null;
    if (target) {
      const section = target.closest('details');
      if (section) section.open = true;
      target.classList.add('api-target');
      requestAnimationFrame(() => target.scrollIntoView({block: 'center'}));
    }
  }

  function namespacePage(name) {
    const scope = name === '(global)' ? '' : name;
    const own = prep.symbols.filter(s => !s.c && s.scope === scope);
    const children = [...new Set(prep.namespaces.filter(item => item.startsWith(scope ? scope + '::' : '') && item !== scope && (scope || item))
      .map(item => item.slice(scope ? scope.length + 2 : 0).split('::')[0]))].sort();
    const types = own.filter(s => typeKinds.has(s.k)).sort((a, b) => a.sn.localeCompare(b.sn));
    ctx.setBreadcrumb(name, '类与函数', '#api');
    content.innerHTML = ctx.heading('07 / API reference', name === '(global)' ? '全局命名空间' : name, '该命名空间下的类型、自由函数、常量与宏。',
        `<span class="pill neutral">${types.length} 个类型</span>`) +
      (children.length ? `${ctx.sectionHeading('子命名空间')}<div class="relation-chips">${children.map(child => `<a class="relation-chip" href="#api/${enc(scope ? scope + '::' + child : child)}">${esc(child)}</a>`).join('')}</div>` : '') +
      (types.length ? `${ctx.sectionHeading('类型', `${types.length}`)}<div class="panel api-group"><div class="api-type-grid">${types.map(s => typeCard(s)).join('')}</div></div>` : '') +
      memberTable('函数', own.filter(s => s.k === 'function')) + memberTable('变量与常量', own.filter(s => s.k === 'var')) + memberTable('宏', own.filter(s => s.k === 'macro')) +
      `<p><a class="secondary-button" href="#api">← 返回类与函数索引</a></p>`;
  }

  // ---------- folder tree
  const folderLabel = {
    docs: '文档', api: '接口参考', modules: '模块手册', applications: '应用说明', guides: '工程指南', protocols: '协议规范',
    'getting-started': '入门与配置', dev: '开发记录', archive: '已归档', samples: '样例', include: '公共头文件', lib: '库实现',
    drivers: '驱动', applications_: '', 'architecture-browser': '文档浏览器', datasheets: '数据手册', tests: '测试',
  };
  const treeKey = 'skywalker-tree-open';
  const readOpen = () => { try { return new Set(JSON.parse(localStorage.getItem(treeKey) || '["docs"]')); } catch { return new Set(['docs']); } };
  const writeOpen = set => { try { localStorage.setItem(treeKey, JSON.stringify([...set])); } catch { /* storage unavailable */ } };

  function buildTree(entries) {
    const root = {dirs: new Map(), files: [], count: 0};
    for (const entry of entries) {
      const parts = entry.path.split('/');
      let node = root;
      node.count++;
      for (const part of parts.slice(0, -1)) {
        if (!node.dirs.has(part)) node.dirs.set(part, {dirs: new Map(), files: [], count: 0});
        node = node.dirs.get(part);
        node.count++;
      }
      node.files.push({...entry, name: parts.at(-1)});
    }
    return root;
  }

  function renderNode(node, prefix, open) {
    const dirs = [...node.dirs].sort((a, b) => a[0].localeCompare(b[0], 'zh'));
    const files = [...node.files].sort((a, b) => a.name.localeCompare(b.name, 'zh'));
    return dirs.map(([name, child]) => {
      const path = prefix ? `${prefix}/${name}` : name;
      return `<details class="tree-dir" data-path="${esc(path)}" ${open.has(path) ? 'open' : ''}>
        <summary><span class="tree-ico" aria-hidden="true"></span><span class="tree-name">${esc(name)}</span>${folderLabel[name] ? `<span class="tree-label">${esc(folderLabel[name])}</span>` : ''}<span class="tree-count">${child.count}</span></summary>
        <div class="tree-children">${renderNode(child, path, open)}</div></details>`;
    }).join('') + files.map(file => {
      const header = file.kind === 'source';
      return `<a class="tree-leaf ${header ? 'is-source' : ''}" href="${esc(header ? fileRoute(file.path) : readRoute(file.path))}" data-text="${esc((file.title + ' ' + file.path).toLowerCase())}">
        <span class="tree-doc-ico" aria-hidden="true"></span><span class="tree-title">${esc(header ? file.name : file.title)}</span><span class="tree-file">${esc(header ? `${file.symbols} 个符号` : file.name)}</span></a>`;
    }).join('');
  }

  async function tree(params) {
    const showSources = params.get('src') === '1';
    let sources = [];
    if (showSources) {
      try {
        await loadSymbols();
        sources = prep.files.map((path, index) => ({path, title: path, kind: 'source', symbols: prep.fileCount.get(index) || 0})).filter(item => item.symbols);
      } catch { /* the tree still lists Markdown when the symbol index is unavailable */ }
    }
    const docs = ctx.documents().map(doc => ({path: doc.path, title: doc.title, kind: 'doc'}));
    const open = readOpen();
    open.add('docs');
    const total = docs.length + sources.length;
    content.innerHTML = ctx.heading('08 / Folder tree', '文档树', '按仓库文件夹浏览全部 Markdown 文档；打开「头文件」可一并浏览带符号索引的 C/C++ 接口文件。',
        `<span class="pill neutral">${total} 个文件</span>`) + ctx.documentWarning() +
      `<div class="panel tree-panel"><div class="tree-tools">
        <label class="api-search"><svg class="ui-icon" viewBox="0 0 24 24" aria-hidden="true"><circle cx="10.5" cy="10.5" r="7"/><path d="m16 16 5 5"/></svg>
          <input id="tree-filter" type="search" autocomplete="off" placeholder="按标题或路径过滤，如 motor、drivers、串口"></label>
        <button type="button" class="secondary-button" id="tree-expand">全部展开</button>
        <button type="button" class="secondary-button" id="tree-collapse">全部折叠</button>
        <label class="tree-toggle"><input type="checkbox" id="tree-src" ${showSources ? 'checked' : ''}> 同时显示头文件</label></div>
        <div class="tree-body" id="tree-body">${renderNode(buildTree([...docs, ...sources]), '', open)}</div>
        <p class="tree-empty empty-state" id="tree-empty" hidden>没有匹配的文件。</p></div>`;
    const body = document.getElementById('tree-body'), filter = document.getElementById('tree-filter'), empty = document.getElementById('tree-empty');
    body.addEventListener('toggle', event => {
      const dir = event.target.closest?.('details.tree-dir');
      if (!dir || filter.value.trim()) return;
      const set = readOpen();
      if (dir.open) set.add(dir.dataset.path); else set.delete(dir.dataset.path);
      writeOpen(set);
    }, true);
    const apply = () => {
      const terms = filter.value.toLowerCase().split(/\s+/).filter(Boolean);
      const saved = readOpen();
      let any = false;
      body.querySelectorAll('.tree-leaf').forEach(leaf => {
        leaf.hidden = !terms.every(term => leaf.dataset.text.includes(term));
        any ||= !leaf.hidden;
      });
      [...body.querySelectorAll('details.tree-dir')].reverse().forEach(dir => {
        const visible = !!dir.querySelector('.tree-leaf:not([hidden])');
        dir.hidden = !visible;
        if (terms.length) dir.open = visible; else dir.open = saved.has(dir.dataset.path);
      });
      empty.hidden = any;
    };
    filter.addEventListener('input', apply);
    document.getElementById('tree-expand').addEventListener('click', () => {
      const set = new Set();
      body.querySelectorAll('details.tree-dir').forEach(dir => { dir.open = true; set.add(dir.dataset.path); });
      writeOpen(set);
    });
    document.getElementById('tree-collapse').addEventListener('click', () => {
      body.querySelectorAll('details.tree-dir').forEach(dir => { dir.open = false; });
      writeOpen(new Set());
    });
    document.getElementById('tree-src').addEventListener('change', event => {
      window.location.hash = event.target.checked ? 'tree?src=1' : 'tree';
    });
  }

  // ---------- global search section
  async function symbolSection(query) {
    const text = query.trim();
    if (!text) return '';
    try { await loadSymbols(); } catch { return ''; }
    const {list, terms} = search(text, 'all', '');
    if (!list.length) return '';
    const hl = highlighter(terms.filter(term => !term.includes(':')));
    return `<h2>类 / 函数 · ${list.length}</h2><ul class="panel api-list">${list.slice(0, 12).map(s => resultRow(s, hl)).join('')}</ul>
      ${list.length > 12 ? `<p><a class="secondary-button" href="#api?q=${enc(text)}">查看全部 ${list.length} 条接口结果 →</a></p>` : ''}`;
  }

  return {api, tree, symbolSection};
};
