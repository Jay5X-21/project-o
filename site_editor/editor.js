/* The editing layer that edit.py adds to the page at /edit.

   edit.py numbers every element (data-e). What changed is marked on the elements themselves, so it
   survives copying and undo:
     data-ed-t    the text inside changed: send all of it
     data-ed-s    children were added, removed or moved: send the list, keep unchanged children as they are
     data-ed-a    attributes that changed, as JSON
     data-ed-new  made in the editor, not in the file yet */
(() => {
'use strict';
const root = document.documentElement;
const q = (s, r = document) => r.querySelector(s);
const qa = (s, r = document) => [...r.querySelectorAll(s)];
const norm = s => s.replace(/\s+/g, ' ').trim();
const BASE = JSON.parse(q('#ed-base').textContent);
let prev = BASE, lastSaved = '[]', diskHash = null, editing = true, saving = false;

/* ---------- which text can be edited ---------- */
const SKIP = 'svg, script, style, button, video, [data-f], .stop__pin, .rrow__num, .vlist, .vitem__cat, #ed-ui';
const hasText = el => [...el.childNodes].some(n => n.nodeType === 3 && n.data.trim());
const makeUnit = el => {
  el.dataset.edUnit = '';
  el.contentEditable = String(editing);
  el.spellcheck = true;
};
const findUnits = el => {
  if (el.matches(SKIP)) return;
  if (hasText(el)) makeUnit(el); else [...el.children].forEach(findUnits);
};
findUnits(document.body);
qa('.vitem:not([data-vid]) .vitem__text > *').forEach(findUnits);   // entries that only link somewhere have no player to edit them in
qa('a, img').forEach(el => { el.draggable = false; });
const unitOf = n => n && (n.nodeType === 1 ? n : n.parentElement)?.closest('[data-ed-unit]');
const isRich = el => el.parentElement?.matches('.fold__body, .rtext') || el.localName === 'li';

/* ---------- changes and undo ---------- */
const FLAGS = ['data-ed-t', 'data-ed-s', 'data-ed-a'];
const ATTRS = ['href', 'src', 'alt', 'class', 'content', 'width', 'height', 'data-vcat'];
const put = (el, name, v) => v == null ? el.removeAttribute(name) : el.setAttribute(name, v);
const read = { html: el => el.innerHTML, nodes: el => [...el.childNodes], attrs: el => ATTRS.map(a => el.getAttribute(a)) };
const grab = ([el, mode]) => ({ el, mode, data: read[mode](el), flags: FLAGS.map(f => el.getAttribute(f)) });
const restore = s => {
  if (s.mode === 'html') s.el.innerHTML = s.data;
  else if (s.mode === 'nodes') s.el.replaceChildren(...s.data);
  else ATTRS.forEach((a, i) => put(s.el, a, s.data[i]));
  FLAGS.forEach((f, i) => put(s.el, f, s.flags[i]));
};
let undo = [], redo = [], burst = null, quiet = false;
// call before a change, with the [element, 'html' | 'nodes' | 'attrs'] pairs it will touch
const record = (...pairs) => {
  if (quiet) return;
  undo.push(pairs.map(grab));
  redo = []; burst = null;
};
const asOne = fn => { const was = quiet; quiet = true; try { fn(); } finally { quiet = was; } };
const step = (from, to) => {
  const snaps = from.pop();
  if (!snaps) return;
  to.push(snaps.map(s => grab([s.el, s.mode])));
  snaps.slice().reverse().forEach(restore);
  burst = null;
  snaps.forEach(s => { if (s.mode === 'html' && s.el.matches('[data-ed-unit]')) syncLinked(s.el); });
  syncVideos();
  const el = snaps[0].el;
  if (el.isConnected && el.matches('[data-ed-unit]')) { el.focus(); caretAt(el, true); }
  changed();
};
const setAttr = (el, name, v) => {
  const a = JSON.parse(el.dataset.edA || '{}');
  a[name] = v;
  el.dataset.edA = JSON.stringify(a);
  put(el, name, v);
};

/* ---------- what gets sent to edit.py ---------- */
const uploaded = new Map();   // blob: address -> path in img/
const WHOLE = 'svg, img, video, picture, iframe';
const fixed = (name, v) => name === 'src' && uploaded.get(v) || v;
const ser = (n, deep) => {
  if (n.nodeType === 3) return deep ? n.data.replace(/\u00a0 | \u00a0/g, ' ') : n.data;   // browsers type a double space as a fixed space
  if (n.nodeType === 8) return { c: n.data };
  if (n.nodeType !== 1) return null;
  const ref = n.dataset.e;
  if (ref == null) {
    if (!deep && n.dataset.edNew == null) return null;   // added by the page's own scripts
    if (/^(strong|em|b|i|code|a)$/.test(n.localName) && !n.textContent) return null;
    const a = {};
    for (const at of n.attributes) a[at.name] = fixed(at.name, at.value);
    return { t: n.localName, a, k: kids(n, true) };
  }
  const out = { r: +ref };
  if (n.dataset.edA) out.a = Object.fromEntries(Object.entries(JSON.parse(n.dataset.edA)).map(([k, v]) => [k, fixed(k, v)]));
  if (n.matches(WHOLE)) return out;
  if (deep || n.dataset.edT != null) {
    out.k = kids(n, true);
    if (n.dataset.edT != null) {   // browsers leave a line break or fixed space at the end of edited text
      while (out.k.length && out.k[out.k.length - 1].t === 'br') out.k.pop();
      const end = out.k.length - 1;
      if (typeof out.k[end] === 'string') out.k[end] = out.k[end].replace(/[\u00a0 ]+$/, '');
    }
  }
  else if (n.dataset.edS != null || q(FLAGS.map(f => `[${f}]`).join(), n)) out.k = kids(n, false);
  return out;
};
const kids = (el, deep) => [...el.childNodes].map(c => ser(c, deep)).filter(c => c != null);
const collect = () => {
  const sel = FLAGS.map(f => `[${f}]`).join();
  const out = qa(sel).filter(el => el.dataset.e != null && !el.parentElement?.closest(sel)).map(el => ser(el, false));
  if (videos && JSON.stringify(videos) !== videosAtStart) out.push({ r: +q('#video-data').dataset.e, json: videos });
  return out;
};

/* ---------- text that appears twice ---------- */
const ariaTwins = new Set(qa('[data-e][aria-label]').filter(el => norm(el.textContent) === norm(el.getAttribute('aria-label'))));
const mailTwins = new Set(qa('a[href^="mailto:"]').filter(a => a.getAttribute('href') === 'mailto:' + a.textContent));
const navTwins = qa('#navigation [data-ed-unit]').reduce((m, el) => {   // the bar and the phone menu repeat the same labels
  const key = el.localName + '|' + norm(el.textContent);
  return m.set(key, [...(m.get(key) || []), el]);
}, new Map());
const syncLinked = unit => {
  const label = unit.closest('[aria-label]');
  if (label && ariaTwins.has(label)) setAttr(label, 'aria-label', norm(label.textContent));
  if (mailTwins.has(unit)) setAttr(unit, 'href', 'mailto:' + unit.textContent.trim());
  for (const group of navTwins.values()) if (group.includes(unit)) group.forEach(el => {
    if (el !== unit && el.textContent !== unit.textContent) { el.textContent = unit.textContent; el.dataset.edT = ''; }
  });
};

/* ---------- video bank: the list items are the truth, the JSON and the player follow ---------- */
const videos = typeof VIDEOS !== 'undefined' && q('.vlist') ? VIDEOS : null;
const videosAtStart = JSON.stringify(videos);
const videoById = new Map((videos || []).map(v => [v.id, v]));
const vidOf = li => q('.vitem', li)?.dataset.vid;
const vfields = qa('.theater__main [data-f="title"], .theater__main [data-f="desc"]');
vfields.forEach(el => { makeUnit(el); el.dataset.edVideo = el.dataset.f; el.dataset.edPh = el.dataset.f === 'desc' ? 'Add a description' : 'Add a title'; });
const shownVideo = () => q('.vitem.is-on')?.closest('li');
const vpart = (li, f) => q(f === 'title' ? '.vitem__text strong' : '.vitem__desc', li);
const syncVideos = () => {
  if (!videos || !q('.vlist')) return;   // the video bank itself may be deleted
  const list = qa('.vlist > li').filter(vidOf).map(li => {
    const v = videoById.get(vidOf(li));
    v.title = vpart(li, 'title').textContent;
    v.desc = vpart(li, 'desc').textContent;
    v.cat = li.dataset.vcat;
    return v;
  });
  videos.splice(0, videos.length, ...list);
  const on = videoById.get(vidOf(shownVideo() || document.createElement('li')));
  if (on) qa('.theater__main [data-f]').forEach(el => { if (el.textContent !== on[el.dataset.f]) el.textContent = on[el.dataset.f] || ''; });
};
const setVideoCat = (li, cat) => {
  const tag = q('.vitem__cat', li);
  record([li, 'attrs'], [tag, 'html']);
  setAttr(li, 'data-vcat', cat);
  tag.textContent = cat; tag.dataset.edT = '';
  syncVideos(); changed();
};

/* ---------- blocks: paragraphs, list items, folds, team members ... ---------- */
const ITEM = '.fold__body > *, .rtext > *, main li, main tr, main p:not([data-f]), details.fold, details.rrow, article.impl-card, .hero__actions > a';
const NAMES = [['img, svg', 'Picture'], ['.vlist > li', 'Video'], ['.stop', 'Design stop'], ['.mate', 'Team member'], ['.step', 'Step'], ['.tiles > li', 'Tile'],
  ['.chips > li', 'Tag'], ['.built__grid > li', 'Photo'], ['.hero__facts > li', 'Fact'], ['details.rrow', 'Result'], ['details', 'Fold-out'],
  ['article', 'Card'], ['a', 'Button'], ['li', 'List item'], ['tr', 'Table row'], ['p', 'Paragraph'], ['ul, ol', 'List'], ['table', 'Table'], ['figure', 'Figure']];
// bigger parts, up to whole sections: these can be deleted and commented on, not moved or copied
const BLOCK = 'main > section, .writeup, .built, .reel, .trail, .steps, .rrows-wrap, .impl__lens, .impl__cards, .crew, .tiles, .hero__photo, .hero__facts, .teampic';
const BLOCK_NAMES = [['#opening', 'Opening'], ['.trail', 'Flight path'], ['.steps', 'Steps'], ['.impl__lens', 'Illustration'], ['.impl__cards', 'Cards'],
  ['.crew', 'Team list'], ['.tiles', 'Tiles'], ['.hero__photo', 'Opening photo'], ['.teampic', 'Team photo'], ['.hero__facts', 'Facts']];
const isSection = el => el.matches('main > section');
const nameOf = el => {
  if (!el.matches(BLOCK)) return (NAMES.find(([s]) => el.matches(s)) || [0, 'Text'])[1];
  const set = BLOCK_NAMES.find(([s]) => el.matches(s)), menu = isSection(el) && q(`.nav__links a[href="#${el.id}"]`), head = q('h2, h3', el);
  const name = set ? set[1] : menu ? norm(menu.textContent) : norm([...head.childNodes].find(n => n.nodeType === 3 && n.data.trim())?.data || head.textContent);
  return isSection(el) ? name + ' section' : name;
};
const levelsOf = el => { const out = []; for (let n = el; n && n !== document.body; n = n.parentElement) if (n.matches(ITEM + ', ' + BLOCK) && !n.closest('summary')) out.push(n); return out; };
// the 01, 02 ... of design stops and results, when parent is the list that holds them
const numbers = parent => [...parent.children].filter(c => c.matches('.stop, .rrow')).map(c => q('.stop__pin, .rrow__num', c)).filter(Boolean);
const renumber = parent => numbers(parent).forEach((n, i) => {
  const t = String(i + 1).padStart(2, '0');
  if (n.textContent !== t) { n.textContent = t; n.dataset.edT = ''; }
});
// change the children of parent as one undo step
const restructure = (parent, fn, ...also) => {
  record([parent, 'nodes'], ...numbers(parent).map(n => [n, 'html']), ...also);
  parent.dataset.edS = '';
  asOne(fn);
  renumber(parent); syncVideos(); changed();
};
const gapBefore = el => { const p = el.previousSibling; return p && p.nodeType === 3 && !p.data.trim() ? p : null; };
const insertAfter = (el, fresh) => { const gap = gapBefore(el); el.after(...(gap ? [gap.cloneNode()] : []), fresh); };
const neighbour = (el, dir) => { let n = el; do n = dir < 0 ? n.previousElementSibling : n.nextElementSibling; while (n && n.hidden); return n; };
const move = (el, dir) => {
  const other = neighbour(el, dir);
  if (!other) return;
  restructure(el.parentElement, () => {
    if ((dir < 0 ? el.previousElementSibling : el.nextElementSibling) === other) {   // swap, so the line breaks in the file stay put
      const a = document.createComment(''), b = document.createComment('');
      el.replaceWith(a); other.replaceWith(b); a.replaceWith(other); b.replaceWith(el);
    } else dir < 0 ? other.before(el) : other.after(el);
  });
  el.scrollIntoView({ block: 'nearest' });
};
const duplicate = el => {
  const copy = el.cloneNode(true);
  [copy, ...qa('[id]', copy)].forEach(n => { if (n.id) setAttr(n, 'id', null); });
  [copy, ...qa('[data-ed-sel]', copy)].forEach(n => n.removeAttribute('data-ed-sel'));
  restructure(el.parentElement, () => insertAfter(el, copy));
  const first = copy.matches('[data-ed-unit]') ? copy : q('[data-ed-unit]', copy);
  if (first) { first.focus({ preventScroll: true }); caretAt(first, true); }
  select(first || copy, copy);
  copy.scrollIntoView({ block: 'nearest' });
};
// links to a part that is going away: drop menu entries and buttons, send "top" links to the top, keep the words of links in text
const unlinkAll = el => {
  const ids = new Set([el, ...qa('[id]', el)].map(n => n.id).filter(Boolean)), touched = [], fixes = [];
  for (const a of qa('a[href^="#"]')) {
    if (el.contains(a) || !ids.has(a.getAttribute('href').slice(1))) continue;
    const entry = a.closest('#navigation li') || (a.matches('.foot__col:not(.foot__top) a, .hero__actions a') ? a : null), unit = unitOf(a);
    if (entry) { const p = entry.parentElement; touched.push([p, 'nodes']); fixes.push(() => { p.dataset.edS = ''; gapBefore(entry)?.remove(); entry.remove(); }); }
    else if (!unit || unit === a) { touched.push([a, 'attrs']); fixes.push(() => setAttr(a, 'href', '#')); }
    else { touched.push([unit, 'html']); fixes.push(() => { a.replaceWith(...a.childNodes); unit.dataset.edT = ''; }); }
  }
  return { touched, fix: () => fixes.forEach(f => f()), count: fixes.length };
};
const removeBlock = el => {
  const links = unlinkAll(el), name = nameOf(el);
  restructure(el.parentElement, () => {
    for (let n = el.previousSibling; n && (n.nodeType === 8 || (n.nodeType === 3 && !n.data.trim())); n = el.previousSibling) n.remove();   // with its comment in the file
    el.remove(); links.fix();
  }, ...links.touched);
  select(null);
  say(`${name} deleted${links.count ? ', with the links to it' : ''}.`, ['Undo', () => step(undo, redo)]);
};
const remove = el => {
  if (el.matches(BLOCK)) return removeBlock(el);
  const next = neighbour(el, 1) || neighbour(el, -1), name = nameOf(el);
  if (videos && el.matches('.vlist > li') && el.contains(q('.vitem.is-on')) && next) q('.vitem', next).click();
  restructure(el.parentElement, () => { gapBefore(el)?.remove(); el.remove(); });
  select(null);
  say(`${name} deleted.`, ['Undo', () => step(undo, redo)]);
};

/* ---------- typing ---------- */
const caretAt = (el, end) => { const r = document.createRange(); r.selectNodeContents(el); r.collapse(!end); const s = getSelection(); s.removeAllRanges(); s.addRange(r); };
const range = () => { const s = getSelection(); return s.rangeCount ? s.getRangeAt(0) : null; };
const type = text => document.execCommand('insertText', false, text);
const split = unit => {
  restructure(unit.parentElement, () => {
    const r = range();
    r.deleteContents();
    r.setEnd(unit, unit.childNodes.length);
    const fresh = document.createElement(unit.localName);
    fresh.dataset.edNew = '';
    fresh.append(r.extractContents());
    unit.dataset.edT = '';
    insertAfter(unit, fresh);
    makeUnit(fresh); fresh.focus(); caretAt(fresh);
  }, [unit, 'html']);
  return unitOf(range().startContainer);
};
const joinBack = unit => {
  const before = unit.previousElementSibling;
  if (!before || before.localName !== unit.localName || !before.matches('[data-ed-unit]')) return false;
  restructure(unit.parentElement, () => {
    before.focus(); caretAt(before, true);
    const r = range().cloneRange();
    before.append(...unit.childNodes);
    before.dataset.edT = '';
    gapBefore(unit)?.remove(); unit.remove();
    const s = getSelection(); s.removeAllRanges(); s.addRange(r);
  }, [before, 'html'], [unit, 'html']);
  return true;
};
const atStart = unit => {
  const r = range();
  if (!r || !r.collapsed) return false;
  const lead = document.createRange();
  lead.setStart(unit, 0); lead.setEnd(r.startContainer, r.startOffset);
  return !lead.toString();
};
// keep undo steps to a word or two of typing
const beforeTyping = unit => {
  if (quiet || (burst && burst.el === unit && Date.now() - burst.t < 900)) { if (burst) burst.t = Date.now(); return; }
  const f = unit.dataset.edVideo;
  if (f) { const li = shownVideo(); if (li) record([vpart(li, f), 'html']); } else record([unit, 'html']);
  burst = { el: unit, t: Date.now() };
};
const afterTyping = unit => {
  const f = unit.dataset.edVideo;
  if (f) {
    const li = shownVideo(); if (!li) return;
    const part = vpart(li, f);
    part.textContent = norm(unit.textContent); part.dataset.edT = '';
    const v = videoById.get(vidOf(li)); v[f] = part.textContent;
  } else { unit.dataset.edT = ''; syncLinked(unit); }
  changed();
};
const format = cmd => {
  const unit = unitOf(range()?.startContainer);
  if (!unit || unit.dataset.edVideo) return;
  if (range().collapsed) return say('Select some words first.');
  record([unit, 'html']);
  asOne(() => {
    if (cmd !== 'code') return document.execCommand(cmd);
    const r = range(), inside = (r.startContainer.nodeType === 1 ? r.startContainer : r.startContainer.parentElement).closest('code');
    if (inside) return inside.replaceWith(...inside.childNodes);
    const code = document.createElement('code');
    code.append(r.extractContents().textContent);
    r.insertNode(code); r.selectNodeContents(code);
  });
  afterTyping(unit);
};

document.addEventListener('beforeinput', e => {
  const unit = unitOf(e.target);
  if (!unit || !editing) return;
  if (e.inputType === 'historyUndo' || e.inputType === 'historyRedo') { e.preventDefault(); return; }
  if (e.inputType === 'insertParagraph' || e.inputType === 'insertFromDrop') { e.preventDefault(); return; }
  if (unit.dataset.edVideo && /^(format|insertLineBreak)/.test(e.inputType)) { e.preventDefault(); return; }
  beforeTyping(unit);
}, true);
document.addEventListener('input', e => { const unit = unitOf(e.target); if (unit && editing && !quiet) afterTyping(unit); }, true);
document.addEventListener('paste', e => {
  const unit = unitOf(e.target);
  if (!unit || !editing) return;
  e.preventDefault();
  const parts = e.clipboardData.getData('text/plain').split(/\r?\n/).map(norm).filter(Boolean);
  if (!parts.length) return;
  if (parts.length === 1 || !isRich(unit)) return type(parts.join(' '));
  // several paragraphs: one block each
  restructure(unit.parentElement, () => parts.reduce((u, text, i) => { const at = i ? split(u) : u; type(text); at.dataset.edT = ''; return at; }, unit), [unit, 'html']);
}, true);
document.addEventListener('keydown', e => {
  const mod = e.metaKey || e.ctrlKey, key = e.key.toLowerCase(), inPanel = e.composedPath()[0].matches?.('input, select, textarea');
  if (mod && key === 's') { e.preventDefault(); return save(); }
  if (!editing || inPanel) return;
  if (mod && e.altKey && e.code === 'KeyM') { e.preventDefault(); return openNote(!target); }
  if (mod && key === 'z') { e.preventDefault(); return e.shiftKey ? step(redo, undo) : step(undo, redo); }
  const unit = unitOf(e.target);
  if (!unit || e.isComposing) return;
  if (mod && key === 'k') { e.preventDefault(); return openLink(); }
  if (mod && (key === 'b' || key === 'i')) { e.preventDefault(); return format(key === 'b' ? 'bold' : 'italic'); }
  if (e.key === 'Escape') { unit.blur(); return select(null); }
  if (e.key === 'Enter' && !e.shiftKey) {
    e.preventDefault();
    if (isRich(unit) && !unit.dataset.edVideo) split(unit); else unit.blur();
  } else if (e.key === ' ' && !mod && unit.closest('summary')) { e.preventDefault(); type(' ');   // a space would fold the section
  } else if (e.key === 'Backspace' && !mod && isRich(unit) && atStart(unit) && joinBack(unit)) e.preventDefault();
}, true);
document.addEventListener('keyup', e => { if (editing && e.key === ' ' && unitOf(e.target)?.closest('summary')) e.preventDefault(); }, true);

/* ---------- photos ---------- */
const pending = new Map();   // blob: address -> { blob, name }, uploaded when saving
const LONGEST = 1600;
const shrink = async file => {   // phone photos are huge: keep the long side to 1600 px and store WebP, like the photos already here
  if (/svg|gif/.test(file.type)) return { blob: file, name: file.name };
  const bmp = await createImageBitmap(file).catch(() => null);
  if (!bmp) throw new Error('This browser cannot open that image. Try a JPEG, PNG or WebP file.');
  const k = Math.min(1, LONGEST / Math.max(bmp.width, bmp.height));
  if (k === 1 && file.type === 'image/webp') return { blob: file, name: file.name };
  const c = document.createElement('canvas');
  c.width = Math.round(bmp.width * k); c.height = Math.round(bmp.height * k);
  c.getContext('2d').drawImage(bmp, 0, 0, c.width, c.height);
  const blob = await new Promise(done => c.toBlob(done, 'image/webp', .86));
  if (blob.type !== 'image/webp') return { blob: file, name: file.name };
  return { blob, name: file.name.replace(/\.\w+$/, '') + '.webp' };
};
const replacePhoto = async (target, file) => {
  try {
    const p = await shrink(file), url = URL.createObjectURL(p.blob), probe = new Image();
    probe.src = url; await probe.decode();
    pending.set(url, p);
    let img = target;
    if (target.localName === 'img') record([img, 'attrs']);
    else {   // a drawing in a design card gives way to a photo
      img = document.createElement('img');
      img.dataset.edNew = ''; img.alt = '';
      restructure(target.parentElement, () => target.replaceWith(img));
    }
    for (const [k, v] of [['src', url], ['width', probe.naturalWidth], ['height', probe.naturalHeight]]) img.dataset.edNew != null ? img.setAttribute(k, v) : setAttr(img, k, String(v));
    select(img); changed();
    say('Photo replaced. Check that the alt text still fits.');
  } catch (err) { say(err.message || 'That file could not be opened as an image.'); }
};

/* ---------- panel ---------- */
const host = document.createElement('div');
host.id = 'ed-ui';
const ui = host.attachShadow({ mode: 'open' });
ui.innerHTML = `<style>
:host { all: initial; position: fixed; inset: auto 0 14px; z-index: 2147483647; display: flex; justify-content: center; pointer-events: none; }
* { box-sizing: border-box; font: 500 13px/1.3 system-ui, sans-serif; }
[hidden] { display: none !important; }
.dock { pointer-events: auto; max-width: calc(100vw - 24px); padding: 6px; border-radius: 12px; background: #1c1e22; color: #f2f3f5; box-shadow: 0 0 0 1px #ffffff26, 0 10px 34px #0007; }
.row { display: flex; flex-wrap: wrap; align-items: center; gap: 4px; padding: 2px; }
.row:not([hidden]) ~ .row { margin-top: 4px; padding-top: 6px; border-top: 1px solid #ffffff1f; }
.grp { display: inline-flex; flex-wrap: wrap; align-items: center; gap: 4px; }
.grp + .grp:not([hidden]) { margin-left: 4px; padding-left: 8px; border-left: 1px solid #ffffff2b; }
button, select, input, textarea { min-height: 30px; padding: 4px 10px; border: 0; border-radius: 7px; background: #ffffff14; color: inherit; }
button { cursor: pointer; white-space: nowrap; }
button:hover:not(:disabled) { background: #ffffff2b; }
button:disabled { opacity: .38; cursor: default; }
button[aria-pressed="true"] { background: #2f7de1; color: #fff; }
:focus-visible { outline: 2px solid #8fc0ff; outline-offset: 1px; }
input, textarea { width: 320px; max-width: 70vw; background: #fff; color: #17191c; }
select option { color: #17191c; background: #fff; }
label { display: inline-flex; flex-wrap: wrap; align-items: center; gap: 6px; color: #c9cdd3; }
.msg { flex: 1; min-width: 150px; padding: 0 8px; color: #c9cdd3; }
.msg button { margin-left: 8px; }
.save { background: #2f7de1; color: #fff; font-weight: 650; }
.save:hover:not(:disabled) { background: #4a91ee; }
.about { color: #fff; } textarea { width: 420px; resize: vertical; }
.notes { max-width: 760px; } .hint { flex: 1; padding: 0 8px; color: #c9cdd3; }
.list { width: 100%; max-height: 34vh; margin: 0 0 4px; padding: 0; overflow: auto; list-style: none; }
.list li { display: flex; align-items: center; gap: 6px; padding: 7px 8px; border-bottom: 1px solid #ffffff1f; }
.body { flex: 1; min-width: 0; } .where { overflow: hidden; color: #a9afb8; text-overflow: ellipsis; white-space: nowrap; }
.text { margin-top: 2px; white-space: pre-wrap; overflow-wrap: anywhere; } .answer { margin-top: 3px; color: #a6dba0; }
.state { color: #c9cdd3; white-space: nowrap; } .state.working, .state.sent { color: #ffc46b; } .state.done { color: #a6dba0; }
.b { font-weight: 800; } .i { font-style: italic; } .c { font-family: ui-monospace, monospace; }
</style>
<div class="dock" role="toolbar" aria-label="Page editor">
  <div class="row ctx" hidden>
    <span class="grp levels"></span>
    <span class="grp fmt">
      <button class="b" data-do="bold" aria-label="Bold" title="Bold (⌘B)">B</button><button class="i" data-do="italic" aria-label="Italic" title="Italic (⌘I)">I</button><button class="c" data-do="code" title="Code">code</button><button data-do="link" title="Link (⌘K)">Link</button>
    </span>
    <span class="grp status"><label>Dot <select data-on="status"><option value="ok">Green</option><option value="tested">Purple</option><option value="part">Orange</option></select></label></span>
    <span class="grp photo"><button data-do="photo">Replace photo…</button><label class="alt">Alt text <input data-on="alt" placeholder="What the photo shows"></label></span>
    <span class="grp video"><label>Filter <select data-on="cat"></select></label></span>
    <span class="grp block"><button data-do="up" aria-label="Move earlier" title="Move earlier">↑</button><button data-do="down" aria-label="Move later" title="Move later">↓</button><button data-do="copy">Duplicate</button><button data-do="delete">Delete</button></span>
    <span class="grp"><button data-do="note" title="Comment for Claude (⌥⌘M)">Comment</button></span>
  </div>
  <form class="row linkrow" hidden><label>Link to <input class="href" placeholder="https://… or #team" autocomplete="off"></label><button>Set link</button><button type="button" data-do="unlink">Remove link</button><button type="button" data-do="closelink">Cancel</button></form>
  <form class="row noterow" hidden><label>What should Claude change about <span class="about"></span>? <textarea rows="2" placeholder="Make this shorter"></textarea></label><button>Add comment</button><button type="button" data-do="closenote">Cancel</button></form>
  <div class="row notes" hidden><ol class="list"></ol><span class="hint"></span><button data-do="pagenote">Comment on whole page</button><button data-do="clear">Clear finished</button><button class="save" data-do="send"></button></div>
  <form class="row inforow" hidden><label>Page title <input class="ptitle"></label><label>Search description <input class="pdesc"></label><button>Done</button></form>
  <div class="row">
    <span class="msg" role="status"></span>
    <button data-do="undo" disabled title="Undo (⌘Z)">Undo</button><button data-do="redo" disabled title="Redo (⇧⌘Z)">Redo</button>
    <button data-do="folds">Open all folds</button><button data-do="info">Page title</button><button data-do="notes">Comments</button><button data-do="preview" aria-pressed="false">Preview</button>
    <button class="save main" data-do="save" disabled title="Save (⌘S)">Save</button>
  </div>
</div><input type="file" accept="image/*" hidden>`;
const css = document.createElement('style');
css.textContent = `
.ed-on body { padding-bottom: 130px; }
.ed-on [data-ed-unit] { cursor: text; }
.ed-on [data-ed-unit]:hover { outline: 1.5px dashed #2f8bff; outline-offset: 3px; }
.ed-on [data-ed-unit]:focus { outline: 2px solid #2f8bff; outline-offset: 3px; }
.ed-on [data-ed-unit]:empty { min-width: 4em; min-height: 1.3em; }
.ed-on [data-ed-unit]:empty::before { content: attr(data-ed-ph); opacity: .6; }
.ed-on img:not(.vthumb img), .ed-on .polaroid__img svg { cursor: pointer; }
.ed-on img:not(.vthumb img):hover { outline: 1.5px dashed #2f8bff; outline-offset: -3px; }
.ed-on [data-ed-note] { outline: 2px dotted #d99a00; outline-offset: 3px; }
.ed-on [data-ed-sel] { outline: 2px solid #ff8a1f !important; outline-offset: 3px; }`;
document.head.append(css);
document.body.append(host);
const $ = s => ui.querySelector(s);
const show = (s, on) => { $(s).hidden = !on; };

let sayTimer = 0;
const say = (text, ...actions) => {
  $('.msg').replaceChildren(text, ...actions.map(([label, fn]) => { const b = document.createElement('button'); b.textContent = label; b.onclick = () => { idle(); fn(); }; return b; }));
  clearTimeout(sayTimer);
  if (!actions.length || actions[0][0] === 'Undo') sayTimer = setTimeout(idle, 6000);
};
const isDirty = () => JSON.stringify(collect()) !== lastSaved;
const idle = () => { clearTimeout(sayTimer); sayTimer = 0; $('.msg').textContent = isDirty() ? 'Unsaved changes' : lastSaved === '[]' ? 'Click any text to edit it' : 'Saved to index.html'; };

let target = null, level = null;   // the text or photo being edited, and the block the arrows and Delete act on
let picked = false;                // the block was chosen by hand, so comments are about it too
const select = (el, wanted) => {
  target = el; picked = false;
  const levels = el ? levelsOf(el) : [];
  // never preselect a whole section from a click on its text: Delete would take all of it
  level = wanted && levels.includes(wanted) ? wanted : levels.find(l => l === el || !l.matches(BLOCK)) || null;
  show('.linkrow', false);
  render();
};
const isPhoto = el => el && (el.localName === 'img' || el.localName === 'svg');
const render = () => {
  qa('[data-ed-sel]').forEach(el => el.removeAttribute('data-ed-sel'));
  if (target && !target.isConnected) { target = null; level = null; }
  show('.ctx', editing && !!target);
  if (!target || !editing) return;
  const levels = levelsOf(target), text = target.matches('[data-ed-unit]');
  if (level && (level !== target || isPhoto(target))) level.dataset.edSel = '';
  if (isPhoto(target)) target.dataset.edSel = '';
  $('.levels').replaceChildren(...levels.map(el => { const b = document.createElement('button'); b.textContent = nameOf(el); b.setAttribute('aria-pressed', String(el === level)); b.onclick = () => { level = el; picked = true; render(); }; return b; }));
  show('.levels', levels.length);
  show('.fmt', text && !target.dataset.edVideo);
  show('.status', target.matches('.status'));
  if (target.matches('.status')) $('[data-on=status]').value = (target.className.match(/status--(ok|tested|part)/) || [])[1] || '';
  show('.photo', isPhoto(target));
  show('.alt', target.localName === 'img');
  if (target.localName === 'img') $('[data-on=alt]').value = target.getAttribute('alt') || '';
  const video = level && level.matches('.vlist > li');
  show('.video', video);
  if (video) {
    const cats = qa('.theater .chips [data-cat]').map(b => b.dataset.cat).filter(c => c !== 'All');
    $('[data-on=cat]').replaceChildren(...cats.map(c => new Option(c, c)));
    $('[data-on=cat]').value = level.dataset.vcat;
  }
  show('.block', !!level);
  if (level) {
    const whole = level.matches(BLOCK);
    show('[data-do=up]', !whole); show('[data-do=down]', !whole);
    $('[data-do=delete]').textContent = isSection(level) ? 'Delete section' : 'Delete';
    $('[data-do=up]').disabled = !neighbour(level, -1);
    $('[data-do=down]').disabled = !neighbour(level, 1);
    show('[data-do=copy]', !video && !whole);
    // the player always starts with the video called "demo"
    $('[data-do=delete]').disabled = !!video && vidOf(level) === 'demo';
    $('[data-do=delete]').title = $('[data-do=delete]').disabled ? 'The player opens with this video, so it has to stay' : '';
  }
};
let tick = 0;
const changed = () => {
  clearTimeout(tick);
  tick = setTimeout(() => {
    $('[data-do=undo]').disabled = !undo.length;
    $('[data-do=redo]').disabled = !redo.length;
    $('[data-do=save]').disabled = saving || !isDirty();
    if (!$('.notes').hidden) drawNotes();
    if (!sayTimer && !$('.msg button')) idle();
    render();
    dispatchEvent(new Event('resize'));   // the page redraws its flight path around the new layout
  }, 120);
};

/* ---------- links ---------- */
let linkAt = null;
const inlineLink = unit => { const r = range(); const a = r && (r.startContainer.nodeType === 1 ? r.startContainer : r.startContainer.parentElement).closest('a'); return a && a !== unit && unit.contains(a) ? a : null; };
const openLink = () => {
  const unit = target;
  if (!unit || !unit.matches('[data-ed-unit]') || unit.dataset.edVideo) return;
  const inner = inlineLink(unit), outer = inner ? null : unit.closest('a'), r = range();
  if (!inner && !outer && (!r || r.collapsed || !unit.contains(r.commonAncestorContainer))) return say('Select the words to link first.');
  linkAt = { unit, inner, outer, range: r && r.cloneRange() };
  $('.href').value = (inner || outer)?.getAttribute('href') || '';
  show('.linkrow', true); show('[data-do=unlink]', !!inner);
  $('.href').focus(); $('.href').select();
};
const setLink = url => {
  const { unit, inner, outer, range: r } = linkAt;
  url = url.trim();
  if (/^[^\s@/:]+@[^\s@/]+\.\w+$/.test(url)) url = 'mailto:' + url;
  else if (/^(www\.|[\w-]+(\.[\w-]+)*\.(com|org|edu|net|io|dev|gov)\b)/i.test(url)) url = 'https://' + url;
  if (!url || /^\s*javascript:/i.test(url)) return say('Type a web address, or #name for a section of this page.');
  if (outer) { record([outer, 'attrs']); setAttr(outer, 'href', url); }
  else {
    record([unit, 'html']);
    if (inner) inner.dataset.e != null ? setAttr(inner, 'href', url) : inner.setAttribute('href', url);
    else { const a = document.createElement('a'); a.href = url; a.draggable = false; a.append(r.extractContents()); qa('a', a).forEach(x => x.replaceWith(...x.childNodes)); r.insertNode(a); }
    unit.dataset.edT = '';
  }
  show('.linkrow', false); changed();
};

/* ---------- comments for Claude, kept in comments.json ---------- */
let notes = [], noteAt = null;
const keyOf = el => el.localName === 'img' ? el.getAttribute('src') : norm(el.textContent).slice(0, 300);
const anchorOf = el => el ? {
  where: levelsOf(el).reverse().map(nameOf).concat(levelsOf(el)[0] === el ? [] : [nameOf(el)]).join(' › '),
  near: el.closest('[id]:not(#ed-ui)')?.id || '', tag: el.localName, context: isPhoto(el) ? el.getAttribute('src') || '' : keyOf(el),
} : { where: 'Whole page' };
const placed = new Map();   // comment id -> its element
const place = n => {
  const known = placed.get(n.id);
  if (known?.isConnected) return known;
  const scope = n.near && document.getElementById(n.near);
  if (!scope) return null;
  const el = [scope, ...qa(n.tag, scope)].find(e => e.localName === n.tag && (isSection(e) || n.tag === 'svg' || keyOf(e) === n.context)) || null;
  if (el) placed.set(n.id, el);
  return el;
};
const openNote = whole => {
  const sel = getSelection(), unit = target && !isPhoto(target) ? target : null;
  const words = !whole && unit && sel.rangeCount && !sel.isCollapsed && unit.contains(sel.getRangeAt(0).commonAncestorContainer) ? norm(sel.toString()) : '';
  // the words you marked, else the block picked in the bar, else the text or photo itself
  const el = whole ? null : words && !target.dataset.edVideo ? target : level && (picked || target.dataset.edVideo) ? level : target;
  noteAt = { el, quote: words || (!el || el.matches(BLOCK) || isPhoto(el) ? '' : norm(el.textContent).slice(0, 160)) };
  $('.about').textContent = !el ? 'the whole page' : words ? `“${words.length > 60 ? words.slice(0, 60) + '…' : words}”` : isPhoto(el) ? 'this picture' : nameOf(el);
  show('.linkrow', false); show('.noterow', true);
  $('textarea').value = ''; $('textarea').focus();
};
const askComments = async body => { notes = await post('/__edit/comments', JSON.stringify(body)); drawNotes(); };
const addNote = async () => {
  const text = $('textarea').value.trim();
  if (!text) return;
  const had = new Set(notes.map(n => n.id)), { el, quote } = noteAt;
  try {
    await askComments({ op: 'add', comment: { ...anchorOf(el), quote, text } });
    const added = notes.find(n => !had.has(n.id));
    if (el && added) placed.set(added.id, el);
    show('.noterow', false); show('.notes', true); drawNotes();
  } catch (err) { say(err.message); }
};
const sendNotes = async () => {
  if (isDirty() && !await save()) return;   // Claude works on the file, so it has to hold your latest text
  try {
    const anchors = Object.fromEntries(notes.filter(n => n.status === 'open' && placed.get(n.id)?.isConnected).map(n => [n.id, anchorOf(placed.get(n.id))]));
    await askComments({ op: 'send', anchors });
  } catch (err) { say(err.message); }
};
const STATUS = { open: 'Not sent', sent: 'Waiting for Claude', working: 'Claude is on it', done: 'Done' };
const drawNotes = () => {
  qa('[data-ed-note]').forEach(el => el.removeAttribute('data-ed-note'));
  notes.forEach(n => { if (n.status !== 'done') place(n)?.setAttribute('data-ed-note', ''); });
  const make = (tag, cls, text) => Object.assign(document.createElement(tag), { className: cls, textContent: text });
  const button = (text, fn) => { const b = make('button', '', text); b.type = 'button'; b.onclick = fn; return b; };
  $('.list').replaceChildren(...notes.map(n => {
    const li = document.createElement('li'), body = make('div', 'body', ''), el = place(n);
    body.append(make('div', 'where', n.where + (n.quote ? `: “${n.quote}”` : '')), make('div', 'text', n.text));
    if (n.answer) body.append(make('div', 'answer', 'Claude: ' + n.answer));
    li.append(body, make('span', 'state ' + n.status, n.status === 'open' && n.answer ? 'Needs you' : STATUS[n.status]));
    if (el) li.append(button('Show', () => { for (let d = el.closest('details'); d; d = d.parentElement.closest('details')) d.open = true; el.scrollIntoView({ block: 'center' }); select(el, el); }));
    li.append(button('Delete', () => askComments({ op: 'delete', ids: [n.id] }).catch(err => say(err.message))));
    return li;
  }));
  const open = notes.filter(n => n.status === 'open').length, finished = notes.filter(n => n.status === 'done').length;
  $('.hint').textContent = !notes.length ? 'No comments yet. Click something on the page, then Comment.'
    : notes.some(n => n.status === 'sent') ? 'If nothing happens, tell Claude Code: do the site comments.' : '';
  show('[data-do=send]', open); $('[data-do=send]').textContent = `${isDirty() ? 'Save and send' : 'Send'} ${open} to Claude`;
  show('[data-do=clear]', finished);
  $('[data-do=notes]').textContent = notes.length ? `Comments (${notes.length})` : 'Comments';
};

/* ---------- saving ---------- */
const post = async (path, body) => {
  const res = await fetch(path, { method: 'POST', headers: { 'X-Site-Editor': '1' }, body })
    .catch(() => { throw new Error('The editor server is not running. Start it again, then save: your edits are still here.'); });
  const data = await res.json();
  if (!res.ok) throw Object.assign(new Error(data.error), { status: res.status });
  return data;
};
const FOLDS = 'ed-open-folds';
const reload = () => {   // come back with the same folds open
  sessionStorage.setItem(FOLDS, JSON.stringify(qa('details[open][id]').map(d => d.id)));
  leaving = true; location.reload();
};
let leaving = false;
const save = async force => {
  if (saving) return;
  saving = true; $('[data-do=save]').disabled = true; $('.msg').textContent = 'Saving…';
  try {
    for (const [url, p] of pending) if (!uploaded.has(url) && qa('img').some(i => i.getAttribute('src') === url)) {
      uploaded.set(url, (await post('/__edit/image?name=' + encodeURIComponent(p.name), p.blob)).path);
    }
    const edits = collect();
    const done = await post('/__edit/save', JSON.stringify({ base: BASE, prev, edits, force: force === true }));
    prev = done.mine; diskHash = done.hash; lastSaved = JSON.stringify(edits);
    if (done.merged) say('Saved, together with changes made to the file outside this page.', ['Reload to see them', reload]);
    else say('Saved to index.html');
    return true;
  } catch (err) {
    if (err.status === 409) say('Not saved: the same lines of index.html were also changed outside this page.', ['Save mine over them', () => save(true)], ['Drop mine and reload', reload]);
    else say(err.message, ['Try again', save]);
  } finally { saving = false; changed(); }
};
const checkDisk = async () => {
  if (saving || document.hidden) return;
  const now = await fetch('/__edit/state').then(r => r.ok ? r.json() : null).catch(() => null);
  if (!now || saving) return;
  if (JSON.stringify(now.comments) !== JSON.stringify(notes)) { notes = now.comments; drawNotes(); }
  if (diskHash && now.hash !== diskHash) {
    const dirty = isDirty();
    say('index.html changed outside this page.' + (dirty ? ' Saving will merge both.' : ''), dirty ? ['OK', () => {}] : ['Reload to see it', reload]);
  }
  diskHash = now.hash;
};
setInterval(checkDisk, 3000);
addEventListener('focus', checkDisk);
addEventListener('beforeunload', e => { if (!leaving && isDirty()) e.preventDefault(); });

/* ---------- panel buttons and page clicks ---------- */
const actions = {
  bold: () => format('bold'), italic: () => format('italic'), code: () => format('code'), link: openLink,
  unlink: () => { const { unit, inner } = linkAt; record([unit, 'html']); inner.replaceWith(...inner.childNodes); unit.dataset.edT = ''; show('.linkrow', false); changed(); },
  closelink: () => show('.linkrow', false),
  photo: () => $('input[type=file]').click(),
  note: () => openNote(false), pagenote: () => openNote(true), closenote: () => show('.noterow', false), send: sendNotes,
  notes: () => { show('.notes', $('.notes').hidden); drawNotes(); },
  clear: () => askComments({ op: 'delete', ids: notes.filter(n => n.status === 'done').map(n => n.id) }).catch(err => say(err.message)),
  up: () => move(level, -1), down: () => move(level, 1), copy: () => duplicate(level), delete: () => remove(level),
  undo: () => step(undo, redo), redo: () => step(redo, undo), save: () => save(),
  folds: () => { const all = qa('main details'), open = !all.every(d => d.open); all.forEach(d => { d.open = open; }); $('[data-do=folds]').textContent = open ? 'Close all folds' : 'Open all folds'; },
  info: () => { const on = $('.inforow').hidden; show('.inforow', on); if (on) { $('.ptitle').value = document.title; $('.pdesc').value = q('meta[name=description]')?.content || ''; $('.ptitle').focus(); } },
  preview: () => {
    editing = !editing;
    root.classList.toggle('ed-on', editing);
    qa('[data-ed-unit]').forEach(el => { el.contentEditable = String(editing); });
    $('[data-do=preview]').setAttribute('aria-pressed', String(!editing));
    show('.linkrow', false); select(null);
  },
};
ui.addEventListener('mousedown', e => { if (e.target.closest('button')) e.preventDefault(); });   // keep the text selection
ui.addEventListener('click', e => { const b = e.target.closest('[data-do]'); if (b) actions[b.dataset.do](); });
ui.addEventListener('keydown', e => { if (e.key === 'Escape') { show('.linkrow', false); show('.inforow', false); show('.noterow', false); } });
$('.noterow').onsubmit = e => { e.preventDefault(); addNote(); };
$('textarea').onkeydown = e => { if (e.key === 'Enter' && !e.shiftKey && !e.isComposing) { e.preventDefault(); addNote(); } };
$('.linkrow').onsubmit = e => { e.preventDefault(); setLink($('.href').value); };
$('.inforow').onsubmit = e => { e.preventDefault(); show('.inforow', false); };
const setHead = (sel, was, now) => qa(sel).forEach(m => { if (m.content === was) { record([m, 'attrs']); setAttr(m, 'content', now); } });
$('.ptitle').onchange = e => { const t = q('title'), was = document.title; setHead('meta[property="og:title"]', was, e.target.value); record([t, 'html']); t.textContent = e.target.value; t.dataset.edT = ''; changed(); };
$('.pdesc').onchange = e => { const was = q('meta[name=description]').content; setHead('meta[name=description], meta[property="og:description"]', was, e.target.value); changed(); };
$('[data-on=alt]').onchange = e => { if (target.dataset.edNew != null) target.alt = e.target.value; else { record([target, 'attrs']); setAttr(target, 'alt', e.target.value); } changed(); };
$('[data-on=cat]').onchange = e => setVideoCat(level, e.target.value);
$('[data-on=status]').onchange = e => { record([target, 'attrs']); setAttr(target, 'class', 'status status--' + e.target.value); changed(); };
$('input[type=file]').onchange = e => { const f = e.target.files[0]; e.target.value = ''; if (f && target) replacePhoto(target, f); };

document.addEventListener('focusin', e => {
  if (!editing || host.contains(e.target)) return;
  const unit = unitOf(e.target);
  if (!unit) return;
  if (unit.dataset.edVideo) { const li = shownVideo(); target = unit; level = li; picked = false; show('.linkrow', false); render(); $('.levels').hidden = true; } else if (unit !== target) select(unit);
});
// text that was emptied takes its block with it, so no invisible leftovers stay in the page
document.addEventListener('focusout', e => {
  const unit = unitOf(e.target);
  if (!editing || quiet || !unit || unit.dataset.edT == null || !unit.matches(ITEM) || norm(unit.textContent) || q('img', unit)) return;
  setTimeout(() => { if (unit.isConnected && document.activeElement !== unit && !norm(unit.textContent)) remove(unit); });
});
document.addEventListener('click', e => {
  if (!editing || e.target === host) return;
  const unit = unitOf(e.target), link = e.target.closest('a'), fold = e.target.closest('summary');
  if (link) {
    e.preventDefault();
    if (e.metaKey || e.ctrlKey) { const to = link.getAttribute('href'); if (to.startsWith('#')) q(to)?.scrollIntoView(); else window.open(link.href); return; }
  }
  if (unit && fold) { e.preventDefault(); fold.parentElement.open = true; return; }   // clicking words edits them; the + closes the fold
  if (unit) return;
  const li = e.target.closest('.vlist > li'), photo = e.target.closest('img') || e.target.closest('.polaroid__img svg');
  if (li) select(li); else if (photo) select(photo); else if (!e.target.closest('button, summary, video')) select(e.target.closest(BLOCK));
}, true);

JSON.parse(sessionStorage.getItem(FOLDS) || '[]').forEach(id => { const d = document.getElementById(id); if (d) d.open = true; });
sessionStorage.removeItem(FOLDS);
root.classList.add('ed-on');
idle(); changed(); drawNotes(); checkDisk();
})();
