/*
 * This program source code file is part of PCBuddy, a fork of KiCad.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef PCBUDDY_CHAT_PAGE_H
#define PCBUDDY_CHAT_PAGE_H

// The PCBuddy panel's page: transcript, review bar and composer.  The string "/*VARS*/" in the style is
// replaced with the theme colours before loading.  The page talks to C++ by navigating to
// "pcbuddy:<action>?<argument>" (see PCBUDDY_CHAT_VIEW); C++ calls its functions with RunScript.  The head,
// the script (two adjacent pieces), the @-mention popup and the slash commands are separate literals, each under
// 16 KB for MSVC, joined at load.

inline const char* PCBUDDY_CHAT_PAGE_HEAD = R"HTML(<!doctype html><meta charset="utf-8">
<style>
:root { /*VARS*/ --sans: "IBM Plex Sans", "Inter", system-ui, "Segoe UI", sans-serif; --mono: "IBM Plex Mono", "JetBrains Mono", ui-monospace, monospace; }
* { box-sizing: border-box; }
html, body { margin: 0; height: 100%; background: var(--bg); color: var(--fg); }
body { font: 13px/1.5 var(--sans); display: flex; flex-direction: column; }
button { font: inherit; color: inherit; }
.head { display: flex; align-items: center; gap: 6px; padding: 6px 10px; border-bottom: 1px solid var(--line); }
.head b { flex: 1; font-weight: 600; }
/* The logo: a chip with a face.  While a run goes it blinks, the smile redraws itself and a dot runs along it */
.logo { flex: none; color: var(--fg); display: block; }
.logo path { stroke-dasharray: 27; }
.eye { transform-box: fill-box; transform-origin: center; }
.busy .head .eye, #stat .eye { animation: blink 3.6s infinite; }
@keyframes blink { 0%, 90%, 100% { transform: scaleY(1); } 95% { transform: scaleY(.1); } }
.busy .head .logo path, #stat .logo path { animation: draw 1.8s ease-in-out infinite; }
@keyframes draw { 0% { stroke-dashoffset: 27; } 55%, 100% { stroke-dashoffset: 0; } }
.empty .logo { margin: 0 auto 10px; opacity: .6; }
#tok { color: var(--muted); font-size: 11.5px; }
pre { position: relative; font-family: var(--mono); font-size: 12px; background: var(--code); padding: 6px 8px; border-radius: 4px; overflow-x: auto; margin: 4px 0; white-space: pre; }
pre code { padding: 0; background: none; }
table { border-collapse: collapse; margin: 4px 0; font-size: 12px; display: block; overflow-x: auto; }
th, td { border: 1px solid var(--line); padding: 2px 6px; text-align: left; }
th { background: var(--panel2); }
.ico { border: 0; background: none; border-radius: 4px; width: 24px; height: 24px; cursor: pointer; color: var(--muted); font-size: 16px; line-height: 1; }
.ico:hover { background: var(--code); color: var(--fg); }
#m { flex: 1; min-height: 0; overflow-y: auto; padding: 12px 10px; display: flex; flex-direction: column; gap: 12px; }
.empty { color: var(--muted); text-align: center; margin-top: 40px; }
.me { background: var(--user); border-radius: 6px; padding: 8px 10px; overflow-wrap: anywhere; }
.ai { overflow-wrap: anywhere; }
.note { color: var(--muted); font-size: 12px; }
.err { background: var(--bad-bg); border-radius: 6px; padding: 8px 10px; overflow-wrap: anywhere; }
.h { font-weight: 600; margin: 6px 0 2px; }
.li { padding-left: 10px; text-indent: -10px; }
hr { border: 0; border-top: 1px solid var(--code); margin: 6px 0; }
code { font-family: var(--mono); font-size: 12px; background: var(--code); padding: 1px 4px; border-radius: 3px; }
.steps { border: 1px solid var(--line); border-radius: 6px; overflow: hidden; }
.steps .h { padding: 5px 10px; color: var(--muted); background: var(--panel2); cursor: pointer; user-select: none; }
.steps .h::before { content: "\25B8  "; }
.steps.open .h::before { content: "\25BE  "; }
.tool { display: none; gap: 8px; align-items: baseline; padding: 4px 10px; border-top: 1px solid var(--line); font-family: var(--mono); font-size: 12px; overflow-wrap: anywhere; }
.steps.open .tool { display: flex; }
.dot { width: 7px; height: 7px; border-radius: 50%; background: var(--good); flex: none; }
.dot.run { background: var(--accent); animation: pulse 1s infinite; }
@keyframes pulse { 50% { opacity: .3; } }
.dot.bad { background: var(--bad); }
.steps .h.bad { color: var(--bad); }
@media (prefers-reduced-motion: reduce) { .eye, .logo path, .dot.run { animation: none !important; } }
.starts { display: flex; flex-wrap: wrap; gap: 6px; justify-content: center; margin-top: 14px; }
.starts .btn { color: var(--fg); padding: 4px 12px; }
.pick.warn { border-color: var(--bad); color: var(--bad); }
.ask { border: 1px solid var(--accent); border-radius: 6px; padding: 8px 10px; display: flex; flex-wrap: wrap; gap: 6px; align-items: center; }
.ask .d { flex-basis: 100%; font-family: var(--mono); font-size: 12px; color: var(--fg); overflow-wrap: anywhere; }
.ask .btn { margin-right: 2px; }
.restore { float: right; margin-left: 8px; }
.acts { margin-top: 2px; display: flex; gap: 10px; opacity: .4; }
.ai:hover .acts, .ai:focus-within .acts, .err .acts { opacity: 1; }
#jump { position: absolute; left: 50%; transform: translateX(-50%); top: -34px; border: 1px solid var(--line); background: var(--bg); border-radius: 12px; padding: 2px 10px; font-size: 12px; cursor: pointer; box-shadow: 0 4px 12px rgba(0,0,0,.2); }
#jump[hidden] { display: none; }
#ring { width: 18px; height: 18px; display: inline-block; position: relative; }
#ring:hover::after { content: attr(data-tip); position: absolute; top: 24px; right: 0; width: max-content; max-width: 230px; padding: 5px 8px; border: 1px solid var(--line); border-radius: 4px; background: var(--panel2); color: var(--fg); font-size: 12px; line-height: 1.4; z-index: 5; pointer-events: none; }
#ring[hidden] { display: none; }
.btn { border: 1px solid var(--line); background: var(--panel2); border-radius: 4px; padding: 2px 10px; cursor: pointer; }
.btn:hover { border-color: var(--accent); }
.btn.pri { background: var(--accent); border-color: var(--accent); color: var(--accent-fg); }
.btn.sm { padding: 0 8px; font-size: 12px; }
#sim { border-top: 1px solid var(--line); background: var(--panel2); padding: 8px 12px 10px; display: flex; flex-direction: column; gap: 6px; } #sim .bar { display: flex; align-items: center; gap: 8px; } #sim b { flex: 1; font-size: 12px; font-weight: 600; letter-spacing: .02em; } #sr .btn { width: 26px; padding: 2px 0; text-align: center; } #sr input, #so input { flex: 1; min-width: 0; accent-color: var(--accent, #4a8cff); } #st { min-width: 96px; text-align: right; font: 12px var(--mono); color: var(--muted); white-space: nowrap; } #sim[hidden], #sr[hidden] { display: none; }
#so[hidden] { display: none; }
#so { display: flex; flex-direction: column; gap: 4px; font-size: 12px; color: var(--muted); }
#so .opt { width: 40px; }
.seg { display: flex; flex-wrap: wrap; gap: 3px; }
.seg button { font: 12px var(--mono); padding: 1px 6px; border: 1px solid var(--line); border-radius: 4px; background: var(--code); color: var(--fg); cursor: pointer; }
.seg button:hover { border-color: var(--accent); }
.seg button.on { background: var(--accent); border-color: var(--accent); color: var(--accent-fg); }
#chg { border-top: 1px solid var(--line); background: var(--panel2); padding: 6px 10px; }
#chg .bar, .file { display: flex; align-items: center; gap: 6px; }
#chg b { flex: 1; font-weight: 600; }
#files { max-height: 130px; overflow-y: auto; margin-top: 4px; }
.file { padding: 2px 0; font-size: 12px; }
.file span { flex: 1; font-family: var(--mono); overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
#queue { padding: 0 10px 4px; }
.qi { display: flex; align-items: center; gap: 6px; padding: 3px 8px; margin-top: 3px; border: 1px solid var(--line); border-radius: 6px; background: var(--panel2); opacity: .8; }
.qi span { flex: 1; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
#queue[hidden], #chg[hidden], #rev[hidden], #menu[hidden], #hl[hidden] { display: none; }
#rev { padding: 4px 10px 0; text-align: right; }
#stat { padding: 4px 12px 0; color: var(--muted); font-size: 12px; display: flex; align-items: center; gap: 6px; }
#stat[hidden] { display: none; }
.link { color: var(--accent); cursor: pointer; background: none; border: 0; padding: 0; font-size: 12px; }
#comp { border-top: 1px solid var(--line); padding: 8px 10px 10px; position: relative; }
#sel { display: inline-block; max-width: 100%; margin-bottom: 6px; padding: 2px 8px; border: 1px solid var(--line); border-radius: 10px; background: var(--user); font-size: 11.5px; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
#sel[hidden] { display: none; }
#box { border: 1px solid var(--line); border-radius: 6px; background: var(--panel2); padding: 8px 10px 6px; }
#box:focus-within { border-color: var(--accent); }
#in { width: 100%; border: 0; outline: 0; resize: none; background: none; color: var(--fg); font: inherit; min-height: 38px; max-height: 160px; display: block; }
.row { display: flex; align-items: center; gap: 6px; margin-top: 6px; }
.pick { border: 1px solid var(--line); background: var(--bg); border-radius: 4px; padding: 1px 8px; font-size: 12px; cursor: pointer; max-width: 55%; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
.pick::after { content: " \25BE"; color: var(--muted); font-size: 10px; }
.pick:hover { border-color: var(--accent); }
#send { margin-left: auto; width: 26px; height: 26px; border-radius: 50%; border: 0; background: var(--accent); color: var(--accent-fg); display: grid; place-items: center; cursor: pointer; flex: none; }
#menu { position: absolute; left: 10px; bottom: 74px; width: 240px; border: 1px solid var(--line); background: var(--bg); border-radius: 6px; padding: 4px; box-shadow: 0 8px 24px rgba(0,0,0,.25); }
#menu .it { padding: 4px 8px; border-radius: 4px; cursor: pointer; }
#menu .it:hover { background: var(--code); }
#menu .it.sel { background: var(--user); }
#hl { position: fixed; top: 36px; left: 10px; right: 10px; max-height: 60vh; overflow: auto; border: 1px solid var(--line); background: var(--bg); border-radius: 6px; padding: 4px; box-shadow: 0 8px 24px rgba(0,0,0,.25); z-index: 5; }
#hl .it { display: flex; align-items: center; gap: 6px; padding: 5px 8px; border-radius: 4px; cursor: pointer; }
#hl .it:hover { background: var(--code); }
#hl .it span { flex: 1; min-width: 0; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
#hl .it small { display: block; color: var(--muted); font-size: 11.5px; }
#hl .it.none { color: var(--muted); cursor: default; }
#hl .x { border: 0; background: none; color: var(--muted); cursor: pointer; font-size: 15px; }
#hl .x:hover { color: var(--bad); }
#chips { display: flex; flex-wrap: wrap; gap: 6px; margin-bottom: 6px; }
#chips[hidden] { display: none; }
.chip { position: relative; }
.chip img, .th img { height: 44px; max-width: 80px; object-fit: cover; border-radius: 4px; border: 1px solid var(--line); display: block; }
.chip button { position: absolute; top: -5px; right: -5px; width: 16px; height: 16px; padding: 0; border-radius: 50%; border: 0; background: var(--fg); color: var(--bg); font-size: 12px; line-height: 16px; cursor: pointer; }
.th { display: flex; flex-wrap: wrap; gap: 4px; margin-top: 6px; }
#menu .it small { display: block; color: var(--muted); font-size: 11.5px; }
</style>
<div class="head"><svg class="logo" width="18" height="18" viewBox="0 0 64 64"><rect x="6" y="6" width="52" height="52" rx="12" fill="none" stroke="currentColor" stroke-width="5"/><circle class="eye" cx="23" cy="26" r="5" fill="currentColor"/><circle class="eye" cx="41" cy="26" r="5" fill="currentColor"/><path d="M21 41l5 5h12l5-5" fill="none" stroke="var(--accent)" stroke-width="5" stroke-linecap="round" stroke-linejoin="round"/></svg><b></b><small id="tok" hidden></small><span id="ring" title="" hidden></span><button class="ico" id="hist" title="Chat history"><svg width="15" height="15" viewBox="0 0 16 16"><circle cx="8" cy="8" r="6" fill="none" stroke="currentColor" stroke-width="1.4"/><path d="M8 4.5V8l2.5 1.5" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="round"/></svg></button><button class="ico" id="new" title="New chat"><svg width="15" height="15" viewBox="0 0 16 16"><path d="M8 3v10M3 8h10" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="round"/></svg></button></div>
<div id="hl" hidden></div>
<div id="m"></div>
<div id="sim" hidden><div class="bar"><b id="sn"></b><button class="ico" id="sg" title="Span and speed" hidden><svg width="15" height="15" viewBox="0 0 16 16"><path d="M2 5h12M2 11h12" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="round"/><circle cx="6" cy="5" r="1.9" fill="var(--panel2)" stroke="currentColor" stroke-width="1.4"/><circle cx="10.5" cy="11" r="1.9" fill="var(--panel2)" stroke="currentColor" stroke-width="1.4"/></svg></button><button class="btn sm" id="sx" title="Remove the map from the board">&#10005;</button></div><div class="bar" id="sr"><button class="btn sm" id="sp" title="Play the warm-up">&#9654;</button><input type="range" id="ss" min="0" max="1000" value="1000"><span id="st"></span></div><div id="so"><div class="bar"><span class="opt">Span</span><div class="seg" id="sc"></div></div><div class="bar"><span class="opt">Speed</span><input type="range" id="sv" min="-100" max="100" value="0" title="Play speed, 0.1x to 10x"><span id="sw">1x</span></div></div></div>
<div id="chg" hidden><div class="bar"><b id="cn"></b><button class="btn sm" id="rej">Undo all</button><button class="btn sm pri" id="acc">Keep all</button></div><div id="files"></div></div>
<div id="rev" hidden><button class="link" id="rv">Revert run</button></div>
<div id="stat" hidden><svg class="logo" width="16" height="16" viewBox="0 0 64 64"><rect x="6" y="6" width="52" height="52" rx="12" fill="none" stroke="currentColor" stroke-width="5"/><circle class="eye" cx="23" cy="26" r="5" fill="currentColor"/><circle class="eye" cx="41" cy="26" r="5" fill="currentColor"/><path d="M21 41l5 5h12l5-5" fill="none" stroke="var(--accent)" stroke-width="5" stroke-linecap="round" stroke-linejoin="round"/><circle r="3.5" fill="#a8f0cf"><animateMotion dur="1.8s" repeatCount="indefinite" path="M21 41l5 5h12l5-5"/></circle></svg><span></span></div>
<div id="comp">
<button id="jump" hidden>&darr; Latest</button>
<div id="menu" hidden></div>
<div id="sel" hidden></div>
<div id="queue" hidden></div>
<div id="box"><div id="chips" hidden></div><textarea id="in" rows="1" placeholder="Ask PCBuddy to route, place or review"></textarea>
<div class="row"><button class="pick" id="mode"></button><button class="pick" id="model"></button><button id="send" title="Send"></button></div></div>
</div>
)HTML";

inline const char* PCBUDDY_CHAT_PAGE_SCRIPT = R"HTML(<script>
const box = document.getElementById('m'), $ = id => document.getElementById(id), inp = $('in');
const IMG_TYPES = ['image/png', 'image/jpeg', 'image/gif', 'image/webp'], MAX_BYTES = 5 * 1048576, MAX_SIDE = 1568, CHUNK = 32768;
let live = '', imgs = [], sending = [], up = null, entries = [], open = false, expanded = new Set(), seq = 0, st = { running: false, review: false, changes: [], auto: false, restore: false, mode: 1, model: '' };
const MODES = [['Plan', 'Reads and answers; changes nothing'], ['Manual', 'Edits wait for you to keep or undo'], ['Auto', 'Edits apply at once; revert the run if needed'], ['YOLO', 'Auto, plus the model may run scripts on your computer']];
const SEND = '<svg width="12" height="12" viewBox="0 0 12 12"><path d="M6 10V2M2.5 5.5 6 2l3.5 3.5" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"/></svg>';
const STOP = '<svg width="10" height="10" viewBox="0 0 10 10"><rect width="10" height="10" rx="1.5" fill="currentColor"/></svg>';
const LOGO = '<svg class="logo" width="64" height="64" viewBox="0 0 64 64"><rect x="6" y="6" width="52" height="52" rx="12" fill="none" stroke="currentColor" stroke-width="5"/><circle class="eye" cx="23" cy="26" r="5" fill="currentColor"/><circle class="eye" cx="41" cy="26" r="5" fill="currentColor"/><path d="M21 41l5 5h12l5-5" fill="none" stroke="var(--accent)" stroke-width="5" stroke-linecap="round" stroke-linejoin="round"/></svg>';
const post = (a, arg) => { location.href = 'pcbuddy:' + a + '?' + encodeURIComponent(arg || '') + '&n=' + (++seq); };
const esc = s => s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
const plain = n => { n = n.replace(/_/g, ' '); return n ? n[0].toUpperCase() + n.slice(1) : n; };
const QUEUE = '<svg width="12" height="12" viewBox="0 0 12 12"><path d="M1.5 3h6M1.5 6h4M1.5 9h4M9 5.5v5M6.5 8h5" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="round"/></svg>';
const inl = s => s.replace(/`([^`\n]+)`/g, '<code>$1</code>').replace(/\*\*([^*\n]+)\*\*/g, '<b>$1</b>');
// Headings, bullets and rules per line, then the inline marks; those rows are blocks so they take no <br>
// Fenced code and pipe tables take several lines; each becomes one block
const ROW = /^\s*\|.*\|\s*$/;
const fmt = s => {
  const L = esc(s).split('\n'), o = [];
  for (let i = 0; i < L.length; i++) {
    const l = L[i];
    if (/^\s*```/.test(l)) {
      const c = []; while (++i < L.length && !/^\s*```/.test(L[i])) c.push(L[i]);
      o.push('<pre><code>' + c.join('\n') + '</code></pre>'); continue;
    }
    if (ROW.test(l) && /^\s*\|[\s:|-]+\|\s*$/.test(L[i + 1] || '')) {
      const row = (r, t) => '<tr>' + r.trim().slice(1, -1).split('|').map(c => '<' + t + '>' + inl(c.trim()) + '</' + t + '>').join('') + '</tr>';
      let h = '<table>' + row(l, 'th'); i++;
      while (ROW.test(L[i + 1] || '')) h += row(L[++i], 'td');
      o.push(h + '</table>'); continue;
    }
    let m = /^#{1,6}\s+(.*)$/.exec(l);
    if (m) { o.push('<div class="h">' + inl(m[1]) + '</div>'); continue; }
    m = /^\s*[-*]\s+(.*)$/.exec(l);
    if (m) { o.push('<div class="li">• ' + inl(m[1]) + '</div>'); continue; }
    o.push(/^-{3,}$/.test(l.trim()) ? '<hr>' : inl(l) + '<br>');
  }
  return o.join('');
};
// What the agent is doing, from the last thing it did; shown only while a run is going
function status() {
  const last = entries[entries.length - 1];
  let t = 'Thinking';
  if (last && last.k === 'text' && open) t = 'Writing';
  else if (last && last.k === 'ask' && last.a === 0) t = 'Waiting for your approval';
  else if (live) t = live;
  else if (last && last.k === 'tool') {
    const n = last.t;
    t = /drc|erc/.test(n) ? 'Checking the design' : /route|track|via|zone/.test(n) ? 'Routing'
      : /place|move|rotate|footprint/.test(n) ? 'Placing' : /^(get|list|find|read|lookup)/.test(n) ? 'Reading the design' : 'Working';
  }
  $('stat').hidden = !st.running; $('stat').lastChild.textContent = t + '\u2026'; document.body.classList.toggle('busy', st.running);
}
let held = false; // while a saved chat is replayed: it is drawn once, at the end
function render(scroll) {
  if (held) return;
  status();
  let h = '', lastUser = -1;
  entries.forEach((e, i) => { if (e.k === 'user') lastUser = i; });
  if (!entries.length) h = '<div class="empty">' + LOGO + 'Ask PCBuddy to route, place or review.<br>Type / for commands.<div class="starts"><button class="btn" data-start="/review">Review the design</button><button class="btn" data-start="/drc">Run DRC</button><button class="btn" data-start="/route">Route unrouted nets</button></div></div>';
  for (let i = 0; i < entries.length; i++) {
    const e = entries[i];
    if (e.k === 'tool') {
      let j = i; while (j + 1 < entries.length && entries[j + 1].k === 'tool') j++;
      const n = j - i + 1, o = expanded.has(i), live = st.running && j === entries.length - 1, nb = entries.slice(i, j + 1).filter(x => x.bad).length;
      h += '<div class="steps' + (o ? ' open' : '') + '"><div class="h' + (nb ? ' bad' : '') + '" data-i="' + i + '">' + (live ? 'Working, ' : 'Completed ') + n + (n === 1 ? ' step' : ' steps') + (nb ? ', ' + nb + ' failed' : '') + '</div>';
      for (let t = i; t <= j; t++) h += '<div class="tool" title="' + esc(entries[t].t) + '"><span class="dot' + (live && t === j ? ' run' : '') + (entries[t].bad ? ' bad' : '') + '"></span>' + esc(plain(entries[t].t)) + '</div>';
      h += '</div>'; i = j;
    } else {
      if (e.k === 'ask') {
        const nl = e.t.indexOf('\n'), nm = nl < 0 ? e.t : e.t.slice(0, nl), dt = nl < 0 ? '' : e.t.slice(nl + 1);
        const les = nm === 'save_lesson';
        h += e.a === 0 ? '<div class="ask"><span>' + (les ? 'Save this as a lesson for later chats?' : 'Allow <code>' + esc(nm) + '</code>?') + '</span><button class="btn sm pri" data-ask="1" data-i="' + i + '">' + (les ? 'Save' : 'Allow once') + '</button><button class="btn sm" data-ask="0" data-i="' + i + '" title="Do not run it; the model is told you declined">Skip</button><div class="d">' + esc(dt) + '</div></div>'
          : '<div class="note">' + (e.a === 1 ? 'Allowed ' : 'Skipped ') + esc(nm) + '</div>';
      } else {
        const rs = e.k === 'user' && i === lastUser && st.restore && !st.running ? '<span class="restore"><button class="link" data-retry="1" title="Rewind to before this message, undo its unreviewed changes and send it again">Retry</button> <button class="link" data-restore="1" title="Rewind the chat to before this message and undo its unreviewed changes">Restore</button></span>' : '';
        const ac = e.k === 'text' ? '<div class="acts"><button class="link" data-copy="' + i + '">Copy</button></div>'
          : e.k === 'err' && !st.running && lastUser >= 0 ? '<div class="acts"><button class="link" data-resend="' + lastUser + '">Retry</button></div>' : '';
        const th = e.im ? '<div class="th">' + e.im.map(u => '<img src="' + u + '">').join('') + '</div>' : '';
        h += '<div class="' + ({ user: 'me', text: 'ai', err: 'err', note: 'note' }[e.k]) + '">' + rs + fmt(e.t) + th + ac + '</div>';
      }
    }
  }
  // Follow new output only when the person is already at the bottom; scroll 2 always goes there
  const near = box.scrollHeight - box.scrollTop - box.clientHeight < 80;
  box.innerHTML = h;
  if (scroll === 2 || (scroll && near)) box.scrollTop = box.scrollHeight;
  jump();
}
function jump() { $('jump').hidden = box.scrollHeight - box.scrollTop - box.clientHeight < 80; }
box.addEventListener('scroll', jump);
$('jump').onclick = () => { box.scrollTop = box.scrollHeight; };
box.addEventListener('click', ev => {
  const sg = ev.target.closest('[data-start]'); if (sg) { inp.value = sg.dataset.start; submit(); return; }
  const q = ev.target.closest('[data-ask]');
  if (q) { entries[+q.dataset.i].a = +q.dataset.ask ? 1 : 2; post(+q.dataset.ask ? 'allow' : 'skip'); render(false); return; }
  if (ev.target.closest('[data-restore]')) { post('restore'); return; }
  if (ev.target.closest('[data-retry]')) { retry = true; post('restore'); return; }
  const c = ev.target.closest('[data-copy]'); if (c) { copy(entries[+c.dataset.copy].t); c.textContent = 'Copied'; return; }
  const rs = ev.target.closest('[data-resend]'); if (rs) { post('send', entries[+rs.dataset.resend].t); return; }
  const h = ev.target.closest('.h'); if (!h) return;
  const i = +h.dataset.i; expanded.has(i) ? expanded.delete(i) : expanded.add(i); render(false);
});
$('queue').addEventListener('click', ev => { const b = ev.target.closest('[data-q]'); if (b) post(b.dataset.q, b.dataset.i); });
function add(k, t, im) {
  if (k === 'end') { open = false; live = ''; return; }
  if (k === 'live') { live = t; status(); return; }
  if (k === 'fail') { for (let i = entries.length - 1; i >= 0; i--) if (entries[i].k === 'tool') { entries[i].bad = true; break; } render(true); return; }
  if (k === 'usage') { const p = t.split('/'); ring(+p[0], +p[1] || 0, +p[2] || 0, p[3] === 'e'); return; }
  if (k === 'ask') { entries.push({ k, t, a: 0 }); open = false; render(true); return; }
  if (k === 'user') { entries.push(im && im.length ? { k, t, im } : { k, t }); sending = []; open = false; render(2); return; }
  const last = entries[entries.length - 1];
  if (k === 'text' && open && last && last.k === 'text') last.t += t;
  else {
    const e = { k, t };
    entries.push(e); open = k === 'text';
  }
  render(true);
}
let lastRing = null;
function ring(n, w, at, est) {
  lastRing = [n, w, at, est];
  // w is what the provider reports; when it does not, guess by model family and step up if the count passes it
  let WINDOW = w || (/deepseek|gemini/i.test(st.model || '') ? 1000000 : 200000);
  while (n > WINDOW) WINDOW *= 2;
  const CAP = at > 0 && at < WINDOW ? at : WINDOW, f = Math.min(1, n / CAP), c = 2 * Math.PI * 7;
  $('tok').hidden = false; $('tok').textContent = Math.round(n / 1000) + 'k/' + Math.round(CAP / 1000) + 'k';
  $('ring').hidden = false; $('ring').dataset.tip = 'Context: about ' + Math.round(n / 1000) + 'k of ' + Math.round(CAP / 1000) + 'k tokens' + (CAP < WINDOW ? ' before auto-compress; the window is ' + Math.round(WINDOW / 1000) + 'k' : '') + ' (' + (est ? 'estimated from the saved chat' : w ? 'from the provider' : 'estimated window') + ')' + (at ? '' : '; auto-compress off');
  $('ring').innerHTML = '<svg width="18" height="18" viewBox="0 0 18 18"><circle cx="9" cy="9" r="7" fill="none" stroke="var(--line)" stroke-width="2.5"/><circle cx="9" cy="9" r="7" fill="none" stroke="' + (f > .85 ? 'var(--bad)' : 'var(--accent)') + '" stroke-width="2.5" stroke-dasharray="' + (f * c) + ' ' + c + '" transform="rotate(-90 9 9)"/></svg>';
}
function restored() {
  let i = entries.length - 1; while (i >= 0 && entries[i].k !== 'user') i--;
  if (i < 0) return;
  const t = entries[i].t; entries.length = i; expanded.clear(); open = false; render(true); setInput(t);
  if (retry) { retry = false; submit(); }
}
let retry = false;
// Copies through a hidden text box: the page's own scheme is not a secure context, so navigator.clipboard may be missing
function copy(t) { const a = document.createElement('textarea'); a.value = t; document.body.appendChild(a); a.select(); document.execCommand('copy'); a.remove(); }
function selection(t) { $('sel').hidden = !t; $('sel').textContent = t ? 'Selected: ' + t : ''; }
function clearAll() { entries = []; expanded.clear(); open = false; $('ring').hidden = true; $('tok').hidden = true; $('hl').hidden = true; render(false); }
function chats(list) {
  $('hl').hidden = false;
  $('hl').innerHTML = list.length ? list.map(c => '<div class="it" data-id="' + esc(c.id) + '"><span>' + esc(c.title) + '<small>' + new Date(c.when * 1000).toLocaleString() + '</small></span><button class="x" data-del="1" title="Delete chat">&times;</button></div>').join('') : '<div class="it none">No saved chats</div>';
}
$('hist').onclick = () => { if ($('hl').hidden) post('history'); else $('hl').hidden = true; };
$('hl').onclick = e => {
  const it = e.target.closest('.it'); if (!it || !it.dataset.id) return;
  if (e.target.closest('[data-del]')) post('delete', it.dataset.id); else { $('hl').hidden = true; post('open', it.dataset.id); }
};
)HTML" R"HTML(function setInput(t) {
  // A send that could not start gives its pictures back too
  if (sending.length) { imgs = sending.concat(imgs); sending = []; chips(); }
  inp.value = t; grow(); sync(); inp.focus();
}
function grow() { inp.style.height = 'auto'; inp.style.height = Math.min(inp.scrollHeight, 160) + 'px'; }
function sync() {
  const stop = st.running && !inp.value.trim() && !imgs.length;
  $('send').innerHTML = stop ? STOP : (st.running ? QUEUE : SEND); $('send').title = stop ? 'Stop' : (st.running ? 'Add to queue' : 'Send');
}
const fmtT = s => s < 60 ? s.toFixed(s < 10 ? 1 : 0) + " s" : (s / 60).toFixed(1) + " min";
let simTotal = 0, simCap = 0, simSpeed = 1, simTimer = 0;
const CAPS = [10, 60, 300, 1800, 7200, 43200];
function simStop() { clearInterval(simTimer); simTimer = 0; $("sp").textContent = "▶"; }
function simAt() { return +$("ss").value / 1000 * simCap; }
function simShow() { $("st").textContent = fmtT(simAt()) + " / " + fmtT(simCap); post("simframe", simAt().toFixed(2)); }
function seg(id, items, cur, pick) {
  const el = $(id); el.innerHTML = "";
  items.forEach(([v, l]) => { const b = document.createElement("button"); b.textContent = l; b.className = v === cur ? "on" : ""; b.onclick = () => { pick(v); seg(id, items, v, pick); }; el.appendChild(b); });
}
function setSpan(v) { simCap = v; $("ss").value = 1000; simShow(); }
function setSim(o) {
  simStop(); $("sim").hidden = !o; if (!o) return;
  $("sn").textContent = o.title + (o.busy ? " — rendering…" : ""); simTotal = o.total || 0; $("sr").hidden = $("sg").hidden = !simTotal; $("so").hidden = true;
  if (!simTotal) return;
  simCap = simTotal; $("ss").value = 1000; $("st").textContent = fmtT(simCap) + " / " + fmtT(simCap);
  seg("sc", CAPS.filter(c => c < simTotal * 0.95).map(c => [c, fmtT(c)]).concat([[simTotal, "Full"]]), simTotal, setSpan);
  $("sv").oninput = () => { simSpeed = Math.pow(10, +$("sv").value / 100); $("sw").textContent = (simSpeed < 1 ? simSpeed.toFixed(2) : simSpeed.toFixed(1)).replace(/\.?0+$/, "") + "x"; };
}
$("sx").onclick = () => post("simclose");
$("sg").onclick = () => { $("so").hidden = !$("so").hidden; };
$("ss").oninput = simShow;
$("sp").onclick = () => {
  if (simTimer) { simStop(); return; }
  if (+$("ss").value >= 1000) $("ss").value = 0;
  $("sp").textContent = "❚❚";
  // 1x runs the whole span in 20 s
  simTimer = setInterval(() => { const v = Math.min(1000, +$("ss").value + 1000 / 20 / 7 * simSpeed); $("ss").value = v; simShow(); if (v >= 1000) simStop(); }, 143);
};
function setState(s) {
  if (!s.running) entries.forEach(e => { if (e.k === 'ask' && e.a === 0) e.a = 2; });
  const modelChanged = s.model !== st.model;
  st = s; if (modelChanged && lastRing && !$('ring').hidden) ring(...lastRing);
  const n = s.changes.length; $('chg').hidden = !(s.review && n > 0);
  $('cn').textContent = n + (n === 1 ? ' change' : ' changes');
  $('files').innerHTML = s.changes.map(c => '<div class="file"><span title="' + esc(c.t) + '">' + esc(c.t) + '</span><button class="btn sm" data-a="undo" data-id="' + c.id + '">Undo</button><button class="btn sm" data-a="keep" data-id="' + c.id + '">Keep</button></div>').join('');
  $('rev').hidden = !(s.auto && !s.running);
  $('rej').hidden = $('acc').hidden = s.running; // ending the whole review waits for the run
  const q = s.queue || []; $('queue').hidden = !q.length;
  $('queue').innerHTML = q.map((t, i) => '<div class="qi"><span title="' + esc(t) + '">' + esc(t) + '</span><button class="btn sm" data-q="qsend" data-i="' + i + '" title="Stop the current run and send this now">Send now</button><button class="btn sm" data-q="qdel" data-i="' + i + '" title="Remove from queue">\u2715</button></div>').join('');
  $('mode').textContent = MODES[s.mode][0]; $('mode').classList.toggle('warn', s.mode === 3); $('model').textContent = s.model || 'Model';
  sync(); render(false);
}
// The URL is too short for a picture, so each is sent in pieces, one per ack() from C++: "<type>|<F, N or C>|<base64>"
function submit() {
  let t = inp.value.trim();
  if (!t && !imgs.length) { if (st.running) post('stop'); return; }
  if (t[0] === '/' && !imgs.length) { t = slash(t); if (t === null) { inp.value = ''; grow(); sync(); return; } }
  if (up) return;
  sending = imgs; imgs = []; inp.value = ''; grow(); chips();
  const q = [];
  sending.forEach(x => { for (let o = 0, n = 0; o < x.d.length; o += CHUNK, n++) q.push(x.m + '|' + (q.length ? (n ? 'C' : 'N') : 'F') + '|' + x.d.slice(o, o + CHUNK)); });
  up = { q, t }; ack();
}
function ack() {
  if (!up) return;
  if (up.q.length) { post('img', up.q.shift()); return; }
  const t = up.t; up = null; post('send', t);
}
function chips() {
  $('chips').hidden = !imgs.length; sync();
  $('chips').innerHTML = imgs.map((x, i) => '<span class="chip"><img src="' + x.t + '"><button data-x="' + i + '" title="Remove">&times;</button></span>').join('');
}
// Keeps the picture if it is a supported type under 5 MB; one over MAX_SIDE is redrawn smaller
function attach(f) {
  if (!f || !IMG_TYPES.includes(f.type)) return;
  if (f.size > MAX_BYTES) { add('err', (f.name || 'The image') + ' is over 5 MB'); return; }
  const r = new FileReader();
  r.onload = () => {
    const im = new Image();
    im.onerror = () => add('err', 'That image could not be read');
    im.onload = () => {
      const k = Math.min(1, MAX_SIDE / Math.max(im.naturalWidth, im.naturalHeight)), draw = (s, m) => {
        const c = document.createElement('canvas'); c.width = Math.max(1, Math.round(im.naturalWidth * s)); c.height = Math.max(1, Math.round(im.naturalHeight * s));
        const g = c.getContext('2d'); g.fillStyle = '#fff'; if (m === 'image/jpeg') g.fillRect(0, 0, c.width, c.height);
        g.drawImage(im, 0, 0, c.width, c.height); return c.toDataURL(m, .85);
      };
      let m = f.type, u = r.result;
      if (k < 1) { m = m === 'image/png' ? m : 'image/jpeg'; u = draw(k, m); }
      imgs.push({ m, d: u.slice(u.indexOf(',') + 1), t: draw(Math.min(1, 64 / Math.max(im.naturalWidth, im.naturalHeight)), 'image/jpeg') });
      chips();
    };
    im.src = r.result;
  };
  r.readAsDataURL(f);
}
inp.addEventListener('paste', e => {
  const fs = [...(e.clipboardData ? e.clipboardData.items : [])].filter(i => i.kind === 'file' && i.type.startsWith('image/')).map(i => i.getAsFile());
  if (fs.length) { e.preventDefault(); fs.forEach(attach); }
});
document.addEventListener('dragover', e => e.preventDefault());
document.addEventListener('drop', e => { e.preventDefault(); [...e.dataTransfer.files].forEach(attach); });
$('chips').onclick = e => { const b = e.target.closest('[data-x]'); if (b) { imgs.splice(+b.dataset.x, 1); chips(); } };
inp.addEventListener('keydown', e => {
  if (e.key === 'Enter' && !e.shiftKey && !e.isComposing) { e.preventDefault(); submit(); }
  else if (e.key === 'ArrowUp' && !inp.value) {
    // An empty box takes back the last thing sent
    const u = entries.filter(x => x.k === 'user').pop(); if (u) { e.preventDefault(); setInput(u.t); }
  }
});
inp.addEventListener('input', () => { grow(); sync(); });
$('send').onclick = submit;
$('files').onclick = e => { const b = e.target.closest('button'); if (b) post(b.dataset.a, b.dataset.id); };
$('acc').onclick = () => post('accept'); $('rej').onclick = () => post('reject');
$('rv').onclick = () => post('revert'); $('new').onclick = () => post('new');
$('model').onclick = () => { $('menu').hidden = true; post('model'); };
$('mode').onclick = e => {
  const m = $('menu'); if (!m.hidden) { m.hidden = true; return; }
  yolo = false;
  m.innerHTML = MODES.map((x, i) => '<div class="it' + (i === st.mode ? ' sel' : '') + '" data-i="' + i + '">' + x[0] + '<small>' + x[1] + '</small></div>').join('');
  m.hidden = false; e.stopPropagation();
};
let yolo = false; // YOLO needs a second click
$('menu').onclick = e => {
  const it = e.target.closest('.it'); if (!it) return;
  if (+it.dataset.i === 3 && st.mode !== 3 && !yolo) { yolo = true; it.querySelector('small').textContent = 'Click again: the model may run scripts on your computer'; e.stopPropagation(); return; }
  post('mode', it.dataset.i); $('menu').hidden = true;
};
document.addEventListener('click', e => { $('menu').hidden = true; if (!e.target.closest('#hl, #hist')) $('hl').hidden = true; });
// Esc closes an open list, else stops the run; the @ and / lists catch their own Esc first
document.addEventListener('keydown', e => {
  if (e.key !== 'Escape') return;
  if (!$('hl').hidden || !$('menu').hidden) { $('hl').hidden = true; $('menu').hidden = true; }
  else if (st.running) post('stop');
});
setState(st); render(false); sync();
</script>
)HTML";

inline const char* PCBUDDY_CHAT_PAGE_MENTIONS = R"HTML(<style>
#at { position: fixed; width: 260px; max-height: 220px; overflow-y: auto; border: 1px solid var(--line); background: var(--bg); border-radius: 6px; padding: 4px; box-shadow: 0 8px 24px rgba(0,0,0,.25); z-index: 6; }
#at[hidden] { display: none; }
#at .it { display: flex; gap: 8px; align-items: baseline; padding: 3px 8px; border-radius: 4px; cursor: pointer; white-space: nowrap; }
#at .it.sel { background: var(--user); }
#at .it b { font-family: var(--mono); font-size: 12px; font-weight: 500; }
#at .it small { flex: 1; min-width: 0; color: var(--muted); overflow: hidden; text-overflow: ellipsis; }
#at .none { color: var(--muted); padding: 3px 8px; }
</style>
<script>
// @-mentions: typing "@" asks C++ for the design's parts, nets, sheets and datasheets ("mentions" -> setMentions)
// and lists those that match what follows; the pick is inserted as "@U3" or "@net:USB_DP".
let ments = [], at = null, atShut = -1;
const pop = document.createElement('div'); pop.id = 'at'; pop.hidden = true; document.body.appendChild(pop);
function setMentions(l) { ments = l || []; if (at) atUpdate(); }
// Candidates {t, d} for the typed text q: tokens starting with it (with or without their "net:" prefix) first,
// then any whose token or description contains it
function mfilter(l, q) {
  q = q.toLowerCase();
  const a = [], b = [];
  for (const m of l) {
    const t = m.t.toLowerCase();
    if (t.startsWith(q) || t.slice(t.indexOf(':') + 1).startsWith(q)) a.push(m);
    else if ((t + ' ' + (m.d || '').toLowerCase()).includes(q)) b.push(m);
  }
  return a.concat(b).slice(0, 50);
}
// The "@" word the caret is in, as [start of the "@", text after it], or null
function atWord(v, c) { const m = /(^|\s)@([^\s@]*)$/.exec(v.slice(0, c)); return m ? [c - m[2].length - 1, m[2]] : null; }
function atClose() { at = null; pop.hidden = true; }
function atUpdate() {
  const w = atWord(inp.value, inp.selectionStart);
  if (!w) atShut = -1;
  if (!w || w[0] === atShut) { atClose(); return; }
  if (!at || at.s !== w[0]) { at = { s: w[0], i: 0 }; atShut = -1; post('mentions'); }
  at.list = mfilter(ments, w[1]); at.i = Math.min(at.i, Math.max(0, at.list.length - 1));
  pop.innerHTML = at.list.length ? at.list.map((m, i) => '<div class="it' + (i === at.i ? ' sel' : '') + '" data-i="' + i + '"><b>@' + esc(m.t) + '</b><small>' + esc(m.d || '') + '</small></div>').join('') : '<div class="none">No matches</div>';
  // Place the list above the "@": a hidden copy of the text up to it shows where the browser put it
  const cs = getComputedStyle(inp), d = document.createElement('div'), sp = document.createElement('span');
  d.style.cssText = 'position:absolute;visibility:hidden;white-space:pre-wrap;overflow-wrap:break-word;box-sizing:border-box;width:' + inp.offsetWidth + 'px;font:' + cs.font + ';padding:' + cs.padding;
  d.textContent = inp.value.slice(0, at.s); sp.textContent = '@'; d.appendChild(sp); document.body.appendChild(d);
  const r = inp.getBoundingClientRect(), x = r.left + sp.offsetLeft, y = r.top + sp.offsetTop - inp.scrollTop;
  d.remove();
  pop.style.left = Math.max(4, Math.min(x, innerWidth - 264)) + 'px'; pop.style.bottom = Math.max(4, innerHeight - y + 2) + 'px';
  pop.hidden = false;
  const s = pop.querySelector('.sel'); if (s) s.scrollIntoView({ block: 'nearest' });
}
function atPick(i) {
  const m = at && at.list[i]; if (!m) return;
  const c = inp.selectionStart, rest = inp.value.slice(c);
  inp.value = inp.value.slice(0, at.s) + '@' + m.t + (/^\s/.test(rest) ? '' : ' ') + rest;
  const p = at.s + m.t.length + 2; inp.setSelectionRange(p, p); atClose(); grow(); sync(); inp.focus();
}
// Runs before the composer's own Enter handler, so Enter picks from the list instead of sending
document.addEventListener('keydown', e => {
  if (!at || pop.hidden || e.target !== inp) return;
  const n = at.list.length;
  if (e.key === 'ArrowDown' || e.key === 'ArrowUp') { if (n) { at.i = (at.i + (e.key === 'ArrowDown' ? 1 : n - 1)) % n; atUpdate(); } }
  else if ((e.key === 'Enter' || e.key === 'Tab') && n && !e.shiftKey) atPick(at.i);
  else if (e.key === 'Escape') { atShut = at.s; atClose(); }
  else return;
  e.preventDefault(); e.stopPropagation();
}, true);
inp.addEventListener('input', atUpdate);
inp.addEventListener('click', atUpdate);
inp.addEventListener('blur', atClose);
pop.addEventListener('mousedown', e => { e.preventDefault(); const it = e.target.closest('.it'); if (it) atPick(+it.dataset.i); });
</script>
)HTML";

inline const char* PCBUDDY_CHAT_PAGE_SLASH = R"HTML(<style>
#sl { position: fixed; width: 280px; max-height: 260px; overflow-y: auto; border: 1px solid var(--line); background: var(--bg); border-radius: 6px; padding: 4px; box-shadow: 0 8px 24px rgba(0,0,0,.25); z-index: 6; }
#sl[hidden] { display: none; }
#sl .it { display: flex; gap: 8px; align-items: baseline; padding: 3px 8px; border-radius: 4px; cursor: pointer; white-space: nowrap; }
#sl .it.sel { background: var(--user); }
#sl .it b { font-family: var(--mono); font-size: 12px; font-weight: 500; }
#sl .it small { flex: 1; min-width: 0; color: var(--muted); overflow: hidden; text-overflow: ellipsis; }
</style>
<script>
// Slash commands: "/" at the start of the prompt box lists them.  Some act on the page or the panel; the rest
// expand to a prompt for the agent, with what follows the command filling in the target.
const CMDS = [
  ['new', 'Start a new chat', () => post('new')],
  ['clear', 'Start a new chat', () => post('new')],
  ['history', 'Open saved chats', () => post('history')],
  ['model', 'Pick the model', () => post('model')],
  ['mode', 'plan, manual, auto or yolo', a => { const i = ['plan', 'manual', 'auto', 'yolo'].indexOf(a.toLowerCase()); if (i < 0) $('mode').click(); else post('mode', i); }, 1],
  ['compact', 'Summarise older messages to free context', () => post('compact')],
  ['autocompact', 'Auto-summarise at <k tokens>, or off', a => post('autocompact', a), 1],
  ['context', 'How much of the context window is used', () => add('note', $('tok').hidden ? 'No context used yet.' : 'Context: ' + $('ring').dataset.tip.slice(9))],
  ['export', 'Save this chat as Markdown', () => post('export')],
  ['help', 'List commands and shortcuts', () => add('note', CMDS.map(c => '/' + c[0] + (c[3] ? ' <arg>' : '') + '  ' + c[1]).join('\n')
    + '\nEnter sends, Shift+Enter new line, Esc stops a run, Up recalls your last message, @ mentions a part or net.')],
  ['drc', 'Run DRC and fix what it finds', 'Run DRC on the board, fix every violation you can, then report what is left.'],
  ['erc', 'Run ERC and fix what it finds', 'Run ERC on the schematic, fix every error you can, then report what is left.'],
  ['review', 'Review the design', 'Run review_design, fix the must findings and list the rest.'],
  ['route', 'Route nets (all unrouted by default)', a => 'Route ' + (a || 'all unrouted nets') + ', then run DRC.', 1],
  ['place', 'Place footprints', a => 'Place ' + (a || 'the unplaced footprints') + ' following the placement rules, then run placement_report.', 1],
  ['explain', 'Explain the selection or a part', a => 'Explain ' + (a || 'the selected items') + ': what it does in the circuit and why it is there.', 1],
  ['fix', 'Fix a problem', a => 'Fix ' + (a || 'the problems in the selected items') + ', then verify with ERC or DRC.', 1],
  ['datasheet', 'Read a part\'s datasheet', a => 'Ingest the datasheet of ' + (a || 'the selected part') + ' and summarise its key specs and reference circuit.', 1],
  ['source', 'Find a part at LCSC/JLCPCB', a => 'Find ' + (a || 'the selected part') + ' at LCSC/JLCPCB: stock, price, basic or extended, and alternatives.', 1],
  ['bom', 'Check the BOM', 'List the BOM grouped by value and footprint with LCSC numbers; flag parts with no LCSC number or low stock.']
];
// Runs "/cmd arg": returns the prompt to send, or null when the command was carried out here
function slash(t) {
  const sp = t.search(/\s/), n = (sp < 0 ? t.slice(1) : t.slice(1, sp)).toLowerCase(), a = sp < 0 ? '' : t.slice(sp + 1).trim();
  const c = CMDS.find(x => x[0] === n);
  if (!c) { add('err', 'Unknown command /' + n + '. Type /help for the list.'); return null; }
  if (typeof c[2] === 'string') return c[2] + (a ? ' ' + a : '');
  const r = c[2](a);
  return typeof r === 'string' ? r : null;
}
let sl = null;
const slp = document.createElement('div'); slp.id = 'sl'; slp.hidden = true; document.body.appendChild(slp);
function slClose() { sl = null; slp.hidden = true; }
function slUpdate() {
  const m = /^\/(\S*)$/.exec(inp.value.slice(0, inp.selectionStart));
  if (!m || inp.value.includes(' ')) { slClose(); return; }
  const q = m[1].toLowerCase(), l = CMDS.filter(c => c[0].startsWith(q) && !(c[0] === 'clear'));
  if (!l.length) { slClose(); return; }
  sl = { l, i: sl ? Math.min(sl.i, l.length - 1) : 0 };
  slp.innerHTML = l.map((c, i) => '<div class="it' + (i === sl.i ? ' sel' : '') + '" data-i="' + i + '"><b>/' + c[0] + '</b><small>' + esc(c[1]) + '</small></div>').join('');
  const r = inp.getBoundingClientRect();
  slp.style.left = r.left + 'px'; slp.style.bottom = (innerHeight - r.top + 4) + 'px'; slp.hidden = false;
  const s = slp.querySelector('.sel'); if (s) s.scrollIntoView({ block: 'nearest' });
}
// A command that takes a target waits for it after a space; the others run at once
function slPick(i) {
  const c = sl && sl.l[i]; if (!c) return;
  slClose(); inp.value = '/' + c[0] + (c[3] ? ' ' : ''); grow(); sync(); inp.focus();
  if (!c[3]) submit();
}
document.addEventListener('keydown', e => {
  if (!sl || e.target !== inp) return;
  const n = sl.l.length;
  if (e.key === 'ArrowDown' || e.key === 'ArrowUp') { sl.i = (sl.i + (e.key === 'ArrowDown' ? 1 : n - 1)) % n; slUpdate(); }
  else if ((e.key === 'Enter' || e.key === 'Tab') && !e.shiftKey) slPick(sl.i);
  else if (e.key === 'Escape') slClose();
  else return;
  e.preventDefault(); e.stopPropagation();
}, true);
inp.addEventListener('input', slUpdate);
inp.addEventListener('blur', slClose);
slp.addEventListener('mousedown', e => { e.preventDefault(); const it = e.target.closest('.it'); if (it) slPick(+it.dataset.i); });
</script>
)HTML";

#endif
