// Scan controls on top of the live viewer (scansim/live_static/viewer.html). Served by native/scanner.
const css = document.createElement('style');
css.textContent = `
#bar{position:fixed;left:10px;bottom:max(10px,env(safe-area-inset-bottom));display:flex;gap:8px;z-index:5}
#bar button{font-weight:600}#go.stop{background:#8f2529;border-color:#e5484d}#go:disabled{opacity:.5}
#msg{position:fixed;left:50%;transform:translateX(-50%);top:max(10px,env(safe-area-inset-top));max-width:min(440px,46vw);background:var(--panel);border-radius:10px;padding:8px 12px;font-size:13px;z-index:5}
#msg:empty{display:none}#msg div{margin:2px 0}#msg .bad{color:#ff9a9d}
#cams{position:fixed;inset:0;background:var(--bg);display:none;z-index:4;padding:90px 10px 80px;overflow:auto;box-sizing:border-box}
#cams.on{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:10px;align-content:start}
#cams img{width:100%;aspect-ratio:1280/800;background:#000;border-radius:8px;display:block}#cams p{margin:4px 0}
#ctl{grid-column:1/-1;display:flex;gap:8px;flex-wrap:wrap}
@media(max-width:700px){#hud{font-size:12px;min-width:150px;padding:8px}#legend,#shapes{display:none!important}#gauges{bottom:130px!important}#btns{bottom:max(66px,calc(env(safe-area-inset-bottom) + 56px))!important}#msg{top:auto;bottom:235px;max-width:calc(100vw - 40px)}}`;
document.head.append(css);
document.body.insertAdjacentHTML('beforeend', `<div id="msg"></div>
<div id="cams"><div><p id="ca">Camera A (left)</p><img id="ia" alt="camera A"></div><div><p id="cb">Camera B (right)</p><img id="ib" alt="camera B"></div>
<div id="ctl"><button data-do="swap">Swap A / B</button><button data-do="exp" data-v="-1">Darker</button><button data-do="exp" data-v="1">Brighter</button><button data-do="lasers">Test lasers</button><button data-do="rescan">Find cameras again</button></div></div>
<div id="bar"><button id="go">Start scan</button><button id="cam">Cameras</button><button id="lib">Past scans</button></div>`);
const $ = i => document.getElementById(i);
const send = (what, v = '') => fetch(`cmd?do=${what}&v=${v}`, { method: 'POST', headers: { 'X-Scanner': '1' } });
$('pipes').parentElement.style.display = $('shapes').style.display = 'none';      // no shape detection in this version
let st = {}, sent = 0;
$('go').onclick = async () => { sent = Date.now(); $('go').disabled = true; if ($('cams').classList.contains('on')) history.back(); try { await send(st.state === 'scanning' ? 'stop' : 'start'); } catch (e) {} };
$('lib').onclick = () => { location.href = 'library.html'; };
const cams = on => { $('cams').classList.toggle('on', on); $('cam').classList.toggle('on', on); send('preview', on ? 1 : 0).catch(() => {}); };   // rings light the dots only while you look at the cameras
$('cam').onclick = () => { if ($('cams').classList.contains('on')) history.back(); else { cams(true); history.pushState({ cams: 1 }, ''); } };   // Back closes the camera view
addEventListener('popstate', () => cams(false));
$('ctl').onclick = e => { const b = e.target.closest('button'); if (b) send(b.dataset.do, b.dataset.v || ''); };
async function tick() {
  if (document.hidden) { setTimeout(tick, 1000); return; }          // in the background: stay quiet, so the scanner can rest the cameras
  try {
    st = await (await fetch('status', { cache: 'no-store' })).json();
    const run = st.state === 'scanning', busy = st.state === 'finishing' || Date.now() - sent < 600;
    $('go').textContent = run ? (st.replay ? 'Stop replay' : 'Stop + save') : st.state === 'finishing' ? (st.replay ? 'Finishing…' : 'Saving…') : 'Start scan';
    $('lib').style.display = run || st.state === 'finishing' ? 'none' : ''; $('go').classList.toggle('stop', run); $('go').disabled = busy || (!run && !st.ready);
    $('msg').replaceChildren(...(st.messages || []).map(m => { const d = document.createElement('div'); d.textContent = m.text; if (m.bad) d.className = 'bad'; return d; }));
    (st.cams || []).forEach((c, i) => $(i ? 'cb' : 'ca').textContent = `Camera ${'AB'[i]} (${i ? 'right' : 'left'}) · ${c.fps} fps · ${c.dots} dots · exposure ${(c.exp / 10).toFixed(1)} ms`);
  } catch (e) {}
  setTimeout(tick, st.state === 'scanning' ? 400 : 800);
}
tick();
async function pics() {
  if ($('cams').classList.contains('on') && !document.hidden) for (const [i, id] of [[0, 'ia'], [1, 'ib']]) {
    try { const r = await fetch(`preview?cam=${i}`, { cache: 'no-store' }); if (r.ok) { const u = URL.createObjectURL(await r.blob()), im = $(id), old = im.src; im.onload = () => old.startsWith('blob:') && URL.revokeObjectURL(old); im.src = u; } } catch (e) {} }
  setTimeout(pics, 200);
}
pics();
