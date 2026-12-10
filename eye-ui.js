/* eye-ui.js — the "Track my eyes" stone: starts the camera + gyroscope tracker and drives whichever depth renderer the page has
   (window.DZ for the 2D renderer, window.Depth for the true-3D one). Nothing is shown, stored or sent. */
import { startTracking, stopTracking, recenter, preload, getStatus } from './tracker.js';
const btn = document.getElementById('eyeBtn'), note = document.getElementById('eyeNote'), dot = document.getElementById('eyeDot'), dotB = dot && dot.querySelector('b');
const R = window.DZ ? {
  on: () => window.DZ.enable(), off: () => window.DZ.disable(), eye: (x, y, z) => window.DZ.setEye(x, y, z)
} : {
  on: () => { if (window.Depth.enable) window.Depth.enable(); }, off: () => window.Depth.setEye(null), eye: (x, y, z) => window.Depth.setEye(x, y, z)
};
const label = t => { const s = btn.querySelector('span'); if (s) s.textContent = t; };
const say = (t, ms = 7000) => { note.textContent = t; note.hidden = !t; clearTimeout(say.t); if (t && ms) say.t = setTimeout(() => note.hidden = true, ms); };
let mode = 'off', orbitRaf = 0;
function markDot(x, y) { if (dotB) dotB.style.transform = `translate(${Math.max(-22, Math.min(22, x * .35)).toFixed(1)}px,${Math.max(-16, Math.min(16, -y * .35)).toFixed(1)}px)`; }
function stopAll() {
  if (mode === 'camera') stopTracking();
  cancelAnimationFrame(orbitRaf); orbitRaf = 0; mode = 'off';
  btn.classList.remove('on'); label('Track my eyes'); if (dot) dot.hidden = true; R.off();
}
function startOrbit(msg) {
  mode = 'orbit'; R.on(); btn.classList.add('on'); label('Stop preview'); if (dot) dot.hidden = false; say(msg);
  const t0 = performance.now();
  const go = n => { if (mode !== 'orbit') return; const t = (n - t0) / 1000, f = Math.min(1, t / 1.5), x = Math.sin(t * .8) * 70 * f, y = Math.sin(t * 1.1) * 40 * f;
    R.eye(x, -y, 330); markDot(x, y); orbitRaf = requestAnimationFrame(go); };   /* a head moving ±7 cm left-right and ±4 cm up-down, 33 cm away */
  orbitRaf = requestAnimationFrame(go);
}
btn.addEventListener('click', () => {
  if (mode !== 'off') return stopAll();
  mode = 'camera'; R.on(); btn.classList.add('on'); label('Starting…'); if (dot) dot.hidden = false;
  /* startTracking asks for camera and motion permission synchronously, inside this tap */
  const p = startTracking(pose => { R.eye(pose.x, -pose.y, pose.z); markDot(pose.x, pose.y); });   /* tracker: mm, +y up; renderers: +y down */
  say('Look straight at the screen for a moment while it learns your centre. Then move your head or tilt the phone. Tap the small square to re-centre.', 0);
  p.then(st => {
    if (mode !== 'camera') return;
    if (st.camera === 'starting' || st.camera === 'ok') { label('Stop tracking'); setTimeout(() => say(''), 6000); return; }
    stopTracking(); mode = 'off';
    const why = st.camera === 'denied' ? 'The camera is blocked here' + (window.top !== window ? ' (Claude’s viewer doesn’t allow it)' : '') : 'The camera isn’t available here';
    startOrbit(why + '. Showing a slow preview orbit instead.');
  }, () => { if (mode === 'camera') { stopTracking(); mode = 'off'; startOrbit('The tracker couldn’t start. Showing a slow preview orbit instead.'); } });
});
if (dot) dot.addEventListener('click', () => { if (mode === 'camera') { recenter(); say('Re-centring: look straight at the screen for a moment.', 3000); } });
document.addEventListener('visibilitychange', () => { if (document.hidden && mode !== 'off') stopAll(); });
/* fetch the detector while the page is being looked at, so the first tap starts quickly */
const idle = window.requestIdleCallback || (f => setTimeout(f, 1500));
idle(() => { preload().catch(() => {}); });
window.__eyeStatus = getStatus;
