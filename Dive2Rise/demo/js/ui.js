// UI pieces shared by index.html and k1.html.

/** Launch speed of the current ball on the 3D view; v in m/s, null hides it. */
export function showSpeed(el, v) {
  const key = v ? v.toFixed(1) : '';
  if (el.dataset.v === key) return;
  el.dataset.v = key;
  el.hidden = !v;
  if (v) el.innerHTML = `<b>${key}</b><span>m/s</span><small>${(v * 3.6).toFixed(0)} km/h ball speed</small>`;
}

/** Filled part of a big range slider (Chromium / Safari; Firefox has ::-moz-range-progress). */
export function fillSlider(el) {
  el.style.setProperty('--fill', `${(100 * (el.value - el.min)) / (el.max - el.min)}%`);
}
