// Llamadas al servidor y dibujo en SVG. La página define pintar(), que se llama con cada estado nuevo.
const SVGNS = 'http://www.w3.org/2000/svg';
let MAPA = null, T = null, WEB = null;
const $ = id => document.getElementById(id);

// Botones: el servidor solo acepta iniciar, detener, base, descartar (con el id como número) y tomar / devolver control (con el robot).
// Si rechaza la orden o no responde, se avisa en la página en vez de perderla en silencio.
let tAviso = null;
function avisar(texto, fijo){              // fijo: se queda hasta recargar la página
  const a = $('aviso');
  a.textContent = texto; a.hidden = false;
  clearTimeout(tAviso);
  if (!fijo) tAviso = setTimeout(() => { a.hidden = true; }, 6000);
}
async function orden(o, ruta = '/api/orden'){
  try{
    const r = await fetch(ruta, {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(o)});
    const d = await r.json();
    if (r.ok) WEB = d; else avisar('No se mandó: ' + (d.error || r.status));
  }catch(e){ avisar('No se mandó: sin conexión con el tablero'); }
}

// ---------------------------------------------------------------- conexión (SSE)
function conectar(){
  const es = new EventSource('/eventos');
  const cx = $('conexion');
  es.onopen = () => { cx.className = 'pild ok'; cx.lastElementChild.textContent = 'conectado'; };
  es.onerror = () => { cx.className = 'pild mal'; cx.lastElementChild.textContent = 'sin conexión (reintentando)'; };
  es.onmessage = ev => {
    const d = JSON.parse(ev.data);
    WEB = d.web;
    if (d.tablero && d.tablero.robots) T = d.tablero;
    pintar();
  };
}

// ---------------------------------------------------------------- dibujo (SVG, metros: y hacia arriba)
const Y = y => -y;
function el(tag, attrs, padre, texto){
  const e = document.createElementNS(SVGNS, tag);
  for (const k in attrs) e.setAttribute(k, attrs[k]);
  if (texto !== undefined) e.textContent = texto;
  if (padre) padre.appendChild(e);
  return e;
}
// texto que viene del coordinador: nunca como HTML
const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;', '<':'&lt;', '>':'&gt;', '"':'&quot;', "'":'&#39;'}[c]));

// ---------------------------------------------------------------- control manual (flechas o WASD)
// Solo manda si el robot elegido tiene el control tomado y la pestaña tiene el foco. Al soltar manda un alto; si la
// página deja de mandar, el servidor y el navegador frenan solos a los 0.5 s.
const V_MANUAL = .18, W_MANUAL = .7;
const TECLAS = {w:[1, 0], arrowup:[1, 0], s:[-1, 0], arrowdown:[-1, 0], a:[0, 1], arrowleft:[0, 1], d:[0, -1], arrowright:[0, -1]};
const teclas = new Set();
let moviendo = false;
const enManual = () => !!(WEB && T && (T.robots[WEB.seleccionado] || {}).manual);
addEventListener('keydown', e => {
  const k = e.key.toLowerCase();
  if (!TECLAS[k] || e.ctrlKey || e.metaKey || e.altKey || !enManual()) return;
  e.preventDefault();                                   // que las flechas no muevan la página
  teclas.add(k);
});
addEventListener('keyup', e => teclas.delete(e.key.toLowerCase()));
addEventListener('blur', () => teclas.clear());
function mandar(v, w){
  fetch('/api/mando', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({v, w})}).catch(() => {});
}
setInterval(() => {
  if (!enManual()){ teclas.clear(); moviendo = false; return; }
  let v = 0, w = 0;
  teclas.forEach(k => { v += TECLAS[k][0]; w += TECLAS[k][1]; });
  v = Math.sign(v) * V_MANUAL; w = Math.sign(w) * W_MANUAL;
  if (v || w || moviendo) mandar(v, w);
  moviendo = !!(v || w);
}, 100);
