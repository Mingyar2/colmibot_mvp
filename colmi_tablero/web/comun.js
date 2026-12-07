// Llamadas al servidor y dibujo en SVG. La página define pintar(), que se llama con cada estado nuevo.
const SVGNS = 'http://www.w3.org/2000/svg';
let MAPA = null, T = null, WEB = null;
const $ = id => document.getElementById(id);

// Botones: el servidor solo acepta iniciar, detener, base y descartar (este con el id como número).
// Si rechaza la orden o no responde, se avisa en la página en vez de perderla en silencio.
let tAviso = null;
function avisar(texto, fijo){              // fijo: se queda hasta recargar la página
  const a = $('aviso');
  a.textContent = texto; a.hidden = false;
  clearTimeout(tAviso);
  if (!fijo) tAviso = setTimeout(() => { a.hidden = true; }, 6000);
}
async function orden(o){
  try{
    const r = await fetch('/api/orden', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(o)});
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
