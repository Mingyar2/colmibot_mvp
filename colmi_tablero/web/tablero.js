// Tablero del operador: planta con el estado de los pasillos, robots, alertas con foto, video de robot1 y bitácora.
// Datos: /mapa (una vez) y /eventos (el /tablero/estado del coordinador, en vivo). Botones: comun.js -> /api/orden.

// ---------------------------------------------------------------- mapa
function colorEstado(estado, edad, validez){
  if (estado === 'obstruido') return 'var(--obstruido)';
  if (estado === 'en_revision') return 'var(--revision)';
  if (estado === 'libre') return edad !== null && edad <= validez ? 'var(--libre)' : 'var(--vencida)';
  return 'var(--desconocido)';
}
function edadTxt(e){ return e === null || e === undefined ? 'sin revisar' : e < 90 ? `hace ${Math.round(e)} s` : `hace ${Math.round(e / 60)} min`; }

let capaDin = null, capaRobots = null;
function dibujarMapa(){
  const s = $('mapa'); s.innerHTML = '';
  const p = MAPA.principal;
  let xmin, xmax, ymin, ymax;
  if (MAPA.plano){                      // con plano: el encuadre es el edificio completo
    xmin = ymin = Infinity; xmax = ymax = -Infinity;
    MAPA.plano.muros.forEach(([x0, y0, x1, y1]) => {
      xmin = Math.min(xmin, x0); xmax = Math.max(xmax, x1); ymin = Math.min(ymin, y0); ymax = Math.max(ymax, y1); });
    xmin -= .5; xmax += .5; ymin -= .5; ymax += .5;
  } else {                              // sin plano: el principal y sus secundarios
    xmin = p.x0 - 3; xmax = p.x1 + 3; ymin = ymax = p.y_eje;
    MAPA.secundarios.forEach(q => { ymin = Math.min(ymin, q.y_fin, q.y_entrada); ymax = Math.max(ymax, q.y_fin, q.y_entrada); });
    ymin -= 1.5; ymax += 1.5;
  }
  s.setAttribute('viewBox', `${xmin} ${-ymax} ${xmax - xmin} ${ymax - ymin}`);
  el('rect', {x:xmin, y:-ymax, width:xmax - xmin, height:ymax - ymin, fill:'var(--planta)'}, s);
  if (MAPA.plano) dibujarPlano(s);
  else el('rect', {x:p.x0, y:Y(p.y_eje + p.ancho / 2), width:p.x1 - p.x0, height:p.ancho, fill:'var(--pasillo)', opacity:.35}, s);
  capaDin = el('g', {}, s);
  p.tramos.forEach(t => el('text', {x:(t.x0 + t.x1) / 2, y:Y(p.y_eje) + .25, 'font-size':.7, fill:'#d8e3ea',
    'text-anchor':'middle', 'font-weight':700, opacity:.8}, s, t.id));
  MAPA.lineas.forEach(l => el('line', {x1:l.x0, y1:Y(l.y0), x2:l.x1, y2:Y(l.y1),
    stroke: l.color === 'blanca' ? '#ffffff' : '#0b0f12', 'stroke-width':.05, opacity:.6}, s));
  capaRobots = el('g', {}, s);
}

// planta del laboratorio: pisos, muebles con su forma y muros (coordenadas del mundo, metros)
const PISO = {pasillo:'#1e2830', salon:'#19222a', taller:'#212a31'};
function rr(g, x0, y0, x1, y1, a){ return el('rect', Object.assign({x:x0, y:Y(y1), width:x1 - x0, height:y1 - y0}, a), g); }
function dibujarPlano(s){
  const P = MAPA.plano, g = el('g', {}, s);
  P.pisos.forEach(([x0, y0, x1, y1, t]) => rr(g, x0, y0, x1, y1, {fill:PISO[t] || PISO.salon}));
  P.muebles.forEach(m => mueble(g, m));
  P.muros.forEach(([x0, y0, x1, y1, t]) => rr(g, x0, y0, x1, y1,
    t === 'vidrio' ? {fill:'#5fa8d3', opacity:.75} : {fill:t === 'taller' ? '#aeb8c0' : '#c9d2d9'}));
  P.cerradas.forEach(([x0, y0, x1, y1]) => rr(g, x0, y0, x1, y1, {fill:'#a0703c'}));
}
function mueble(g, [t, x0, y0, x1, y1]){
  const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, w = x1 - x0, h = y1 - y0, L = .02;
  const caja = fill => rr(g, x0, y0, x1, y1, {fill, rx:.06, stroke:'#0b0f12', 'stroke-width':L});
  const circ = (r, fill, x = cx, y = cy) => el('circle', {cx:x, cy:Y(y), r, fill, stroke:'#0b0f12', 'stroke-width':L}, g);
  switch (t){
    case 'mesa_lab': caja('#3f5568'); break;
    case 'mesa_blanca': caja('#cfd6db'); break;
    case 'escritorio': caja('#9a7650'); break;
    case 'estacion_neum': caja('#2d5fa8'); rr(g, x0 + .1, y1 - .12, x1 - .1, y1 - .04, {fill:'#c9ccd0'}); break;
    case 'banco': case 'silla': circ(Math.min(.2, w / 2), '#6b7784'); break;
    case 'gabinete_azul': caja('#2d5a9e'); break;
    case 'pizarron': rr(g, x0, y0, x1, y1, {fill:'#f2f2f0'}); break;
    case 'extintor': circ(.1, '#d0342c'); break;
    case 'bote': circ(.18, '#5f646a'); break;
    case 'torno': caja('#56636d'); circ(Math.min(w, h) * .3, '#9aa3ab', w >= h ? x0 + .3 : cx, w >= h ? cy : y1 - .3); break;
    case 'fresadora': caja('#4a7d73'); circ(Math.min(w, h) * .25, '#8fb5ad'); break;
    case 'cnc': caja('#dfe2de'); rr(g, x0 - .02, cy - h * .3, x0 + .06, cy + h * .3, {fill:'#1c2a33'}); break;
    case 'laser': caja('#eef0ef'); rr(g, x0 + .05, cy - h * .2, x1 - .05, cy + h * .2, {fill:'#2a62c9'}); break;
    case 'cabina':                                     // cubículo verde abierto hacia el pasillo
      el('path', {d:`M${x0} ${Y(y1)} L${x1} ${Y(y1)} L${x1} ${Y(y0)} L${x0} ${Y(y0)}`, fill:'#173b39', 'fill-opacity':.5,
        stroke:'#1d9a8f', 'stroke-width':.1}, g);
      rr(g, x1 - .8, cy - .3, x1 - .2, cy + .3, {fill:'#2a62c9', rx:.05}); break;
    case 'robot':                                      // celda del brazo ABB: cerco + brazo naranja
      rr(g, x0, y0, x1, y1, {fill:'none', stroke:'#9aa0a6', 'stroke-width':.06, 'stroke-dasharray':'.25 .15'});
      circ(.4, '#e8731c', cx, cy + .3);
      el('line', {x1:cx, y1:Y(cy + .3), x2:cx + 1, y2:Y(cy + .3), stroke:'#e8731c', 'stroke-width':.2, 'stroke-linecap':'round'}, g);
      break;
    case 'pista':                                      // tapete negro con circuito de cinta azul
      caja('#0b0b0c');
      rr(g, x0 + w * .15, y0 + h * .2, x1 - w * .15, y1 - h * .2, {fill:'none', stroke:'#2f6fe0', 'stroke-width':.06, rx:.15});
      break;
    default: caja('#4b5560');
  }
}

function actualizarMapa(){
  if (!MAPA || !T) return;
  const v = T.validez_s, p = MAPA.principal;
  capaDin.innerHTML = '';
  // celdas del principal: una franja delgada sobre el eje
  (T.celdas || []).forEach(c => {
    const r = el('rect', {x:c.x0, y:Y(p.y_eje) - .15, width:c.x1 - c.x0 - .08, height:.3,
      fill:colorEstado(c.estado, c.edad, v), opacity: c.estado === 'desconocido' ? .35 : .55}, capaDin);
    el('title', {}, r, `x ${c.x0}–${c.x1} m: ${c.estado}, ${edadTxt(c.edad)}${c.por ? ' por ' + c.por : ''}`);
  });
  // secundarios: una franja a lo largo, con su nombre y hace cuánto se revisó
  MAPA.secundarios.forEach(q => {
    const st = (T.secundarios || {})[q.id] || {};
    const y0 = Math.min(q.y_entrada, q.y_fin), y1 = Math.max(q.y_entrada, q.y_fin);
    const r = el('rect', {x:q.x - .15, y:Y(y1), width:.3, height:y1 - y0, rx:.15,
      fill:colorEstado(st.estado, st.edad, v), opacity:.8}, capaDin);
    el('title', {}, r, `${q.id}: ${st.estado || '—'}, ${edadTxt(st.edad)}${st.por ? ' por ' + st.por : ''}${st.nota ? ' · ' + st.nota : ''}`);
    const yl = q.y_fin > q.y_entrada ? y0 + 1.2 : y1 - 1.2;
    el('text', {x:q.x + .35, y:Y(yl), 'font-size':.72, fill:'#fff', 'font-weight':700}, capaDin, q.id);
    el('text', {x:q.x + .35, y:Y(yl) + .63, 'font-size':.4, fill:'#dfe7ec'}, capaDin, edadTxt(st.edad));
  });
  // obstrucciones activas: una X roja donde se vieron
  (T.alertas || []).filter(a => a.estado !== 'resuelta' && a.donde && a.donde.x !== undefined).forEach(a => {
    const g = el('g', {transform:`translate(${a.donde.x} ${Y(a.donde.y)})`}, capaDin);
    el('circle', {r:.55, fill:'var(--obstruido)', opacity:.9}, g);
    el('path', {d:'M-.25 -.25 L.25 .25 M.25 -.25 L-.25 .25', stroke:'#fff', 'stroke-width':.12}, g);
    el('title', {}, g, `${a.que} — ${a.donde.texto}`);
  });
  // robots: flecha hacia donde mira (blanca = principal, amarilla = secundarios)
  capaRobots.innerHTML = '';
  for (const [nombre, r] of Object.entries(T.robots)){
    if (r.x === null || r.x === undefined) continue;
    const g = el('g', {transform:`translate(${r.x} ${Y(r.y)}) rotate(${-(r.yaw || 0) * 180 / Math.PI})`}, capaRobots);
    el('path', {d:'M1.1 0 L-.7 .75 L-.4 0 L-.7 -.75 Z', fill: r.rol === 1 ? '#ffffff' : '#ffd166', stroke:'#000',
      'stroke-width':.1, transform:'scale(.5)'}, g);
    el('text', {x:r.x, y:Y(r.y) - .9, 'font-size':.6, fill:'#fff', 'text-anchor':'middle', 'font-weight':700}, capaRobots, nombre);
  }
}

// ---------------------------------------------------------------- paneles
const TAREAS = {inactivo:'inactivo', arrancar:'arrancando', mision:'en misión', elegir:'eligiendo pasillo',
  esperando_paso:'esperando paso', alerta:'DETENIDO por obstrucción', manual:'control manual', base:'a la base'};
const PAPEL = {principal:'principal', secundarios:'secundarios'};
const tarjetas = {};
// La tarjeta y su botón se crean una sola vez: si se rehicieran con cada estado, un clic a medias se perdería.
function tarjeta(nombre){
  if (tarjetas[nombre]) return tarjetas[nombre];
  const caja = document.createElement('div');
  caja.innerHTML = `<button class="nombre" title="Ver su cámara">${esc(nombre)}</button><small></small><small></small><button class="control"></button>`;
  const [que, estado] = caja.querySelectorAll('small'), boton = caja.querySelector('.control');
  boton.onclick = e => {
    e.stopPropagation();                                  // no es un clic en la tarjeta
    orden({tipo: T.robots[nombre].manual ? 'devolver_control' : 'tomar_control', robot: nombre});
  };
  caja.onclick = async () => { await orden({robot: nombre}, '/api/camara'); pintarRobots(); };   // ver su cámara
  $('robots').appendChild(caja);
  return tarjetas[nombre] = {caja, que, estado, boton};
}
function pintarRobots(){
  const camara = WEB ? WEB.camara : 'robot1';
  for (const [nombre, r] of Object.entries(T.robots)){
    const t = tarjeta(nombre);
    const que = r.verificando ? 'revisando el principal' : (TAREAS[r.tarea] || r.tarea) + (r.sec ? ' ' + r.sec : '');
    t.caja.className = 'robot' + (r.tarea === 'alerta' ? ' detenido' : '') + (r.manual ? ' manual' : '') + (nombre === camara ? ' vista' : '');
    t.que.textContent = `${PAPEL[r.papel] || '—'} · ${que}`;
    t.estado.textContent = r.vivo ? (r.guardian || 'navegador: ' + (r.nav || '—')) : 'sin datos';
    t.boton.textContent = r.manual ? 'Devolver control' : 'Tomar control';
    t.boton.className = r.manual ? 'control peligro' : 'control';
  }
  $('video').alt = `Cámara en vivo de ${camara}`;
  $('fuente-txt').textContent = WEB ? `Cámara de ${camara} · ${WEB.video_vivo ? 'en vivo' : 'sin video'}` : '';
  $('mando-txt').textContent = enManual() ? `Manejando ${WEB.seleccionado}: flechas o WASD` : '';
}

const TIPOS = {obstruccion:'Obstrucción — robot detenido', obstruccion_vista:'Obstrucción vista', aviso:'Aviso (fondo del pasillo)'};
function pintarAlertas(){
  const cont = $('alertas');
  // arriba de todo para que el operador las vea sin bajar: primero las activas, luego las últimas 3 resueltas
  const todas = T.alertas || [];
  const lista = todas.filter(a => a.estado !== 'resuelta').concat(todas.filter(a => a.estado === 'resuelta').slice(0, 3));
  if (!lista.length){ cont.innerHTML = '<div class="vacio">Sin alertas.</div>'; return; }
  cont.innerHTML = '';
  lista.forEach(a => {
    const d = document.createElement('div');
    d.className = 'alerta' + (a.tipo === 'aviso' ? ' aviso' : '') + (a.estado === 'resuelta' ? ' resuelta' : '');
    const foto = a.foto ? `<img src="/fotos/${encodeURIComponent(a.foto)}" alt="Foto de la alerta ${esc(a.id)}">`
                        : '<div class="sinfoto">tomando foto…</div>';
    const estado = a.estado === 'resuelta' ? 'resuelta' + (a.resuelta ? ': ' + a.resuelta : '') : 'activa';
    d.innerHTML = `${foto}<div style="min-width:0"><b>#${esc(a.id)} ${esc(TIPOS[a.tipo] || a.tipo)}</b>
      <p><b style="display:inline;color:var(--texto)">${esc(a.que)}</b> · ${esc(a.robot)} · ${esc(a.hora)} (${edadTxt(a.edad)})</p>
      <p>${esc(a.donde && a.donde.texto)}</p><p>${esc(estado)}</p><div class="fila"></div></div>`;
    const img = d.querySelector('img');
    if (img) img.onclick = () => { $('dlg-img').src = img.src; $('dlg').showModal(); };
    if (a.estado !== 'resuelta'){
      const b = document.createElement('button');
      b.textContent = a.tipo === 'obstruccion' ? 'Ya se quitó: continuar' : 'Descartar';
      if (a.tipo === 'obstruccion') b.className = 'prim';
      b.onclick = () => orden({tipo:'descartar', id:Number(a.id)});     // el coordinador solo reconoce el id como número
      d.querySelector('.fila').appendChild(b);
    }
    cont.appendChild(d);
  });
}

function pintarEventos(){
  $('eventos').innerHTML = (T.eventos || []).map(e =>
    `<li class="${e.nivel === 'info' ? '' : 'alerta-ev'}"><time>${esc(e.hora)}</time>${esc(e.texto)}</li>`).join('') || '<li>—</li>';
}

let firmaAlertas = '', firmaEventos = '';
function pintar(){
  if (!T) return;
  $('validez').textContent = Math.round(T.validez_s);
  $('patrulla').innerHTML = `patrulla <b>${T.activa ? 'ACTIVA' : 'detenida'}</b>`;
  pintarRobots();
  actualizarMapa();
  const fa = JSON.stringify((T.alertas || []).map(a => [a.id, a.estado, a.foto, Math.round((a.edad || 0) / 10)]));
  if (fa !== firmaAlertas){ firmaAlertas = fa; pintarAlertas(); }
  const ev = T.eventos || [];
  const fe = ev.length ? ev[0].t + '|' + ev.length : '';
  if (fe !== firmaEventos){ firmaEventos = fe; pintarEventos(); }
}

// Si el mapa no carga, igual se conecta (robots, alertas y bitácora siguen) y se avisa que hay que recargar.
fetch('/mapa')
  .then(r => { if (!r.ok) throw new Error(r.status); return r.json(); })
  .then(m => { MAPA = m; dibujarMapa(); })
  .catch(() => avisar('No se pudo cargar el mapa. Recarga la página para intentar de nuevo.', true))
  .finally(conectar);
