"""
Grafo de rutas de la planta (lee <mundo>_rutas.yaml, generado por generar_industrial.py) -> listas de puntos.

Ordenes que entiende (las usa el navegador):
  principal            recorre TODO el pasillo principal (prioridad 1): al este por el carril este hasta el fondo,
                       cruza al carril oeste y regresa hasta la entrada de la base. Con `hasta` (x) solo hasta ahi.
  S1..S8               desde donde este: por el carril del sentido que toque hasta el cruce, entra al secundario
                       por su eje, llega al fondo, da vuelta y regresa al carril. En el MVP no entra a salones:
                       la clave `desvios` del YAML se ignora.
  base                 regresa a SU lugar de la base y queda mirando al este.
  cruce:Jn             va al punto del carril frente al cruce n (sin entrar).
Los puntos son (x, y) en el marco `world`; el ultimo puede llevar yaw final.
"""

import math

import yaml

MARGEN_FONDO = 1.2          # no llegar hasta el muro del fondo de un secundario
MARGEN_EXTREMO = 1.5        # ni hasta el muro del extremo este del principal


class Grafo:

    def __init__(self, ruta_yaml=''):
        if not ruta_yaml:
            raise ValueError('falta el parametro "rutas": ruta al <mundo>_rutas.yaml (la pasa el launch)')
        self.archivo = ruta_yaml
        g = yaml.safe_load(open(self.archivo))
        self.g = g
        self.validez = float(g.get('validez_revision_s', 60))
        self.roles = dict(g.get('roles', {}))
        self.base = g['base']
        p = g['pasillo_principal']
        self.x_ini, self.x_fin = float(p['x_ini']), float(p['x_fin']) - MARGEN_EXTREMO
        self.tramos = p['tramos']
        self.carril = {k: float(v) for k, v in g['carriles'].items()}
        self.cruces = {c['id']: c for c in g['cruces']}
        self.secundarios = {s['id']: s for s in g['secundarios']}
        self.arucos = {int(a['id']): a for a in g.get('arucos', [])}
        self.lineas = g.get('lineas_guia', [])
        self.aruco_lado = float(g.get('aruco_lado_m', 0.20))
        # MVP sin desvios a salones: queda vacio para quien lo lea (lugares, coordinador)
        self.desvios = {}
        # PUERTA de la base: x por donde se sale de la zona de la base al pasillo (y se regresa). La escribe el
        # generador del mundo (`base: puerta_x`) donde no estorba nada; sin ella, 3 m al este del inicio del principal
        self.x_puerta = float(self.base.get('puerta_x', self.x_ini + 3.0))

    # ------------------------------------------------------------------ ayudas
    def carril_hacia(self, x_desde, x_hasta):
        return self.carril['este'] if x_hasta >= x_desde else self.carril['oeste']

    def al_carril(self, x, y, x_destino):
        """Puntos para ir desde (x, y) a (x_destino, carril) por el carril del sentido correcto."""
        yc = self.carril_hacia(x, x_destino)
        pts = []
        if abs(y - yc) > 0.15:
            pts.append((x + (1.5 if x_destino >= x else -1.5), yc))   # incorporarse en diagonal suave
        pts.append((x_destino, yc))
        return pts

    def salida_de_base(self, robot, x, y, x_destino):
        """Si el robot esta en SU lugar de la base: sale como regresa, en tramos rectos (a la puerta y de ahi al
        carril del sentido de x_destino). Antes salia en UNA diagonal larga hasta el carril, que dejaba 0.09-0.13 m
        de error al arrancar. Fuera de la base: []."""
        b = self.base.get(robot)
        if not isinstance(b, dict) or math.hypot(x - float(b['x']), y - float(b['y'])) > 0.5:
            return []
        return [(self.x_puerta, y), (self.x_puerta, self.carril_hacia(self.x_puerta, x_destino))]

    def lugar(self, x, y):
        """Donde esta (x, y): 'principal', el id de un secundario, 'base' o None (fuera de los pasillos, como un salon:
        desde ahi no hay ruta segura)."""
        oeste, este = self.carril['oeste'], self.carril['este']
        if self.x_ini <= x <= self.x_fin + MARGEN_EXTREMO and oeste - 0.6 <= y <= este + 0.6:
            return 'principal'
        for sid, s in self.secundarios.items():
            ys = sorted((float(s['y_entrada']), float(s['y_fin'])))
            if abs(x - float(s['x'])) <= float(s['ancho']) / 2 + 0.3 and ys[0] - 0.3 <= y <= ys[1] + 0.3:
                return sid
        bases = [b for b in self.base.values() if isinstance(b, dict)]
        if bases and min(float(b['x']) for b in bases) - 0.5 <= x <= self.x_puerta + 0.3 \
                and min(float(b['y']) for b in bases) - 0.5 <= y <= este:
            return 'base'
        return None

    def salida_de_secundario(self, x, y, x_destino):
        """Si esta dentro de un secundario: por su eje hasta el carril (en linea recta toparia con muros o mesas)."""
        s = self.secundarios.get(self.lugar(x, y))
        if s is None:
            return []
        xs = float(s['x'])
        eje = [(xs, y)] if abs(x - xs) > 0.3 else []
        return eje + [(xs, self.carril_hacia(xs, x_destino))]

    def desde(self, robot, x, y, x_destino):
        """(puntos de salida de la base o [], x, y desde donde sigue la ruta)."""
        s = self.salida_de_base(robot, x, y, x_destino) or self.salida_de_secundario(x, y, x_destino)
        return (s, *s[-1]) if s else ([], x, y)

    def tramo_de(self, x):
        for t in self.tramos:
            if float(t['x0']) <= x <= float(t['x1']):
                return t['id']
        return self.tramos[-1]['id'] if x > float(self.tramos[-1]['x1']) else self.tramos[0]['id']

    # ------------------------------------------------------------------ rutas
    def ruta(self, orden, robot, x, y, hasta=None):
        """Devuelve (puntos, yaw_final o None). `hasta`: x maxima del principal (modo demo: solo un pedazo)."""
        if orden == 'principal':
            xf = min(self.x_fin, float(hasta)) if hasta else self.x_fin
            s, x, y = self.desde(robot, x, y, xf)
            pts = s + self.al_carril(x, y, xf)
            pts += [(xf, self.carril['oeste']), (self.x_puerta, self.carril['oeste'])]
            return pts, None
        if orden == 'base':
            b = self.base[robot]
            pts = self.salida_de_secundario(x, y, self.x_puerta)
            if pts:
                x, y = pts[-1]
            pts += self.al_carril(x, y, self.x_puerta) if x > self.x_puerta + 0.3 else []
            pts += [(self.x_puerta, float(b['y'])), (float(b['x']), float(b['y']))]
            return pts, float(b.get('yaw', 0.0))
        if orden.startswith('cruce:'):
            c = self.cruces[orden.split(':', 1)[1]]
            s, x, y = self.desde(robot, x, y, float(c['x']))
            return s + self.al_carril(x, y, float(c['x'])), None
        if orden in self.secundarios:
            s, x, y = self.desde(robot, x, y, float(self.secundarios[orden]['x']))
            pts = s + self.al_carril(x, y, float(self.secundarios[orden]['x']))
            yc = pts[-1][1]
            return pts + self.recorrido_secundario(orden) + [(float(self.secundarios[orden]['x']), yc)], None
        raise ValueError(f'orden desconocida: {orden}')

    def recorrido_secundario(self, sid):
        """Puntos de un secundario desde su entrada (sin el carril): el fondo y de regreso a la entrada."""
        s = self.secundarios[sid]
        xs, ye, yf = float(s['x']), float(s['y_entrada']), float(s['y_fin'])
        signo = 1.0 if yf > ye else -1.0
        fondo = yf - signo * MARGEN_FONDO
        pts = [(xs, ye + signo * 0.5)]
        if abs(fondo - ye) > 0.0:       # como v2.0 sin desvios (lejos = 0.0)
            pts.append((xs, fondo))
        return pts + [(xs, ye + signo * 0.5)]
