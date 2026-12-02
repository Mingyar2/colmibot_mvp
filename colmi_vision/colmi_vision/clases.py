"""
Registro UNICO de clases de objetos de COLMIBOT (lo usan los generadores de mundos, el de datasets y el detector YOLO).

ETIQUETA GLOBAL = indice en GLOBAL + 1 (es lo que va en el plugin Label de Gazebo). No reordenar: solo agregar al final
(los mundos ya generados guardan la etiqueta global).

Cada ENTORNO tiene su propio modelo YOLO con SOLO sus clases (modelos mas chicos y rapidos, menos confusiones):
  escolar     aulas y pasillos de la escuela
  industrial  planta / nave industrial
  laboratorio el lugar real de pruebas (edificio de laboratorios + taller); lo que hay ahi mas lo que suele quedar
              tirado en un pasillo (decision del equipo, 2026-11-24)
TIPO de cada clase:
  movil  puede OBSTRUIR un pasillo (si su pie cae dentro del pasillo -> obstruccion)
  fijo   forma parte del trazo de los pasillos (racks, maquinas, bancas/escritorios): referencia, no obstruccion
Que pasillo se obstruye NO lo dice la camara: lo dice el MAPA (pie del objeto -> coordenadas de la planta -> pasillo).
"""

GLOBAL = ['caja', 'tarima', 'cono', 'silla', 'mesa', 'mochila', 'bote', 'maceta',     # 1..8 (escuela v1)
          'persona', 'robot', 'barril', 'montacargas', 'transpaleta', 'carrito', 'rack', 'maquina']

ETIQUETA = {c: i + 1 for i, c in enumerate(GLOBAL)}

ENTORNOS = {
    'escolar': ['persona', 'robot', 'mochila', 'silla', 'caja', 'cono', 'bote', 'carrito', 'mesa', 'maceta'],
    'industrial': ['persona', 'robot', 'caja', 'tarima', 'cono', 'barril', 'montacargas', 'transpaleta', 'carrito',
                   'rack', 'maquina'],
    'laboratorio': ['persona', 'robot', 'caja', 'silla', 'bote', 'cono', 'mochila', 'carrito', 'mesa', 'maquina'],
}

FIJAS = {'mesa', 'rack', 'maquina'}


def tipo(clase):
    return 'fijo' if clase in FIJAS else 'movil'


def mapa_etiquetas(entorno):
    """etiqueta global (1..) -> indice de clase del modelo del entorno (0..), solo las clases de ese entorno."""
    return {ETIQUETA[c]: i for i, c in enumerate(ENTORNOS[entorno])}
