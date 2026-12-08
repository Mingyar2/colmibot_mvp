"""Utilidades sin ROS para recorrido, validación y registros de la minidemo."""
import json
import math
from datetime import datetime
from pathlib import Path


class DistanciaRecorrida:
    def __init__(self):
        self.anterior = None
        self.metros = 0.0

    def reiniciar(self, pose=None):
        self.anterior = pose
        self.metros = 0.0

    def actualizar(self, x, y):
        if not math.isfinite(x) or not math.isfinite(y):
            return self.metros
        actual = (x, y)
        if self.anterior is not None:
            paso = math.hypot(x - self.anterior[0], y - self.anterior[1])
            if paso <= 1.0:
                self.metros += paso
        self.anterior = actual
        return self.metros


def tof_valido(distancia, minimo=0.03, maximo=2.0):
    if math.isinf(distancia):
        return distancia > 0
    return math.isfinite(distancia) and distancia > 0 and minimo <= distancia <= maximo


def objeto_registrable(objeto, clases=(), solo_en_camino=True):
    if not isinstance(objeto, dict) or objeto.get('confirmada') is not True:
        return False
    clase = objeto.get('clase')
    if not isinstance(clase, str) or not clase or (clases and clase not in clases):
        return False
    if solo_en_camino and objeto.get('en_camino') is not True:
        return False
    confianza = objeto.get('conf')
    return isinstance(confianza, (int, float)) and math.isfinite(confianza)


class RegistroDemo:
    def __init__(self, directorio_base, robot):
        marca = datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f')
        self.directorio = Path(directorio_base).expanduser() / f'{marca}_{robot}'
        self.directorio.mkdir(parents=True, exist_ok=False)
        self.eventos = self.directorio / 'eventos.jsonl'

    def agregar(self, evento):
        evento = {
            'hora': datetime.now().astimezone().isoformat(timespec='milliseconds'),
            **evento,
        }
        with self.eventos.open('a', encoding='utf-8') as archivo:
            archivo.write(json.dumps(evento, ensure_ascii=False, allow_nan=False) + '\n')
            archivo.flush()
        return evento

    def terminar(self, resultado):
        destino = self.directorio / 'resultado.json'
        destino.write_text(json.dumps(resultado, ensure_ascii=False, indent=2, allow_nan=False) + '\n',
                           encoding='utf-8')
        return destino
