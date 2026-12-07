"""Guion M9: persona y barril reales en Gazebo, operador web y regreso a base."""
import argparse
import json
import math
import subprocess
import time
import urllib.request
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

FUEL = 'https://fuel.gazebosim.org/1.0/'
PERSONA = (8.0, 1.455)
BASES = {'robot1': (0.0, 0.0), 'robot2': (0.0, -1.069)}


def posicion_barril(robot1, robot2):
    """Punto 1.5 m delante de robot2 en su ruta actual, sin ponerlo encima de robot1."""
    try:
        x1, y1 = robot1['x'], robot1['y']
        x2, y2, yaw = robot2['x'], robot2['y'], robot2['yaw']
    except (KeyError, TypeError):
        return None
    if not all(math.isfinite(v) for v in (x1, y1, x2, y2, yaw)):
        return None
    if robot2.get('sec') in ('S1', 'S3'):
        x, y = 9.31, y2 + 1.5 * (1 if math.sin(yaw) >= 0 else -1)
        if not -4.5 <= y <= 30.5:
            return None
    elif 2.0 <= x2 <= 18.0 and 0.5 <= y2 <= 2.0:
        sentido = 1 if math.cos(yaw) >= 0 else -1
        x, y = x2 + 1.5 * sentido, 1.455 if sentido > 0 else 1.07
    else:
        return None
    if math.hypot(x - x1, y - y1) < 1.0:
        return None
    return x, y


class Demo:
    def __init__(self, puerto, salida, duracion):
        self.puerto = puerto
        self.salida = Path(salida)
        self.salida.mkdir(parents=True, exist_ok=True)
        self.duracion = duracion
        self.inicio = time.monotonic()
        self.estado = {}
        self.resultado = {}
        self.modelos = set()
        self.bitacora = (self.salida / 'guion.txt').open('w', buffering=1)
        self.nodo = Node('demo_m9')
        self.nodo.create_subscription(String, '/tablero/estado', self.recibir_estado, 10)

    def recibir_estado(self, msg):
        try:
            self.estado = json.loads(msg.data)
        except ValueError:
            pass

    def narrar(self, texto):
        linea = f'[{time.monotonic() - self.inicio:6.1f}] {texto}'
        print(linea, flush=True)
        self.bitacora.write(linea + '\n')

    def esperar(self, condicion, max_s, descripcion):
        limite = time.monotonic() + max_s
        while time.monotonic() < limite and time.monotonic() - self.inicio < self.duracion:
            rclpy.spin_once(self.nodo, timeout_sec=0.1)
            try:
                if condicion():
                    return True
            except (KeyError, IndexError, TypeError):
                pass
        raise TimeoutError(descripcion)

    def pausa(self, segundos):
        limite = time.monotonic() + segundos
        while time.monotonic() < limite:
            if time.monotonic() - self.inicio >= self.duracion:
                raise TimeoutError(f'pausa de {segundos} s: limite total de la demo')
            rclpy.spin_once(self.nodo, timeout_sec=0.1)

    def api(self, datos):
        request = urllib.request.Request(
            f'http://localhost:{self.puerto}/api/orden', data=json.dumps(datos).encode(),
            headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(request, timeout=5) as response:
            return json.loads(response.read())

    def robot(self, robot):
        return self.estado['robots'][robot]

    def alertas(self, robot, tipos, solo_activas=True):
        return [a for a in self.estado.get('alertas', [])
                if a.get('robot') == robot and a.get('tipo') in tipos
                and (not solo_activas or a.get('estado') != 'resuelta')]

    def alerta(self, alerta_id):
        return next(a for a in self.estado['alertas'] if a['id'] == alerta_id)

    def gz(self, args):
        proceso = subprocess.run(['gz', 'service', '-s'] + args, capture_output=True, text=True, timeout=20)
        return proceso.returncode == 0 and 'true' in proceso.stdout

    def poner(self, nombre, uri, x, y, z=0.0, yaw=0.0):
        ok = self.gz(['/world/laboratorio/create', '--reqtype', 'gz.msgs.EntityFactory', '--reptype',
                      'gz.msgs.Boolean', '--timeout', '10000', '--req',
                      f'sdf_filename: "{uri}", name: "{nombre}", allow_renaming: false, '
                      f'pose: {{position: {{x: {x}, y: {y}, z: {z}}}, orientation: '
                      f'{{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}}}'])
        if not ok:
            raise RuntimeError(f'No se pudo poner {nombre} en Gazebo')
        self.modelos.add(nombre)
        self.narrar(f'Modelo puesto: {nombre} en ({x:.2f}, {y:.3f})')

    def quitar(self, nombre, obligatorio=True):
        ok = self.gz(['/world/laboratorio/remove', '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
                      '--timeout', '5000', '--req', f'name: "{nombre}", type: MODEL'])
        if obligatorio and not ok:
            raise RuntimeError(f'No se pudo quitar {nombre} de Gazebo')
        if ok:
            self.modelos.discard(nombre)
            self.narrar(f'Modelo quitado: {nombre}')

    def descartar(self, alerta):
        self.api({'tipo': 'descartar', 'id': alerta['id']})
        self.narrar(f'Operador pulsa "Ya se quito: continuar" para alerta {alerta["id"]}')
        self.esperar(lambda: self.alerta(alerta['id'])['estado'] == 'resuelta', 15, 'alerta resuelta')

    def caso_persona(self):
        self.narrar('== 1. Persona en el carril este del principal')
        self.poner('persona_principal', FUEL + 'OpenRobotics/models/Standing person', *PERSONA, yaw=3.14)
        self.pausa(2)
        self.api({'tipo': 'iniciar'})
        self.narrar('Patrulla iniciada desde el tablero')
        self.esperar(lambda: self.alertas('robot1', {'obstruccion'}), 300, 'robot1 detenido por la persona')
        alerta = self.alertas('robot1', {'obstruccion'})[0]
        self.resultado['persona_alerta'] = alerta['que']
        self.resultado['persona_detiene'] = self.robot('robot1')['tarea'] == 'alerta'
        self.narrar(f'Alerta {alerta["id"]}: {alerta["que"]}; robot1 tarea={self.robot("robot1")["tarea"]}')
        if not self.resultado['persona_detiene']:
            raise RuntimeError('Robot1 no quedo detenido por la persona')
        self.esperar(lambda: self.alerta(alerta['id']).get('foto'), 20, 'foto de la persona')
        alerta = self.alerta(alerta['id'])
        foto = Path.home() / '.ros/colmi_tablero/fotos' / alerta['foto']
        self.resultado['persona_foto'] = foto.is_file() and foto.stat().st_size > 0
        if not self.resultado['persona_foto']:
            raise RuntimeError(f'La foto no existe o esta vacia: {foto}')
        self.narrar(f'Foto guardada: {foto}')
        self.quitar('persona_principal')
        self.pausa(1)
        self.descartar(alerta)
        self.esperar(lambda: self.robot('robot1')['x'] > PERSONA[0] + 1.5, 150,
                     'robot1 continua despues de la persona')
        self.resultado['persona_continua'] = True

    def caso_barril(self):
        self.narrar('== 2. Barril en la ruta actual de robot2')
        posicion = None
        limite = time.monotonic() + 45
        while posicion is None and time.monotonic() < limite:
            posicion = posicion_barril(self.robot('robot1'), self.robot('robot2'))
            if posicion is None:
                self.pausa(0.2)
        if posicion is None:
            raise TimeoutError(f'No hubo ruta segura para el barril: {self.estado.get("robots")}')
        x, y = posicion
        self.resultado['barril_xy'] = [round(x, 2), round(y, 2)]
        self.poner('barril_principal', FUEL + 'OpenRobotics/models/Construction Barrel', x, y)
        self.esperar(lambda: self.alertas('robot2', {'obstruccion', 'obstruccion_vista'}), 300,
                     'robot2 detenido o esperando por el barril')
        alerta = self.alertas('robot2', {'obstruccion', 'obstruccion_vista'})[0]
        self.pausa(2)
        tarea = self.robot('robot2')['tarea']
        self.resultado['barril_espera'] = tarea in ('alerta', 'esperando_paso')
        self.resultado['barril_alerta'] = alerta['que']
        self.narrar(f'Alerta {alerta["id"]}: {alerta["que"]}; robot2 tarea={tarea}')
        if not self.resultado['barril_espera']:
            raise RuntimeError(f'Robot2 no espero por el barril; tarea={tarea}')
        self.quitar('barril_principal')
        self.pausa(1)
        self.descartar(alerta)
        self.esperar(lambda: self.robot('robot2')['tarea'] == 'mision'
                     and self.robot('robot2')['nav'] == 'navegando', 150, 'robot2 continua despues del barril')
        self.resultado['barril_continua'] = True

    def regresar_base(self):
        self.narrar(f'== 3. Regreso a base desde {self.estado.get("robots")}')
        self.api({'tipo': 'base'})
        for robot, (bx, by) in BASES.items():
            self.esperar(lambda r=robot: self.robot(r)['nav'] == 'llego', 600, f'{robot} llega a base')
            distancia = math.hypot(self.robot(robot)['x'] - bx, self.robot(robot)['y'] - by)
            self.resultado[f'{robot}_base_m'] = round(distancia, 3)
            if distancia > 0.5:
                raise RuntimeError(f'{robot} llego lejos de su base: {distancia:.2f} m')
            self.narrar(f'{robot} en base, distancia={distancia:.2f} m')
        self.resultado['regreso_base'] = True

    def ejecutar(self):
        try:
            self.esperar(lambda: self.estado.get('robots'), 60, 'primer estado del tablero')
            self.caso_persona()
            self.caso_barril()
            self.regresar_base()
            self.resultado['m9'] = 'PASS'
            self.narrar('== M9 PASS: persona, barril y regreso a base completados')
            return 0
        except (TimeoutError, RuntimeError, OSError, ValueError) as error:
            self.resultado['m9'] = 'FAIL'
            self.resultado['error'] = str(error)
            self.resultado['robots_final'] = self.estado.get('robots', {})
            self.resultado['eventos_final'] = self.estado.get('eventos', [])[-10:]
            self.narrar(f'== M9 FAIL: {error}')
            return 1
        finally:
            self.salida.joinpath('resultado.json').write_text(
                json.dumps(self.resultado, ensure_ascii=False, indent=2) + '\n')
            for nombre in tuple(self.modelos):
                try:
                    self.quitar(nombre, obligatorio=False)
                except (OSError, subprocess.SubprocessError):
                    pass
            self.bitacora.close()
            self.nodo.destroy_node()


def main(argv=None):
    parser = argparse.ArgumentParser(description='Ejecuta el guion integrado M9 contra la demo ya lanzada')
    parser.add_argument('--puerto', type=int, default=8080)
    parser.add_argument('--salida', default='runs/m9/manual')
    parser.add_argument('--duracion', type=float, default=1800.0, help='limite total en segundos')
    args = parser.parse_args(argv)
    rclpy.init()
    try:
        return Demo(args.puerto, args.salida, args.duracion).ejecutar()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
