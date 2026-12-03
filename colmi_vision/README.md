# colmi_vision — ver y frenar

Dueño: **Victor**.

| Nodo | Escucha | Publica |
|---|---|---|
| `detector_yolo` | `camera/image_raw`, `camera/camera_info` | `vision/objetos` (JSON), `vision/yolo_debug` (imagen con los recuadros) |

## Cómo correrlo
El detector necesita onnxruntime, que no viene con ROS. Una sola vez, desde la raíz del repo:
```bash
colmi_vision/crear_venv.sh
```
Después, al lanzar la simulación (también desde la raíz del repo), se le dice qué python usar:
```bash
ros2 launch colmi_sim sim_2robots.launch.py vision:=true python_yolo:=$PWD/colmi_vision/venv/bin/python
```
Sin `python_yolo:=` el detector arranca con el python del sistema y se cae porque no encuentra onnxruntime.

**Modelo:** por omisión carga el del laboratorio (`entorno:=laboratorio`, `imgsz:=320`); con `entorno:=coco`, el
de fotos reales. Para qué sirve cada uno: [modelos/README.md](modelos/README.md).

## Qué publica: `vision/objetos`
Una lista JSON, un elemento por objeto que ve la cámara:

| Campo | Qué es |
|---|---|
| `clase`, `conf` | qué es (`persona`, `barril`…) y qué tan seguro está (0 a 1) |
| `tipo` | `movil` (puede tapar el pasillo: persona, barril…) o `fijo` (mesa, máquina, rack: de esos se encargan los TOF) |
| `confirmada` | también se vio en el cuadro anterior, o `conf ≥ 0.70`; así un error de un solo cuadro no frena al robot |
| `distancia_m`, `lateral_m` | qué tan lejos está y qué tan a un lado (+ = izquierda), en metros |
| `pie_visible` | si se ve dónde toca el piso (ver abajo) |
| `dist_error_m` | cuánto se puede equivocar `distancia_m` |
| `ancho_m`, `bbox` | ancho del objeto y su recuadro en la imagen (x, y, ancho, alto en píxeles) |
| `en_camino` | es `movil` y queda dentro del ancho del robot |
| `alerta` | confirmada, en el camino y a menos de 1 m |

**Cómo mide la distancia.** Se fija en dónde toca el piso el objeto (el borde de abajo del recuadro): entre más abajo
en la imagen, más cerca está. Sabiendo que la cámara está a 0.155 m del piso, eso se convierte en metros. De lejos es
menos preciso, porque un píxel equivale a más metros (`dist_error_m` lo dice).

**Si no se ven los pies** (`pie_visible: false`, el recuadro toca el borde de abajo), `distancia_m` es **a lo más**:
el objeto está a esa distancia o más cerca. En la imagen de `vision/yolo_debug` se marca con `<`, p. ej. `<0.9m`.

## Rendimiento
- Solo procesa la imagen más nueva, hasta `hz_max` veces por segundo: si el modelo es más lento que la cámara, se
  salta imágenes en vez de atrasarse.
- `hilos_opencv` = 1: con imágenes de 640×480, repartir el trabajo entre varios hilos cuesta más de lo que ahorra.
- `camara_qos` = `auto`: elige cómo suscribirse a la cámara según cómo publique (así llegan los ~30 cuadros por
  segundo en lugar de perder la mitad).
