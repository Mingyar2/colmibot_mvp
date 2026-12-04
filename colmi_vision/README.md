# colmi_vision — ver y frenar

Dueño: **Victor**.

| Nodo | Escucha | Publica |
|---|---|---|
| `detector_yolo` | `camera/image_raw`, `camera/camera_info` | `vision/objetos` (JSON), `vision/yolo_debug` (imagen con los recuadros) |
| `guardian` | `cmd_vel_entrada`, `tof/{frente,izq,der}`, `vision/objetos` | `cmd_vel`, `guardian/estado` |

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

## El guardián
Se pone entre el navegador y las ruedas: recibe la velocidad que pide el navegador (`cmd_vel_entrada`) y deja pasar
a las ruedas (`cmd_vel`) solo lo que es seguro. Únicamente limita el **avance**: girar y retroceder siempre se
permite, para que el robot pueda salir.

| Estado (`guardian/estado`) | Cuándo | Avance |
|---|---|---|
| `LIBRE` | nada estorba | lo que pida el navegador |
| `REDUCIENDO` | algo en el camino a menos de 1 m (cámara), o un TOF lo ve cerca (60 cm de frente, 35 cm de lado) | más lento entre más cerca |
| `DETENIDO` | a menos de 0.5 m (cámara), o un TOF a menos de 25 cm de frente / 20 cm de lado | 0 |
| `SIN VISION` | el detector deja de publicar, o manda algo que no se entiende (JSON dañado; `confirmada` o `en_camino` ausentes o no booleanos; distancia `NaN`, vacía, negativa o fuera de rango) | 0 (por seguridad) |
| `SIN TOF` | alguno de los tres TOF no ha publicado desde el arranque, dejó de publicar o manda una lectura inválida (`NaN` o negativa; `+inf` sí vale: no hay nada enfrente) | 0 (por seguridad) |

El mensaje es texto: `ESTADO: detalle`, p. ej. `DETENIDO: obstaculo en el camino a 0.54 m`. Se repite cada segundo.

- **La cámara puede equivocarse:** lo que ve a menos de 1 m solo cuenta si algún TOF también ve algo a esa distancia
  (con 40 cm de margen).
- **Un dato malo no lo tumba:** se queda en `SIN VISION` o `SIN TOF` y sigue en cuanto vuelven a llegar datos buenos.
- **Si el navegador se calla** más de 1 s, el guardián manda alto en lugar de repetir la última velocidad.
- **Al cerrarlo** (Ctrl+C o `kill`) manda alto, para que el robot no siga con la última velocidad.

**Cambio respecto a v2.0:** allá el guardián escuchaba `vision/detecciones`; aquí escucha `vision/objetos`, que es
lo que publica `detector_yolo` (tabla de tópicos, `docs/TOPICOS.md`). También se volvió más estricto: en v2.0, un TOF
que todavía no publicaba no frenaba, y un JSON dañado de visión tiraba el nodo.

Probarlo sin navegador (con la simulación corriendo y `vision:=true`):
```bash
ros2 topic pub -r 10 /robot1/cmd_vel_entrada geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
ros2 topic echo /robot1/guardian/estado
```

## Rendimiento
- Solo procesa la imagen más nueva, hasta `hz_max` veces por segundo: si el modelo es más lento que la cámara, se
  salta imágenes en vez de atrasarse.
- `hilos_opencv` = 1: con imágenes de 640×480, repartir el trabajo entre varios hilos cuesta más de lo que ahorra.
- `camara_qos` = `auto`: elige cómo suscribirse a la cámara según cómo publique (así llegan los ~30 cuadros por
  segundo en lugar de perder la mitad).
