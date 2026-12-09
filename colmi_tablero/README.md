# colmi_tablero — la página del operador

Dueño: **Victor**. Contrato de tópicos: [docs/TOPICOS.md](../docs/TOPICOS.md).

Trae el servidor `tablero_web`, que corre en la PC del operador y hace de puente entre ROS y la página, y la
página (`web/`): la planta del laboratorio con el estado de los pasillos y los robots, las alertas con su foto, el
video del robot elegido, la bitácora y los botones iniciar, a la base y detener. Cada alerta activa tiene su botón para
descartarla ("Ya se quitó: continuar" si el robot está detenido). Si el servidor rechaza una orden, la página lo avisa.

**Control manual.** Cada tarjeta de robot tiene "Tomar control" / "Devolver control". Solo un robot a la vez: tomar
otro devuelve el anterior a automático, y el video cambia a la cámara del que se maneja (un clic en la tarjeta
de un robot muestra su cámara sin tomar el control). Se maneja con flechas o WASD
mientras la pestaña tiene el foco. Si dejan de llegar comandos, el robot se para solo a los 0.5 s. El guardián sigue
frenando ante obstáculos (con `vision:=true`).

| Nodo | Escucha | Publica |
|---|---|---|
| `tablero_web` | `/tablero/estado`, `/<robot>/vision/yolo_debug` del robot elegido (o `camera/image_raw` si el detector no corre) | `/tablero/orden`, `/<robot>/cmd_vel_manual` |

## Qué sirve (http://<ip>:8080)

| Ruta | Qué es |
|---|---|
| `GET /` | la página (`web/index.html`, con `tablero.js`, `tablero.css` y `comun.js`) |
| `GET /mapa` | el plano del laboratorio y sus rutas (de `<lugar>_rutas.yaml`), para dibujar el mapa |
| `GET /eventos` | el `/tablero/estado` del coordinador en vivo, hasta 4 veces por segundo |
| `GET /video` | el video de la cámara del robot elegido (robot1 al empezar), solo mientras alguien lo ve |
| `GET /fotos/<nombre>.jpg` | la foto de una alerta (las guarda el coordinador en `~/.ros/colmi_tablero/fotos`) |
| `POST /api/orden` | un botón de la página: lo publica en `/tablero/orden`. Solo acepta `iniciar`, `detener`, `base`, `descartar` (este con `id` numérico, p. ej. `{"tipo": "descartar", "id": 3}`), `tomar_control` y `devolver_control` (con `robot`); lo demás responde 400 |
| `POST /api/camara` | `{"robot": "robot2"}`: de qué robot es el video (un clic en su tarjeta); no toma el control |
| `POST /api/mando` | `{"v": m/s, "w": rad/s}` al robot con el control tomado; sin control responde 409 |

## Cómo correrlo

Lo arranca `central.launch.py` junto con el coordinador. Solo, desde la raíz del repo:
```bash
ros2 run colmi_tablero tablero_web --ros-args -p rutas:=$PWD/colmi_sim/worlds/laboratorio_rutas.yaml
curl -X POST localhost:8080/api/orden -d '{"tipo": "iniciar"}'     # sale en /tablero/orden
```
y abrir http://localhost:8080 en el navegador.

## Qué se quitó del tablero completo

Sin el mando Xbox, sin la ventana de grabar recorridos y sin la señal WiFi.
