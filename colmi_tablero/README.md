# colmi_tablero — la página del operador

Dueño: **Victor**. Contrato de tópicos: [docs/TOPICOS.md](../docs/TOPICOS.md).

Trae el servidor `tablero_web`, que corre en la PC del operador y hace de puente entre ROS y la página, y la
página (`web/`): la planta del laboratorio con el estado de los pasillos y los robots, las alertas con su foto, el
video de robot1, la bitácora y los botones iniciar, a la base y detener. Cada alerta activa tiene su botón para
descartarla ("Ya se quitó: continuar" si el robot está detenido). Si el servidor rechaza una orden, la página lo avisa.

| Nodo | Escucha | Publica |
|---|---|---|
| `tablero_web` | `/tablero/estado`, `/robot1/vision/yolo_debug` (o `camera/image_raw` si el detector no corre) | `/tablero/orden` |

## Qué sirve (http://<ip>:8080)

| Ruta | Qué es |
|---|---|
| `GET /` | la página (`web/index.html`, con `tablero.js`, `tablero.css` y `comun.js`) |
| `GET /mapa` | el plano del laboratorio y sus rutas (de `<lugar>_rutas.yaml`), para dibujar el mapa |
| `GET /eventos` | el `/tablero/estado` del coordinador en vivo, hasta 4 veces por segundo |
| `GET /video` | el video de la cámara de robot1, solo mientras alguien lo ve |
| `GET /fotos/<nombre>.jpg` | la foto de una alerta (las guarda el coordinador en `~/.ros/colmi_tablero/fotos`) |
| `POST /api/orden` | un botón de la página: lo publica en `/tablero/orden`. Solo acepta `iniciar`, `detener`, `base` y `descartar` (este con `id` numérico, p. ej. `{"tipo": "descartar", "id": 3}`); lo demás responde 400 |

## Cómo correrlo

Lo arranca `central.launch.py` junto con el coordinador. Solo, desde la raíz del repo:
```bash
ros2 run colmi_tablero tablero_web --ros-args -p rutas:=$PWD/colmi_sim/worlds/laboratorio_rutas.yaml
curl -X POST localhost:8080/api/orden -d '{"tipo": "iniciar"}'     # sale en /tablero/orden
```
y abrir http://localhost:8080 en el navegador.

## Qué se quitó del tablero completo

Sin elegir robot (el video es siempre de robot1), sin el mando Xbox, sin la ventana de grabar recorridos y sin la
señal WiFi.
