# Tabla de tópicos — el acuerdo entre los tres

Los nodos no se llaman entre sí: se hablan por **tópicos** de ROS (mensajes con
nombre). Esta tabla es el contrato: si cada quien respeta nombres y quién
publica/quien escucha, las tres partes encajan al unirlas sin reescribir nada.

**Reglas:**

- Si alguien necesita cambiar un tópico, lo avisa al equipo y **se cambia aquí primero**.
- `<robot>` es `robot1` o `robot2`. Papeles fijos en el MVP: robot1 = pasillo
  principal, robot2 = pasillos secundarios.

| Tópico | Publica | Escucha | Para qué |
|---|---|---|---|
| `/<robot>/nav/orden` | coordinador (Mingyar) | navegador (Fernando) | a dónde ir, pausa, reanudar, detener |
| `/<robot>/nav/estado` | navegador (Fernando) | coordinador (Mingyar) | dónde va el robot y si llegó |
| `/<robot>/guardian/estado` | guardián (Victor) | coordinador (Mingyar) | si el robot está frenado y por qué |
| `/<robot>/vision/objetos` | detector (Victor) | guardián (Victor), coordinador (Mingyar) | qué ve la cámara (JSON; `distancia_m` es cota superior cuando `pie_visible=false`) |
| `/<robot>/camera/image_raw` | cámara (Gazebo o `usb_cam`) | detector, localizador, coordinador y tablero | imagen cruda; el coordinador la usa como respaldo para la foto de una alerta |
| `/<robot>/vision/yolo_debug` | detector (Victor) | coordinador (Mingyar), tablero (Victor) | imagen con recuadros; foto preferida de alertas y video de robot1 |
| velocidades: navegador → guardián → robot | navegador (Fernando) | guardián (Victor) | el guardián deja pasar o frena |
| `/tablero/estado` | coordinador (Mingyar) | tablero (Victor) | lo que se dibuja en la página |
| `/tablero/orden` | tablero (Victor) | coordinador (Mingyar) | botones del operador |
| `/<robot>/cmd_vel_manual` | tablero (Victor) | navegador | velocidad del teclado, solo con el control tomado |

Órdenes del tablero que entran en el MVP: `iniciar`, `detener`, `base`,
`descartar` (el botón "continuar" del operador), `tomar_control` y `devolver_control`.

---

> **Estado:** propuesta inicial del equipo. La tabla se considera
> **activa** cuando los tres la confirmen "de acuerdo".
> Nadie programa contra esta tabla antes de eso.
