# Colmibot · MVP (gemelo digital)

Demo mínima del Colmibot: dos robots patrullan el laboratorio simulado, detectan
personas y obstáculos, y un operador los vigila desde un tablero web.

## Equipo

| Persona | Su parte | Paquetes / archivos |
|---|---|---|
| **Mingyar** | Repo, simulación, coordinador, driver físico y demo | `colmi_description`, `colmi_sim`, `colmi_driver`, `coordinador.py` dentro de `colmi_patrulla`, `tools/demo` |
| **Fernando** | Navegación | `colmi_patrulla` (todo menos el coordinador) |
| **Victor** | Visión y tablero | `colmi_vision`, `colmi_tablero` |

El acuerdo de comunicación entre nodos está en [`docs/TOPICOS.md`](docs/TOPICOS.md).

## Qué se muestra en la demo (~5 minutos, un solo comando)

1. Los dos robots salen de su base, recorren sus pasillos y regresan (navegación).
2. Una persona en el pasillo principal: el robot se detiene, la alerta sale con
   foto en el tablero y el operador pulsa "continuar" (visión y tablero).
3. Un barril bloquea el pasillo: el coordinador avisa y el otro robot espera
   hasta que se quita (coordinación).

Con F5 y V6 integrados, la demo M9 se ejecuta con:

```bash
bash tools/demo/demo.sh
```

El guion y la verificación de aceptación están en [tools/demo/README.md](tools/demo/README.md).

## Minidemo aparte: un robot en un salón

`colmi_demo` es una versión independiente y más simple: un robot recorre 3.5 m, registra objetos
confirmados con foto y frena por distancia o TOF frontal. No usa la patrulla, el coordinador ni el tablero.

```bash
ros2 launch colmi_demo demo_salon_sim.launch.py \
  python_yolo:=$PWD/colmi_vision/venv/bin/python directorio_salida:=$PWD/runs/demo_salon
```

La ejecución y la preparación todavía pendiente del robot físico están en
[colmi_demo/README.md](colmi_demo/README.md).
