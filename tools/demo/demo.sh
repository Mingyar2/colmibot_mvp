#!/usr/bin/env bash
# Uso: bash tools/demo/demo.sh [puerto] [--cerrar]
set -eo pipefail
cd "$(dirname "$0")/../.."
PUERTO=${1:-8080}
CERRAR=${2:-}
if pgrep -f '^gz sim .*laboratorio.sdf' >/dev/null; then
    echo "Ya hay un Gazebo del laboratorio activo; cierralo antes de ejecutar M9"
    exit 1
fi
if ! python3 -c "import socket; s=socket.socket(); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); s.bind(('0.0.0.0', $PUERTO)); s.close()" 2>/dev/null; then
    echo "El puerto $PUERTO ya esta ocupado; usa otro, por ejemplo: bash tools/demo/demo.sh 8081 --cerrar"
    exit 1
fi
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((30 + $$ % 200))}
export GZ_PARTITION=${GZ_PARTITION:-colmibot_m9_$$}
source /opt/ros/jazzy/setup.bash
if [ ! -f install/setup.bash ]; then
    echo "Falta install/setup.bash: ejecuta colcon build antes de la demo"
    exit 1
fi
source install/setup.bash
if [ ! -x colmi_vision/venv/bin/python ]; then
    echo "Falta el entorno YOLO: ejecuta colmi_vision/crear_venv.sh"
    exit 1
fi
SALIDA="runs/m9/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SALIDA"
setsid ros2 launch colmi_sim sim_2robots.launch.py demo:=true v_max:=0.40 \
    python_yolo:="$PWD/colmi_vision/venv/bin/python" puerto_web:="$PUERTO" >"$SALIDA/launch.log" 2>&1 &
LP=$!
cleanup() {
    set +e
    if kill -0 "$LP" 2>/dev/null; then
        kill -INT -- "-$LP" 2>/dev/null
        for _ in $(seq 1 20); do
            kill -0 "$LP" 2>/dev/null || break
            sleep 0.5
        done
        if kill -0 "$LP" 2>/dev/null; then
            kill -TERM -- "-$LP" 2>/dev/null
        fi
        wait "$LP" 2>/dev/null
    fi
}
trap cleanup EXIT INT TERM
echo "Arrancando M9; bitacora: $SALIDA; tablero: http://localhost:$PUERTO"
LISTO=0
for _ in $(seq 1 90); do
    if python3 -c "import urllib.request; urllib.request.urlopen('http://localhost:$PUERTO/', timeout=1).read(128)" \
        2>/dev/null; then
        LISTO=1
        break
    fi
    if ! kill -0 "$LP" 2>/dev/null; then
        echo "El launch termino antes de abrir el tablero; revisa $SALIDA/launch.log"
        exit 1
    fi
    sleep 1
done
if [ "$LISTO" != 1 ]; then
    echo "Tiempo agotado esperando el tablero; revisa $SALIDA/launch.log"
    exit 1
fi
ros2 run colmi_sim demo_guion --puerto "$PUERTO" --salida "$SALIDA"
if [ "$CERRAR" != "--cerrar" ]; then
    echo "M9 termino; la simulacion sigue abierta para presentar. Ctrl+C para cerrar."
    wait "$LP"
fi
