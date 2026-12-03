#!/bin/bash
# Crea colmi_vision/venv (ignorado por git) con lo de requirements.txt. uso: colmi_vision/crear_venv.sh
# --system-site-packages: el detector corre como nodo ROS y necesita rclpy/cv_bridge del sistema (/opt/ros/jazzy).
# --without-pip: no hace falta el paquete python3-venv; se instala con el pip3 del sistema.
# Si venv ya existe pero está incompleto (p. ej. falló una instalación), lo completa.
set -e
cd "$(dirname "$0")"
[ -z "$ROS_DISTRO" ] && source /opt/ros/jazzy/setup.bash

# Todo lo que usa el detector, desde el mismo python, incluida una conversión de imagen con cv_bridge.
verificar() {
    venv/bin/python - <<'EOF'
import cv2, numpy, onnxruntime, rclpy  # noqa: F401
from cv_bridge import CvBridge
b = CvBridge()
img = b.imgmsg_to_cv2(b.cv2_to_imgmsg(numpy.zeros((480, 640, 3), numpy.uint8), 'bgr8'), 'bgr8')
assert img.shape == (480, 640, 3)
print('venv OK: onnxruntime', onnxruntime.__version__, '· opencv', cv2.__version__, '· numpy', numpy.__version__,
      '· rclpy y cv_bridge')
EOF
}

if [ -d venv ] && verificar 2>/dev/null; then
    exit 0
fi
[ -d venv ] && echo "colmi_vision/venv está incompleto: se completa la instalación"
python3 -m venv --without-pip --system-site-packages venv
pip3 --python venv/bin/python install -r requirements.txt
verificar || { echo "ERROR: el venv sigue sin funcionar; bórralo (rm -rf colmi_vision/venv) y vuelve a correr"; exit 1; }
