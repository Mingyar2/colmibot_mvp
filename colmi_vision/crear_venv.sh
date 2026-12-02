#!/bin/bash
# Crea colmi_vision/venv (ignorado por git) con lo de requirements.txt. uso: colmi_vision/crear_venv.sh
# --system-site-packages: el detector corre como nodo ROS y necesita rclpy/cv_bridge del sistema (/opt/ros/jazzy).
# --without-pip: no hace falta el paquete python3-venv; se instala con el pip3 del sistema.
set -e
cd "$(dirname "$0")"
[ -d venv ] && { echo "ya existe colmi_vision/venv (bórralo para recrearlo)"; exit 0; }
python3 -m venv --without-pip --system-site-packages venv
pip3 --python venv/bin/python install -r requirements.txt
venv/bin/python -c "import onnxruntime, cv2, numpy; print('venv OK: onnxruntime', onnxruntime.__version__, '· opencv', cv2.__version__, '· numpy', numpy.__version__)"
