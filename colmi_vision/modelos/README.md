# Modelos del detector

| Archivo | Para qué | Entrenado con |
|---|---|---|
| `yolo11n_laboratorio_v2_320.onnx` | **El del MVP** (se carga por omisión): la demo en Gazebo | imágenes de la simulación del laboratorio |
| `yolo11n_coco_416.onnx` | Para el robot real y para comparar: `entorno:=coco` | fotos reales (COCO: personas, sillas, mochilas…) |

El del laboratorio solo ha visto imágenes simuladas, así que con la cámara real puede fallar; COCO no ve bien en la
simulación, pero con la cámara real sirve de respaldo y para saber si una falla es del modelo o de la cámara.

Se ejecutan con onnxruntime (lo instala `colmi_vision/crear_venv.sh`). OpenCV 4.6, el de Ubuntu 24.04, **no** puede
cargarlos.

**Origen y licencia:** los dos son YOLO11n de Ultralytics (el de laboratorio, reentrenado por nosotros); su licencia
es **AGPL-3.0** (https://ultralytics.com/license).
