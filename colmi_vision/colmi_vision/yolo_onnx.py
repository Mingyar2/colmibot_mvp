"""
Inferencia YOLO (formato de salida de Ultralytics YOLOv8/YOLO11 exportado a ONNX) SIN ROS.

Motor:
  - onnxruntime si esta instalado (rapido, mismo motor en la PC y en la Raspberry Pi 5)
  - si no, cv2.dnn (viene con OpenCV; mas lento y depende de la version de OpenCV)

Salida del modelo: (1, 4 + n_clases, n_anclas) -> [cx, cy, w, h, score_clase_0, ..., score_clase_n] por ancla,
en pixeles de la imagen de entrada (imgsz x imgsz). No trae "objectness": el score es el de la clase.
"""
import cv2
import numpy as np

# Nombres COCO (orden de Ultralytics). Se usan si el modelo no trae sus propios nombres en metadata.
COCO = ['person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck', 'boat', 'traffic light',
        'fire hydrant', 'stop sign', 'parking meter', 'bench', 'bird', 'cat', 'dog', 'horse', 'sheep', 'cow',
        'elephant', 'bear', 'zebra', 'giraffe', 'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
        'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat', 'baseball glove', 'skateboard', 'surfboard',
        'tennis racket', 'bottle', 'wine glass', 'cup', 'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple',
        'sandwich', 'orange', 'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
        'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse', 'remote', 'keyboard',
        'cell phone', 'microwave', 'oven', 'toaster', 'sink', 'refrigerator', 'book', 'clock', 'vase',
        'scissors', 'teddy bear', 'hair drier', 'toothbrush']


class YoloOnnx:

    def __init__(self, ruta, hilos=2, motor='auto'):
        self.motor = None
        self.nombres = None
        if motor in ('auto', 'onnxruntime'):
            try:
                import onnxruntime as ort
                opciones = ort.SessionOptions()
                opciones.intra_op_num_threads = hilos
                opciones.inter_op_num_threads = 1
                self.sesion = ort.InferenceSession(ruta, opciones, providers=['CPUExecutionProvider'])
                entrada = self.sesion.get_inputs()[0]
                self.nombre_entrada = entrada.name
                self.imgsz = int(entrada.shape[2])
                meta = self.sesion.get_modelmeta().custom_metadata_map
                if 'names' in meta:          # Ultralytics guarda "{0: 'person', 1: ...}"
                    import ast
                    d = ast.literal_eval(meta['names'])
                    self.nombres = [d[i] for i in sorted(d)]
                self.motor = 'onnxruntime'
            except ImportError:
                if motor == 'onnxruntime':
                    raise
        if self.motor is None:
            try:
                self.red = cv2.dnn.readNetFromONNX(ruta)
            except cv2.error as e:
                # p. ej. OpenCV 4.6 (apt de Ubuntu 24.04) no soporta la capa de atencion de YOLO11
                raise RuntimeError(
                    f'onnxruntime no esta instalado y OpenCV {cv2.__version__} no puede cargar {ruta}. '
                    'Instala onnxruntime (pip install onnxruntime) o lanza con python:=<python con onnxruntime>.'
                ) from e
            self.imgsz = None                # se toma del parametro imgsz al inferir
            self.motor = 'opencv'
        if self.nombres is None:
            self.nombres = COCO

    def preparar(self, bgr, imgsz):
        """Letterbox: escala manteniendo proporcion y rellena con gris a imgsz x imgsz."""
        h, w = bgr.shape[:2]
        r = min(imgsz / h, imgsz / w)
        nh, nw = round(h * r), round(w * r)
        dy, dx = (imgsz - nh) // 2, (imgsz - nw) // 2
        lienzo = np.full((imgsz, imgsz, 3), 114, np.uint8)
        lienzo[dy:dy + nh, dx:dx + nw] = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        blob = cv2.dnn.blobFromImage(lienzo, 1 / 255.0, swapRB=True)   # NCHW float32 RGB
        return blob, r, dx, dy

    def inferir(self, bgr, conf=0.35, iou=0.45, imgsz=416, clases=None):
        """Devuelve lista de (nombre, score, x, y, w, h) en pixeles de la imagen original."""
        imgsz = self.imgsz or imgsz
        blob, r, dx, dy = self.preparar(bgr, imgsz)
        if self.motor == 'onnxruntime':
            salida = self.sesion.run(None, {self.nombre_entrada: blob})[0]
        else:
            self.red.setInput(blob)
            salida = self.red.forward()
        p = salida[0].T                                   # (n_anclas, 4 + n_clases)
        scores = p[:, 4:]
        cls = scores.argmax(1)
        sc = scores[np.arange(len(cls)), cls]
        ok = sc >= conf
        if clases is not None:
            ok &= np.isin(cls, clases)
        p, cls, sc = p[ok], cls[ok], sc[ok]
        if not len(sc):
            return []
        cx, cy, bw, bh = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
        x = (cx - bw / 2 - dx) / r
        y = (cy - bh / 2 - dy) / r
        cajas = np.stack([x, y, bw / r, bh / r], 1)
        # NMS por clase: se desplaza cada clase para que cajas de clases distintas no se supriman entre si
        desplazadas = cajas.copy()
        desplazadas[:, :2] += cls[:, None] * 4096
        idx = cv2.dnn.NMSBoxes(desplazadas.tolist(), sc.tolist(), conf, iou)
        idx = np.array(idx).reshape(-1)
        H, W = bgr.shape[:2]
        res = []
        for i in idx:
            x0, y0, w0, h0 = cajas[i]
            x1, y1 = max(0.0, x0), max(0.0, y0)
            x2, y2 = min(W - 1.0, x0 + w0), min(H - 1.0, y0 + h0)
            res.append((self.nombres[cls[i]], float(sc[i]), int(x1), int(y1), int(x2 - x1), int(y2 - y1)))
        return res
