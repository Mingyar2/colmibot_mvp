# M10 — empaquetado y entrega del MVP simulado

El ZIP se genera con `git archive`: contiene exactamente los archivos versionados en la referencia elegida, sin
`build/`, `install/`, `log/`, `runs/`, `venv/` ni caches. Los modelos ONNX necesarios sí quedan incluidos. El entorno
de Python de YOLO se vuelve a crear en la máquina destino con `colmi_vision/crear_venv.sh`.

## Antes de etiquetar

- [ ] F6–F7 y V7 integrados en `main`; #14 revisada e integrada.
- [ ] M9 integrado en `main` y dos `PASS` seguidos con sus carpetas de evidencia.
- [ ] `colcon build` y `python3 -m flake8 <paquetes>` limpios.
- [ ] Pruebas de `colmi_patrulla`, `colmi_sim` y demás paquetes con suites pasando.
- [ ] `git status` limpio. No se incluye D1 ni el robot físico en esta aceptación.

Solo después de completar esa lista:

```bash
git tag -a mvp -m "Colmibot MVP simulado: demo integrada"
git push origin mvp
bash tools/entrega/empaquetar.sh mvp
```

La última orden crea `entrega/colmibot_mvp_mvp.zip` y su archivo `.sha256`. Para probar el mecanismo sin crear la
etiqueta se puede usar otra referencia, por ejemplo `HEAD`:

```bash
bash tools/entrega/empaquetar.sh HEAD /tmp/colmibot_entrega
```

## Verificación en otra carpeta o máquina

Descomprimir el ZIP y ejecutar desde la carpeta `colmibot_mvp` resultante:

```bash
source /opt/ros/jazzy/setup.bash
colmi_vision/crear_venv.sh
colcon build
source install/setup.bash
bash tools/demo/demo.sh
```

La entrega se acepta cuando la demo vuelve a terminar con `M9 PASS` desde ese contenido descomprimido. Las corridas
y el nuevo `venv` quedan fuera del ZIP; no se deben volver a agregar al comprimir.
