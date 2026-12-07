# M9 — demo integrada del MVP

Levanta dos robots con F5, visión, coordinador y tablero V6. El guion crea objetos reales en Gazebo y usa la API
del tablero como lo haría el operador; no sustituye navegador, guardián ni coordinador con robots falsos.

```bash
cd ~/Colmi_Git/colmibot_mvp
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
bash tools/demo/demo.sh
```

Abrir **http://localhost:8080**. Cada corrida usa un `ROS_DOMAIN_ID` y una `GZ_PARTITION` propios para no mezclar
mensajes con otras simulaciones. Antes de arrancar comprueba que no haya otro Gazebo del laboratorio ni un servidor
en el puerto elegido; si el puerto está ocupado, se puede usar otro (por ejemplo, 8081).

El guion ejecuta:

1. Persona en el principal: robot1 frena, aparece alerta con foto, el operador continúa y robot1 sigue.
2. Barril en la ruta actual de robot2 (principal, S1 o S3): robot2 espera, el operador continúa y robot2 retoma su misión.
3. Ambos reciben la orden de regresar a base y deben terminar cerca de su pose inicial.

La duración de pared depende del rendimiento de Gazebo; en una máquina con poco factor de tiempo real el regreso
puede tardar varios minutos. Los límites del guion dejan margen para ese caso sin cambiar las velocidades de las pruebas.

Cada corrida crea `runs/m9/<fecha_hora>/` con `launch.log`, `guion.txt` y `resultado.json`. El resultado correcto
termina con `"m9": "PASS"`. Los archivos de `runs/` no se incluyen en git ni en la entrega.

Para cerrar automáticamente al terminar el guion:

```bash
bash tools/demo/demo.sh 8080 --cerrar
```

Para la aceptación de M9 hay que obtener **dos PASS seguidos desde `main`**, revisando que no haya `process has
died`, `sin_avance` ni módulos ausentes durante la ejecución. Los mensajes de cierre forzado no cuentan como
resultado funcional, pero deben investigarse si aparecen antes de finalizar la demo.
