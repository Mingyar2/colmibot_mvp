#!/usr/bin/env bash
# Uso: bash tools/entrega/empaquetar.sh [ref] [directorio_salida]
set -eo pipefail
cd "$(dirname "$0")/../.."
REF=${1:-mvp}
SALIDA=${2:-entrega}
if ! git rev-parse --verify --quiet "$REF^{commit}" >/dev/null; then
    echo "La referencia '$REF' no existe. Crea la etiqueta mvp solo despues de la aceptacion final."
    exit 1
fi
if [ -n "$(git status --porcelain)" ]; then
    echo "Hay cambios sin commit: el ZIP saldria del commit, no de esos archivos. Revisa git status."
    exit 1
fi
mkdir -p "$SALIDA"
NOMBRE=${REF//\//_}
ZIP="$SALIDA/colmibot_mvp_${NOMBRE}.zip"
git archive --format=zip --prefix=colmibot_mvp/ --output="$ZIP" "$REF"
python3 - "$ZIP" <<'PY'
from pathlib import Path
import hashlib
import sys
import zipfile

archivo = Path(sys.argv[1])
with zipfile.ZipFile(archivo) as zf:
    malo = zf.testzip()
    if malo:
        raise SystemExit(f'Archivo corrupto dentro del ZIP: {malo}')
    nombres = zf.namelist()
    prohibidos = [n for n in nombres if any(parte in n for parte in (
        '/build/', '/install/', '/log/', '/runs/', '/venv/', '__pycache__'))]
    if prohibidos:
        raise SystemExit(f'El ZIP contiene artefactos locales: {prohibidos[:3]}')
    requeridos = ['colmibot_mvp/colmi_vision/modelos/yolo11n_laboratorio_v2_320.onnx',
                  'colmibot_mvp/colmi_vision/crear_venv.sh']
    faltantes = [n for n in requeridos if n not in nombres]
    if faltantes:
        raise SystemExit(f'Faltan archivos necesarios para la simulacion: {faltantes}')
digest = hashlib.sha256(archivo.read_bytes()).hexdigest()
archivo.with_suffix(archivo.suffix + '.sha256').write_text(f'{digest}  {archivo.name}\n')
print(f'ZIP verificado: {archivo} ({len(nombres)} archivos)')
print(f'SHA-256: {digest}')
PY
