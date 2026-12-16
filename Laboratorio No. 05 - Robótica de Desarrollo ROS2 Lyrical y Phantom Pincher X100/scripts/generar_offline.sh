#!/usr/bin/env bash
# Ejecuta todas las actividades en modo --offline (modelo de servo, sin ROS ni
# robot) y deja registros y gráficas de referencia en resultados/offline/.
# Usa una copia temporal de config/ para no escribir calibracion.yaml con datos
# simulados en el repositorio.
#   bash scripts/generar_offline.sh            (desde la raíz del repositorio)
set -euo pipefail
RAIZ="$(cd "$(dirname "$0")/.." && pwd)"
PKG="$RAIZ/src/px100_lab5"
TMP="$(mktemp -d)"
cp "$PKG"/config/*.yaml "$TMP"/
rm -f "$TMP/calibracion.yaml" "$TMP/limites.yaml"
export PX100_LAB5_CONFIG="$TMP" PX100_LAB5_RESULTADOS="$RAIZ/resultados" PYTHONPATH="$PKG:${PYTHONPATH:-}"
rm -rf "$RAIZ/resultados/offline"
correr() { echo; echo "=================== $* ==================="; python3 -c "import sys; from px100_lab5.$1 import main; sys.argv=['$1']+sys.argv[1:]; main()" "${@:2}" --offline || true; }
correr limites --estimar
correr calibracion --verificar
correr articular --demo
correr movimientos simultaneo
correr movimientos comparar --config 2
correr interpolacion
correr sinusoidal
correr cinematica_directa --actividad7
correr cinematica_inversa --pruebas
correr ensenanza --demo
for f in cuadrado triangulo circulo iniciales; do correr trazado --figura $f; done
correr coreografia --validar
correr coreografia
rm -rf "$TMP"
echo; echo "Listo: $RAIZ/resultados/offline"
