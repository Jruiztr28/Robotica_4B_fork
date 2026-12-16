#!/usr/bin/env bash
# Captura la ventana de RViz (Windows + WSLg) como evidencias/rviz/<nombre>.png
# y la copia también a Documentos\Robotica_ROS2\lab5_evidencias.
#   bash scripts/capturar_rviz.sh act11_config2
set -u
NOMBRE="$1"
RAIZ="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$RAIZ/evidencias/rviz"
mkdir -p "$DEST"
command -v powershell.exe >/dev/null 2>&1 || { echo "  (sin powershell.exe: no se captura $NOMBRE)"; exit 0; }
PERFIL=$(cd /mnt/c && cmd.exe /c 'echo %USERPROFILE%' 2>/dev/null | tr -d '\r')
WIN_OUT="$(wslpath "$PERFIL")/Documents/Robotica_ROS2/lab5_evidencias"
mkdir -p "$WIN_OUT"
cp "$RAIZ/scripts/capturar_ventana.ps1" "$WIN_OUT/capturar_ventana.ps1"
SALIDA=$(cd /mnt/c && powershell.exe -NoProfile -ExecutionPolicy Bypass \
    -File "$(wslpath -w "$WIN_OUT/capturar_ventana.ps1")" -Title "RViz" \
    -Out "$(wslpath -w "$WIN_OUT")\\$NOMBRE.png" 2>&1 | tr -d '\r')
if [ -f "$WIN_OUT/$NOMBRE.png" ]; then
    # solo la vista 3D (la captura de Windows trae también lo que rodea a la ventana)
    python3 "$RAIZ/scripts/recortar_rviz.py" "$WIN_OUT/$NOMBRE.png" "$DEST/$NOMBRE.png" 2>/dev/null \
        || echo "  (no se recortó $NOMBRE: instala python3-pil)"
    echo "  [captura] $NOMBRE.png"
else
    echo "  (no se pudo capturar $NOMBRE: $SALIDA)"
fi
