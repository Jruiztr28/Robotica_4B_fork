#!/usr/bin/env bash
# =============================================================================
# instalar_lab5_wsl.sh - Laboratorio 05 (PhantomX Pincher X100, ROS 2 Lyrical)
# Requiere Ubuntu 26.04 con ROS 2 Lyrical ya instalado (Laboratorio 04).
#   1. Instala las dependencias del robot (DYNAMIXEL SDK, xacro, RViz, ...).
#   2. Clona (o actualiza) este repositorio en ~/ros2_lyrical/phantom_ws/src.
#   3. Compila con colcon --symlink-install y agrega el workspace al .bashrc.
#   4. Corre las pruebas de cinemática y verifica que los paquetes existan.
# Uso:  bash instalar_lab5_wsl.sh
# =============================================================================
set -eo pipefail
REPO_URL="${REPO_URL:-https://github.com/Jruiztr28/RoboticaLab5.git}"
WS="$HOME/ros2_lyrical/phantom_ws"
verde() { printf '\033[1;32m%s\033[0m\n' "$*"; }
rojo()  { printf '\033[1;31m%s\033[0m\n' "$*"; }

[ -f /opt/ros/lyrical/setup.bash ] || { rojo "No está ROS 2 Lyrical (/opt/ros/lyrical). Instálalo primero."; exit 1; }

verde "[1/4] Dependencias (pide la contraseña de Ubuntu una vez)"
sudo apt-get update -qq
sudo apt-get install -y \
    ros-lyrical-dynamixel-sdk ros-lyrical-xacro ros-lyrical-robot-state-publisher \
    ros-lyrical-joint-state-publisher ros-lyrical-joint-state-publisher-gui \
    ros-lyrical-rviz2 ros-lyrical-tf2-ros ros-lyrical-tf2-tools liburdfdom-tools \
    python3-tk python3-serial python3-numpy python3-yaml python3-matplotlib python3-pil python3-pytest \
    ffmpeg git git-lfs

verde "[2/4] Repositorio en $WS/src/RoboticaLab5"
mkdir -p "$WS/src"
if [ -d "$WS/src/RoboticaLab5/.git" ]; then
    git -C "$WS/src/RoboticaLab5" pull --ff-only
else
    git clone "$REPO_URL" "$WS/src/RoboticaLab5"
fi
# Modelo oficial del KIT (PhantomX Pincher con pinza, canastilla y canecas) que usa RViz.
# Se clona fuera del workspace y se copia solo phantomx_pincher_description: el KIT trae su
# propio pincher_control, que chocaría con el del curso.
KIT=$HOME/KIT_Phantom_X_Pincher_ROS2
if [ ! -d "$KIT/.git" ]; then
    git lfs install >/dev/null 2>&1 || true
    git clone --depth 1 https://github.com/labsir-un/KIT_Phantom_X_Pincher_ROS2 "$KIT"
fi
git -C "$KIT" lfs pull >/dev/null 2>&1 || true
mkdir -p "$WS/src/kit" && cp -r "$KIT/phantom_ws/src/phantomx_pincher_description" "$WS/src/kit/"

verde "[3/4] Compilación"
set +u
# shellcheck disable=SC1091
source /opt/ros/lyrical/setup.bash
cd "$WS"
rosdep install -y -r -i --from-paths src --rosdistro lyrical >/dev/null 2>&1 || true
colcon build --symlink-install
LINEA="source $WS/install/setup.bash"
grep -qxF "$LINEA" "$HOME/.bashrc" || echo "$LINEA" >> "$HOME/.bashrc"
# shellcheck disable=SC1091
source "$WS/install/setup.bash"

verde "[4/4] Verificación"
for p in pincher_control pincher_description px100_lab5; do
    if ros2 pkg prefix "$p" >/dev/null 2>&1; then echo "  OK  $p"; else rojo "  FALTA $p"; fi
done
python3 -m pytest -q "$WS/src/RoboticaLab5/src/px100_lab5/test" || rojo "Fallaron pruebas"
verde "Listo. Abre una terminal nueva (o: source ~/.bashrc) y sigue GUIA_EJECUCION.md"
