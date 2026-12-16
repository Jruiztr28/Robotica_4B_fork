#!/usr/bin/env bash
# =============================================================================
# lab5_simulacion.sh - corre TODAS las actividades del Laboratorio 05 sobre
# ROS 2 + RViz sin robot (use_hardware:=false), guarda registros y gráficas en
# resultados/rviz/ y capturas de RViz en evidencias/rviz/.
# Duración aproximada: 8 minutos. No toques el teclado mientras corre.
#   bash ~/ros2_lyrical/phantom_ws/src/RoboticaLab5/scripts/lab5_simulacion.sh
# Para el robot real usa los comandos de GUIA_EJECUCION.md (no este script).
# =============================================================================
set -o pipefail
RAIZ="$(cd "$(dirname "$0")/.." && pwd)"
WS="$(cd "$RAIZ/../.." && pwd)"
verde() { printf '\033[1;32m%s\033[0m\n' "$*"; }
rojo()  { printf '\033[1;31m%s\033[0m\n' "$*"; }
set +u
# shellcheck disable=SC1091
source /opt/ros/lyrical/setup.bash
verde "== Compilando el workspace $WS"
(cd "$WS" && colcon build --symlink-install 2>&1 | tail -3)
# shellcheck disable=SC1091
source "$WS/install/setup.bash"

verde "== Limpiando procesos y memoria compartida de ejecuciones anteriores"
pkill -f "lab5.launch.py" 2>/dev/null; pkill -f rviz2 2>/dev/null; pkill -f control_servo 2>/dev/null
pkill -f robot_state_publisher 2>/dev/null; pkill -f static_transform_publisher 2>/dev/null
sleep 1
rm -f /dev/shm/fastdds_* /dev/shm/sem.fastdds_* /dev/shm/fastrtps_* 2>/dev/null
ros2 daemon stop >/dev/null 2>&1

mkdir -p "$RAIZ/resultados/rviz"
LOG="$RAIZ/resultados/rviz/launch.log"
verde "== Lanzando el sistema (RViz se abre en una ventana aparte)"
setsid ros2 launch px100_lab5 lab5.launch.py use_hardware:=false > "$LOG" 2>&1 &
LANZ=$!
limpiar() { kill -INT -"$LANZ" 2>/dev/null; sleep 2; kill -9 -"$LANZ" 2>/dev/null; }
trap limpiar EXIT
if ! python3 "$RAIZ/scripts/esperar_joint_states.py" 40; then
    rojo "No llegó /joint_states en 40 s. Diagnóstico en $LOG"
    { echo; echo "== ros2 node list"; timeout 10 ros2 node list --no-daemon;
      echo "== ros2 topic list"; timeout 10 ros2 topic list --no-daemon; env | grep -E "^ROS|^RMW"; } >> "$LOG" 2>&1
    exit 1
fi
sleep 8   # que RViz termine de cargar el modelo

export PX100_LAB5_CAPTURA="bash '$RAIZ/scripts/capturar_rviz.sh' {nombre}"
export PX100_LAB5_RESULTADOS="$RAIZ/resultados"
CONSOLA="$RAIZ/resultados/rviz/consola.txt"
: > "$CONSOLA"
correr() {
    verde ""; verde "== ros2 run px100_lab5 $*"
    echo "\$ ros2 run px100_lab5 $*" >> "$CONSOLA"
    ros2 run px100_lab5 "$@" 2>&1 | tee -a "$CONSOLA" || rojo "  ($1 terminó con error)"
    echo >> "$CONSOLA"
}
correr articular --demo
correr movimientos simultaneo
correr movimientos comparar --config 2
correr interpolacion
correr sinusoidal
correr calibracion --verificar --no-guardar
correr cinematica_directa --actividad7
correr cinematica_inversa --pruebas
correr ensenanza --demo
for f in cuadrado triangulo circulo iniciales; do correr trazado --figura "$f"; done
correr coreografia --cuenta 0
sed -i 's/\x1b\[[0-9;]*m//g' "$CONSOLA"
verde ""
verde "== Listo"
verde "Resultados: $RAIZ/resultados/rviz   Capturas: $RAIZ/evidencias/rviz"
verde "(copia de las capturas en Documentos\\Robotica_ROS2\\lab5_evidencias)"
