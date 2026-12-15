#!/usr/bin/env bash
# =============================================================================
# capturar_evidencias.sh - Laboratorio 04 (ROS 2 Lyrical + turtlesim)
#
# Ejecuta los comandos de inspeccion de la arquitectura que pide la guia,
# guarda cada salida en evidencias/consola/*.txt y las inserta en el README.md
# (entre los marcadores <!-- BEGIN nombre --> y <!-- END nombre -->).
#
# Uso (con turtlesim, turtle_follower y move_turtle CORRIENDO):
#     bash scripts/capturar_evidencias.sh
# =============================================================================
# (sin "set -u": los setup.bash de ROS usan variables no definidas)

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$REPO_DIR/evidencias/consola"
mkdir -p "$OUT"

# Cargar ROS 2 si la terminal aun no lo tiene
if ! command -v ros2 >/dev/null 2>&1; then
    # shellcheck disable=SC1091
    source /opt/ros/lyrical/setup.bash
fi
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$HOME/ros2_ws/install/setup.bash"
fi

if ! ros2 node list 2>/dev/null | grep -q turtlesim; then
    echo "ERROR: no encuentro el nodo /turtlesim."
    echo "Primero ejecute en otras terminales:"
    echo "  ros2 launch my_turtle_controller lab4.launch.py"
    echo "  ros2 run my_turtle_controller move_turtle"
    exit 1
fi

# run <archivo> <comando...> : guarda "$ comando" + salida
run() {
    local name="$1"; shift
    local file="$OUT/$name.txt"
    echo "\$ $*" > "$file"
    "$@" 2>&1 | sed 's/\x1b\[[0-9;]*m//g' >> "$file"
    echo "  -> evidencias/consola/$name.txt"
}

echo "Capturando salidas de consola..."
run 01_node_list        ros2 node list
run 02_topic_list       ros2 topic list
run 02b_topic_list_t    ros2 topic list -t
# topic echo es continuo: se toman ~2 s y se recortan las primeras 36 lineas
{
    echo "\$ ros2 topic echo /turtle1/pose"
    timeout 2 ros2 topic echo /turtle1/pose 2>&1 | sed 's/\x1b\[[0-9;]*m//g' | head -n 36
    echo "... (salida recortada, el topico publica ~62 mensajes por segundo)"
} > "$OUT/03_topic_echo_pose.txt"
echo "  -> evidencias/consola/03_topic_echo_pose.txt"
run 04_topic_info       ros2 topic info /turtle1/cmd_vel
run 04b_topic_info_v    ros2 topic info /turtle1/cmd_vel --verbose
run 05_service_list     ros2 service list
run 05b_service_list_t  ros2 service list -t
run 06_node_info_controller ros2 node info /turtle_controller
run 06b_node_info_follower  ros2 node info /turtle_follower

# Insertar las salidas en el README.md
python3 - "$REPO_DIR/README.md" "$OUT" <<'PY'
import os
import re
import sys

readme, out = sys.argv[1], sys.argv[2]
text = open(readme, encoding='utf-8').read()
count = 0
for name in sorted(os.listdir(out)):
    if not name.endswith('.txt'):
        continue
    key = name[:-4]
    content = open(os.path.join(out, name), encoding='utf-8').read().rstrip()
    block = '<!-- BEGIN %s -->\n```text\n%s\n```\n<!-- END %s -->' % (key, content, key)
    pattern = re.compile(r'<!-- BEGIN %s -->.*?<!-- END %s -->' % (re.escape(key), re.escape(key)),
                         re.S)
    text, n = pattern.subn(lambda m: block, text)
    count += n
open(readme, 'w', encoding='utf-8').write(text)
print('README.md actualizado: %d bloques de consola insertados.' % count)
PY

if [ -z "${LAB4_AUTO:-}" ]; then
    echo
    echo "Listo. Falta la captura de rqt_graph: ejecute  rqt_graph  y guarde la"
    echo "imagen como evidencias/08_rqt_graph.png"
fi
