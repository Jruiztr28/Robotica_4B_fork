#!/usr/bin/env bash
# =============================================================================
# lab4_completo.sh - Laboratorio 04 (ROS 2 Lyrical + turtlesim) en WSL2
#
# Ejecuta TODO el laboratorio de forma automatica y guarda las evidencias:
#   1. Compila el paquete.
#   2. Abre turtlesim + nodo seguidor (lab4.launch.py).
#   3. Ejecuta move_turtle en modo demostracion (demo:=true): recorre las
#      flechas, s, t, r, p, a, q, w y las letras J D R T C G S usando la misma
#      funcion handle_key() que el teclado.
#   4. En cada checkpoint toma una captura PNG de la ventana de turtlesim
#      (con PowerShell de Windows, via interop de WSL).
#   5. Corre scripts/capturar_evidencias.sh (ros2 node/topic/service ...),
#      captura la terminal y abre rqt_graph para capturarlo.
#   6. Copia todo a evidencias/ y a Documentos\Robotica_ROS2\lab4_evidencias.
#
# Uso (en Ubuntu/WSL):
#   cd ~/ros2_ws/src/RoboticaLab4 && git pull && bash scripts/lab4_completo.sh
#
# Mientras corre (~3-4 min) no uses el computador: las capturas toman lo que
# esta en pantalla.
# =============================================================================

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$HOME/ros2_ws"
DEMO_DIR=/tmp/lab4_demo
EVID_DIR="$REPO_DIR/evidencias"
TITULO_TERMINAL="Lab4 - Evidencias"
PIDS=()

azul()  { printf '\n\033[1;34m==> %s\033[0m\n' "$*"; }
verde() { printf '\033[1;32m    %s\033[0m\n' "$*"; }
rojo()  { printf '\033[1;31m    %s\033[0m\n' "$*"; }

limpiar() {
    for p in "${PIDS[@]}"; do kill -- -"$p" 2>/dev/null || kill "$p" 2>/dev/null; done
    pkill -f turtlesim_node 2>/dev/null
    pkill -f 'my_turtle_controller/move_turtle' 2>/dev/null
    pkill -f 'my_turtle_controller/turtle_follower' 2>/dev/null
    pkill -f rqt_graph 2>/dev/null
}
trap 'limpiar; exit 130' INT TERM

printf '\033]0;%s\007' "$TITULO_TERMINAL"

# ---------------------------------------------------------------------------
azul "Preparando"
# Carpeta de Windows para las capturas (Documentos\Robotica_ROS2\lab4_evidencias)
WIN_PROFILE_W=$(cd /mnt/c 2>/dev/null && cmd.exe /c 'echo %USERPROFILE%' 2>/dev/null | tr -d '\r')
if [ -n "$WIN_PROFILE_W" ] && command -v powershell.exe >/dev/null 2>&1; then
    WIN_OUT="$(wslpath "$WIN_PROFILE_W")/Documents/Robotica_ROS2/lab4_evidencias"
    mkdir -p "$WIN_OUT/consola"
    cp "$REPO_DIR/scripts/capturar_ventana.ps1" "$WIN_OUT/capturar_ventana.ps1"
    PS1_W="$(wslpath -w "$WIN_OUT/capturar_ventana.ps1")"
    verde "Capturas en: $(wslpath -w "$WIN_OUT")"
else
    WIN_OUT=""
    rojo "No hay interop con Windows: las capturas PNG se tomaran a mano (Win+Shift+S)."
fi

capturar() {  # $1 = nombre del archivo sin .png; resto = -Title/-Class/-Maximize
    local nombre="$1"; shift
    if [ -z "$WIN_OUT" ]; then
        rojo "Toma ahora la captura '$nombre' con Win+Shift+S (tienes 15 s)"; sleep 15; return
    fi
    rm -f "$WIN_OUT/$nombre.png"
    local salida
    salida=$(cd /mnt/c && powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$PS1_W" \
        "$@" -Out "$(wslpath -w "$WIN_OUT")\\$nombre.png" 2>&1 | tr -d '\r')
    if [ -f "$WIN_OUT/$nombre.png" ]; then
        verde "Captura $nombre.png lista  ($salida)"
    else
        rojo "Fallo la captura $nombre: $salida"
    fi
}

MODO=completo
[ "${1:-}" = "--arquitectura" ] && MODO=arquitectura

# shellcheck disable=SC1091
source /opt/ros/lyrical/setup.bash
limpiar
# Archivos de memoria compartida de Fast DDS que quedan de ejecuciones
# anteriores (en WSL producen el aviso "RTPS_TRANSPORT_SHM Error").
pkill -9 -f rqt_gui 2>/dev/null
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* /dev/shm/fastdds_* /dev/shm/sem.fastdds_* 2>/dev/null
rm -rf "$DEMO_DIR"; mkdir -p "$DEMO_DIR"

azul "Compilando my_turtle_controller"
(cd "$WS_DIR" && colcon build --symlink-install --packages-select my_turtle_controller) \
    || { rojo "Fallo la compilacion"; exit 1; }
# shellcheck disable=SC1091
source "$WS_DIR/install/setup.bash"

ros2 daemon stop >/dev/null 2>&1; ros2 daemon start >/dev/null 2>&1

# ---------------------------------------------------------------------------
azul "Abriendo turtlesim + seguidor (lab4.launch.py)"
setsid ros2 launch my_turtle_controller lab4.launch.py > "$DEMO_DIR/launch.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 1 60); do
    ros2 node list 2>/dev/null | grep -q '^/turtlesim$' && break
    sleep 0.5
done
ros2 node list 2>/dev/null | grep -q '^/turtlesim$' || { rojo "turtlesim no arranco (ver $DEMO_DIR/launch.log)"; limpiar; exit 1; }
verde "turtlesim y turtle_follower corriendo"
sleep 2

azul "Iniciando move_turtle en modo demostracion"
setsid ros2 run my_turtle_controller move_turtle --ros-args -p demo:=true -p demo_dir:="$DEMO_DIR" \
    -p demo_mode:="$MODO" \
    < /dev/null > "$DEMO_DIR/move_turtle.log" 2>&1 &
MT_PID=$!
PIDS+=($MT_PID)
tail -n +1 -f "$DEMO_DIR/move_turtle.log" | grep --line-buffered -E 'DEMO|CHECKPOINT|Letra|Figura|ERROR|WARN' &
TAIL_PID=$!

# ---------------------------------------------------------------------------
ULTIMO=""
FIN=0
for _ in $(seq 1 1800); do          # maximo ~15 min
    if [ -f "$DEMO_DIR/checkpoint" ]; then
        read -r CP < "$DEMO_DIR/checkpoint"
        if [ -n "$CP" ] && [ "$CP" != "$ULTIMO" ]; then
            ULTIMO="$CP"
            case "$CP" in
                consola)
                    kill "$TAIL_PID" 2>/dev/null
                    azul "Salidas de consola (ros2 node/topic/service)"
                    LAB4_AUTO=1 bash "$REPO_DIR/scripts/capturar_evidencias.sh" | sed 's/^/    /'
                    clear
                    printf '\033]0;%s\007' "$TITULO_TERMINAL"
                    for f in 01_node_list 02_topic_list 04_topic_info; do
                        cat "$EVID_DIR/consola/$f.txt"; echo
                    done
                    echo '$ ros2 service list | grep -vE "parameter|type_description"'
                    ros2 service list | grep -vE 'parameter|type_description'
                    sleep 1
                    capturar 09_comandos_terminal -Class CASCADIA_HOSTING_WINDOW_CLASS -Maximize
                    tail -n 0 -f "$DEMO_DIR/move_turtle.log" | grep --line-buffered -E 'DEMO|CHECKPOINT|ERROR' &
                    TAIL_PID=$!
                    ;;
                rqt)
                    azul "Generando el grafo con el generador de rqt_graph (respaldo)"
                    python3 "$REPO_DIR/scripts/grafo_rqt.py" "$DEMO_DIR/08_rqt_graph_dot" 2>&1 | sed 's/^/    /'
                    if [ -n "$WIN_OUT" ] && [ -f "$DEMO_DIR/08_rqt_graph_dot.png" ]; then
                        cp "$DEMO_DIR/08_rqt_graph_dot.png" "$DEMO_DIR/08_rqt_graph_dot.dot" "$WIN_OUT/"
                        verde "Grafo 08_rqt_graph_dot.png listo"
                    fi
                    azul "Abriendo rqt_graph"
                    python3 -c "import pydot; print('pydot', pydot.__version__)" > "$DEMO_DIR/rqt.log" 2>&1
                    command -v dot >> "$DEMO_DIR/rqt.log" 2>&1 || echo "FALTA graphviz (dot)" >> "$DEMO_DIR/rqt.log"
                    setsid ros2 run rqt_graph rqt_graph >> "$DEMO_DIR/rqt.log" 2>&1 &
                    RQT_PID=$!
                    PIDS+=($RQT_PID)
                    sleep 6
                    printf '\n\033[1;33m    En rqt_graph: elige "Nodes/Topics" (menu de arriba a la izquierda),\n'
                    printf '    pulsa el boton de refrescar y luego presiona ENTER aqui (o espera 2 min).\033[0m\n'
                    for _ in $(seq 1 240); do
                        [ -n "$WIN_OUT" ] && [ -f "$WIN_OUT/continuar" ] && { rm -f "$WIN_OUT/continuar"; break; }
                        read -r -t 0.5 _ < /dev/tty && break
                    done
                    capturar 08_rqt_graph -Title rqt_graph -Maximize
                    [ -n "$WIN_OUT" ] && cp "$DEMO_DIR/rqt.log" "$WIN_OUT/rqt.log" 2>/dev/null
                    kill -- -"$RQT_PID" 2>/dev/null || kill "$RQT_PID" 2>/dev/null
                    ;;
                fin)
                    FIN=1
                    ;;
                *)
                    capturar "$CP" -Title TurtleSim
                    ;;
            esac
            echo "$CP" > "$DEMO_DIR/ack"
            [ "$FIN" = 1 ] && break
        fi
    fi
    if ! kill -0 "$MT_PID" 2>/dev/null; then
        rojo "move_turtle se detuvo inesperadamente. Ultimas lineas del log:"
        tail -n 20 "$DEMO_DIR/move_turtle.log"
        break
    fi
    sleep 0.5
done

kill "$TAIL_PID" 2>/dev/null
sleep 1
limpiar

# ---------------------------------------------------------------------------
azul "Guardando evidencias en Windows"
# Las evidencias se suben al repo desde Windows. Aqui se deja
# el clon de WSL limpio para que un "git pull" posterior no tenga conflictos.
if [ -n "$WIN_OUT" ]; then
    cp "$EVID_DIR"/consola/*.txt "$WIN_OUT/consola/" 2>/dev/null
    cp "$DEMO_DIR"/*.log "$WIN_OUT/" 2>/dev/null
    rm -f "$EVID_DIR"/consola/*.txt
    git -C "$REPO_DIR" checkout -- README.md 2>/dev/null
    ls -1 "$WIN_OUT"/*.png 2>/dev/null | sed 's|.*/|    |'
    ls -1 "$WIN_OUT"/consola/*.txt 2>/dev/null | sed 's|.*/|    consola/|'
    verde "Carpeta: $(wslpath -w "$WIN_OUT")"
else
    ls -1 "$EVID_DIR"/consola/*.txt 2>/dev/null | sed 's|.*/|    consola/|'
fi

if [ "$FIN" = 1 ]; then
    printf '\n\033[1;32mLAB 4 COMPLETO.\033[0m Revisa las evidencias en la carpeta de Windows y subelas al repo.\n'
else
    printf '\n\033[1;31mLa demostracion no termino completa.\033[0m Revisa los mensajes de arriba.\n'
fi
