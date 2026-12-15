#!/usr/bin/env bash
# =============================================================================
# instalar_ros2_lyrical_wsl.sh
# Instala ROS 2 Lyrical Luth en Ubuntu 26.04 (WSL2) siguiendo la guia del curso
# (labsir-un/Robotica_2026-II_Instalacion_ROS2_Lyrical_Ubuntu_26.04) y deja
# listo el workspace ~/ros2_ws con el Lab 4 (RoboticaLab4) compilado.
#
# Uso, dentro de Ubuntu (WSL):
#   bash instalar_ros2_lyrical_wsl.sh   (desde la carpeta donde este el archivo)
#
# Se puede volver a ejecutar sin problema: los pasos ya hechos se saltan.
# =============================================================================
set -e

paso() { printf '\n\033[1;34m==> %s\033[0m\n' "$*"; }
ok()   { printf '\033[1;32m    OK: %s\033[0m\n' "$*"; }
fallo(){ printf '\n\033[1;31mERROR: %s\033[0m\n' "$*"; exit 1; }
on_err() { fallo "el paso anterior fallo (linea $1). Copia el mensaje de error para revisarlo."; }
trap 'on_err $LINENO' ERR

APT="sudo DEBIAN_FRONTEND=noninteractive apt-get"
REPO_LAB4="https://github.com/Jruiztr28/RoboticaLab4.git"

# ---------------------------------------------------------------------------
paso "0/8 Verificando que esto es Ubuntu 26.04"
. /etc/os-release
[ "$VERSION_ID" = "26.04" ] || fallo "Esto es $PRETTY_NAME, se necesita Ubuntu 26.04."
ok "$PRETTY_NAME ($(uname -m)), codename ${UBUNTU_CODENAME:-$VERSION_CODENAME}"
grep -qi microsoft /proc/version && ok "Corriendo dentro de WSL"
echo "    Te va a pedir la contrasena de Ubuntu (la que creaste al instalarlo)."
sudo -v

# ---------------------------------------------------------------------------
paso "1/8 Actualizando el sistema (puede tardar varios minutos)"
$APT update
$APT -y upgrade

# ---------------------------------------------------------------------------
paso "2/8 Configurando locale UTF-8"
$APT install -y locales
sudo locale-gen en_US en_US.UTF-8 >/dev/null
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
ok "locale en_US.UTF-8"

# ---------------------------------------------------------------------------
paso "3/8 Habilitando Universe e instalando curl/git"
$APT install -y software-properties-common curl git usbutils
sudo add-apt-repository -y universe >/dev/null
ok "universe habilitado"

# ---------------------------------------------------------------------------
paso "4/8 Agregando el repositorio oficial de ROS 2 (ros2-apt-source)"
if dpkg -s ros2-apt-source >/dev/null 2>&1; then
    ok "ros2-apt-source ya estaba instalado"
else
    V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
        | grep -F '"tag_name"' | awk -F'"' '{print $4}')
    [ -n "$V" ] || fallo "no se pudo consultar la version de ros-apt-source (revisa internet y vuelve a ejecutar)."
    CODENAME=${UBUNTU_CODENAME:-$VERSION_CODENAME}
    curl -fL -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.${CODENAME}_all.deb"
    $APT install -y /tmp/ros2-apt-source.deb
    ok "ros2-apt-source $V"
fi
$APT update
$APT -y upgrade

# ---------------------------------------------------------------------------
paso "5/8 Instalando ROS 2 Lyrical Desktop + herramientas (lo mas largo: 10-30 min)"
$APT install -y ros-lyrical-desktop ros-dev-tools
$APT install -y python3-rosdep python3-colcon-common-extensions python3-argcomplete graphviz
# turtlesim y rqt_graph vienen en desktop; se asegura por si acaso
for p in ros-lyrical-turtlesim ros-lyrical-rqt-graph; do
    dpkg -s "$p" >/dev/null 2>&1 || $APT install -y "$p" || echo "    (aviso: no se pudo instalar $p)"
done
ok "ROS 2 Lyrical instalado"

# ---------------------------------------------------------------------------
paso "6/8 Configurando rosdep y ~/.bashrc"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
grep -qxF "source /opt/ros/lyrical/setup.bash" ~/.bashrc \
    || echo "source /opt/ros/lyrical/setup.bash" >> ~/.bashrc
grep -qF "ros2_ws/install/setup.bash" ~/.bashrc \
    || echo '[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash' >> ~/.bashrc
ok "ROS se carga solo en cada terminal nueva"

# ---------------------------------------------------------------------------
paso "7/8 Creando ~/ros2_ws y clonando el Lab 4"
mkdir -p ~/ros2_ws/src
if [ -d ~/ros2_ws/src/RoboticaLab4/.git ]; then
    git -C ~/ros2_ws/src/RoboticaLab4 pull --ff-only || true
    ok "RoboticaLab4 ya existia (actualizado)"
else
    git clone "$REPO_LAB4" ~/ros2_ws/src/RoboticaLab4
    ok "RoboticaLab4 clonado"
fi

# ---------------------------------------------------------------------------
paso "8/8 Compilando el workspace"
trap - ERR; set +e
# shellcheck disable=SC1091
source /opt/ros/lyrical/setup.bash
set -e; trap 'on_err $LINENO' ERR
cd ~/ros2_ws
colcon build --symlink-install --packages-select my_turtle_controller
ok "my_turtle_controller compilado"

# ---------------------------------------------------------------------------
paso "Verificacion final"
trap - ERR; set +e
# shellcheck disable=SC1091
source ~/ros2_ws/install/setup.bash
echo "    ROS_DISTRO  = $ROS_DISTRO"
echo "    Ubuntu      = $(lsb_release -ds)"
echo "    Ejecutables del Lab 4:"
ros2 pkg executables my_turtle_controller | sed 's/^/      /'
ros2 pkg prefix turtlesim >/dev/null 2>&1 && echo "    turtlesim   = OK" || echo "    turtlesim   = FALTA"
command -v rqt_graph >/dev/null && echo "    rqt_graph   = OK" || echo "    rqt_graph   = FALTA"
[ -n "$WAYLAND_DISPLAY$DISPLAY" ] && echo "    WSLg (GUI)  = OK ($WAYLAND_DISPLAY $DISPLAY)" \
    || echo "    WSLg (GUI)  = no detectado: las ventanas graficas podrian no abrir"

printf '\n\033[1;32mTODO LISTO.\033[0m Cierra esta terminal y abre una nueva para empezar.\n'
printf 'Prueba rapida:  ros2 run turtlesim turtlesim_node\n'
