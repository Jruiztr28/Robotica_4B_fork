# Guía de ejecución - Laboratorio 05 (PhantomX Pincher X100, ROS 2 Lyrical en WSL)

Esta guía parte del Ubuntu 26.04 en WSL con ROS 2 Lyrical que se dejó instalado en el Laboratorio 04. Todos los comandos van en la terminal **Ubuntu-26.04**: en Windows Terminal, abre la flecha ˅ y elige Ubuntu-26.04.

> Cada comando largo va **en una sola línea**. Si la terminal lo parte al pegarlo, revisa que no haya quedado un salto de línea en medio.

---

## Parte 1 - Instalación (una sola vez)

```bash
mkdir -p ~/ros2_lyrical/phantom_ws/src && git clone https://github.com/Jruiztr28/RoboticaLab5.git ~/ros2_lyrical/phantom_ws/src/RoboticaLab5 && bash ~/ros2_lyrical/phantom_ws/src/RoboticaLab5/scripts/instalar_lab5_wsl.sh
```

El script hace lo siguiente:

- instala el DYNAMIXEL SDK, xacro, RViz, tf2, matplotlib y las demás dependencias;
- clona este repositorio en `~/ros2_lyrical/phantom_ws/src/RoboticaLab5`;
- compila con `colcon build --symlink-install` y agrega el workspace al `~/.bashrc`;
- corre las pruebas.

Al final deben aparecer `OK pincher_control`, `OK pincher_description`, `OK px100_lab5` y `11 passed`. Después abre una terminal nueva.

Para actualizar más adelante:

```bash
cd ~/ros2_lyrical/phantom_ws/src/RoboticaLab5 && git pull && cd ~/ros2_lyrical/phantom_ws && colcon build --symlink-install && source install/setup.bash
```

---

## Parte 2 - Todo el laboratorio en RViz, sin robot (un comando)

```bash
bash ~/ros2_lyrical/phantom_ws/src/RoboticaLab5/scripts/lab5_simulacion.sh
```

El script:

1. Abre RViz con el robot.
2. Corre todas las actividades (4, 5, 7 a 15) en orden.
3. Guarda los CSV, las tablas y las gráficas en `resultados/rviz/`.
4. Toma capturas de RViz en las poses importantes y las deja en `evidencias/rviz/` (copia en `Documentos\Robotica_ROS2\lab5_evidencias`).

Tarda unos 8 minutos. No cierres ni muevas la ventana de RViz mientras corre.

Para subir los resultados:

```bash
cd ~/ros2_lyrical/phantom_ws/src/RoboticaLab5 && git add resultados/rviz evidencias && git commit -m "Resultados en RViz" && git push
```

---

## Parte 3 - Uso manual (dos terminales)

**Terminal 1:** sistema (controlador + RViz).

```bash
ros2 launch px100_lab5 lab5.launch.py
```

**Terminal 2:** el programa de la actividad. Por ejemplo:

```bash
ros2 run px100_lab5 articular
ros2 run px100_lab5 cinematica_directa 25 25 20 -20
ros2 run px100_lab5 cinematica_inversa 200 0 120 0 --ejecutar
ros2 run px100_lab5 ensenanza
ros2 run px100_lab5 trazado --figura circulo
ros2 run px100_lab5 coreografia --validar
```

`Ctrl+C` detiene cualquier programa; el robot se queda en la última posición enviada. La tabla completa de programas está en el README (sección 1).

---

## Parte 4 - Robot real 🔧 (en el laboratorio)

### 4.1 Conectar el U2D2 a WSL (una vez por sesión)

En **PowerShell como administrador**. La primera vez, instala usbipd con `winget install usbipd`. Luego:

```powershell
usbipd list
usbipd bind --busid <BUSID>
usbipd attach --wsl --busid <BUSID>
```

`<BUSID>` es el del dispositivo "USB Serial Converter" o "FTDI" en la lista. En Ubuntu:

```bash
ls /dev/ttyUSB*
sudo chmod 666 /dev/ttyUSB0
```

### 4.2 Actividades 1 y 2 - preparación e identificación

```bash
ros2 run pincher_control scan_dynamixel --ros-args -p protocol_version:=1.0 -p port:=/dev/ttyUSB0
ros2 launch px100_lab5 lab5.launch.py use_hardware:=true motor_model:=ax12a
```

Antes de mover, compara la postura real con la de RViz. Luego, en otra terminal, corre `ros2 run px100_lab5 articular` y mueve cada articulación +20° para anotar en la tabla de la Actividad 2 del README el ID y el sentido positivo real. Si una articulación gira al revés que en RViz, corrige su signo en `joint_signs` (`src/pincher_control/config/ax12a.yaml`) y vuelve a lanzar.

### 4.3 Orden recomendado

| Paso | Comando (terminal 2) | Notas |
|---|---|---|
| 1 | `ros2 run px100_lab5 limites` | Act. 6. Primero los límites: `j 2`, `+5`… `s`, `-5`… `i`, para cada articulación; `m 10`; `g` |
| 2 | `ros2 run px100_lab5 calibracion --verificar` | Act. 5. Guarda `config/calibracion.yaml` |
| 3 | `ros2 run px100_lab5 articular --demo` | Act. 4 🎥 |
| 4 | `ros2 run px100_lab5 movimientos simultaneo` | Act. 7 🎥 |
| 5 | `ros2 run px100_lab5 movimientos comparar --config 2` | Act. 8 🎥 |
| 6 | `ros2 run px100_lab5 interpolacion` | Act. 9 |
| 7 | `ros2 run px100_lab5 sinusoidal` | Act. 10 |
| 8 | `ros2 run px100_lab5 cinematica_directa --actividad7` | Act. 11, con foto del robot en cada configuración |
| 9 | `ros2 run px100_lab5 cinematica_inversa --pruebas` | Act. 12 |
| 10 | `ros2 run px100_lab5 ensenanza` | Act. 13 🎥: enseñar 8 poses (g), reproducir (p), cambiar tiempo (t), detener (espacio) |
| 11 | `ros2 run px100_lab5 trazado --figura iniciales` | Act. 14 🎥 (y cuadrado, triángulo, círculo) |
| 12 | `ros2 run px100_lab5 coreografia --audio ~/cancion.mp3` | Act. 15 🎥 |

Los resultados quedan en `resultados/robot/`. Con el robot real, la calibración y los límites se escriben en `src/px100_lab5/config/`, y todos los programas los usan desde ese momento.

**Seguridad:**

- La parada de software es `ros2 service call /pincher/software_stop std_srvs/srv/Trigger "{}"`, pero no reemplaza desconectar la fuente: tenla al alcance.
- No sujetes el robot con los servos energizados.
- Ten presente que al cerrar el controlador se desactiva el torque y el brazo cae. Termina siempre en HOME y sostén el brazo antes de cerrar el launch.

### 4.4 Coreografía: sincronizar con la canción

```bash
ros2 run px100_lab5 marcar_tiempos
```

Pon la canción, presiona Enter justo cuando empiece y espacio en cada cambio de sección: estrofa 1, coro 1, estrofa 2, coro 2, final y fin. Luego:

```bash
ros2 run px100_lab5 coreografia --validar
```

Para grabar: deja la canción en `~/cancion.mp3` y corre `coreografia --audio ~/cancion.mp3`. Si prefieres, usa la cuenta regresiva y da play en el celular cuando aparezca "¡PLAY!".

---

## Parte 5 - Videos

Cada video empieza con la introducción oficial de LabSIR (enlace en el enunciado). Se puede grabar la pantalla con **Win + Alt + R** (Xbox Game Bar) y el robot con el celular, y luego unirlos en Clipchamp. Los enlaces se pegan en la sección 16 del README.

---

## Solución de problemas

| Síntoma | Solución |
|---|---|
| `No llega /joint_states` | Falta la terminal 1 (`ros2 launch px100_lab5 lab5.launch.py`) o se cerró. |
| `RTPS_TRANSPORT_SHM Error` | `rm -f /dev/shm/fastdds_* /dev/shm/sem.fastdds_*` y vuelve a lanzar. |
| `[RECHAZADO] ... fuera de [..]` | El valor viola un límite seguro: es la protección funcionando. Elige otro valor. |
| `[RECHAZADO] ... el TCP queda a z = ...` | Esa postura llevaría la pinza a la mesa. |
| `alcanzaría ... °/s` | Movimiento muy rápido: en enseñanza, sube el tiempo de transición (tecla t). |
| No se abre el puerto | Repite `usbipd attach` y `sudo chmod 666 /dev/ttyUSB0`. |
| RViz no aparece | Cierra WSL (`wsl --shutdown` en PowerShell) y vuelve a abrir Ubuntu. |
