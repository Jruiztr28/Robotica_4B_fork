# Guía de ejecución - Laboratorio 04 (ROS 2 Lyrical + Turtlesim en WSL2)

Guía para ejecutar el laboratorio en **Windows 11 + WSL2 con Ubuntu 26.04 LTS y ROS 2 Lyrical Luth**: instalar el entorno, generar todas las evidencias con un solo comando, usar el teclado y grabar el video.

> Las terminales de Ubuntu se abren desde la Terminal de Windows: clic en la flecha **˅** junto al **+** → **Ubuntu 26.04**. El prompt se ve así: `juan@JuanRuiz-Acer:~$`. Para pegar en esa terminal se usa **Ctrl+V** o clic derecho.

---

## Parte 1. Instalar el entorno (una sola vez)

En PowerShell:

```powershell
wsl --update
wsl --install -d Ubuntu-26.04
```

Si pide reiniciar, se reinicia y se repite el segundo comando. Al final se crea el usuario y la contraseña de Ubuntu.

Dentro de Ubuntu se ejecuta el instalador incluido en este repositorio, [`scripts/instalar_ros2_lyrical_wsl.sh`](scripts/instalar_ros2_lyrical_wsl.sh). Sigue la guía del curso: locale UTF-8, repositorio `ros2-apt-source`, `ros-lyrical-desktop`, `ros-dev-tools`, `rosdep`, `.bashrc`, y clona y compila este repo en `~/ros2_ws`.

```bash
curl -fsSLO https://raw.githubusercontent.com/Jruiztr28/RoboticaLab4/main/scripts/instalar_ros2_lyrical_wsl.sh
bash instalar_ros2_lyrical_wsl.sh
```

Debe terminar con **TODO LISTO** y mostrar `ROS_DISTRO = lyrical`, los ejecutables `move_turtle` y `turtle_follower`, `turtlesim = OK` y `WSLg (GUI) = OK`.

> La instalación tarda entre 15 y 40 minutos. Si se demora, `sudo` vuelve a pedir la contraseña; si nadie la escribe a tiempo sale `sudo: timed out`. Basta con volver a ejecutar el script, que salta lo que ya está hecho.

---

## Parte 2. Generar todas las evidencias (un comando)

```bash
cd ~/ros2_ws/src/RoboticaLab4 && git pull && bash scripts/lab4_completo.sh
```

Durante unos 3 a 4 minutos **no uses el computador**: las capturas toman lo que está en pantalla. Lo que va a pasar:

1. Se abre la ventana azul de **TurtleSim**, aparece `turtle2` abajo a la izquierda y camina hacia `turtle1`.
2. La tortuga se mueve sola recorriendo todas las funciones: flechas, cuadrado, triángulo, trayectoria automática, lápiz, letras **JDRTCGS** y líder-seguidor. En la terminal van saliendo líneas `DEMO ...` y `CHECKPOINT ...`, y después de cada figura una línea verde `Captura NN_....png lista`.
3. La terminal se limpia y muestra `ros2 node list`, `ros2 topic list`, `ros2 topic info` y `ros2 service list`, y se captura.
4. Se abre **rqt_graph**. Elige **Nodes/Topics** en el menú de arriba a la izquierda, pulsa el botón de refrescar (flechas circulares) y presiona **Enter** en la terminal. Si no haces nada, a los 60 s se captura igual.
5. Todo se cierra y sale **LAB 4 COMPLETO**.

Las evidencias quedan en `Documentos\Robotica_ROS2\lab4_evidencias`:

| Archivo | Contenido |
|---|---|
| `01_movimiento_manual.png` | Recorrido con flechas |
| `02_cuadrado.png` | Tecla `s` |
| `03_triangulo.png` | Tecla `t` |
| `04_trayectoria_automatica.png` | Tecla `a` durante 25 s |
| `05_reinicio_lapiz.png` | Tecla `r` y tramo sin dibujar con `p` |
| `06_letras.png` | `w` + J D R T C G S |
| `07_lider_seguidor.png` | `turtle2` siguiendo a `turtle1` |
| `08_rqt_graph.png` | Grafo de nodos y tópicos |
| `09_comandos_terminal.png` | Comandos de inspección |
| `consola/*.txt` | Salidas completas de `ros2 node/topic/service` |

Después se suben al repositorio en `evidencias/` y las salidas de consola se insertan en el README.

---

## Parte 3. Usar el teclado (para el video)

**Terminal 1** (Ubuntu):

```bash
ros2 launch my_turtle_controller lab4.launch.py
```

**Terminal 2** (otra pestaña de Ubuntu):

```bash
ros2 run my_turtle_controller move_turtle
```

Da **clic en la terminal 2** antes de presionar teclas: las teclas se leen ahí, no en la ventana de turtlesim. Con el Bloq Mayús apagado:

| Teclas | Acción |
|---|---|
| Flechas | Mover |
| `s` / `t` | Cuadrado / triángulo |
| `r` | Reiniciar al centro |
| `p` | Lápiz on/off |
| `a` / `q` | Trayectoria automática / detener |
| `w` y luego `J` `D` **Shift+R** **Shift+T** `C` `G` **Shift+S** | Escribir las iniciales |
| `h` | Ayuda |
| `Ctrl+C` | Salir |

Para inspeccionar la arquitectura en una tercera terminal: `ros2 node list`, `ros2 topic list`, `ros2 topic echo /turtle1/pose` (Ctrl+C para salir), `ros2 topic info /turtle1/cmd_vel`, `ros2 service list` y `ros2 run rqt_graph rqt_graph`.

---

## Parte 4. Video (máximo 10 minutos)

Grabación en Windows: **Recortes** (Snipping Tool) → modo **Grabar** → seleccionar la pantalla. El archivo queda en `Vídeos\Capturas de pantalla`. Conviene grabar por partes y unirlas con Clipchamp.

| Tiempo | Sección | Contenido |
|---|---|---|
| 0:00 - 0:20 | Introducción oficial LabSIR | Video de introducción del laboratorio |
| 0:20 - 0:50 | Presentación del equipo | Nombres y aportes de cada integrante |
| 0:50 - 3:30 | Análisis y código | `KeyboardReader` (cbreak + select), timer de 50 Hz y cola de pasos (por qué no bloquea), cuadrado y triángulo con v, w y t, letras en lazo cerrado, nodo seguidor y su ley de control |
| 3:30 - 7:00 | Demostración con teclado | Parte 3: flechas, `s`, `t`, `r`, `p`, `a`/`q`, `w` + JDRTCGS, líder-seguidor |
| 7:00 - 8:45 | Arquitectura ROS 2 | `node list`, `topic list`, `topic echo`, `topic info`, `service list`, `rqt_graph` |
| 8:45 - 10:00 | Conclusiones | Conclusiones y aprendizajes |

---

## Problemas frecuentes en WSL

| Síntoma | Solución |
|---|---|
| `ros2: command not found` | Abrir una pestaña **nueva** de Ubuntu (el `.bashrc` carga ROS) o ejecutar `source /opt/ros/lyrical/setup.bash`. |
| `Package 'my_turtle_controller' not found` | `source ~/ros2_ws/install/setup.bash` o recompilar: `cd ~/ros2_ws && colcon build --symlink-install`. |
| No se abre la ventana de turtlesim | Ejecutar `wsl --update` en PowerShell y luego `wsl --shutdown`; abrir Ubuntu de nuevo. |
| Las teclas no hacen nada | El foco está en la ventana de turtlesim. Dar clic en la terminal donde corre `move_turtle`. |
| `R`, `T` o `S` hacen otra acción | Usar **Shift** para las letras. Si pasa al revés, el Bloq Mayús está encendido. |
| `ros2 node list` vacío | `ros2 daemon stop && ros2 daemon start`. |
| `rqt_graph` abre pero el grafo sale en blanco | Falta Graphviz (el programa `dot` que usa `pydot` para dibujar): `sudo apt install -y graphviz`. |
| Avisos `RTPS_TRANSPORT_SHM Error ... open_and_lock_file failed` | Archivos de memoria compartida de Fast DDS de ejecuciones anteriores: `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*` (el script de evidencias ya lo hace). |
| La terminal no muestra lo que escribo | `move_turtle` se cerró de forma anormal: escribir `reset` y Enter. |
| Una captura salió con otra ventana encima | Repetir `bash scripts/lab4_completo.sh` sin tocar el computador. |
