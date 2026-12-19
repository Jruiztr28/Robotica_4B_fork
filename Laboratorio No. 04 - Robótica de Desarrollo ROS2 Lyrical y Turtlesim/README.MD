<div align="center">
<picture>
    <source srcset="https://imgur.com/5bYAzsb.png" media="(prefers-color-scheme: dark)">
    <source srcset="https://imgur.com/Os03JoE.png" media="(prefers-color-scheme: light)">
    <img src="https://imgur.com/Os03JoE.png" alt="Escudo UNAL" width="350px">
</picture>

<h3>Curso de Robótica 2026-II</h3>

<h1>Laboratorio No. 04</h1>

<h2>Robótica de Desarrollo: Intro a ROS 2 Lyrical Luth con Turtlesim</h2>

<h4>Juan Diego Ruiz Trejo<br>
    Carlos Daniel Guzmán Sandoval</h4>

<p>
  <img alt="Ubuntu 26.04 LTS" src="https://img.shields.io/badge/Ubuntu-26.04%20LTS-E95420?logo=ubuntu&logoColor=white">
  <img alt="WSL2" src="https://img.shields.io/badge/WSL2-Windows%2011-0078D4?logo=windows&logoColor=white">
  <img alt="ROS 2 Lyrical" src="https://img.shields.io/badge/ROS%202-Lyrical%20Luth-22314E?logo=ros&logoColor=white">
  <img alt="Python" src="https://img.shields.io/badge/Python-rclpy-3776AB?logo=python&logoColor=white">
  <img alt="Package" src="https://img.shields.io/badge/Package-turtlesim-2ea44f">
</p>

</div>

<div align="justify">

## Tabla de contenidos

- [1. Descripción general](#1-descripción-general)
- [2. Estructura del repositorio](#2-estructura-del-repositorio)
- [3. Compilación y ejecución](#3-compilación-y-ejecución)
  - [3.1 Modo demostración](#31-modo-demostración)
- [4. Control manual de la tortuga](#4-control-manual-de-la-tortuga)
- [5. Funciones automáticas](#5-funciones-automáticas)
- [6. Dibujo de letras personalizadas](#6-dibujo-de-letras-personalizadas)
- [7. Sistema líder-seguidor](#7-sistema-líder-seguidor)
- [8. Nodos, tópicos y servicios utilizados](#8-nodos-tópicos-y-servicios-utilizados)
- [9. Verificación de la arquitectura ROS 2](#9-verificación-de-la-arquitectura-ros-2)
- [10. Diagrama de flujo](#10-diagrama-de-flujo)
- [11. Evidencias de funcionamiento](#11-evidencias-de-funcionamiento)
- [12. Video explicativo](#12-video-explicativo)
- [13. Conclusiones](#13-conclusiones)
- [Referencias](#referencias)

---

## 1. Descripción general

El objetivo del laboratorio es controlar la tortuga del simulador `turtlesim` desde un nodo propio de ROS 2 Lyrical Luth escrito en Python con `rclpy`, sin usar `turtle_teleop_key`. La solución tiene dos nodos:

- **`turtle_controller`** (`move_turtle.py`): lee el teclado de la terminal, mueve a `turtle1` con las flechas, dibuja un cuadrado y un triángulo equilátero, reinicia la posición, activa o desactiva el lápiz, ejecuta una trayectoria automática que nunca sale de la ventana, detiene la tortuga y dibuja las iniciales de los integrantes.
- **`turtle_follower`** (`turtle_follower.py`): crea una segunda tortuga, `turtle2`, con el servicio `/spawn` y la hace perseguir a `turtle1` usando la pose de ambas tortugas y un controlador proporcional.

Se usan los tres mecanismos básicos de comunicación de ROS 2: **publicación** (`/turtleX/cmd_vel`), **suscripción** (`/turtleX/pose`) y **servicios** (`/spawn`, `/clear`, `/turtle1/set_pen`, `/turtle1/teleport_absolute`, `/turtle2/set_pen`).

> En ROS 2 Lyrical las interfaces de turtlesim (`Pose`, `Spawn`, `SetPen`, `TeleportAbsolute`) están en el paquete `turtlesim_msgs`, no en `turtlesim`. El código importa desde `turtlesim_msgs` y, si no existe, usa `turtlesim` para mantener compatibilidad con distribuciones anteriores.

### Decisión de diseño principal: ejecución no bloqueante

La guía exige que las funciones automáticas no bloqueen el nodo. Por eso ninguna figura usa `time.sleep()` ni bucles `while`. Todo corre dentro de **un único timer de 50 Hz**:

1. Se leen las teclas disponibles sin esperar (`select` + terminal en modo *cbreak*).
2. Si hay un comando manual activo, se publica.
3. Si no, se ejecuta **un ciclo** del paso actual de una **cola de pasos** (`Step`).

Cada figura o letra se convierte en una lista de pasos elementales (`timed`, `goto`, `turn_to`, `pen`, `service`, `wander`) que el timer va consumiendo. Mientras la tortuga dibuja, el nodo sigue leyendo el teclado: cualquier flecha o la tecla `q` interrumpen la rutina inmediatamente.

---

## 2. Estructura del repositorio

```text
RoboticaLab4/
├── README.md                         <- este documento
├── GUIA_EJECUCION.md                 <- paso a paso para compilar, ejecutar y capturar evidencias
├── my_turtle_controller/             <- paquete ROS 2 (ament_python)
│   ├── package.xml
│   ├── setup.py
│   ├── setup.cfg
│   ├── resource/my_turtle_controller
│   ├── launch/
│   │   └── lab4.launch.py            <- turtlesim + nodo seguidor
│   └── my_turtle_controller/
│       ├── __init__.py
│       ├── move_turtle.py            <- nodo turtle_controller (teclado, figuras, letras)
│       └── turtle_follower.py        <- nodo turtle_follower (turtle2 sigue a turtle1)
├── scripts/
│   ├── lab4_completo.sh              <- ejecuta la demostración completa y toma todas las evidencias
│   ├── capturar_evidencias.sh        <- guarda las salidas de ros2 node/topic/service
│   └── capturar_ventana.ps1          <- captura PNG de una ventana (PowerShell, llamado desde WSL)
└── evidencias/
    ├── consola/                      <- salidas de consola en texto
    └── *.png                         <- capturas de pantalla
```

El repositorio se clona dentro de `~/ros2_ws/src/`, así `colcon` encuentra el paquete `my_turtle_controller` directamente.

---

## 3. Compilación y ejecución

La guía completa, con lo que debe aparecer en pantalla en cada paso, está en [`GUIA_EJECUCION.md`](GUIA_EJECUCION.md). Resumen:

```bash
# Compilar
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --packages-select my_turtle_controller
source install/setup.bash

# Terminal 1: turtlesim + seguidor
ros2 launch my_turtle_controller lab4.launch.py

# Terminal 2: control por teclado (las teclas se escriben en ESTA terminal)
ros2 run my_turtle_controller move_turtle
```

`move_turtle` no se incluye en el launch porque necesita una terminal propia para leer el teclado.

**Entorno usado.** El laboratorio se ejecutó en **Ubuntu 26.04 LTS sobre WSL2** (Windows 11) con ROS 2 Lyrical Luth instalado desde los paquetes oficiales, siguiendo la guía del curso. WSLg muestra las ventanas de `turtlesim` y `rqt_graph` como ventanas normales de Windows.

### 3.1 Modo demostración

Además del control por teclado, `move_turtle` tiene un parámetro opcional `demo`:

```bash
ros2 run my_turtle_controller move_turtle --ros-args -p demo:=true
```

En este modo, la clase `DemoRunner` recorre la lista `DEMO_SEQUENCE`: flechas, `r`, `s`, `t`, `a`, `q`, `p`, `w` y las letras `J D R T C G S`. Cada tecla de la secuencia se entrega al **mismo método `handle_key()`** que usa el teclado real, así que se ejecuta exactamente el mismo código que cuando una persona presiona las teclas. Las flechas "mantenidas" se simulan repitiendo la tecla cada 0.1 s, igual que la autorrepetición del teclado. La secuencia también corre dentro del timer de 50 Hz, sin bloquear el nodo.

El script [`scripts/lab4_completo.sh`](scripts/lab4_completo.sh) usa este modo para producir las evidencias de forma reproducible:

1. Compila el paquete y abre `turtlesim` + `turtle_follower`.
2. Lanza la demostración.
3. En cada *checkpoint* captura la ventana de `turtlesim` con PowerShell ([`capturar_ventana.ps1`](scripts/capturar_ventana.ps1)).
4. Ejecuta los comandos de inspección y abre `rqt_graph`.

```bash
cd ~/ros2_ws/src/RoboticaLab4 && bash scripts/lab4_completo.sh
```

---

## 4. Control manual de la tortuga

| Tecla | Acción | Comando publicado en `/turtle1/cmd_vel` |
|:---:|---|---|
| ↑ | Avanzar | `linear.x = +2.0`, `angular.z = 0` |
| ↓ | Retroceder | `linear.x = −2.0`, `angular.z = 0` |
| ← | Girar a la izquierda | `linear.x = 0`, `angular.z = +1.5` |
| → | Girar a la derecha | `linear.x = 0`, `angular.z = −1.5` |

**Lectura del teclado.** La clase `KeyboardReader` pone la terminal en modo *cbreak* con `termios`/`tty`: las teclas llegan sin presionar Enter y sin eco, y `Ctrl+C` sigue funcionando. En cada ciclo del timer, `select()` con tiempo de espera cero revisa si hay bytes disponibles, así la lectura nunca bloquea. Las flechas llegan como secuencias de escape ANSI (`ESC [ A` = ↑, `ESC [ B` = ↓, `ESC [ C` = →, `ESC [ D` = ←) y se traducen a `UP`, `DOWN`, `RIGHT` y `LEFT`. Al salir, `restore()` devuelve la terminal a su configuración original.

**Movimiento.** Cada pulsación activa la velocidad correspondiente durante `manual_hold = 0.5 s`. Si la tecla se mantiene presionada, la repetición automática del teclado renueva el comando y el movimiento es continuo; al soltarla, la tortuga se detiene sola medio segundo después. Una flecha cancela cualquier rutina automática en curso.

---

## 5. Funciones automáticas

Cada acción es un método independiente de la clase `TurtleController`:

| Tecla | Método | Descripción |
|:---:|---|---|
| `s` | `draw_square()` | Cuadrado de lado 3.0 en sentido antihorario |
| `t` | `draw_triangle()` | Triángulo equilátero de lado 3.0 |
| `r` | `reset_turtle()` | Lleva la tortuga al centro (5.54, 5.54) con θ = 0 y borra el dibujo |
| `p` | `toggle_pen()` | Activa o desactiva el lápiz |
| `a` | `start_auto_trajectory()` | Trayectoria automática que no sale de la ventana |
| `q` | `stop_turtle()` | Detiene completamente la tortuga |
| `w` | `go_to_writing_start()` | (Adicional) va sin dibujar al inicio del renglón para escribir letras |
| `h` | `print_help()` | (Adicional) muestra la tabla de teclas |

### 5.1 Cuadrado y triángulo (lazo abierto por tiempo)

Las dos figuras se generan con velocidades y tiempos definidos, como pide la guía. Para un polígono regular de lado $L$, el tiempo de cada lado y de cada giro es:

$$t_{lado} = \frac{L}{v}, \qquad t_{giro} = \frac{\theta_{ext}}{\omega}$$

| Figura | $L$ | $v$ [u/s] | $t_{lado}$ [s] | $\theta_{ext}$ | $\omega$ [rad/s] | $t_{giro}$ [s] |
|---|:---:|:---:|:---:|:---:|:---:|:---:|
| Cuadrado | 3.0 | 1.5 | 2.000 | 90° = π/2 | 1.0 | 1.571 |
| Triángulo equilátero | 3.0 | 1.5 | 2.000 | 120° = 2π/3 | 1.0 | 2.094 |

Antes de empezar, `_ensure_polygon_fits()` simula los vértices desde la pose actual. Si alguno quedaría a menos de 0.6 unidades del borde, la tortuga primero se reubica sin dibujar en un punto seguro con θ = 0, y después dibuja la figura completa dentro de la ventana.

### 5.2 Reinicio (`r`)

Se encadenan cuatro llamadas a servicios: `/turtle1/set_pen` (levanta el lápiz para que el teletransporte no deje rastro), `/turtle1/teleport_absolute` (x = 5.544, y = 5.544, θ = 0), `/clear` (borra los trazos) y `/turtle1/set_pen` (restaura el lápiz). No se usa `/reset` porque ese servicio elimina todas las tortugas, incluida `turtle2`.

### 5.3 Lápiz (`p`)

Alterna el estado del lápiz y llama `/turtle1/set_pen` con `off = 1` (apagado) u `off = 0` (encendido), trazo blanco de ancho 3. Las rutinas automáticas respetan este estado: si el usuario apaga el lápiz, las figuras se recorren sin dibujar.

### 5.4 Trayectoria automática (`a`)

Es un movimiento tipo "billar". La tortuga avanza en línea recta a 2.0 u/s y en cada ciclo proyecta un punto 1.2 unidades adelante. Si ese punto saldría del rectángulo seguro $[0.6,\ 10.49] \times [0.6,\ 10.49]$, la tortuga se detiene, gira en el sitio hacia el centro de la ventana con una desviación aleatoria de ±45° y continúa. Como el giro siempre apunta hacia el interior, la tortuga nunca toca los bordes. La trayectoria sigue hasta presionar `q`, una flecha u otra rutina.

### 5.5 Detención (`q`)

Vacía la cola de pasos, cancela el control manual, publica `linear.x = angular.z = 0` y restaura el lápiz del usuario.

---

## 6. Dibujo de letras personalizadas

| Integrante | Iniciales |
|---|---|
| **J**uan **D**iego **R**uiz **T**rejo | J, D, R, T |
| **C**arlos **G**uzmán **S**andoval | C, G, S |

| Letra | Tecla | Método |
|:---:|:---:|---|
| J | `J` o `j` | `draw_letter_j()` |
| D | `D` o `d` | `draw_letter_d()` |
| R | `Shift + R` | `draw_letter_r()` |
| T | `Shift + T` | `draw_letter_t()` |
| C | `C` o `c` | `draw_letter_c()` |
| G | `G` o `g` | `draw_letter_g()` |
| S | `Shift + S` | `draw_letter_s()` |

**Conflicto de teclas.** Las letras R, T y S coinciden con las acciones de reiniciar, triángulo y cuadrado. Se resolvió así: **minúscula = acción** y **mayúscula (Shift) = letra**. Las letras sin conflicto (J, D, C, G) funcionan con ambas. Por eso el Bloq Mayús debe estar apagado.

**Definición geométrica.** Cada letra se describe en un recuadro normalizado $[0,1] \times [0,1]$ como una lista de trazos formados por vértices rectos y arcos de elipse. Al dibujarla, el recuadro se escala a 1.0 × 2.0 unidades y se ubica en la posición de la tortuga. El método `_plan_letter()` convierte cada punto en un paso `goto` en coordenadas reales, con el lápiz levantado entre trazos.

**Control en lazo cerrado.** A diferencia de las figuras geométricas, las letras usan la pose como realimentación (`_step_goto`):

- Si el error de orientación es grande (una esquina), la tortuga gira en el sitio hasta alinearse ($|e_\theta| < 0.02$ rad) y luego avanza.
- Mientras avanza corrige el rumbo con $\omega = 6\,e_\theta$ (saturado a ±3 rad/s).
- Los vértices son puntos *precisos*: la tortuga frena con $v = \mathrm{sat}(4d)$ y termina a menos de 0.05 unidades. Los puntos intermedios de un arco son *de paso*: se atraviesan a velocidad constante para que la curva salga suave.

**Escritura de palabras.** Si se presiona otra letra mientras se dibuja una, la nueva se encola a la derecha; si no cabe, baja a un nuevo renglón. Con `w` seguido de `J D R T C G S` (las mayúsculas con Shift), las siete iniciales quedan en una sola línea.

---

## 7. Sistema líder-seguidor

El nodo `turtle_follower` crea a `turtle2` en (1.5, 1.5) con el servicio `/spawn` y le apaga el lápiz con `/turtle2/set_pen` para que no raye los dibujos del líder. Si `turtle2` desaparece (por ejemplo, porque alguien llamó `/reset`), el nodo lo detecta porque dejan de llegar mensajes de `/turtle2/pose` y la vuelve a crear.

En cada ciclo (20 Hz) se leen las poses de ambas tortugas y se calcula:

$$d = \sqrt{(x_1 - x_2)^2 + (y_1 - y_2)^2}, \qquad \alpha = \mathrm{atan2}(y_1 - y_2,\ x_1 - x_2), \qquad e = \mathrm{wrap}(\alpha - \theta_2)$$

donde $d$ es la distancia entre tortugas, $\alpha$ la dirección hacia el líder y $e$ la orientación relativa normalizada a $(-\pi, \pi]$. La ley de control proporcional es:

$$v_2 = \min\big(v_{max},\ k_v (d - d_{seg})\big)\cdot\max(0, \cos e), \qquad \omega_2 = \mathrm{sat}(k_\omega\, e,\ \omega_{max})$$

con $k_v = 1.2$, $k_\omega = 5.0$, $v_{max} = 2.5$ u/s, $\omega_{max} = 4.0$ rad/s y distancia de seguridad $d_{seg} = 1.0$. Cuando $d \le d_{seg}$, `turtle2` se detiene para no montarse sobre `turtle1`. El factor $\cos e$ evita que el seguidor avance mientras está mirando en otra dirección: primero gira y luego acelera. El resultado es que `turtle2` se aproxima progresivamente a `turtle1`.

Todos los valores son parámetros de ROS 2 y se pueden cambiar sin tocar el código, por ejemplo:

```bash
ros2 run my_turtle_controller turtle_follower --ros-args -p safe_distance:=1.5 -p follower_pen:=true
```

---

## 8. Nodos, tópicos y servicios utilizados

### Nodos

| Nodo | Ejecutable | Función |
|---|---|---|
| `/turtlesim` | `turtlesim turtlesim_node` | Simulador: integra la velocidad, publica la pose y ofrece los servicios |
| `/turtle_controller` | `my_turtle_controller move_turtle` | Teclado, figuras, letras y control de `turtle1` |
| `/turtle_follower` | `my_turtle_controller turtle_follower` | Crea `turtle2` y la hace seguir a `turtle1` |

### Tópicos

| Tópico | Tipo | Publica | Se suscribe |
|---|---|---|---|
| `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | `turtle_controller` | `turtlesim` |
| `/turtle1/pose` | `turtlesim_msgs/msg/Pose` | `turtlesim` | `turtle_controller`, `turtle_follower` |
| `/turtle2/cmd_vel` | `geometry_msgs/msg/Twist` | `turtle_follower` | `turtlesim` |
| `/turtle2/pose` | `turtlesim_msgs/msg/Pose` | `turtlesim` | `turtle_follower` |

### Servicios

| Servicio | Tipo | Cliente | Uso |
|---|---|---|---|
| `/spawn` | `turtlesim_msgs/srv/Spawn` | `turtle_follower` | Crear `turtle2` |
| `/turtle2/set_pen` | `turtlesim_msgs/srv/SetPen` | `turtle_follower` | Apagar el lápiz del seguidor |
| `/turtle1/set_pen` | `turtlesim_msgs/srv/SetPen` | `turtle_controller` | Tecla `p` y levantar el lápiz entre trazos |
| `/turtle1/teleport_absolute` | `turtlesim_msgs/srv/TeleportAbsolute` | `turtle_controller` | Tecla `r` |
| `/clear` | `std_srvs/srv/Empty` | `turtle_controller` | Tecla `r`: borrar el dibujo |

Todas las llamadas a servicios son asíncronas (`call_async`) y se revisan en ciclos siguientes del timer, con un tiempo máximo de espera de 3 s. Si un servicio no está disponible o no responde, se registra un error y el nodo continúa en lugar de bloquearse.

---

## 9. Verificación de la arquitectura ROS 2

Las salidas se obtuvieron con `turtlesim`, `turtle_follower` y `move_turtle` en ejecución, usando el script [`scripts/capturar_evidencias.sh`](scripts/capturar_evidencias.sh). Las salidas completas están en [`evidencias/consola/`](evidencias/consola/).

### 9.1 `ros2 node list`

Lista los nodos activos en el grafo de ROS 2. Deben aparecer los tres nodos de la aplicación: `/turtlesim`, `/turtle_controller` y `/turtle_follower`. Confirma qué procesos participan en la comunicación y con qué nombre se registraron.

<!-- BEGIN 01_node_list -->
```text
$ ros2 node list
/turtle_controller
/turtle_follower
/turtlesim
```
<!-- END 01_node_list -->

### 9.2 `ros2 topic list`

Muestra todos los tópicos existentes. Aparecen los tópicos de cada tortuga (`cmd_vel`, `pose` y `color_sensor`) y los tópicos internos de ROS 2 (`/parameter_events`, `/rosout`). Que existan `/turtle2/cmd_vel` y `/turtle2/pose` demuestra que la segunda tortuga se creó correctamente. Con la opción `-t` se ve además el tipo de mensaje de cada tópico.

<!-- BEGIN 02_topic_list -->
```text
$ ros2 topic list
/parameter_events
/rosout
/turtle1/cmd_vel
/turtle1/color_sensor
/turtle1/pose
/turtle2/cmd_vel
/turtle2/color_sensor
/turtle2/pose
```
<!-- END 02_topic_list -->

<!-- BEGIN 02b_topic_list_t -->
```text
$ ros2 topic list -t
/parameter_events [rcl_interfaces/msg/ParameterEvent]
/rosout [rcl_interfaces/msg/Log]
/turtle1/cmd_vel [geometry_msgs/msg/Twist]
/turtle1/color_sensor [turtlesim_msgs/msg/Color]
/turtle1/pose [turtlesim_msgs/msg/Pose]
/turtle2/cmd_vel [geometry_msgs/msg/Twist]
/turtle2/color_sensor [turtlesim_msgs/msg/Color]
/turtle2/pose [turtlesim_msgs/msg/Pose]
```
<!-- END 02b_topic_list_t -->

### 9.3 `ros2 topic echo /turtle1/pose`

Imprime en tiempo real los mensajes `turtlesim_msgs/msg/Pose` que publica el simulador: posición `x`, `y`, orientación `theta` y velocidades `linear_velocity` y `angular_velocity`. Es exactamente la información que usan `turtle_controller` (letras, trayectoria automática) y `turtle_follower` (seguimiento) como realimentación.

<!-- BEGIN 03_topic_echo_pose -->
```text
$ ros2 topic echo /turtle1/pose
x: 1.7243891954421997
y: 8.25700569152832
theta: -0.6430914402008057
linear_velocity: 0.0
angular_velocity: 1.3588308095932007
---
x: 1.7243891954421997
y: 8.25700569152832
theta: -0.6230894327163696
linear_velocity: 0.0
angular_velocity: 1.250124454498291
---
x: 1.7243891954421997
y: 8.25700569152832
theta: -0.6046875715255737
linear_velocity: 0.0
angular_velocity: 1.1501144170761108
---
x: 1.7243891954421997
y: 8.25700569152832
theta: -0.5862857699394226
linear_velocity: 0.0
angular_velocity: 1.1501144170761108
---
x: 1.7243891954421997
y: 8.25700569152832
theta: -0.5693560838699341
linear_velocity: 0.0
angular_velocity: 1.0581051111221313
---
x: 1.7243891954421997
y: 8.25700569152832
theta: -0.5552529096603394
linear_velocity: 0.0
angular_velocity: 0.8814476728439331
---
... (salida recortada, el topico publica ~62 mensajes por segundo)
```
<!-- END 03_topic_echo_pose -->

### 9.4 `ros2 topic info /turtle1/cmd_vel`

Indica el tipo del tópico (`geometry_msgs/msg/Twist`) y cuántos publicadores y suscriptores tiene. Se espera 1 publicador (`turtle_controller`) y 1 suscriptor (`turtlesim`). Con `--verbose` aparecen los nombres de los nodos y la QoS de cada extremo, lo que confirma que el movimiento de `turtle1` se gestiona exclusivamente desde `move_turtle.py`.

<!-- BEGIN 04_topic_info -->
```text
$ ros2 topic info /turtle1/cmd_vel
Type: geometry_msgs/msg/Twist
Publisher count: 1
Subscription count: 1
```
<!-- END 04_topic_info -->

<!-- BEGIN 04b_topic_info_v -->
```text
$ ros2 topic info /turtle1/cmd_vel --verbose
Type: geometry_msgs/msg/Twist

Publisher count: 1

Node name: turtle_controller
Node namespace: /
Topic type: geometry_msgs/msg/Twist
Topic type hash: RIHS01_9c45bf16fe0983d80e3cfe750d6835843d265a9a6c46bd2e609fcddde6fb8d2a
Endpoint type: PUBLISHER
GID: 01.0f.92.17.a5.0e.9e.a5.00.00.00.00.00.00.13.03
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (10)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Subscription count: 1

Node name: turtlesim
Node namespace: /
Topic type: geometry_msgs/msg/Twist
Topic type hash: RIHS01_9c45bf16fe0983d80e3cfe750d6835843d265a9a6c46bd2e609fcddde6fb8d2a
Endpoint type: SUBSCRIPTION
GID: 01.0f.92.17.4d.0e.c4.b2.00.00.00.00.00.00.1c.04
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (7)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite
```
<!-- END 04b_topic_info_v -->

### 9.5 `ros2 service list`

Lista los servicios disponibles. Están los servicios globales del simulador (`/spawn`, `/kill`, `/clear`, `/reset`), los de cada tortuga (`set_pen`, `teleport_absolute`, `teleport_relative`) y los servicios de parámetros que ROS 2 crea automáticamente para cada nodo (`describe_parameters`, `get_parameters`, `set_parameters`, etc.). Que existan los servicios de `/turtle2/...` confirma que `/spawn` se llamó correctamente.

<!-- BEGIN 05_service_list -->
```text
$ ros2 service list
/clear
/kill
/reset
/spawn
/turtle1/set_pen
/turtle1/teleport_absolute
/turtle1/teleport_relative
/turtle2/set_pen
/turtle2/teleport_absolute
/turtle2/teleport_relative
/turtle_controller/describe_parameters
/turtle_controller/get_parameter_types
/turtle_controller/get_parameters
/turtle_controller/get_type_description
/turtle_controller/list_parameters
/turtle_controller/set_parameters
/turtle_controller/set_parameters_atomically
/turtle_follower/describe_parameters
/turtle_follower/get_parameter_types
/turtle_follower/get_parameters
/turtle_follower/get_type_description
/turtle_follower/list_parameters
/turtle_follower/set_parameters
/turtle_follower/set_parameters_atomically
/turtlesim/describe_parameters
/turtlesim/get_parameter_types
/turtlesim/get_parameters
/turtlesim/get_type_description
/turtlesim/list_parameters
/turtlesim/set_parameters
/turtlesim/set_parameters_atomically
```
<!-- END 05_service_list -->

### 9.6 `ros2 node info` (complementario)

Resume, para cada nodo propio, sus suscriptores, publicadores, servidores y clientes de servicio. Permite comprobar de un vistazo la tabla de la sección 8.

<!-- BEGIN 06_node_info_controller -->
```text
$ ros2 node info /turtle_controller
/turtle_controller
  Subscribers:
    /turtle1/pose: turtlesim_msgs/msg/Pose
  Publishers:
    /parameter_events: rcl_interfaces/msg/ParameterEvent
    /rosout: rcl_interfaces/msg/Log
    /turtle1/cmd_vel: geometry_msgs/msg/Twist
  Service Servers:
    /turtle_controller/describe_parameters: rcl_interfaces/srv/DescribeParameters
    /turtle_controller/get_parameter_types: rcl_interfaces/srv/GetParameterTypes
    /turtle_controller/get_parameters: rcl_interfaces/srv/GetParameters
    /turtle_controller/get_type_description: type_description_interfaces/srv/GetTypeDescription
    /turtle_controller/list_parameters: rcl_interfaces/srv/ListParameters
    /turtle_controller/set_parameters: rcl_interfaces/srv/SetParameters
    /turtle_controller/set_parameters_atomically: rcl_interfaces/srv/SetParametersAtomically
  Service Clients:
    /clear: std_srvs/srv/Empty
    /turtle1/set_pen: turtlesim_msgs/srv/SetPen
    /turtle1/teleport_absolute: turtlesim_msgs/srv/TeleportAbsolute
  Action Servers:

  Action Clients:
```
<!-- END 06_node_info_controller -->

<!-- BEGIN 06b_node_info_follower -->
```text
$ ros2 node info /turtle_follower
/turtle_follower
  Subscribers:
    /turtle1/pose: turtlesim_msgs/msg/Pose
    /turtle2/pose: turtlesim_msgs/msg/Pose
  Publishers:
    /parameter_events: rcl_interfaces/msg/ParameterEvent
    /rosout: rcl_interfaces/msg/Log
    /turtle2/cmd_vel: geometry_msgs/msg/Twist
  Service Servers:
    /turtle_follower/describe_parameters: rcl_interfaces/srv/DescribeParameters
    /turtle_follower/get_parameter_types: rcl_interfaces/srv/GetParameterTypes
    /turtle_follower/get_parameters: rcl_interfaces/srv/GetParameters
    /turtle_follower/get_type_description: type_description_interfaces/srv/GetTypeDescription
    /turtle_follower/list_parameters: rcl_interfaces/srv/ListParameters
    /turtle_follower/set_parameters: rcl_interfaces/srv/SetParameters
    /turtle_follower/set_parameters_atomically: rcl_interfaces/srv/SetParametersAtomically
  Service Clients:
    /spawn: turtlesim_msgs/srv/Spawn
    /turtle2/set_pen: turtlesim_msgs/srv/SetPen
  Action Servers:

  Action Clients:
```
<!-- END 06b_node_info_follower -->

### 9.7 `rqt_graph`

Muestra el grafo de computación en la vista *Nodes/Topics*: los nodos son óvalos, los tópicos son rectángulos y las flechas van del publicador al suscriptor. En la figura se ven los tres lazos de la aplicación:

- `/turtle_controller → /turtle1/cmd_vel → /turtlesim`: el control por teclado y las rutinas automáticas mueven a `turtle1`.
- `/turtlesim → /turtle1/pose → /turtle_controller` y `/turtle_follower`: los dos nodos usan la pose del líder como realimentación.
- `/turtlesim → /turtle2/pose → /turtle_follower → /turtle2/cmd_vel → /turtlesim`: el lazo de seguimiento de `turtle2`.

También aparecen tópicos que `turtlesim` crea por su cuenta:
- `color_sensor`: el color del fondo bajo cada tortuga.
- `rotate_absolute/_action/status` y `feedback`: tópicos internos de su acción de rotación, que no usamos.
- `/parameter_events`: los eventos de parámetros de cada nodo.

Los servicios no aparecen porque `rqt_graph` solo dibuja la comunicación por tópicos.

> **Nota sobre la imagen.** En WSL2 la ventana de `rqt_graph` abre, pero su área de dibujo queda en blanco. Pasó incluso con Graphviz instalado, con la vista *Nodes/Topics (all)* y pulsando refrescar. Por eso el grafo se generó con [`scripts/grafo_rqt.py`](scripts/grafo_rqt.py). Ese script usa **el mismo generador que `rqt_graph`** (`rqt_graph.rosgraph2_impl.Graph` y `rqt_graph.dotcode.RosGraphDotcodeGenerator`) con los nodos del laboratorio corriendo, y luego lo dibuja con Graphviz (`dot`). El archivo fuente del grafo está en [`evidencias/08_rqt_graph.dot`](evidencias/08_rqt_graph.dot).

<p align="center"><img src="evidencias/08_rqt_graph.png" alt="rqt_graph" width="85%"></p>

---

## 10. Diagrama de flujo

```mermaid
flowchart TD
    INI([Inicio]) --> INIT["rclpy.init y creación de nodos<br/>publicadores, suscriptores y clientes de servicio"]
    INIT --> T0
    INIT --> F0

    subgraph TC["Nodo turtle_controller - move_turtle.py"]
        T0["Timer 50 Hz"] --> K["Lectura del teclado sin bloquear<br/>select + termios en modo cbreak"]
        K --> D{"¿Qué tecla llegó?"}
        D -- "Flechas" --> M["Control manual<br/>v o w durante 0.5 s"]
        D -- "s / t / a" --> AU["Trayectoria automática<br/>encolar pasos: cuadrado, triángulo o billar"]
        D -- "J D R T C G S" --> L["Dibujo de letras<br/>encolar trazos de la inicial"]
        D -- "r / p" --> SV["Servicios: set_pen,<br/>teleport_absolute y clear"]
        D -- "q" --> Q["Detención<br/>vaciar cola y v = w = 0"]
        D -- "Ninguna" --> EX
        AU --> EX["Ejecutar un ciclo del paso actual de la cola"]
        L --> EX
        SV --> EX
        P1[("Lectura de /turtle1/pose<br/>callback: x, y, θ")] -.-> EX
        M --> PUB1["Publicación de Twist en /turtle1/cmd_vel"]
        Q --> PUB1
        EX --> PUB1
        PUB1 --> T0
    end

    subgraph TF["Nodo turtle_follower - turtle_follower.py"]
        F0["Timer 20 Hz"] --> SPW{"¿Llegan poses de turtle2?"}
        SPW -- "No" --> CALL["Llamar /spawn y apagar<br/>el lápiz de turtle2"]
        CALL --> F0
        SPW -- "Sí" --> POS["Lectura de /turtle1/pose y /turtle2/pose"]
        POS --> CALC["Cálculo del seguimiento:<br/>d, ángulo hacia el líder y error e"]
        CALC --> DEC{"¿d > d_seg?"}
        DEC -- "Sí" --> PUB2["Publicar en /turtle2/cmd_vel<br/>v = k_v·(d − d_seg)·cos e, w = k_w·e"]
        DEC -- "No" --> STOP2["Publicar v = w = 0"]
        PUB2 --> F0
        STOP2 --> F0
    end

    TC -. "Ctrl+C" .-> FIN["Finalización segura: v = 0,<br/>restaurar la terminal, destroy_node y shutdown"]
    TF -. "Ctrl+C" .-> FIN
    FIN --> FINAL([Fin])
```

---

## 11. Evidencias de funcionamiento

Las capturas se tomaron en Ubuntu 26.04 LTS (WSL2) con ROS 2 Lyrical Luth, ejecutando `scripts/lab4_completo.sh` (modo demostración, sección 3.1). Las capturas de la ventana de `turtlesim` muestran a `turtle1` (líder) y a `turtle2` (seguidor, sin lápiz).

| Evidencia | Captura |
|---|---|
| Movimiento manual con flechas | <img src="evidencias/01_movimiento_manual.png" width="320"> |
| Cuadrado (tecla `s`) | <img src="evidencias/02_cuadrado.png" width="320"> |
| Triángulo equilátero (tecla `t`) | <img src="evidencias/03_triangulo.png" width="320"> |
| Trayectoria automática (tecla `a`) | <img src="evidencias/04_trayectoria_automatica.png" width="320"> |
| Reinicio (`r`) y lápiz (`p`) | <img src="evidencias/05_reinicio_lapiz.png" width="320"> |
| Letras J D R T C G S | <img src="evidencias/06_letras.png" width="320"> |
| Sistema líder-seguidor | <img src="evidencias/07_lider_seguidor.png" width="320"> |
| Grafo de `rqt_graph` (sección 9.7) | <img src="evidencias/08_rqt_graph.png" width="320"> |
| Terminal con los comandos de inspección | <img src="evidencias/09_comandos_terminal.png" width="320"> |

---

## 12. Video explicativo

<div align="center">
<a href="https://youtu.be/221m6utRLi4"><img src="https://img.youtube.com/vi/221m6utRLi4/maxresdefault.jpg" alt="Ver el video en YouTube" width="70%"></a>
</div>

- **Video (máximo 10 minutos):** [▶ Ver en YouTube: Control de Turtlesim con ROS 2 Lyrical Luth](https://youtu.be/221m6utRLi4)
- **Copia del video:** [`Lab4_JuanRuiz-CarlosGuzman.mp4`](https://github.com/Jruiztr28/RoboticaLab4/blob/main/video/Lab4_JuanRuiz-CarlosGuzman.mp4) (repositorio RoboticaLab4)
- **Carpeta de entrega (video + título y descripción):** [Google Drive](https://drive.google.com/drive/folders/17C5Vl1d1RAKGvKmcfVlqnHS9b0FUXAfW?usp=sharing)
- **Título y descripción:** [`video/Titulo y Descripcion.txt`](video/Titulo%20y%20Descripcion.txt)

**Título:** Control de Turtlesim con ROS 2 Lyrical Luth

**Descripción:** En este video se presenta el desarrollo de un sistema de control para el simulador Turtlesim mediante ROS 2 Lyrical Luth y Python. Se explica el control manual de la tortuga con el teclado, la ejecución de trayectorias automáticas para dibujar figuras geométricas y las letras correspondientes a las iniciales de los integrantes. También se presenta un sistema líder-seguidor en el que una segunda tortuga sigue a la principal. Además, se describe la arquitectura de comunicación de ROS 2 utilizada en el proyecto, incluyendo nodos, tópicos y servicios, y se muestra la verificación de su funcionamiento mediante herramientas de inspección.

Estructura: introducción oficial de LabSIR, presentación del equipo y aportes, análisis y explicación del código, demostración de cada función, arquitectura ROS 2 (nodos, tópicos y servicios) y conclusiones.

---

## 13. Conclusiones

- Separar la lectura del teclado, el control manual y las rutinas automáticas en un único timer con una cola de pasos permitió cumplir la restricción de no bloquear el nodo: la tortuga puede dibujar una letra y, al mismo tiempo, el programa sigue atendiendo el teclado y los servicios. Usar `time.sleep()` dentro de un callback habría congelado tanto la lectura de teclas como la recepción de la pose.
- El control en lazo abierto por tiempo (velocidad × duración) es suficiente para figuras simples como el cuadrado y el triángulo, pero acumula error en cada segmento porque depende de la sincronía entre el timer del nodo y el ciclo de integración de turtlesim. Para las letras, que tienen muchos segmentos y curvas, fue necesario cerrar el lazo con la pose publicada en `/turtle1/pose`.
- El sistema líder-seguidor muestra cómo dos nodos independientes cooperan solo a través de tópicos y servicios: `turtle_follower` no conoce el código de `move_turtle.py`, únicamente lee la pose que publica `turtlesim`. Agregar el factor $\cos e$ a la velocidad lineal y una distancia de seguridad hizo que el seguimiento fuera estable y no invadiera al líder.
- Las herramientas de inspección (`ros2 node`, `ros2 topic`, `ros2 service` y `rqt_graph`) permitieron verificar que la arquitectura implementada coincide con la diseñada: un único publicador en `/turtle1/cmd_vel`, dos suscriptores de `/turtle1/pose` y los servicios usados para crear y reiniciar tortugas.
- En ROS 2 Lyrical las interfaces de turtlesim se movieron a `turtlesim_msgs`, por lo que el código escrito para distribuciones anteriores debe actualizar sus importaciones.

---

## Referencias

[1] LabSIR UN. *Intro Linux*. https://github.com/labsir-un/ROB_Intro_Linux

[2] LabSIR UN. *Intro ROS 2 Lyrical Luth (Ubuntu 26.04)*. https://github.com/labsir-un/Robotica_2026-II_Instalacion_ROS2_Lyrical_Ubuntu_26.04

[3] LabSIR UN. *Intro Turtlesim con ROS 2 Lyrical Luth*. https://github.com/labsir-un/Robotica_2026-II_Turtlesim_ROS2_Lyrical

[4] LabSIR UN. *Arquitectura de funcionamiento de ROS 2 Lyrical Luth*. https://github.com/labsir-un/Robotica_2026-II_Arquitectura_Funcionamiento_ROS2_Graph

[5] Open Robotics. *ROS 2 Lyrical Luth Installation Guide*. https://docs.ros.org/en/lyrical/Get-Started/Installation.html

[6] Open Robotics. *Using turtlesim, ros2, and rqt*. https://docs.ros.org/en/lyrical/Tutorials/Beginner-CLI-Tools/Introducing-Turtlesim/Introducing-Turtlesim.html

[7] Python Software Foundation. *termios — POSIX style tty control*. https://docs.python.org/3/library/termios.html

</div>
