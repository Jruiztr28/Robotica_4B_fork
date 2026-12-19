# Laboratorio 05 - PhantomX Pincher X100 con ROS 2 Lyrical Luth

**Robótica 2026-II - Universidad Nacional de Colombia, sede Bogotá - LabSIR**

| Integrante | Usuario GitHub |
|---|---|
| Juan Diego Ruiz Trejo | [Jruiztr28](https://github.com/Jruiztr28) |
| Carlos Guzmán Sandoval | [carlosguzmans](https://github.com/carlosguzmans) |

Este repositorio contiene la solución completa del Laboratorio 5: el paquete propio `px100_lab5` (ROS 2, Python) y los paquetes base del curso `pincher_control` y `pincher_description`, construidos a partir de la guía oficial. Con `px100_lab5` se controla el manipulador articulación por articulación y en conjunto. También calibra el cero, aplica los límites seguros y genera trayectorias interpoladas y sinusoidales. Además resuelve la cinemática directa e inversa, permite enseñar y reproducir poses, traza figuras con cinemática inversa y ejecuta una coreografía sincronizada con música.

> **Robot real (15 y 16/12/2026).** Las 15 actividades se hicieron con el PhantomX Pincher del KIT del laboratorio. El paquete quedó adaptado a sus medidas, a la convención q = 0 → brazo recto y a los sentidos de giro verificados en el robot (ver secciones 3 y 4). Cada actividad muestra primero los resultados del robot real; los de la versión de referencia (modelo de servo y RViz) quedan al final de cada sección.

> **Estado del trabajo.** Todo el software está implementado y se ejecutó completo de dos maneras: sin ROS, con un modelo de servo (`--offline`, carpeta `resultados/offline`), y con ROS 2 Lyrical + RViz en WSL usando el controlador del curso en modo `use_hardware:=false` (carpeta `resultados/rviz`, capturas en `evidencias/rviz`). Las gráficas de desempeño del README salen del modelo de servo porque este incluye retardo y error de cero; en RViz la posición "medida" es la que publica el controlador sin hardware. Cada figura indica su origen en la esquina. Los resultados del robot real están en `resultados/robot/` y las evidencias (salidas de los programas y videos) en `evidencias/robot/`.

## Contenido

1. [Descripción de la solución](#1-descripción-de-la-solución)
2. [Diagrama de flujo](#2-diagrama-de-flujo-de-las-acciones-del-robot)
3. [Actividades 1 y 2 - Preparación e identificación](#3-actividades-1-y-2---preparación-e-identificación-de-motores)
4. [Actividad 3 - Medición del robot y plano de planta](#4-actividad-3---medición-del-robot-y-plano-de-planta)
5. [Actividad 4 - Movimiento individual](#5-actividad-4---movimiento-individual)
6. [Actividad 5 - Calibración de cero](#6-actividad-5---calibración-de-cero-y-error-articular)
7. [Actividad 6 - Límites seguros](#7-actividad-6---límites-seguros)
8. [Actividades 7 y 8 - Movimiento simultáneo y secuencial](#8-actividades-7-y-8---movimiento-simultáneo-y-secuencial)
9. [Actividad 9 - Interpolación](#9-actividad-9---interpolación-de-trayectorias)
10. [Actividad 10 - Trayectoria sinusoidal](#10-actividad-10---trayectoria-sinusoidal)
11. [Actividad 11 - Cinemática directa](#11-actividad-11---cinemática-directa)
12. [Actividad 12 - Cinemática inversa](#12-actividad-12---cinemática-inversa)
13. [Actividad 13 - Enseñanza y repetición de poses](#13-actividad-13---enseñanza-y-repetición-de-poses)
14. [Actividad 14 - Trazado de figuras](#14-actividad-14---trazado-de-figuras)
15. [Actividad 15 - Coreografía](#15-actividad-15---coreografía-robótica)
16. [Videos](#16-videos)
17. [Conclusiones individuales](#17-conclusiones-individuales)

La guía paso a paso para instalar, ejecutar en RViz y ejecutar en el robot real está en [`GUIA_EJECUCION.md`](GUIA_EJECUCION.md).

---

## 1. Descripción de la solución

### Estructura del repositorio

```text
RoboticaLab5/
├── src/
│   ├── pincher_control/        # paquete base del curso (controlador DYNAMIXEL, GUI, escaneo de IDs)
│   ├── pincher_description/    # paquete base del curso (Xacro, mallas STL, RViz)
│   └── px100_lab5/             # paquete propio del laboratorio
│       ├── px100_lab5/
│       │   ├── kinematics.py       # DH, cinemática directa e inversa
│       │   ├── trajectories.py     # lineal, cúbica, quíntica, seno, tramos
│       │   ├── safety.py           # límites, mesa/base, velocidad
│       │   ├── robot.py            # interfaz ROS 2 / offline, registro, corrección de cero
│       │   ├── articular.py        # Act. 4      calibracion.py   # Act. 5
│       │   ├── limites.py          # Act. 6      movimientos.py   # Act. 7 y 8
│       │   ├── interpolacion.py    # Act. 9      sinusoidal.py    # Act. 10
│       │   ├── cinematica_directa.py # Act. 11   cinematica_inversa.py # Act. 12
│       │   ├── ensenanza.py        # Act. 13     trazado.py       # Act. 14
│       │   └── coreografia.py, marcar_tiempos.py # Act. 15
│       ├── config/lab5.yaml        # geometría, límites, offsets, ejecución
│       ├── config/coreografia.yaml # secciones de la canción y keyframes
│       ├── launch/lab5.launch.py   # controlador + TF del TCP + RViz
│       ├── rviz/lab5.rviz
│       └── test/                   # pruebas (pytest)
├── scripts/                    # instalación en WSL, ejecución completa, figuras
├── resultados/{offline,rviz,robot}/   # CSV, tablas y gráficas de cada actividad
├── evidencias/                 # capturas de RViz y del robot
└── docs/                       # diagrama de flujo y figuras de la documentación
```

### Arquitectura

```mermaid
flowchart LR
    P["Programas de las actividades<br/>(px100_lab5)"] --> R["robot.py<br/>seguridad · corrección de cero · registro"]
    R -- "/pincher/command<br/>sensor_msgs/JointState (rad)" --> C["pincher_controller<br/>(pincher_control)"]
    C -- "/joint_states" --> R
    C -- "/joint_states" --> S["robot_state_publisher"]
    S -- "/tf" --> V["RViz2"]
    T["static_transform_publisher<br/>link4 → tcp"] -- "/tf_static" --> V
    R -- "/lab5/trazo (Marker)" --> V
    C <-- "DYNAMIXEL SDK<br/>(use_hardware:=true)" --> H["Servos AX-12A<br/>ID 1 a 5"]
```

Las decisiones de diseño más importantes son:

- **Un solo punto de salida hacia el robot.** Ningún programa publica directamente en `/pincher/command`. Todos usan la clase `RobotBase` (`robot.py`), que valida antes de mover cada muestra de la trayectoria completa: límites seguros, que el codo, la muñeca y el TCP no bajen de la mesa ni entren en la base, y que la velocidad articular no pase de 120 °/s. Si una muestra falla, el programa **rechaza el movimiento y explica la causa**; nunca recorta el valor en silencio.
- **Trayectorias en tiempo real.** Los movimientos se planifican como trayectorias (quínticas por defecto) y se envían a 30 Hz. Por eso incluso un movimiento "simple" de la actividad 4 es suave y respeta la condición de usar trayectorias interpoladas para los movimientos grandes.
- **Corrección de cero transparente.** El comando enviado es `q_enviado = q_deseado + offset`, con los offsets que mide la actividad 5 y que se guardan en `config/calibracion.yaml`.
- **Mismos programas en tres modos.** `--offline` usa un modelo de servo (sin ROS ni robot) para probar y generar gráficas de referencia. Con `use_hardware:=false` se ve el movimiento en RViz, y con `use_hardware:=true` se mueve el robot real. Los resultados se guardan por separado en `resultados/offline`, `resultados/rviz` y `resultados/robot`.
- **Registro de todo.** Cada ejecución guarda en CSV, en grados, el valor deseado, el enviado y el medido (`/joint_states`). Con eso se calculan los errores y se dibujan las gráficas que pide el enunciado.

### Programas

| Actividad | Comando | Qué hace |
|---|---|---|
| 4 | `ros2 run px100_lab5 articular [--demo]` | Elegir articulación y ángulo; demo: 3 posiciones por articulación y HOME |
| 5 | `ros2 run px100_lab5 calibracion --verificar` | 5 posiciones por articulación, errores, offset de cero, verificación |
| 6 | `ros2 run px100_lab5 limites` | Exploración guiada de los extremos y guardado de `limites.yaml` |
| 7 | `ros2 run px100_lab5 movimientos simultaneo` | Las 5 configuraciones del enunciado |
| 8 | `ros2 run px100_lab5 movimientos comparar --config 2` | Secuencial vs simultáneo: tiempo, trayectoria del TCP, suavidad |
| 9 | `ros2 run px100_lab5 interpolacion` | Lineal, cúbica y quíntica entre dos configuraciones alejadas |
| 10 | `ros2 run px100_lab5 sinusoidal --articulacion codo` | 2 amplitudes × 2 frecuencias, error máximo y RMSE |
| 11 | `ros2 run px100_lab5 cinematica_directa --actividad7` | DH vs TF de RViz para las 5 configuraciones |
| 12 | `ros2 run px100_lab5 cinematica_inversa --pruebas` | 9 puntos: soluciones, codo arriba/abajo, límites, inalcanzables |
| 13 | `ros2 run px100_lab5 ensenanza` | Enseñar poses con el teclado, YAML, reproducir, cambiar tiempo, detener |
| 14 | `ros2 run px100_lab5 trazado --figura iniciales` | Cuadrado, triángulo, círculo o iniciales "JC" por IK |
| 15 | `ros2 run px100_lab5 coreografia` | Coreografía de 62 s validada y sincronizada por secciones |

Todos los programas aceptan `--offline`, y `bash scripts/generar_offline.sh` los corre todos en ese modo. `bash scripts/lab5_simulacion.sh` los corre todos en ROS 2 + RViz y además toma las capturas.

---

## 2. Diagrama de flujo de las acciones del robot

```mermaid
flowchart TD
    A([Inicio]) --> B["ros2 launch px100_lab5 lab5.launch.py<br/>controlador + robot_state_publisher + TF tcp + RViz"]
    B --> C{"¿Llega /joint_states?"}
    C -- no --> C1["Error: revisar launch, puerto USB,<br/>IDs y alimentación"] --> Z([Fin])
    C -- sí --> D["Cargar lab5.yaml + limites.yaml + calibracion.yaml<br/>publicar velocidad del perfil"]
    D --> E["Elegir programa (actividad 4 a 15)"]
    E --> F["Generar el objetivo<br/>ángulos · IK de puntos cartesianos · poses YAML · coreografía"]
    F --> G["Planificar trayectoria<br/>(lineal / cúbica / quíntica / seno)"]
    G --> H{"Validar TODAS las muestras<br/>límites seguros · mesa y base · velocidad"}
    H -- falla --> H1["Rechazar e informar la causa<br/>(no se envía nada)"] --> E
    H -- ok --> I["Enviar /pincher/command a 30 Hz<br/>q_enviado = q_deseado + offset de cero"]
    I --> J["Leer /joint_states y registrar<br/>deseado · enviado · medido"]
    J --> K{"¿Detener? (tecla, Ctrl+C,<br/>parada de software)"}
    K -- sí --> K1["Mantener la última posición<br/>y salir de forma ordenada"] --> Z
    K -- no --> L{"¿Fin de la trayectoria?"}
    L -- no --> I
    L -- sí --> M["Esperar llegada (tolerancia 2°)"]
    M --> N{"¿Más movimientos?"}
    N -- sí --> F
    N -- no --> O["Volver a HOME · guardar CSV, tablas y gráficas"] --> Z
```

---

## 3. Actividades 1 y 2 - Preparación e identificación de motores

> **Robot usado (15/12/2026):** PhantomX Pincher del KIT del laboratorio ([labsir-un/KIT_Phantom_X_Pincher_ROS2](https://github.com/labsir-un/KIT_Phantom_X_Pincher_ROS2)), con 5 servos AX-12A y **pinza de dedos**. No es el PX100 de Interbotix: con todos los servos en 512 el brazo queda **recto hacia arriba**. Desde el 15/12/2026 todo el paquete usa esa convención (**q = 0 → brazo recto**), que es la misma de `/joint_states`, de RViz y del controlador. RViz carga el modelo oficial del KIT ajustado a las medidas de la Actividad 3.

### Actividad 1 - Preparación del robot ✅

1. Fuente de 12 V del kit y cable USB del U2D2. En Windows: `usbipd attach --wsl --busid 1-4` (el U2D2 aparece como `0403:0000 USB Serial Converter`); en Ubuntu: `/dev/ttyUSB0`.
2. Escaneo: `ros2 run pincher_control scan_dynamixel --ros-args -p protocol_version:=1.0` → **IDs 1, 2, 3, 4 y 5, `model_number = 12` (AX-12A), protocolo 1.0, 1 Mbps**.
3. Posición leída con el brazo recto: raw 511-512 en los 5 motores (≈ 0 rad, ±0.3° = 1 tick).
4. `ros2 launch px100_lab5 lab5.launch.py use_hardware:=true motor_model:=ax12a`: comunicación inicializada en los 5 motores y RViz coincide con el robot real.

| Robot real | RViz |
|---|---|
| ![](evidencias/robot/act01_robot_real.jpeg) | ![](evidencias/robot/act01_rviz.jpeg) |

Observaciones: si la fuente de 12 V está apagada al lanzar, el controlador del curso falla con `Incorrect status packet` y deshabilita todo; se relanza después de encender la fuente. Se vieron lecturas perdidas esporádicas (`There is no status packet`, < 0.1 %) y un paquete corrupto que cerraba el controlador (`IndexError` en `read2ByteTxRx`); se parchó `control_servo.py` para tratarlo como lectura fallida.

### Actividad 2 - Identificación de motores ✅

Cada articulación se movió +20° desde la postura recta, una a la vez, comparando el robot real con RViz ([▶ YouTube](https://youtu.be/acGOqvONhm8) · copia: [`evidencias/robot/Act2.mp4`](https://github.com/Jruiztr28/RoboticaLab5/blob/main/evidencias/robot/Act2.mp4)).

| Articulación | ID | Signo en el controlador | Medido [°] | Movimiento del robot real (+20°) | ¿Coincide con RViz? |
|---|---|---|---|---|---|
| Base (`waist`) | 1 | +1 | +19.4 | gira antihorario visto desde arriba (hacia la caneca roja) | Sí |
| Hombro (`shoulder`) | 2 | +1 | +20.5 | se inclina hacia adelante (hacia la zona blanca y el poste) | Sí |
| Codo (`elbow`) | 3 | +1 | +20.2 | se inclina hacia adelante | Sí |
| Muñeca (`wrist`) | 4 | +1 | +19.6 | se inclina hacia adelante | Sí |
| Pinza (`gripper`) | 5 | +1 | +19.6 | se mueve hacia el otro lado de la biela (ver nota) | Sí |

**Corrección de signos.** El controlador del curso trae `joint_signs = [1, −1, −1, −1, 1]` y su launch (`pincher_system.launch.py`) no carga `config/ax12a.yaml`, así que esos signos por defecto eran los que se usaban siempre. Con este robot, el hombro, el codo y la muñeca quedaban al revés que en RViz: con el hombro en +30° el modelo se inclinaba hacia el poste y el robot real hacia el lado contrario, y al girar la base el robot real terminaba en la caneca amarilla cuando RViz iba a la roja. Se verificó con una prueba de referencias fijas (hombro, codo y muñeca a +30° y base a +90°) y se corrigió pasando `joint_signs = [1, 1, 1, 1, 1]` desde el launch. Las actividades se repitieron después de la corrección.

Nota de la pinza: su mecanismo es de biela. Cierra en −100° (13 mm entre dedos), abre al máximo en −15.2° (35 mm) y pasado ese ángulo **vuelve a cerrar** (no se tranca). Por eso desde 0° la pinza se mueve en el lado de la biela que no usan los programas: todos trabajan entre −100° (cerrada) y −15° (abierta).

---

## 4. Actividad 3 - Medición del robot y plano de planta ✅

Medidas con calibrador sobre el robot real en HOME (centros de los horns de los AX-12A), comparadas con el URDF del KIT.

| Magnitud | Medido [mm] | KIT [mm] |
|---|---|---|
| Placa del KIT → superficie del pedestal | 47.2 | 43.0 |
| Pedestal → eje del hombro (motor 2) | 79.5 | 75.0 |
| Pedestal → disco del motor de la base (motor 1) | 38.2 | 40.0 |
| Hombro → codo (L₂) | 106.0 | 99.5 |
| Desfase horizontal hombro → codo (Lm) | 0 | 0 |
| Codo → muñeca (L₃) | 106.0 | 99.5 |
| Muñeca → base inferior de la pinza | 65.5 | 64.5 |
| Muñeca → punta de los dedos | 110.0 | ~102 |
| Largo del dedo (base → fibra más lejana) | 43.0 | ~37 |
| Muñeca → TCP (centro del dedo, L₄) | 88.5 | 83.5 |
| Pinza abierta (máx., `gripper` = −15.2°) / cerrada (−100.0°) | 35 / 13 | — |
| Zona blanca: diámetro / centro → eje de la base | 145 / 96 (KIT) | 146 / 96 |

Geometría usada desde ahora (`config/lab5.yaml`, z = 0 en la placa del KIT bajo el eje de la base): d₁ = 126.7 mm (placa → hombro), L₂ = L₃ = 106 mm, Lm = 0, L₄ = 88.5 mm, `codo_cero` = 90° (q = 0 brazo recto). TCP en HOME a 427.2 mm sobre la placa; alcance del TCP 300.5 mm a la altura del hombro y 272.5 mm sobre la placa. La cinemática DH coincide con el URDF del KIT (TF `world → tcp`) con error 0.00 mm en 300 configuraciones aleatorias.

### Plano de planta

![Plano de planta](evidencias/robot/act03_plano_planta.png)

Tabla completa: [`evidencias/robot/act03_medidas.md`](evidencias/robot/act03_medidas.md).

El modelo de RViz (`src/pincher_description/urdf/robot.xacro`) se genera con [`scripts/robot_real/lab5_kit_urdf.py`](scripts/robot_real/lab5_kit_urdf.py) a partir del paquete `phantomx_pincher_description` del KIT, que `scripts/instalar_lab5_wsl.sh` descarga y copia al workspace. Para mover el robot real a mano con límites seguros está [`scripts/robot_real/lab5_sliders.py`](scripts/robot_real/lab5_sliders.py).

---

## 5. Actividad 4 - Movimiento individual ✅

`articular` muestra una tabla con la posición actual y los límites de cada articulación. Se elige una articulación (1-5) y se escribe el ángulo en grados. El movimiento sale con una trayectoria quíntica, partiendo de la posición actual, y cualquier valor fuera de los límites o que lleve el brazo a la mesa se rechaza con su motivo. Con `--demo` cada articulación recorre tres posiciones y vuelve a HOME:

| Articulación | Posiciones [°] |
|---|---|
| Base | 45, −45, 90 |
| Hombro | 30, −30, 15 |
| Codo | 45, −45, 30 |
| Muñeca | 60, −60, 30 |
| Pinza | −30 (abierta), −90 (cerrada), −50 |

**Robot real (16/12/2026).** `articular --demo` se ejecutó con el robot del KIT y RViz abierto, ya con los signos corregidos: las cinco articulaciones recorrieron sus tres posiciones, en el mismo sentido que el modelo, y volvieron a HOME (brazo recto) sin rechazos. Video: [▶ YouTube](https://youtu.be/LKD9HwQfXPI) · copia: [`evidencias/robot/Act4.mp4`](https://github.com/Jruiztr28/RoboticaLab5/blob/main/evidencias/robot/Act4.mp4). Salida del programa: [`evidencias/robot/act04_individual.txt`](evidencias/robot/act04_individual.txt).

La pinza se mueve entre −30° y −90° porque su mecanismo de biela abre al máximo en −15.2° y, pasado ese ángulo, vuelve a cerrar (Actividad 2).

Posición deseada (trayectoria quíntica) y medida por los servos en el robot real. La medida sigue a la deseada con unos 0.3 s de retraso, que es el tiempo que tarda el AX-12A en alcanzar la referencia a la velocidad configurada, y llega a la posición final en todos los movimientos:

![Actividad 4 - robot real](resultados/robot/act04_individual/act04_individual.png)

Primera posición de cada articulación en RViz (`articular --demo`, versión PX100 de referencia):

| Base 45° | Hombro 30° | Codo 45° | Muñeca 60° | Pinza 30° |
|---|---|---|---|---|
| ![](evidencias/rviz/act04_waist.png) | ![](evidencias/rviz/act04_shoulder.png) | ![](evidencias/rviz/act04_elbow.png) | ![](evidencias/rviz/act04_wrist.png) | ![](evidencias/rviz/act04_gripper.png) |

![Actividad 4](resultados/offline/act04_individual/act04_individual.png)

---

## 6. Actividad 5 - Calibración de cero y error articular ✅

`calibracion` envía cinco posiciones distribuidas en el rango seguro de cada articulación, con las demás en HOME:

| Articulación | Posiciones [°] |
|---|---|
| Base | ±60, ±30, 0 |
| Hombro | ±30, ±15, 0 (con +40° el TCP quedaría a 5 mm de la mesa) |
| Codo | ±40, ±20, 0 |
| Muñeca | ±60, ±30, 0 |
| Pinza | −90, −75, −60, −45, −30 (recorrido útil de la biela) |

En cada posición espera 1.2 s y promedia la posición reportada por el servo durante los últimos 0.6 s. Con eso calcula:

- el error de cada posición, $e_q = q_{deseado} - q_{medido}$;
- el error máximo, $\max|e_q|$;
- el error promedio, $\overline{|e_q|}$;
- el **desplazamiento de cero**, $\bar e_q$, el promedio con signo.

La corrección se implementa sumando ese desplazamiento a cada comando y se guarda en `config/calibracion.yaml`. Con `--verificar` el barrido se repite con la corrección activa.

**Resultado con el robot real (16/12/2026)**, con `ros2 run px100_lab5 calibracion --verificar` (salida completa en [`evidencias/robot/act05_calibracion.txt`](evidencias/robot/act05_calibracion.txt)):

| Articulación | Error máx. [°] | Error prom. \|e\| [°] | Desplazamiento de cero [°] |
|---|---|---|---|
| Base | 0.67 | 0.45 | +0.38 |
| Hombro | 1.38 | 0.85 | −0.10 |
| Codo | 1.10 | 0.63 | −0.47 |
| Muñeca | 0.76 | 0.25 | −0.18 |
| Pinza | 0.70 | 0.41 | +0.41 |

Con la corrección aplicada ($q_{enviado} = q_{deseado} + \bar e_q$):

| Articulación | Error máx. [°] | Error prom. \|e\| [°] |
|---|---|---|
| Base | 0.29 | 0.15 |
| Hombro | 1.43 | 0.82 |
| Codo | 1.41 | 0.90 |
| Muñeca | 0.53 | 0.34 |
| Pinza | 0.56 | 0.28 |

![Calibración - robot real](resultados/robot/act05_calibracion/act05_calibracion.png)

**Análisis.** Todos los errores están por debajo de 1.5°, que equivale a unos 5 pasos del AX-12A (0.29° por paso). La corrección de cero funciona donde el error es casi constante: en la base el error promedio baja de 0.45° a 0.15°, y en la pinza de 0.41° a 0.28°. En el hombro y el codo, en cambio, el error cambia de signo con la posición: con ángulos positivos el servo queda más allá de lo pedido y con negativos también, siempre alejándose de la vertical. Ese patrón no es un error de cero sino el efecto de la gravedad sobre el brazo combinado con el margen de cumplimiento (*compliance*) del AX-12A, que deja de corregir cuando el error es pequeño. Un desplazamiento constante no puede compensarlo, por eso el error de esas dos articulaciones no mejora (y en el codo empeora un poco, porque su desplazamiento promedio de −0.47° sale de mezclar errores de los dos signos). Para reducirlo habría que bajar el margen de cumplimiento o subir la pendiente del servo, o compensar la gravedad según la postura. La corrección quedó guardada en `config/calibracion.yaml` y todos los programas la aplican. La calibración se midió antes de corregir los signos (Actividad 2); como el error está en el espacio articular, al cambiar el signo de hombro, codo y muñeca solo cambia el signo de su desplazamiento de cero: `offsets_cero = [0.381, 0.098, 0.466, 0.176, 0.411]`.

<details><summary>Resultado de referencia con el modelo de servo (antes de tener el robot)</summary>

Resultado de referencia con el modelo de servo. El modelo incluye un error de cero sintético de [0.9, −1.4, 1.1, −0.6, 0.5]° para comprobar que el método lo detecta y lo corrige.

| Articulación | Error máx. [°] | Error prom. |e| [°] | Desplazamiento de cero [°] |
|---|---|---|---|
| Base | 0.92 | 0.90 | +0.90 |
| Hombro | 1.43 | 1.39 | -1.39 |
| Codo | 1.16 | 1.13 | +1.13 |
| Muñeca | 0.66 | 0.63 | -0.63 |
| Pinza | 0.56 | 0.51 | +0.51 |

Con la corrección aplicada:

| Articulación | Error máx. [°] | Error prom. |e| [°] |
|---|---|---|
| Base | 0.09 | 0.03 |
| Hombro | 0.05 | 0.02 |
| Codo | 0.12 | 0.04 |
| Muñeca | 0.08 | 0.02 |
| Pinza | 0.04 | 0.03 |

![Calibración](resultados/offline/act05_calibracion/act05_calibracion.png)


</details>

---

## 7. Actividad 6 - Límites seguros ✅

`limites` es un modo de exploración guiada:

1. Se elige la articulación (`j N`) y se mueve en pasos (`+5`, `-1`, ...) mirando el robot.
2. Durante la exploración el programa solo permite el rango del servo (±150°), y sigue rechazando posturas que lleven el brazo a la mesa.
3. Se marca el último ángulo libre de cada extremo (`i` / `s`) y se define el margen de seguridad (`m 10`).
4. Al guardar (`g`), se escribe `config/limites.yaml` con límite seguro = extremo libre ∓ margen. Desde ese momento **todos** los programas rechazan los valores fuera de esos límites.

Mientras no se mide en el robot, el sistema usa límites provisionales conservadores (`lab5.yaml`). Además siempre aplica la revisión geométrica, que impide que el codo y la muñeca bajen de 30 mm, que el TCP baje de 5 mm sobre la mesa y que el TCP entre en la base. Como referencia, `limites --estimar` busca con el modelo geométrico el primer choque contra la mesa desde HOME, sin conocer topes de cables ni choques de la pinza con el antebrazo:

| Articulación | Extremo inf. [°] | Motivo | Extremo sup. [°] | Motivo |
|---|---|---|---|---|
| Base | -150 | tope del servo | 150 | tope del servo |
| Hombro | -141 | el codo queda a z = 29 mm (mín. 30 mm) | 40 | el TCP queda a z = 1 mm (mín. 5 mm) |
| Codo | -150 | tope del servo | 57 | el TCP queda a z = 4 mm (mín. 5 mm) |
| Muñeca | -150 | tope del servo | 150 | tope del servo |
| Pinza | -90 | tope del servo | 90 | tope del servo |

| Articulación | Límite inferior [°] | Límite superior [°] | Margen de seguridad [°] |
|---|---|---|---|
| Base | −140 | 140 | 10 (tope del servo ±150) |
| Hombro | −95 | 95 | 55 (más la revisión de mesa) |
| Codo | −100 | 95 | 50 / 55 |
| Muñeca | −100 | 100 | 50 |
| Pinza | −45 | 45 | 45 |

*Límites provisionales* (usados hasta la Actividad 5).

**Límites medidos en el robot real (16/12/2026)** con `ros2 run px100_lab5 limites`, después de corregir los signos (Actividad 2). Cada articulación se llevó, desde HOME y con las demás quietas, en pasos de 5° y luego de 1°, hasta el último ángulo sin choques, sin tensar cables y sin que el servo se esforzara. Se usó un margen de 10°. El resultado quedó en `config/limites.yaml` y todos los programas lo aplican:

| Articulación | Extremos libres medidos [°] | Límite inferior [°] | Límite superior [°] |
|---|---|---|---|
| Base | −150 / 150 | −140 | 140 |
| Hombro | −80 / 40 | −70 | 30 |
| Codo | −120 / 150 | −110 | 140 |
| Muñeca | −100 / 110 | −90 | 100 |
| Pinza | 0 / 140 (y −100 en el otro lado, Act. 2) | −100 | 130 |

El hombro es la articulación más limitada hacia adelante (+30°). Cerca de los extremos del codo (140°) y de la muñeca (90°) el servo quedó a 4-6° de la referencia, una señal de que ya estaba cargado. Esto reduce el espacio de trabajo cerca de la mesa, y por eso los puntos de la Actividad 12 y las figuras de la Actividad 14 se ubicaron más altos que en la versión de referencia.

La pinza tiene dos lados de cierre porque su biela pasa por el punto de apertura máxima (−15.2°) y vuelve a cerrar. Todos los programas usan el lado negativo, entre −100° (cerrada, 13 mm) y −15° (abierta, 35 mm). Por eso el límite inferior se dejó en −100° sin margen, para poder agarrar objetos con la pinza cerrada, y el superior es el tope medido al otro lado (140°) menos el margen. Salida completa de la exploración: [`evidencias/robot/act06_limites.txt`](evidencias/robot/act06_limites.txt).

Con estos límites, la configuración 3 de la Actividad 7 (hombro 35°) queda fuera de rango y el programa la ajusta a 30°.

---

## 8. Actividades 7 y 8 - Movimiento simultáneo y secuencial ✅

**Simultáneo.** Las cinco articulaciones parten y llegan al mismo tiempo con un perfil quíntico, cuya duración la fija la articulación que más se desplaza (60 °/s de velocidad media máxima). Antes de mover se revisan las cinco configuraciones del enunciado. Con la geometría y los límites provisionales las cinco son seguras: la más exigente es la 4, `[85, −20, 55, 25, 0]`, que deja el TCP a 34 mm de la mesa. Si alguna configuración resulta insegura para el robot asignado, el programa la ajusta (recorte a los límites y retroceso del hombro hasta despejar la mesa) e imprime la justificación.

**Robot real (16/12/2026).** Video de las dos actividades: [▶ YouTube](https://youtu.be/rBKX7EC92q0) · copia: [`evidencias/robot/Act7y8.mp4`](https://github.com/Jruiztr28/RoboticaLab5/blob/main/evidencias/robot/Act7y8.mp4). Con los límites medidos en la Actividad 6, la configuración 3 (hombro 35°) quedó fuera de rango y el programa la ejecutó con el hombro en 30°, el límite superior seguro. Las otras cuatro se ejecutaron tal como las pide el enunciado. Posiciones del TCP con la geometría medida (q = 0 es el brazo recto):

| Configuración | q [°] | TCP x, y, z [mm] |
|---|---|---|
| 1 | 0, 0, 0, 0, 0 | 0.0, 0.0, 427.2 |
| 2 | 25, 25, 20, −20, 0 | 142.4, 66.4, 377.9 |
| 3 (ajustada) | −35, 30, −30, 30, 0 | 79.7, −55.8, 401.1 |
| 4 | 85, −20, 55, 25, 0 | 8.8, 100.8, 357.4 |
| 5 | 80, −35, 55, −45, 0 | −10.8, −61.0, 393.3 |

![Actividad 7 - robot real](resultados/robot/act07_simultaneo/act07_simultaneo.png)

Comparación de la Actividad 8 en el robot real, de HOME a la configuración 2 (posiciones medidas por los servos):

| Modo | Tiempo [s] | Recorrido TCP [mm] | Distancia directa [mm] | Jerk RMS [°/s³] |
|---|---|---|---|---|
| simultáneo | 1.78 | 170 | 160 | 370 |
| secuencial | 4.65 | 261 | 176 | 239 |

![Trayectoria del TCP - robot real](resultados/robot/act08_secuencial/act08_trayectoria_tcp.png)

Con el robot real se mantiene la conclusión del modelo: el secuencial tarda unas 2.6 veces más y el TCP recorre 1.5 veces más distancia, mientras que el simultáneo va casi en línea recta. Los tiempos reales son mayores que los planificados (1.0 s y 4.0 s) porque el AX-12A llega a cada referencia con retraso. En HOME el TCP está sobre el eje de la base, así que el primer movimiento del secuencial (solo la base) casi no lo desplaza. Las trayectorias medidas tienen quiebres porque los servos se leen a 20 Hz y algunas lecturas se pierden.

Versión de referencia (modelo de servo, geometría PX100). Las cinco configuraciones en RViz:

| 1: [0, 0, 0, 0, 0] | 2: [25, 25, 20, −20, 0] | 3: [−35, 35, −30, 30, 0] | 4: [85, −20, 55, 25, 0] | 5: [80, −35, 55, −45, 0] |
|---|---|---|---|---|
| ![](evidencias/rviz/act07_config1.png) | ![](evidencias/rviz/act07_config2.png) | ![](evidencias/rviz/act07_config3.png) | ![](evidencias/rviz/act07_config4.png) | ![](evidencias/rviz/act07_config5.png) |

![Actividad 7](resultados/offline/act07_simultaneo/act07_simultaneo.png)

**Secuencial (configuración 2).** Se mueve primero la base, luego el hombro, el codo, la muñeca y la pinza, cada una con su propio perfil quíntico.

| Modo | Tiempo [s] | Recorrido TCP [mm] | Distancia directa [mm] | Jerk RMS [°/s³] |
|---|---|---|---|---|
| simultáneo | 1.03 | 196 | 179 | 470 |
| secuencial | 4.03 | 421 | 180 | 242 |

![Trayectoria del TCP](resultados/offline/act08_secuencial/act08_trayectoria_tcp.png)

La comparación muestra lo siguiente:

- **Tiempo.** El secuencial suma los tiempos de cada articulación, y aquí tardó unas 4 veces más.
- **Trayectoria del TCP.** En el simultáneo el TCP sigue una curva suave, cercana a la línea directa. En el secuencial la trayectoria es una poligonal: primero un arco horizontal (solo la base) y luego tramos en el plano vertical del brazo, con más del doble de recorrido.
- **Suavidad.** Cada tramo secuencial es suave por sí mismo, con menor jerk RMS porque se reparte en más tiempo, pero el robot se detiene cuatro veces. El movimiento simultáneo es continuo, y es el que conviene para tareas y para la coreografía. El secuencial sirve para depurar, porque aísla el efecto de cada articulación.

---

## 9. Actividad 9 - Interpolación de trayectorias ✅

Movimiento entre A = [−75, −25, 45, 35, −20]° y B = [75, 20, −35, 50, 25]° en 4 s con los tres métodos:

- **Lineal:** $q(t)=q_0+(q_f-q_0)\,t/T$. Velocidad constante, con saltos al arrancar y frenar, lo que equivale a aceleración impulsiva.
- **Cúbica:** $q(t)=a_0+a_1t+a_2t^2+a_3t^3$ con $\dot q(0)=\dot q(T)=0$. Velocidad continua, pero la aceleración salta en los extremos.
- **Quíntica:** $q(t)=q_0+\Delta q\,(10s^3-15s^4+6s^5)$, $s=t/T$, con velocidad y aceleración nulas en los extremos. Es la más suave y la que usan todos los programas.

**Robot real (16/12/2026):**

| Método | Vel. máx Base [°/s] | Acel. máx Base [°/s²] | Error máx. seguimiento Base [°] |
|---|---|---|---|
| lineal | 37.5 | impulso | 26.66 |
| cubica | 56.2 | 56.2 | 39.95 |
| quintica | 70.3 | 54.1 | 50.43 |

![Interpolación base - robot real](resultados/robot/act09_interpolacion/act09_waist.png)

En el robot real el error de seguimiento es mucho mayor que en el modelo y crece con la velocidad pico de cada método. El controlador del curso configura los AX-12A con `moving_speed = 100`, unos 67 °/s, así que cuando la referencia se mueve más rápido el servo no la alcanza y se va quedando atrás; la base, además, mueve todo el brazo. La cúbica y la quíntica, que tienen mayor velocidad pico para el mismo tiempo, son las que más se atrasan, aunque llegan al mismo punto final sin los golpes de la lineal. Las gráficas de las demás articulaciones están en [`resultados/robot/act09_interpolacion`](resultados/robot/act09_interpolacion).

Versión de referencia (modelo de servo):

| Método | Vel. máx Base [°/s] | Acel. máx Base [°/s²] | Error máx. seguimiento Base [°] |
|---|---|---|---|
| lineal | 37.5 | impulso | 3.42 |
| cubica | 56.2 | 56.2 | 4.86 |
| quintica | 70.3 | 54.1 | 5.83 |

![Interpolación base](resultados/offline/act09_interpolacion/act09_waist.png)

Las gráficas de las demás articulaciones están en [`resultados/offline/act09_interpolacion`](resultados/offline/act09_interpolacion). La lineal llega con menor velocidad pico, pero sus arranques y frenadas son golpes de aceleración que en el robot real se sienten como sacudidas y exigen más corriente. La cúbica elimina el salto de velocidad, y la quíntica además el de aceleración, a cambio de una velocidad pico mayor (1.875·Δq/T frente a 1.5·Δq/T). El error de seguimiento crece con la velocidad pico por el retardo del servo.

---

## 10. Actividad 10 - Trayectoria sinusoidal ✅

$q(t) = q_0 + A\sin(2\pi f t)$ en el **codo**, con $q_0 = 20°$, $A \in \{10°, 25°\}$ y $f \in \{0.2, 0.5\}$ Hz, durante 3 periodos (mínimo 6 s). Antes de mover se verifica que $q_0 \pm A$ esté dentro de los límites, que el brazo no toque la mesa y que la velocidad pico $2\pi f A$ no supere 100 °/s.

**Robot real (16/12/2026):**

| A [°] | f [Hz] | Vel. pico [°/s] | Error máx. [°] | RMSE [°] | Retardo [ms] |
|---|---|---|---|---|---|
| 10 | 0.2 | 12.6 | 8.99 | 5.23 | 600 |
| 10 | 0.5 | 31.4 | 18.00 | 10.84 | 567 |
| 25 | 0.2 | 31.4 | 21.46 | 12.83 | 567 |
| 25 | 0.5 | 78.5 | 44.19 | 28.32 | 633 |

![Sinusoide - robot real](resultados/robot/act10_sinusoidal/act10_sinusoidal.png)

En el robot el retardo es de unos 600 ms, casi diez veces el del modelo, y es parecido en las cuatro pruebas. Con ese retardo, el error crece con la velocidad pico $2\pi fA$, como predice el modelo: las dos pruebas con 31.4 °/s dan errores parecidos (18 y 21°) y la de 78.5 °/s, que además supera la velocidad configurada en el servo (unos 67 °/s), llega a 44°. Las causas más probables del retardo son la velocidad limitada del servo, la lectura de posición a 20 Hz con algunos paquetes perdidos y la comunicación USB → WSL (usbipd) → controlador.

Versión de referencia (modelo de servo):

| A [°] | f [Hz] | Vel. pico [°/s] | Error máx. [°] | RMSE [°] | Retardo [ms] |
|---|---|---|---|---|---|
| 10 | 0.2 | 12.6 | 1.43 | 0.70 | 67 |
| 10 | 0.5 | 31.4 | 2.71 | 1.65 | 67 |
| 25 | 0.2 | 31.4 | 2.85 | 1.72 | 67 |
| 25 | 0.5 | 78.5 | 6.37 | 4.17 | 67 |

![Sinusoide](resultados/offline/act10_sinusoidal/act10_sinusoidal.png)

El error se debe sobre todo al retardo de seguimiento: la medida va atrasada respecto a la referencia. Por eso crece con la velocidad pico $2\pi fA$, y las pruebas (10°, 0.5 Hz) y (25°, 0.2 Hz), que tienen la misma velocidad pico, dan errores parecidos.

---

## 11. Actividad 11 - Cinemática directa ✅

### Parámetros Denavit–Hartenberg (convención estándar)

Con las medidas de la Actividad 3, el codo queda exactamente sobre el hombro ($L_m = 0$), así que el eslabón 2 mide $L_2$ y no hace falta desfase horizontal. Con q = 0 el brazo está recto hacia arriba, lo que en DH se traduce en un desfase de −90° en la articulación 2:

| i | θᵢ | dᵢ [mm] | aᵢ [mm] | αᵢ |
|---|---|---|---|---|
| 1 | q₁ | 126.70 | 0 | −90° |
| 2 | q₂ − 90° | 0 | 106.00 | 0° |
| 3 | q₃ | 0 | 106.00 | 0° |
| 4 | q₄ | 0 | 88.50 | 0° |

d₁ = 126.7 mm es la altura del eje del hombro sobre la placa del KIT (47.2 mm de pedestal + 79.5 mm), y a₄ = 88.5 mm llega hasta el centro de los dedos (TCP).

$$^{i-1}T_i=\begin{bmatrix}\cos\theta_i&-\sin\theta_i\cos\alpha_i&\sin\theta_i\sin\alpha_i&a_i\cos\theta_i\\ \sin\theta_i&\cos\theta_i\cos\alpha_i&-\cos\theta_i\sin\alpha_i&a_i\sin\theta_i\\0&\sin\alpha_i&\cos\alpha_i&d_i\\0&0&0&1\end{bmatrix},\qquad {}^0T_{TCP}={}^0T_1\,{}^1T_2\,{}^2T_3\,{}^3T_4\,R_x(90^\circ)$$

La rotación fija final deja el marco del TCP con x en la dirección de la pinza, y paralelo a los ejes de las articulaciones, de modo que roll = 0, pitch = q₂ + q₃ + q₄ − 90° (con q = 0 la pinza apunta hacia arriba, pitch = −90°) y yaw = q₁. Desarrollando el producto:

$$r = L_2\sin q_2 + L_3\sin(q_2+q_3) + L_4\sin(q_2+q_3+q_4)$$
$$z = d_1 + L_2\cos q_2 + L_3\cos(q_2+q_3) + L_4\cos(q_2+q_3+q_4)$$
$$x = r\cos q_1,\qquad y = r\sin q_1$$

El DH se validó contra el URDF del KIT ajustado a las medidas (la TF `world → tcp` que publica `robot_state_publisher` y dibuja RViz): coincide con error 0.00 mm en 300 configuraciones aleatorias.

**Robot real (16/12/2026).** `cinematica_directa --actividad7` lleva el robot a las cinco configuraciones de la Actividad 7 y compara la posición calculada con el DH con la TF de RViz, que se calcula con la posición medida por los servos:

| # | q1..q4 [°] | x | y | z | roll | pitch | yaw | x TF de RViz | y TF de RViz | z TF de RViz | pitch TF de RViz | dif. modelo [mm] | dif. deseado [mm] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0 0 0 0 | 0.0 | 0.0 | 427.2 | 0.0 | −90.0 | 0.0 | 1.0 | 0.0 | 427.2 | −89.7 | 0.000 | 1.00 |
| 2 | 25 25 20 −20 | 142.4 | 66.4 | 377.9 | 0.0 | −65.0 | 25.0 | 149.3 | 68.4 | 373.2 | −63.0 | 0.000 | 8.58 |
| 3 | −35 30 −30 30 | 79.7 | −55.8 | 401.1 | 0.0 | −60.0 | −35.0 | 85.7 | −59.1 | 399.0 | −58.6 | 0.000 | 7.18 |
| 4 | 85 −20 55 25 | 8.8 | 100.8 | 357.4 | 0.0 | −30.0 | 85.0 | 9.7 | 105.1 | 354.2 | −28.4 | 0.000 | 5.43 |
| 5 | 80 −35 55 −45 | −10.8 | −61.0 | 393.3 | 180.0 | −65.0 | −100.0 | −11.0 | −64.5 | 392.3 | −64.5 | 0.000 | 3.64 |

La **dif. modelo** (DH evaluado en la posición medida frente a la TF de RViz) es 0.000 mm en las cinco: el DH es el mismo modelo que muestra RViz. La **dif. deseado** (posición pedida frente a la que alcanzó el robot) es de 1 a 8.6 mm, porque los servos quedan 1-2° lejos de la referencia (Actividad 5) y en la punta del brazo eso se amplifica por la distancia de unos 300 mm. En la configuración 5, (roll, pitch, yaw) = (180°, −65°, −100°) es la misma orientación que (0°, −115°, 80°), que es la que da la fórmula pitch = q₂ + q₃ + q₄ − 90°: el extractor de ángulos limita el pitch a ±90° y por eso la expresa de la otra forma. Salida completa: [`evidencias/robot/act11_cinematica_directa.txt`](evidencias/robot/act11_cinematica_directa.txt).

<details><summary>Versión de referencia (geometría PX100, en RViz)</summary>

| # | q1..q4 [°] | x | y | z | roll | pitch | yaw | x TF de RViz | y TF de RViz | z TF de RViz | pitch TF de RViz | dif. modelo [mm] | dif. deseado [mm] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0 0 0 0 | 251.5 | -0.0 | 190.5 | 0.0 | 0.0 | 0.0 | 251.5 | -0.0 | 190.5 | 0.0 | 0.000 | 0.00 |
| 2 | 25 25 20 -20 | 227.0 | 105.9 | 46.0 | 0.0 | 25.0 | 25.0 | 227.3 | 105.6 | 46.4 | 24.9 | 0.000 | 0.52 |
| 3 | -35 35 -30 30 | 230.9 | -161.7 | 77.1 | 0.0 | 35.0 | -35.0 | 231.2 | -161.2 | 77.4 | 34.9 | 0.000 | 0.61 |
| 4 | 85 -20 55 25 | 12.0 | 136.8 | 34.1 | 0.0 | 60.0 | 85.0 | 11.8 | 136.5 | 33.8 | 60.1 | 0.000 | 0.50 |
| 5 | 80 -35 55 -45 | 29.6 | 168.0 | 206.0 | 0.0 | -25.0 | 80.0 | 29.5 | 168.4 | 205.0 | -24.6 | 0.000 | 1.10 |

La columna **dif. modelo** (DH evaluado en la posición publicada en `/joint_states` frente a la TF de RViz) es 0.000 mm en las cinco configuraciones: el modelo DH es idéntico al de RViz. La **dif. deseado**, de 0.5 a 1.1 mm, se debe a que el controlador redondea cada ángulo a un paso del AX-12A (0.29°), igual que lo hará el servo real. Las posiciones y orientaciones (roll, pitch, yaw) coinciden con lo que se observa en RViz:

| Config. 2 | Config. 3 | Config. 4 | Config. 5 |
|---|---|---|---|
| ![](evidencias/rviz/act11_config2.png) | ![](evidencias/rviz/act11_config3.png) | ![](evidencias/rviz/act11_config4.png) | ![](evidencias/rviz/act11_config5.png) |


</details>

`ros2 run px100_lab5 cinematica_directa q1 q2 q3 q4` imprime la tabla DH, x, y, z, roll, pitch, yaw y la matriz homogénea de cualquier configuración.

---

## 12. Actividad 12 - Cinemática inversa ✅

Entrada: $(x, y, z, \theta)$, donde θ es el ángulo de la pinza respecto a la horizontal, positivo hacia abajo y medido hacia afuera del eje de la base (θ = 90° apunta a la mesa).

1. **Base:** $q_1=\operatorname{atan2}(y,x)$ (*base al frente*, $r=\sqrt{x^2+y^2}$) o $q_1\pm180^\circ$ (*base girada*, $r<0$ y la pinza en el plano a $180^\circ-\theta$).
2. **Centro de la muñeca** en el plano del brazo: $u = r - L_4\cos\theta$, $v = z + L_4\sin\theta - d_1$.
3. **Codo** (dos eslabones $L_a$ y $L_3$): $\cos\delta=\dfrac{u^2+v^2-L_a^2-L_3^2}{2L_aL_3}$. Si $|\cos\delta|>1$ el punto **no es alcanzable**. $\delta=\pm\arccos(\cdot)$ da las dos ramas.
4. $\gamma_1=\operatorname{atan2}(v,u)-\operatorname{atan2}(L_3\sin\delta,\ L_a+L_3\cos\delta)$, y luego $q_2=\beta-\gamma_1$, $q_3=-(\gamma_1+\delta)-q_2$, $q_4=\theta-q_2-q_3$.
5. Cada solución se clasifica como **codo arriba** o **codo abajo** según si el codo queda sobre o bajo la recta hombro–muñeca. Se descartan las que violan límites o chocan con la mesa o la base, y se ejecuta la válida **más cercana** a la configuración actual (distancia euclidiana en el espacio articular).

Con la geometría medida, $L_m = 0$, así que $L_a = L_2 = 106$ mm y $\beta = 90^\circ$. Hay hasta cuatro soluciones (2 bases × 2 codos). La función se verificó con 1000 configuraciones aleatorias: siempre recupera la configuración original entre sus soluciones (`test_ik_ida_y_vuelta`).

![Espacio de trabajo](docs/figuras/espacio_trabajo.png)

**Robot real (16/12/2026).** Los puntos de prueba se adaptaron al espacio de trabajo y a los límites medidos de este robot (los de la versión PX100 quedaban fuera de límites). El error es la distancia entre el TCP pedido y el que resulta de la posición medida por los servos:

| # | Descripción | x, y, z [mm] | θ [°] | Soluciones | Válidas | q elegida [°] | Resultado | Error TCP [mm] |
|---|---|---|---|---|---|---|---|---|
| 1 | al frente, pinza horizontal | 180, 0, 200 | 0 | 4 | 1 | 0.0 −5.1 112.9 −17.7 | base frente, codo arriba | 8.0 |
| 2 | izquierda, pinza a 45° | 150, 90, 120 | 45 | 4 | 1 | 31.0 9.8 107.4 17.7 | base frente, codo arriba | 9.2 |
| 3 | derecha, cerca de la mesa | 130, −100, 60 | 60 | 4 | 1 | −37.6 29.8 110.9 9.3 | base frente, codo arriba | 5.8 |
| 4 | lateral, base a 90° | 0, 150, 200 | 20 | 4 | 2 | 90.0 −21.6 108.9 22.7 | base frente, codo arriba | 11.3 |
| 5 | pinza vertical hacia la mesa | 130, 30, 80 | 90 | 4 | 1 | 13.0 23.9 97.5 58.7 | base frente, codo arriba | 4.5 |
| 6 | alto, pinza apuntando arriba | 80, 0, 340 | −45 | 4 | 1 | 0.0 −37.7 88.6 −5.9 | base frente, codo arriba | 10.5 |
| 7 | codo arriba y codo abajo válidos | 100, 0, 350 | −15 | 4 | 2 | 0.0 −14.5 37.2 52.3 | base frente, codo arriba | 6.1 |
| 8 | fuera del alcance (no alcanzable) | 380, 0, 100 | 0 | 0 | 0 | — | NO ALCANZABLE | — |
| 9 | detrás del robot | −170, 0, 120 | 0 | 4 | 0 | — | ALCANZABLE GEOMÉTRICAMENTE, pero todas las soluciones violan límites. | — |

Los siete puntos alcanzables se resolvieron y ejecutaron; en los puntos 4 y 7 hay dos soluciones válidas y se eligió la más cercana a la configuración actual. El punto 8 está fuera del alcance máximo del TCP (300.5 mm) y el 9 exige girar la base 180°, fuera de ±140°, así que se informan sin mover el robot. El error de 4.5 a 11.3 mm se debe a que los servos quedan 1-2° lejos de la referencia (Actividad 5), sobre todo el hombro y el codo, que cargan el peso del brazo; en el modelo, con la misma IK, el error era menor a 1 mm. Salida completa: [`evidencias/robot/act12_cinematica_inversa.txt`](evidencias/robot/act12_cinematica_inversa.txt).

Versión de referencia (geometría PX100, en ROS 2 + RViz):

| # | Descripción | x, y, z [mm] | θ [°] | Soluciones | Válidas | q elegida [°] | Resultado | Error TCP [mm] |
|---|---|---|---|---|---|---|---|---|
| 1 | al frente, pinza horizontal | 200, 0, 120 | 0 | 4 | 1 | 0.0 -10.4 57.9 -47.5 | base frente, codo arriba | 0.2 |
| 2 | izquierda, pinza a 45° | 180, 90, 60 | 45 | 4 | 1 | 26.6 -2.0 30.0 17.0 | base frente, codo arriba | 0.6 |
| 3 | derecha, cerca de la mesa | 150, -120, 40 | 70 | 4 | 1 | -38.7 13.7 2.6 53.7 | base frente, codo arriba | 0.4 |
| 4 | lateral, base a 90° | 0, 190, 100 | 20 | 4 | 1 | 90.0 -21.1 53.6 -12.5 | base frente, codo arriba | 0.1 |
| 5 | pinza vertical hacia la mesa | 130, 30, 25 | 90 | 4 | 1 | 13.0 6.0 19.0 65.0 | base frente, codo arriba | 0.3 |
| 6 | alto, pinza apuntando arriba | 120, 0, 260 | -60 | 4 | 1 | 0.0 -36.8 55.4 -78.6 | base frente, codo arriba | 0.5 |
| 7 | codo arriba y codo abajo válidos | 220, 0, 160 | 45 | 4 | 2 | 0.0 18.7 -61.9 88.2 | base frente, codo arriba | 0.4 |
| 8 | fuera del alcance (no alcanzable) | 380, 0, 100 | 0 | 0 | 0 | — | NO ALCANZABLE | — |
| 9 | detrás del robot | -170, 0, 120 | 0 | 4 | 0 | — | ALCANZABLE GEOMÉTRICAMENTE, pero todas las soluciones violan límites. | — |

| Punto 1 | Punto 2 | Punto 3 | Punto 4 |
|---|---|---|---|
| ![](evidencias/rviz/act12_punto1.png) | ![](evidencias/rviz/act12_punto2.png) | ![](evidencias/rviz/act12_punto3.png) | ![](evidencias/rviz/act12_punto4.png) |
| **Punto 5 (pinza vertical)** | **Punto 6 (pinza hacia arriba)** | **Punto 7 (codo arriba elegido)** | |
| ![](evidencias/rviz/act12_punto5.png) | ![](evidencias/rviz/act12_punto6.png) | ![](evidencias/rviz/act12_punto7.png) | |

Detalle completo de soluciones por punto en `resultados/*/act12_cinematica_inversa/` y en la salida del programa. El punto 7 tiene codo arriba y codo abajo válidos, y se elige el más cercano. El punto 8 está fuera del alcance máximo (326 mm). El punto 9 es alcanzable geométricamente, pero exige girar la base 180° o doblar el codo más allá de sus límites, así que se informa y no se mueve el robot.

---

## 13. Actividad 13 - Enseñanza y repetición de poses ✅

`ensenanza` es un modo de enseñanza con teclado:

| Tecla | Acción |
|---|---|
| 1-5 | elegir articulación |
| ← / → | mover la articulación −paso / +paso |
| ↑ / ↓ | cambiar el paso (1, 2, 5, 10, 20°) |
| g | guardar la configuración actual, pidiendo un nombre |
| l | listar las poses |
| b | borrar la última pose |
| t | cambiar el tiempo de transición |
| p | reproducir en el orden registrado (espacio o x la **detiene** en el acto) |
| q | guardar y salir |

Las poses se guardan en `config/poses.yaml`, por ejemplo:

```yaml
tiempo_transicion: 2.0
pausa: 0.4
unidades: grados
articulaciones: [waist, shoulder, elbow, wrist, gripper]
poses:
- nombre: reposo
  q: [0.0, 0.0, 0.0, 0.0, 0.0]
- nombre: mirar_izquierda
  q: [60.0, -10.0, 20.0, 10.0, 0.0]
...
```

La reproducción une las poses con tramos quínticos y valida antes de empezar que ninguna transición supere la velocidad permitida. Si la supera, pide un tiempo de transición mayor. `--demo` enseña 8 poses, las reproduce con transiciones de 2.5 s y 2.0 s, y luego una vez más, detenida a los 5 s (a los 5 s el robot se queda quieto donde estaba). Con el robot del KIT las transiciones se alargaron (antes 2.0 y 1.4 s) porque los cambios de 110° del codo superaban la velocidad permitida.

**Robot real (16/12/2026).** Video: [▶ YouTube](https://youtu.be/yJH6YmqJMk8) · copia: [`evidencias/robot/Act13y14.mp4`](https://github.com/Jruiztr28/RoboticaLab5/blob/main/evidencias/robot/Act13y14.mp4). Poses enseñadas ([`resultados/robot/act13_ensenanza/poses_demo.yaml`](resultados/robot/act13_ensenanza/poses_demo.yaml)):

| # | Pose | Base | Hombro | Codo | Muñeca | Pinza |
|---|---|---|---|---|---|---|
| 1 | reposo | 0 | 0 | 0 | 0 | 0 |
| 2 | mirar_izquierda | 60 | −10 | 110 | 10 | −57.6 |
| 3 | recoger_izq | 60 | 5 | 110 | 40 | −27.6 |
| 4 | cerrar_pinza | 60 | 5 | 110 | 40 | −77.6 |
| 5 | levantar | 30 | −15 | 100 | −10 | −77.6 |
| 6 | mirar_derecha | −50 | 0 | 115 | 20 | −77.6 |
| 7 | soltar_der | −50 | 5 | 110 | 40 | −27.6 |
| 8 | saludo | 0 | −30 | 50 | −20 | −32.6 |

![Enseñanza - robot real](resultados/robot/act13_ensenanza/act13_ensenanza.png)

Versión de referencia (modelo de servo):

![Enseñanza](resultados/offline/act13_ensenanza/act13_ensenanza.png)

---

## 14. Actividad 14 - Trazado de figuras ✅

El trazado es **virtual en RViz** (y con marcador si el docente aprueba el soporte). Así se define y se ejecuta cada figura:

- **Definición.** La figura se define con puntos cartesianos en un plano horizontal, con 80 mm de lado o diámetro. Con el robot del KIT el plano está a z = 90 mm sobre la placa, centrado en (120, 0) mm, sobre la zona blanca, con la pinza inclinada θ = 75°: con el hombro limitado a +30° (Actividad 6) no se alcanzan puntos más bajos. En la versión de referencia era z = 30 mm, centro (190, 0) mm y θ = 60°. El círculo se aproxima con 72 segmentos y las iniciales "JC" se escriben con trazos.
- **Muestreo.** Cada trazo se recorre a 25 mm/s con un perfil quíntico sobre la longitud de arco. Entre trazos la pinza sube 25 mm.
- **Cinemática inversa.** Cada muestra (cada 33 ms) se resuelve con la cinemática inversa, eligiendo la solución más cercana a la anterior. Si hay un salto de más de 15° o un punto no alcanzable, se rechaza la figura antes de mover.
- **Visualización.** En RViz el trazo deseado aparece en verde y el recorrido real del TCP en rojo (tópico `/lab5/trazo`).

**Robot real (16/12/2026).** Video: [▶ YouTube](https://youtu.be/yJH6YmqJMk8) · copia: [`evidencias/robot/Act13y14.mp4`](https://github.com/Jruiztr28/RoboticaLab5/blob/main/evidencias/robot/Act13y14.mp4) (después de la Actividad 13). El error de trazo compara cada punto pedido con la posición del TCP calculada con la posición medida por los servos:

| Figura | Puntos | Duración [s] | Error medio [mm] | Error máximo [mm] |
|---|---|---|---|---|
| Cuadrado | 834 | 27.8 | 4.38 | 12.31 |
| Triángulo | 654 | 21.8 | 4.07 | 8.05 |
| Círculo | 680 | 22.7 | 4.44 | 9.19 |
| Iniciales JC | 836 | 27.9 | 5.33 | 10.83 |

| Cuadrado | Triángulo |
|---|---|
| ![](resultados/robot/act14_trazado/act14_cuadrado.png) | ![](resultados/robot/act14_trazado/act14_triangulo.png) |
| **Círculo** | **Iniciales JC** |
| ![](resultados/robot/act14_trazado/act14_circulo.png) | ![](resultados/robot/act14_trazado/act14_iniciales.png) |

El error medio de 4 a 5 mm viene del retraso del servo y de su error de posición (Actividades 5 y 10); los máximos aparecen en las esquinas y en los cambios de trazo, donde el robot frena y arranca.

Versión de referencia (modelo de servo):

| Cuadrado | Triángulo |
|---|---|
| ![](resultados/offline/act14_trazado/act14_cuadrado.png) | ![](resultados/offline/act14_trazado/act14_triangulo.png) |
| **Círculo** | **Iniciales JC** |
| ![](resultados/offline/act14_trazado/act14_circulo.png) | ![](resultados/offline/act14_trazado/act14_iniciales.png) |

Con el modelo de servo y la corrección de cero aplicada, el error medio de trazo es de 0.8 mm (máximo 2.8 mm). En ROS 2 + RViz el error medio fue de 0.43 a 0.49 mm (máximo 1.3 mm), limitado por la resolución de 0.29° del controlador.

Trazos en RViz (verde: trayectoria deseada; rojo: recorrido del TCP), en el momento en que el robot termina cada figura:

| Cuadrado | Triángulo | Círculo | Iniciales JC |
|---|---|---|---|
| ![](evidencias/rviz/act14_cuadrado.png) | ![](evidencias/rviz/act14_triangulo.png) | ![](evidencias/rviz/act14_circulo.png) | ![](evidencias/rviz/act14_iniciales.png) |

---

## 15. Actividad 15 - Coreografía robótica ✅

La coreografía (`config/coreografia.yaml`) dura **1:00** sobre **"Dubidubidu" (Chipi Chipi Chapa Chapa) de Christell**, la opción 1 del enunciado. Usa el primer minuto del video de la canción, dividido en cuatro secciones:

| Sección | Tiempo en el video | Qué hace el robot |
|---|---|---|
| Intro sin voz | 0:00 – 0:19 | se despierta, hace una reverencia y se incorpora |
| Estrofa 1, parte 1 | 0:19 – 0:32 | mira a izquierda y derecha, abajo y arriba, al ritmo |
| Estrofa 1, parte 2 | 0:32 – 0:45 | "picoteo" y mirada hacia arriba, como el gato del meme |
| Coro ("chipi chipi chapa chapa… dubi dubi daba daba") | 0:45 – 1:00 | la pinza abre y cierra al ritmo, el brazo hace la "ola" y termina con un giro de la base |

Usa las cinco articulaciones (base de −55° a 90°, hombro de −30° a 20°, codo de 0° a 115°, muñeca de −45° a 40° y pinza de −88° a 0°), empieza y termina en HOME, y se valida completa antes de moverse: límites, mesa, velocidad ≤ 110 °/s (pico de 83 °/s, en el codo) y duración ≥ 45 s.

**Sincronización.** Cada keyframe se ubica como fracción de una sección de la canción, así que basta con cambiar los tiempos de inicio de las secciones para reacomodar toda la coreografía. Se pueden marcar con `ros2 run px100_lab5 marcar_tiempos` (Enter al empezar la canción y espacio en cada cambio de sección), o escribirlos en el YAML, como se hizo aquí con los tiempos del video. Al ejecutar hay una cuenta regresiva y la canción se pone en el instante en que aparece "¡PLAY!"; `desfase` en el YAML corrige un adelanto o atraso.

**Robot real (16/12/2026).** Video: [▶ YouTube](https://youtu.be/WIluJY9uHrU) · copia: [`evidencias/robot/Act15.mp4`](https://github.com/Jruiztr28/RoboticaLab5/blob/main/evidencias/robot/Act15.mp4). La coreografía se ejecutó completa y terminó en HOME.

![Coreografía - robot real](resultados/robot/act15_coreografia/act15_coreografia.png)

---

## 16. Videos

Todos los videos comienzan con la introducción oficial de LabSIR y están publicados en YouTube; "copia" enlaza el archivo guardado en el repositorio.

| Video | Enlace |
|---|---|
| Identificación de motores (Act. 2) | [▶ YouTube](https://youtu.be/acGOqvONhm8) · copia: [`evidencias/robot/Act2.mp4`](https://github.com/Jruiztr28/RoboticaLab5/blob/main/evidencias/robot/Act2.mp4) |
| Movimiento individual (Act. 4) | [▶ YouTube](https://youtu.be/LKD9HwQfXPI) · copia: [`evidencias/robot/Act4.mp4`](https://github.com/Jruiztr28/RoboticaLab5/blob/main/evidencias/robot/Act4.mp4) |
| Movimiento simultáneo y secuencial (Act. 7 y 8) | [▶ YouTube](https://youtu.be/rBKX7EC92q0) · copia: [`evidencias/robot/Act7y8.mp4`](https://github.com/Jruiztr28/RoboticaLab5/blob/main/evidencias/robot/Act7y8.mp4) |
| Enseñanza de poses y trazado de figuras (Act. 13 y 14) | [▶ YouTube](https://youtu.be/yJH6YmqJMk8) · copia: [`evidencias/robot/Act13y14.mp4`](https://github.com/Jruiztr28/RoboticaLab5/blob/main/evidencias/robot/Act13y14.mp4) |
| Coreografía (Act. 15) | [▶ YouTube](https://youtu.be/WIluJY9uHrU) · copia: [`evidencias/robot/Act15.mp4`](https://github.com/Jruiztr28/RoboticaLab5/blob/main/evidencias/robot/Act15.mp4) |

---

## 17. Conclusiones individuales

**Juan Diego Ruiz Trejo.** Lo que más me dejó este laboratorio es que un modelo que coincide con RViz no garantiza que coincida con el robot. Durante varias actividades el robot real se movía en espejo respecto al modelo y lo atribuimos primero a la base; solo cuando usamos referencias fijas del KIT (el poste y las canecas) en lugar de la pantalla vimos que el problema estaba en el hombro, el codo y la muñeca, y que el launch del curso nunca cargaba el archivo de configuración, así que los cambios de signo no llegaban al controlador. La lección fue verificar cada cambio con una prueba que no dependa del punto de vista y leer directamente el parámetro que usa el nodo. También comprobé que la seguridad se diseña en el software antes de encender los motores: como todas las trayectorias pasan por un solo punto que revisa límites, altura sobre la mesa y velocidad, los errores de configuración se tradujeron en movimientos rechazados y no en choques. Por último, el robot real mostró lo que el modelo no tenía: un retraso de unos 600 ms por la velocidad limitada del AX-12A y errores de 1-2° que dependen de la gravedad, que una corrección de cero constante no puede compensar y que en la punta del brazo se vuelven varios milímetros.

**Carlos Guzmán Sandoval.** Comparar los movimientos simultáneo y secuencial, y las interpolaciones lineal, cúbica y quíntica, me mostró que la forma de llegar a un punto importa tanto como el punto. La quíntica, con velocidad y aceleración nulas en los extremos, evita los golpes que produce la lineal, y el movimiento simultáneo da trayectorias del TCP más cortas y continuas que el secuencial. La cinemática inversa deja claro que una misma posición puede tener varias soluciones (codo arriba o abajo, base al frente o girada) y que elegir la más cercana a la configuración actual evita saltos bruscos, algo clave al trazar figuras y al reproducir poses.

---

## Referencias

- LabSIR, *Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical* (paquetes base del curso).
- LabSIR, *KIT_Phantom_X_Pincher_ROS2* y *3DModels_KIT_Phantom_Pincher_X100*.
- ROBOTIS, *AX-12A e-Manual* y *DYNAMIXEL SDK*.
- M. W. Spong, S. Hutchinson y M. Vidyasagar, *Robot Modeling and Control*, Wiley.
- J. J. Craig, *Introduction to Robotics: Mechanics and Control*, Pearson.
