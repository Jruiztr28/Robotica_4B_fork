<div align="center">
<picture>
    <source srcset="https://imgur.com/5bYAzsb.png" media="(prefers-color-scheme: dark)">
    <source srcset="https://imgur.com/Os03JoE.png" media="(prefers-color-scheme: light)">
    <img src="https://imgur.com/Os03JoE.png" alt="Escudo UNAL" width="320px">
</picture>

<h3>Robótica 2026-II · Universidad Nacional de Colombia · LabSIR</h3>

<h1>Proyecto final · Estación 4: Inspección y entrega</h1>

<h3>Rutina de verificación de tuberías PVC con PhantomX Pincher X100, visión artificial y ROS 2</h3>

<p>
  <img alt="ROS 2 Lyrical" src="https://img.shields.io/badge/ROS%202-Lyrical%20Luth-22314E?logo=ros&logoColor=white">
  <img alt="Ubuntu 26.04" src="https://img.shields.io/badge/Ubuntu-26.04%20LTS-E95420?logo=ubuntu&logoColor=white">
  <img alt="Raspberry Pi 5" src="https://img.shields.io/badge/Raspberry%20Pi-5-A22846?logo=raspberrypi&logoColor=white">
  <img alt="Python" src="https://img.shields.io/badge/Python-3.14-3776AB?logo=python&logoColor=white">
  <img alt="OpenCV" src="https://img.shields.io/badge/OpenCV-4.10-5C3EE8?logo=opencv&logoColor=white">
  <img alt="YOLO" src="https://img.shields.io/badge/YOLO26n-ONNX-111F68?logo=onnx&logoColor=white">
  <img alt="Dynamixel" src="https://img.shields.io/badge/Dynamixel-AX--12A-FF6600?logo=robotis&logoColor=white">
</p>

<img src="media/img/demo_rutina.jpg" alt="HMI, cámara y robot durante la rutina" width="90%">

<p><b>Profesores:</b> Pedro Fabián Cárdenas Herrera · Manuel Felipe Carranza Montenegro</p>

</div>

---

## 🎬 Video del robot real

<div align="center">
<a href="https://youtu.be/EsncyffN6Q4"><img src="https://img.youtube.com/vi/EsncyffN6Q4/maxresdefault.jpg" alt="Ver el video en YouTube" width="70%"></a>

**[▶ Ver en YouTube: Rutina de verificación de tuberías PVC - Phantom Pincher X100](https://youtu.be/EsncyffN6Q4)**

<sub>El video inicia con la introducción de LabSIR. Copia del archivo en el repositorio del proyecto: <a href="https://github.com/Jruiztr28/RoboticaProyectoFinal/blob/main/media/video/video_proyecto_final.mp4"><code>video_proyecto_final.mp4</code></a></sub>
</div>

> 🗂️ **Repositorio del proyecto:** [Jruiztr28/RoboticaProyectoFinal](https://github.com/Jruiztr28/RoboticaProyectoFinal)
>
> 📑 **Presentación:** [`docs/Estacion4_Pincher_P4.pptx`](docs/Estacion4_Pincher_P4.pptx) · 📄 **Informe técnico:** [`docs/Informe_tecnico_PhantomX_Pincher_vision_ROS2.pdf`](docs/Informe_tecnico_PhantomX_Pincher_vision_ROS2.pdf)

## Contenido

1. [Resumen](#1-resumen)
2. [Integrantes](#2-integrantes)
3. [La estación dentro de la línea](#3-la-estación-dentro-de-la-línea)
4. [Hardware y plano de planta](#4-hardware-y-plano-de-planta)
5. [Arquitectura ROS 2](#5-arquitectura-ros-2)
6. [Diagrama de flujo de la rutina](#6-diagrama-de-flujo-de-la-rutina)
7. [Visión: detección y veredicto](#7-visión-detección-y-veredicto)
8. [Calibración cámara → robot](#8-calibración-cámara--robot)
9. [Cinemática y movimiento seguro](#9-cinemática-y-movimiento-seguro)
10. [Estrategia de agarre y alcance](#10-estrategia-de-agarre-y-alcance)
11. [HMI del operador](#11-hmi-del-operador)
12. [Resultados](#12-resultados)
13. [Ejecución](#13-ejecución)
14. [Paquetes del workspace](#14-paquetes-del-workspace)
15. [Hallazgos y trabajo futuro](#15-hallazgos-y-trabajo-futuro)
16. [Estructura del repositorio](#16-estructura-del-repositorio)

---

## 1. Resumen

La estación es un **inspector de calidad automático**. Una cámara cenital mira cada pieza de PVC que llega al disco blanco, un modelo **YOLO** reconoce la pieza (unión, tee o codo), cuenta los tubos que tiene puestos y detecta daños. Con eso decide un veredicto y el **PhantomX Pincher** lleva la pieza a la caneca que le corresponde:

| Veredicto | Condición | Destino |
| :-- | :-- | :-- |
| 🟢 **Aprobado** | Tiene todos los tubos de su receta y no está dañada | Caneca verde |
| 🟡 **Reproceso** | Le faltan tubos, pero se puede completar | Caneca amarilla |
| 🔴 **Rechazado** | Está dañada o no tiene ningún tubo | Caneca roja |

Todo corre en una **Raspberry Pi 5** con **ROS 2 Lyrical** junto al robot; el PC del operador solo observa y da órdenes por Wi-Fi. En la sesión del 17 de diciembre de 2026 la rutina entregó **32 de 34 piezas (94 %)**, con ciclos de **25 a 30 s** y un error de calibración cámara-robot de **3,0 mm**.

```mermaid
flowchart LR
    A["📷 Mira<br/>la cámara toma la foto"] --> B["🧠 Decide<br/>YOLO reconoce y cuenta tubos"]
    B --> C["🦾 Recoge<br/>IK + agarre seguro"]
    C --> D["🗑️ Entrega<br/>caneca verde, amarilla o roja"]
    D -->|siguiente pieza| A
```

## 2. Integrantes

| Integrante | Rol | GitHub | Correo |
| :-- | :-- | :-- | :-- |
| **Carlos Daniel Guzmán Sandoval** | Visión y calibración | [@carlosguzmans](https://github.com/carlosguzmans) | cguzmansa@unal.edu.co |
| **Juan Diego Ruiz Trejo** | HMI e integración | [@Jruiztr28](https://github.com/Jruiztr28) | jruiztr@unal.edu.co |
| **Alejandro Jiménez Zabala** | Pincher y ROS 2 | [@alejojimenezz](https://github.com/alejojimenezz) | ajimenezz@unal.edu.co |
| **Juan David Molina** | Pruebas y documentación | [@JMolinaG2024](https://github.com/JMolinaG2024) | jumolinago@unal.edu.co |

## 3. La estación dentro de la línea

La línea de tuberías tiene cuatro estaciones; cada una empieza cuando la anterior le confirma que terminó. Nosotros somos la **última**: el control de calidad final.

```mermaid
flowchart LR
    E1["1 · Clasificar<br/>ABB Caín + P1"] --> E2["2 · Orientar<br/>Epson Junior + P2"] --> E3["3 · Ensamblar<br/>Motoman + P3"] --> E4["4 · Verificar<br/>ABB Abel + P4<br/><b>(nosotros)</b>"]
    style E4 fill:#1F3A7A,color:#fff,stroke:#1F3A7A
```

La guía pide que el Pincher posicione la pieza, la cámara la verifique y el ABB **Abel** la deposite. **En la implementación actual el Pincher deja cada pieza directamente en la caneca de su veredicto**: las canecas hacen las veces de la banda de Abel. El intercambio con Abel (estados `IDLE · READY · RUN · WAIT · DONE · FAULT` y confirmación de entrega) queda como trabajo futuro.

<div align="center"><img src="media/img/estacion4_guia.jpg" alt="Figura conceptual de la estación 4" width="55%"><br><sub>Figura conceptual de la estación 4 (guía del proyecto).</sub></div>

## 4. Hardware y plano de planta

| Elemento | Detalle |
| :-- | :-- |
| Robot | PhantomX Pincher X100: 5 servos Dynamixel **AX-12A** (IDs 1–5, protocolo 1.0, 1 Mbps) por adaptador FTDI `/dev/ttyUSB0` |
| Cámara | USB cenital sobre el disco, `/dev/video0`, 640×480 |
| Computador | **Raspberry Pi 5** (Ubuntu 26.04.1, ROS 2 Lyrical, Python 3.14, OpenCV 4.10), 7,7 GiB de RAM |
| Red | Wi-Fi LabSIR, `ROS_DOMAIN_ID=57`; la Pi se anuncia como `pincher.local` |
| PC del operador | HMI, RViz y video en el navegador (puerto 8080) |

El plano usa el marco de la base del robot y la misma orientación que la imagen de la cámara: **+x hacia abajo, +y hacia la derecha**.

<div align="center"><img src="docs/plano_de_planta.png" alt="Plano de planta de la estación 4" width="70%"></div>

| Elemento | Posición (x, y, z) [mm] |
| :-- | :-- |
| Centro del disco de inspección | (95,7; 0) · Ø 73 mm · zona aceptada r = 80 mm |
| Caneca verde (aprobado) | (170, 78, 85) |
| Caneca amarilla (reproceso) | (−15, −130, 60) |
| Caneca roja (rechazado) | (−15, 130, 60) |
| Caneca azul | no la usa la rutina |

## 5. Arquitectura ROS 2

El sistema está dividido en **8 nodos** que se comunican por **tópicos**. Cada nodo tiene un solo trabajo: la cámara captura, el evaluador decide, la rutina planea y el controlador es el **único** que escribe en los servos.

```mermaid
flowchart LR
    cam(["/usb_cam"]) -->|/image_raw| eval(["/evaluador_recetas<br/>YOLO"])
    eval -->|/estado_piezas · JSON 2 Hz| rvc(["/rutina_vision_camara"])
    eval -->|/image_recetas| web(["/web_video_server<br/>:8080"])
    cam -->|/image_raw| web
    rvc -. "misma pieza en memoria<br/>(mismo proceso)" .- rv(["/rutina_vision"])
    rv -->|/pincher/command · 25 Hz| ctrl(["/pincher_controller<br/>Dynamixel"])
    ctrl -->|/pincher/joint_states_raw · 20 Hz| bridge(["/pincher_lab5_bridge<br/>convención DH"])
    bridge -->|/joint_states| rv
    bridge -->|/joint_states| rsp(["/robot_state_publisher"])
    rsp -->|/tf| rviz(["RViz · gemelo virtual"])
    rvc -->|/rutina/pieza_entregada| hmi(["HMI del operador"])
    classDef n fill:#1F3A7A,color:#fff,stroke:#1F3A7A;
    class cam,eval,rvc,rv,ctrl,bridge,rsp,web n;
```

<div align="center"><img src="media/img/grafo_nodos.png" alt="Grafo de nodos ROS 2 en ejecución" width="95%"><br><sub>Grafo real de la captura del 17/12/2026 (8 nodos, 21 tópicos). Izquierda: la visión decide. Derecha: el control mueve.</sub></div>

### Nodos

| Nodo | Paquete / ejecutable | Función |
| :-- | :-- | :-- |
| `/usb_cam` | `usb_cam` | Captura la cámara (640×480, YUYV) |
| `/evaluador_recetas` | `detector_pvc` / `recetas` | Corre YOLO (5 clases), asocia tubos y daños a cada pieza y decide el veredicto |
| `/rutina_vision` | `pincher_vision` / `rutina_vision` | Lado robot de la rutina: planea y envía trayectorias a 25 Hz |
| `/rutina_vision_camara` | `pincher_vision` / `rutina_vision` | Lado visión de la rutina: escucha las evaluaciones y publica el resultado de cada ciclo |
| `/pincher_controller` | `pincher_control` / `control_servo` | Único dueño de `/dev/ttyUSB0`: escribe Goal Position y lee Present Position a 20 Hz |
| `/pincher_lab5_bridge` | `pincher_lab5` / `joint_bridge` | Traduce la medición del controlador a la convención DH (`q_DH = signo · q_ctrl`) |
| `/robot_state_publisher` | `robot_state_publisher` | Transformadas del URDF DH para RViz |
| `/web_video_server` | `web_video_server` | Sirve las imágenes por HTTP (MJPEG, puerto 8080) |

### Tópicos principales

| Tópico | Tipo | Publica → escucha | Frecuencia |
| :-- | :-- | :-- | :-: |
| `/image_raw` | `sensor_msgs/Image` | cámara → evaluador, rutina, navegador | 12,9 Hz |
| `/estado_piezas` | `std_msgs/String` (JSON) | evaluador → rutina | 2 Hz |
| `/image_recetas` | `sensor_msgs/Image` | evaluador → navegador | 20 Hz |
| `/pincher/command` | `sensor_msgs/JointState` | rutina → controlador | 25 Hz |
| `/pincher/joint_states_raw` | `sensor_msgs/JointState` | controlador → puente | 20 Hz |
| `/joint_states` | `sensor_msgs/JointState` | puente → rutina, RViz | 20 Hz |
| `/rutina/pieza_entregada` | `std_msgs/String` (JSON) | rutina → registro / HMI | 1 por ciclo |

Servicios del controlador: `/pincher/home` (HOME), `/pincher/software_stop` (parada por software, quita el torque) y `/pincher/torque_enable`.

Ejemplo de `/estado_piezas`:

```json
[{"receta": "R3", "pieza": "codo", "tubos": 0, "requeridos": 2, "danado": false,
  "estado": "rechazado", "confianza": 0.93, "caja": [x0, y0, x1, y1],
  "centro": [u, v], "tubos_centros": [[u, v], ...]}]
```

## 6. Diagrama de flujo de la rutina

```mermaid
flowchart TD
    S([Inicio]) --> L[Cargar rutina.yaml y la homografía H<br/>IK de las tres canecas]
    L --> H[Ir a HOME]
    H --> W{¿Modo automático?}
    W -- "No" --> E[Esperar Enter del operador]
    W -- "--auto" --> Q[Esperar pieza quieta 10 s<br/>movimiento ≤ 3 mm]
    E --> R[Leer /estado_piezas durante 1,5 s]
    Q --> R
    R --> V{¿≥ 2 lecturas con<br/>una sola pieza en el disco?}
    V -- "No" --> W
    V -- "Sí" --> A[Votar pieza, estado y n.º de tubos<br/>promediar centros y pasar a mm con H]
    A --> G{¿La pieza tiene tubos?}
    G -- "No" --> GG[Agarre guiado con la caja de YOLO]
    G -- "Sí" --> GC[Candidatos: cuerpo, boca blanca, tubo]
    GG --> P[Planear 8 pasos:<br/>IK encima +50 mm y en el agarre]
    GC --> P
    P --> OK{¿Todos los puntos dentro<br/>de límites y alcance?}
    OK -- "No, hay otro candidato" --> GC
    OK -- "No hay candidatos" --> X[Sin agarre posible:<br/>pedir al operador girar la pieza]
    X --> W
    OK -- "Sí" --> M[Bajar y cerrar la pinza −56°<br/>subir con la pieza]
    M --> D{Veredicto}
    D -- "Aprobado" --> CV[Caneca verde]
    D -- "Reproceso" --> CA[Caneca amarilla]
    D -- "Rechazado" --> CR[Caneca roja]
    CV --> O[Bajar 45 mm y soltar −15°]
    CA --> O
    CR --> O
    O --> REG[Sumar conteo · publicar /rutina/pieza_entregada<br/>escribir fila en el CSV]
    REG --> H
```

## 7. Visión: detección y veredicto

**Modelo.** Ultralytics **YOLO26n** entrenado en Colab con fotos de nuestras piezas y exportado a **ONNX** (9,9 MB, sin NMS integrado). Corre en la Raspberry con `cv2.dnn` (OpenCV 4.10, 4 hilos, sin GPU): cada inferencia con su post-proceso tarda unos **0,5 s**, por eso el veredicto sale a 2 Hz.

| Clase | 0 · tee | 1 · codo | 2 · unión | 3 · tubo | 4 · dañado |
| :-- | :-: | :-: | :-: | :-: | :-: |

**Pipeline del nodo `evaluador_recetas`:**

1. **Letterbox** de la imagen 640×480 a 640×640 y `blobFromImage` (escala 1/255, BGR → RGB).
2. Salida `[1, 9, 8400]`: se toma la clase de mayor puntuación y se filtra con confianza > 0,5.
3. **NMS por clase** (`NMSBoxesBatched`, IoU 0,5) para que un tubo pegado a la pieza no la borre.
4. **Detección del disco** por color en HSV (V > 150, S < 140, circularidad ≥ 0,5) cada 5 s; solo cuentan las piezas dentro del disco (los tubos pueden sobresalir hasta 1,35·r).
5. **Evaluación:** cada pieza cuenta los tubos que la tocan (margen 12 px) y si toca una caja de daño.

| Pieza | Receta | Tubos requeridos |
| :-- | :-: | :-: |
| Unión recta | R1 | 2 |
| Tee | R2 | 3 |
| Codo 90° | R3 | 2 |

**Regla de decisión:** dañada o sin tubos → **rechazado**; tubos ≥ requeridos → **aprobado**; en otro caso → **reproceso**.

El nodo usa dos hilos: uno publica la imagen anotada en cada cuadro (por eso `/image_recetas` sale a 20 Hz) y otro corre la inferencia sin frenar el video.

## 8. Calibración cámara → robot

La cámara ve en **píxeles** y el robot trabaja en **milímetros**. La traducción se hace con una **homografía H** calculada con 6 puntos tocados con la pinza (`ros2 run pincher_vision calibrar_camara`):

1. Se pone un marcador negro sobre el disco y se guarda su píxel.
2. Se lleva el centro de la pinza justo encima del marcador.
3. Se registra el par (píxel, posición del TCP medida con la cinemática directa).
4. Con los 6 pares, `cv2.findHomography` calcula H.

<table>
<tr>
<td width="45%"><img src="media/img/calibracion_camara.png" alt="Imagen de calibración" width="100%"></td>
<td>

| Punto | Píxel (u, v) | TCP (x, y, z) [mm] |
| :-: | :-: | :-: |
| 1 | (261,0; 221,9) | (102,0; 0,0; 76,7) |
| 2 | (199,0; 249,7) | (111,6; −53,2; 65,9) |
| 3 | (277,2; 284,1) | (148,2; 0,0; 63,6) |
| 4 | (326,6; 220,6) | (106,8; 42,5; 65,0) |
| 5 | (234,0; 164,5) | (55,5; −26,1; 68,2) |
| 6 | (296,0; 171,0) | (61,9; 22,7; 68,9) |

**Error de reproyección:** 2,97 mm de media y 6,85 mm de máximo.

</td>
</tr>
</table>

```
H = [[ 0.065080,  0.779532,  -91.578582],
     [ 0.731615, -0.053107, -185.675847],
     [-0.000431,  0.000427,    1.000000]]
```

Los puntos se tomaron entre 64 y 77 mm de altura, así que H vale para ese plano. Si se mueve la cámara, el robot o el disco, hay que recalibrar.

## 9. Cinemática y movimiento seguro

Convención **DH** con q = 0 el brazo recto y vertical (TCP en (0, 0, 430) mm):

| i | θᵢ | dᵢ | aᵢ | αᵢ |
| :-: | :-: | :-: | :-: | :-: |
| 1 | q₁ | L0 = 130 mm | 0 | −π/2 |
| 2 | q₂ − π/2 | 0 | L1 = 105 mm | 0 |
| 3 | q₃ | 0 | L2 = 105 mm | 0 |
| 4 | q₄ | 0 | L3 = 90 mm | 0 |

El ángulo de la pinza respecto a la horizontal es φ = π/2 − (q₂ + q₃ + q₄); φ = −90° apunta hacia abajo.

Antes de mover, la rutina revisa **todo** el recorrido; si un solo punto falla, no se mueve nada:

| Paso | Qué hace |
| :-- | :-- |
| **Cinemática inversa** | Hasta 4 soluciones (codo arriba / abajo, frente / atrás); se elige la más cercana a la posición actual |
| **Límites** | Articulares seguros (inferior [−140, −70, −110, −90, −100]°, superior [140, 30, 140, 100, 130]°) y altura mínima de 20 mm para codo, muñeca y TCP |
| **Trayectoria** | Polinomio de 5.º orden (quíntica): velocidad y aceleración cero al inicio y al final, v ≤ 40 °/s, 25 Hz |
| **Parada** | `/pincher/software_stop` quita el torque. **No reemplaza un paro de emergencia físico** |

## 10. Estrategia de agarre y alcance

El Pincher **no tiene giro de muñeca**: los dedos siempre cierran perpendiculares a la línea base → pieza. Si un tubo queda atravesado, un dedo choca con él. Por eso el programa elige el punto de agarre:

| Candidato | Punto | Sirve si | Altura |
| :-- | :-- | :-- | :-: |
| **cuerpo** | Centro de la pieza | Ningún tubo se desvía más de 55° de la línea radial | 35 mm |
| **boca blanca** | Boca a 15 / 22 / 12 mm del centro (unión / tee / codo) | El tubo apunta a la base (desvío ≤ 30°) | 35 mm |
| **tubo** | Centro del tubo negro | Desvío ≤ 30° | 32 mm |
| **guiado** | Calculado con la caja de YOLO | Piezas sin tubos | 35 mm |

Agarres usados en las 32 entregas: **cuerpo 11 · guiado 10 · boca blanca 8 · tubo 3**. Si ninguno sirve, la rutina pide girar la pieza.

<table>
<tr>
<td width="38%"><img src="media/img/mapa_alcance.png" alt="Mapa de alcance sobre el disco" width="100%"></td>
<td>

**Alcance.** El brazo es corto: a la altura de agarre normal (z = 35 mm) alcanza cerca del **48 %** del disco, y a 32 mm cerca del **35 %**. Lo más lejos que llega desde la base es **≈ 11 cm**, así que la pieza se pone en la mitad del disco cercana al robot. En la sesión las piezas quedaron entre 92 y 115 mm en x y entre −18 y 1 mm en y.

<sub>Mapa calculado con la cinemática y los límites del proyecto: verde se alcanza, rojo no.</sub>

</td>
</tr>
</table>

## 11. HMI del operador

<table>
<tr>
<td width="50%"><img src="media/img/hmi_sinoptico.png" alt="HMI sinóptico"><br><sub><b>F1 · Sinóptico:</b> la celda completa, el estado de cada inspección y la calidad acumulada. Si se pierde la conexión con la Raspberry, borra los datos en vez de mostrar valores viejos.</sub></td>
<td width="50%"><img src="media/img/hmi_vision.png" alt="HMI visión"><br><sub><b>F3 · Visión:</b> la imagen con las detecciones (servida por <code>web_video_server</code>) y el veredicto del evaluador de recetas.</sub></td>
</tr>
<tr>
<td><img src="media/img/hmi_depositos.png" alt="HMI depósitos"><br><sub><b>F2 · Depósitos:</b> último depósito reportado y acumulado por caja.</sub></td>
<td><img src="media/img/hmi_diagnostico.png" alt="HMI diagnóstico"><br><sub><b>F4 · Diagnóstico:</b> origen de los datos, estado del enlace y del registro.</sub></td>
</tr>
</table>

## 12. Resultados

Sesión del **17 de diciembre de 2026**, 11 corridas de la rutina entre las 00:47 y las 02:29.

<div align="center">

| 📦 Piezas entregadas | ⏱️ Tiempo de ciclo | 🎯 Error de calibración |
| :-: | :-: | :-: |
| **32 de 34 (94 %)** | **25 – 30 s** por pieza | **3,0 mm** medio · 6,9 mm máx. |

<img src="media/img/resultados_rutina.png" alt="Piezas entregadas por receta y veredicto" width="75%">

</div>

| Receta (pieza) | Aprobado → verde | Reproceso → amarilla | Rechazado → roja | Total |
| :-- | :-: | :-: | :-: | :-: |
| R1 (unión) | 2 | 4 | 4 | 10 |
| R2 (tee) | 4 | 0 | 8 | 12 |
| R3 (codo) | 6 | 1 | 3 | 10 |
| **Total** | **12** | **5** | **15** | **32** |

- Los **2 intentos fallidos** fueron "sin agarre posible": una tee y una unión en las que el modelo contó 4 tubos.
- El gráfico muestra **lo que decidió el modelo**, no si acertó: para medir la exactitud de la clasificación falta anotar la pieza real de cada ciclo.
- Hubo dos cortes de comunicación con los servos (01:11 y 01:21); se relanzó el controlador a las 01:22 y la rutina siguió entregando piezas.

## 13. Ejecución

En la Raspberry (`ssh pincher@pincher.local`), cada línea en su propia terminal. El `~/.bashrc` ya carga ROS 2 Lyrical, el workspace y `ROS_DOMAIN_ID=57`.

```bash
# 1. Robot: controlador + puente DH + robot_state_publisher
ros2 launch pincher_lab5 lab5.launch.py use_hardware:=true start_rviz:=false
# 2. Cámara
ros2 run usb_cam usb_cam_node_exe --ros-args --params-file src/usb_cam/config/params_1.yaml
# 3. Visión (YOLO + recetas)
ros2 run detector_pvc recetas
# 4. Video en el navegador (http://pincher.local:8080)
ros2 run web_video_server web_video_server
# 5. Ensayo sin mover el brazo
ros2 run pincher_vision rutina_vision --solo-vision
# 6. Rutina real (Enter en cada ciclo, o --auto)
ros2 run pincher_vision rutina_vision
```

Calibración de la cámara (solo si se movió algo): `ros2 run pincher_vision calibrar_camara`.

En el PC, con la misma red y `export ROS_DOMAIN_ID=57`, `ros2 node list` y `ros2 topic list` muestran el sistema de la Raspberry. Para ver el gemelo en RViz sin duplicar nodos se lanza `kit.launch.py` con `start_controller`, `start_bridge` y `start_rsp` en `false`.

## 14. Paquetes del workspace

El workspace (`~/colcon_ws/src` en la Raspberry) tiene 4 paquetes propios, unas 5600 líneas:

| Paquete | Propósito | Ejecutables principales |
| :-- | :-- | :-- |
| `pincher_control` | Controlador Dynamixel de la guía (sin modificar): única capa que habla con los servos | `control_servo`, `pincher_gui`, `dynamixel_scanner` |
| `pincher_lab5` | Convención DH, límites seguros, cinemática directa e inversa, trayectorias, puente DH y actividades 1–15 | `lab5.launch.py`, `joint_bridge`, `act01`…`act15` |
| `detector_pvc` | Visión con YOLO en ONNX: detector de piezas y evaluador de recetas | `detector`, `recetas` |
| `pincher_vision` | Une visión y brazo: calibración cámara → robot, estrategia de agarre y rutina de clasificación | `calibrar_camara`, `rutina_vision` |

Además se usan `usb_cam` (compilado desde fuente), `web_video_server`, `robot_state_publisher`, `cv_bridge`, `dynamixel_sdk` y `xacro`.

## 15. Hallazgos y trabajo futuro

| # | Hallazgo | Qué sigue |
| :-: | :-- | :-- |
| 1 | La cámara entrega 12,9 de los 30 cuadros/s pedidos: la Raspberry va cargada y `usb_cam` publica 4 transportes de imagen que nadie usa | Limitar `enable_pub_plugins` a `raw` |
| 2 | En las primeras pruebas el modelo contó 4 o 5 tubos en una tee de 3 bocas | Revisar cajas duplicadas y tubos fuera del disco |
| 3 | Dos cortes de comunicación en el bus de los servos | Revisar cable y fuente |
| 4 | "Port is in use" al cerrar: los motores pueden quedar con torque | Ordenar el apagado del controlador |
| 5 | La homografía vale para el plano donde se tomaron los puntos | Calibrar a la altura de la mesa |
| 6 | El conteo de cajas es lo que reporta el brazo; ningún sensor confirma el depósito | Verificar el depósito con la cámara |
| 7 | Falta medir la exactitud de la clasificación | Anotar la pieza real en cada ciclo |
| 8 | La entrega al ABB Abel aún no está integrada | Implementar el intercambio por estados |

## 16. Estructura de la carpeta

```
Proyecto Final - .../
├── README.MD
├── docs/
│   ├── Estacion4_Pincher_P4.pptx                         # presentación del proyecto
│   ├── Informe_tecnico_PhantomX_Pincher_vision_ROS2.pdf  # informe técnico completo
│   └── plano_de_planta.png / .svg                        # plano de la estación
└── media/
    ├── img/                                              # HMI, grafo de nodos, calibración, resultados
    └── video/info_video_proyecto.txt                     # título y descripción del video
```

El video completo está en YouTube (enlace arriba) y en el repositorio del proyecto [Jruiztr28/RoboticaProyectoFinal](https://github.com/Jruiztr28/RoboticaProyectoFinal).

---

<div align="center">
<sub>Universidad Nacional de Colombia · Facultad de Ingeniería · Departamento de Ingeniería Mecánica y Mecatrónica · LabSIR · 2026-II</sub>
</div>
