# Laboratorio No. 03 – Robótica Industrial: Análisis y Operación del Manipulador EPSON T3-401S

**Universidad Nacional de Colombia – Sede Bogotá · LabSIR · Robótica 2026-II**

| Integrantes | GitHub |
|---|---|
| Juan Diego Ruiz Trejo | [@Jruiztr28](https://github.com/Jruiztr28) |
| Carlos Guzmán Sandoval | [@carlosguzmans](https://github.com/carlosguzmans) |

---

## Contenido

1. [Cuadro comparativo Motoman MH6, ABB IRB 140 y EPSON T3-401S](#1-cuadro-comparativo-motoman-mh6-abb-irb-140-y-epson-t3-401s)
2. [Configuración Home del EPSON T3-401S](#2-configuración-home-del-epson-t3-401s)
3. [Movimientos manuales (jog)](#3-movimientos-manuales-jog)
4. [Niveles de velocidad en movimiento manual](#4-niveles-de-velocidad-en-movimiento-manual)
5. [EPSON RC+ 7.0: funcionalidades y comunicación con el manipulador](#5-epson-rc-70-funcionalidades-y-comunicación-con-el-manipulador)
6. [Tipos de trayectorias en EPSON RC+ 7.0](#6-tipos-de-trayectorias-en-epson-rc-70)
7. [Comparación EPSON RC+ 7.0 vs. RoboDK vs. RobotStudio](#7-comparación-epson-rc-70-vs-robodk-vs-robotstudio)
8. [Diseño del gripper neumático por vacío](#8-diseño-del-gripper-neumático-por-vacío)
9. [Estación en el simulador de EPSON RC+](#9-estación-en-el-simulador-de-epson-rc)
10. [Trayectoria con patrón de salto de caballo](#10-trayectoria-con-patrón-de-salto-de-caballo)
11. [Diagrama de flujo](#11-diagrama-de-flujo)
12. [Plano de planta](#12-plano-de-planta)
13. [Código (anexo)](#13-código-anexo)
14. [Videos](#14-videos)
15. [Estructura del repositorio](#15-estructura-del-repositorio)

---

## 1. Cuadro comparativo Motoman MH6, ABB IRB 140 y EPSON T3-401S

| Característica | Yaskawa Motoman MH6 | ABB IRB 140 | EPSON T3-401S |
|---|---|---|---|
| Fabricante | Yaskawa (Japón) | ABB (Suecia/Suiza) | Seiko Epson (Japón) |
| Tipo / estructura | Articulado vertical | Articulado vertical | SCARA de mesa, *all-in-one* |
| Grados de libertad | 6 (S, L, U, R, B, T) | 6 (ejes 1–6) | 4 (J1, J2 rotacionales, J3 prismático, J4 rotacional) |
| Carga máxima | 6 kg | 6 kg | 3 kg (1 kg nominal) |
| Alcance horizontal | 1422 mm | 810 mm | 400 mm (brazos 225 + 175 mm) |
| Carrera vertical | 2486 mm (alcance vertical) | — | 150 mm (J3) |
| Repetibilidad | ± 0.08 mm | 0.03 mm | J1+J2 ± 0.02 mm · J3 ± 0.02 mm · J4 ± 0.02° |
| Rango articular | S ± 170°, L +155°/−90°, U +250°/−175°, R ± 180°, B +225°/−45°, T ± 360° | 1 ± 180°, 2 +110°/−90°, 3 +50°/−230°, 4 ± 200°, 5 ± 120°, 6 ± 400° | J1 ± 132°, J2 ± 141°, J3 150 mm, J4 ± 360° |
| Velocidad máxima | 220 °/s (S) a 610 °/s (T) | 200 °/s (eje 1) a 450 °/s (eje 6); TCP 2.5 m/s | J1+J2 3700 mm/s · J3 1000 mm/s · J4 2600 °/s |
| Tiempo de ciclo estándar | — | — | 0.54 s |
| Masa del manipulador | 130 kg | 98 kg | 16 kg |
| Controlador | DX100 (externo) | IRC5 (externo) | Integrado en la base del robot |
| Lenguaje / software | RoboDK | RAPID, RobotStudio | SPEL+, EPSON RC+ 7.0 |
| Herramientas neumáticas | Por cuenta del usuario | Por cuenta del usuario | 2 conectores neumáticos de Ø6 mm integrados en el brazo |
| Aplicaciones típicas | Soldadura por arco, manipulación, *machine tending*, empaque | Ensamble, *machine tending*, manipulación, empaque | *Pick & place*, alimentación de piezas, ensamble pequeño, inspección |

**Análisis.** El MH6 y el IRB 140 son brazos de 6 ejes que orientan la herramienta en cualquier dirección. El T3-401S es un SCARA de 4 ejes: mueve la herramienta en X, Y y Z, pero solo la gira alrededor del eje vertical (U). A cambio es mucho más rápido en el plano (3.7 m/s), más repetible (± 0.02 mm), pesa 16 kg y trae el controlador dentro de la base, así que se conecta directo al PC por USB. Para una tarea como mover huevos entre posiciones de una cubeta, donde la herramienta siempre trabaja vertical, el SCARA es la opción natural. El MH6 y el IRB 140 quedan para tareas que necesitan inclinar la herramienta o más alcance y carga.

Fuentes: hoja de datos Epson T3-401S (manual de manipulador serie T, sección 1.8), Epson Europa; hojas de datos Yaskawa MH6 (DX100) y ABB IRB 140 (PR10031EN), y fichas de la librería de RoboDK.

---

## 2. Configuración Home del EPSON T3-401S

En los robots Epson, **Home** no es una posición fija de fábrica: es una posición de reposo que el usuario guarda en pulsos de encoder con la instrucción `HomeSet` y a la que el robot vuelve con `Home` (o con el botón **Home** del *Panel de control* del Administrador de robot). El orden en que se mueven las articulaciones al volver se define con `HOrdr`.

| Concepto | Valor |
|---|---|
| Posición de referencia (pulsos 0 en todos los ejes) | J1 = 0°, J2 = 0°, J3 = 0 mm, J4 = 0° |
| Coordenadas mundo en esa posición | X = 400 mm, Y = 0 mm, Z = 0 mm, U = 0° |
| Descripción | Brazo completamente estirado sobre +X del robot, eje J3 arriba (Z = 0 es el tope superior de la carrera; las Z de trabajo son negativas) |
| Orden de retorno `HOrdr` | `4, 11, 0, 0` → paso 1: J3 (bit 2 = 4) sube; paso 2: J1 + J2 + J4 (1 + 2 + 8 = 11) se mueven juntos |

<img src="imagenes/evidencias_rc/comando_where_hordr.png" width="700">

*Ventana Comando de EPSON RC+ 7.5.2: `Where` muestra la posición en mundo, articulaciones y pulsos; `HOrdr` devuelve el orden de retorno. En un controlador virtual recién creado, `Home` y `HomeSet` sin argumentos dan el error 2228 hasta que se guardan los pulsos de Home (por ejemplo, con `HomeSet 0, 0, 0, 0`).*

Subir primero el eje J3 evita que la herramienta arrastre lo que tenga debajo (en este caso, la cubeta) al volver a Home. Por eso la rutina del laboratorio termina con `Home`: el gripper sale verticalmente de la cubeta y luego el brazo gira a su posición de reposo.

---

## 3. Movimientos manuales (jog)

En el LabSIR el T3-401S se mueve desde el PC, en **Herramientas → Administrador de robot** (F6), pestaña **Mover y enseñar**. El procedimiento es:

1. En la pestaña **Panel de control**, encender los motores con **MOTOR ON** y dejar **POWER LOW** para las primeras pruebas.
2. Ir a **Mover y enseñar** y elegir el **Modo** en la lista desplegable:
   - **Articulación**: cada botón mueve un solo eje (**+J1/−J1**, **+J2/−J2**, **+J3/−J3**, **+J4/−J4**). J1, J2 y J4 se mueven en grados y J3 en milímetros.
   - **Mundo**: movimiento cartesiano en el sistema de la base. Los botones **+X/−X**, **+Y/−Y**, **+Z/−Z** hacen traslaciones y **+U/−U** hace la rotación alrededor de Z.
   - **Herramienta**: los mismos botones, pero sobre los ejes del TCP definido (en este laboratorio, `Tool 1`, centro de la ventosa).
   - **Local** y **ECP**: el mismo movimiento cartesiano sobre un sistema local o un punto de control externo.
3. Elegir la **Distancia de Movimiento**: **Continuo** (el robot se mueve mientras el botón está presionado) o paso a paso **Largo / Medio / Corto**. Los valores de cada paso se ven y se editan en las casillas de la derecha (por ejemplo, Medio = 1 mm o 1°).
4. Presionar los botones de dirección con el mouse. La posición actual se ve en el recuadro **Posición actual** (Mundo, Articulación o Pulso), junto con la orientación del brazo (**Hand: Righty/Lefty**).
5. Para guardar una posición, se elige el archivo `robot1.pts` y el punto en **Enseñar puntos** y se presiona **Enseñar**. Así se crearon `Origin`, `PointX` y `PointY`.

| Modo Mundo (traslaciones X, Y, Z y rotación U) | Modo Articulación (J1 a J4) |
|---|---|
| <img src="imagenes/evidencias_rc/jog_mundo_velocidad_baja.png" width="420"> | <img src="imagenes/evidencias_rc/jog_articulacion.png" width="420"> |

**Rotaciones en X e Y.** El T3-401S tiene 4 grados de libertad, así que solo puede rotar alrededor de Z (U). Los botones **±V** y **±W** (rotaciones en Y y X) y **±J5/±J6** aparecen en gris porque no existen en un SCARA.

**Movimiento a mano.** En el *Panel de control*, el recuadro **Articulaciones libres** permite liberar J1 a J4 (**Liberar todas**, equivalente a `SFree`) y mover el brazo con la mano para enseñar puntos. **Bloquear todas** (`SLock`) los vuelve a poner bajo control del servo.

---

## 4. Niveles de velocidad en movimiento manual

Hay dos controles que se combinan:

| Control | Dónde se cambia | Niveles | Cómo se identifica en pantalla |
|---|---|---|---|
| **Velocidad de jog** | *Mover y enseñar* → lista **Velocidad** | **Baja** y **Alta** | El texto de la lista (Baja / Alta) |
| **Modo de potencia** | *Panel de control* → botones **POWER LOW / POWER HIGH**, o el comando `Power Low` / `Power High` | Low y High | Recuadro de estado **Potencia: BAJA / ALTA**; el botón activo se ve presionado |
| **Distancia por paso** | *Mover y enseñar* → **Distancia de Movimiento** | Continuo, Largo, Medio, Corto | Opción marcada y valores en mm/grados |

- **Baja** sirve para acercarse a un punto con precisión (enseñar la esquina de la cubeta). **Alta** sirve para desplazamientos largos con el robot lejos de obstáculos.
- En **Power Low** el controlador limita la velocidad y la aceleración aunque el programa pida más (`Speed 100` no tiene efecto completo). Es el modo seguro para probar un programa nuevo. **Power High** habilita los valores programados con `Speed`, `Accel`, `SpeedS` y `AccelS`.
- En los programas, la velocidad se fija con `Speed` (porcentaje de la máxima para movimientos PTP como `Go` y `Jump`) y `SpeedS` (mm/s para movimientos lineales como `Move`).

| Panel de control: motores encendidos, potencia baja | Jog con velocidad Alta |
|---|---|
| <img src="imagenes/evidencias_rc/panel_control.png" width="420"> | <img src="imagenes/evidencias_rc/jog_velocidad_alta.png" width="420"> |

---

## 5. EPSON RC+ 7.0: funcionalidades y comunicación con el manipulador

**Funcionalidades principales** (versión usada: 7.5.2, interfaz en español):

- **Proyectos**: agrupan programas SPEL+ (`.prg`), archivos de puntos (`.pts`), etiquetas de E/S (`IOLabels.dat`) y la configuración del robot (`.sprj`).
- **Editor y compilador SPEL+**: *Proyecto → Compilar* (Ctrl+B). El código se compila a objeto (`.obj`) antes de enviarse al controlador.
- **Ventana de ejecutar** (F5): corre funciones (`main`), muestra los `Print` y permite pausar o detener.
- **Administrador de robot** (F6): panel de control (motores, potencia, reset, Home), jog y enseñanza de puntos, definición de herramientas (`Tool`), *locals*, pallets, peso e inercia de la carga.
- **Ventana Comando** (Ctrl+M): ejecuta instrucciones sueltas (`Where`, `Go P1`, `On 9`, `SimSet`, `HomeSet`).
- **Monitor de E/S** (Ctrl+I) y **Etiquetas de E/S**: ver y nombrar las entradas y salidas (aquí `DO_09` y `DI_09`).
- **Simulador** (Ctrl+F5): un controlador virtual con el modelo 3D del robot, donde se cargan objetos y CAD (`.wrl`, `.stp`) y se verifica alcance y colisiones antes de mover el robot real.
- Opciones adicionales: Vision Guide, Force Guide, GUI Builder, mantenimiento e historial de errores.

**Comunicación.** El T3-401S tiene el controlador dentro de la base. EPSON RC+ se conecta a él por **USB** (también puede ser por Ethernet) desde el menú **Conexión**: `Virtual 1` para el simulador o `USB` para el robot real. RC+ **no mueve el robot directamente**: compila el proyecto y lo **descarga al controlador**, junto con puntos, etiquetas y parámetros. El controlador ejecuta el SPEL+, planifica las trayectorias (`Go`, `Jump`, `Move`…), resuelve la cinemática inversa y cierra los lazos de los servomotores. RC+ se queda como interfaz: envía comandos (jog, Motor On, ejecutar) y recibe estado, posiciones, errores y E/S para mostrarlos. Por eso un programa ya cargado sigue corriendo aunque el PC solo esté monitoreando.

---

## 6. Tipos de trayectorias en EPSON RC+ 7.0

| Instrucción SPEL+ | Tipo de trayectoria | Comportamiento | Equivalente RoboDK / RobotStudio |
|---|---|---|---|
| `Go` | Punto a punto (PTP) | Todas las articulaciones se mueven a la vez; el TCP describe una curva no controlada. Es la más rápida. | `MoveJ` / `MoveJ` |
| `Jump` | PTP en arco ("puerta") | Sube J3 hasta `LimZ` o la altura del `Arch`, traslada en el plano y baja sobre el destino. Pensada para *pick & place*. | No existe como instrucción; se arma con 3 movimientos (subir, `MoveJ`, bajar) |
| `Move` | Lineal (CP) | El TCP sigue una recta a velocidad `SpeedS` (mm/s). | `MoveL` / `MoveL` |
| `Arc`, `Arc3` | Circular | Arco por un punto intermedio (`Arc` en el plano XY; `Arc3` en 3D). | `MoveC` / `MoveC` |
| `Curve` + `CVMove` | Spline (CP) | Curva suave que pasa por una lista de puntos, precalculada. | Programas con muchos `MoveL` y *blending* / `MoveC` con zonas |
| `Pass` | PTP con paso cercano | Pasa cerca de puntos intermedios sin detenerse. | Zonas `z10`, `z50` en RAPID; *blending* en RoboDK |
| `BGo`, `BMove`, `TGo`, `TMove` | Relativas | Movimiento relativo al sistema local actual (`B…`) o a la herramienta (`T…`). | `Offs()`, `RelTool()` en RAPID |
| `Jump3`, `Jump3CP` | Arco 3D | `Jump` con trayectoria de salida y entrada definidas en 3D. | — |

La rutina de los huevos usa **`Jump`**: cada huevo sube, se traslada por encima de la cubeta y baja vertical sobre la posición destino. Así no roza los bordes de los alvéolos ni el otro huevo, sin programar puntos de aproximación aparte. En RoboDK y RobotStudio el mismo efecto requiere tres instrucciones por movimiento (aproximación, `MoveJ`, bajada lineal), con sus puntos de aproximación.

---

## 7. Comparación EPSON RC+ 7.0 vs. RoboDK vs. RobotStudio

| Aspecto | EPSON RC+ 7.0 | RoboDK | RobotStudio |
|---|---|---|---|
| Fabricante / alcance | Epson, solo robots Epson | Independiente, más de 1000 robots de unas 50 marcas | ABB, solo robots ABB |
| Lenguaje | SPEL+ nativo | Python (API) o programas gráficos; posprocesadores generan el código nativo (INFORM, RAPID, SPEL+…) | RAPID nativo |
| Simulación | Simulador del controlador virtual (geometría básica y CAD importado) | Entorno 3D completo, estaciones con varios robots, CAD | Controlador virtual idéntico al IRC5 (VirtualController); simulación muy fiel |
| Conexión al robot | Directa, USB/Ethernet, carga el proyecto en el controlador | Por driver (p. ej. MotomanHSE en el Lab 2) o exportando el programa | Directa al IRC5 por Ethernet |
| Programación fuera de línea | Sí (sobre el virtual) | Su punto fuerte: CAD a trayectoria, mecanizado, calibración | Sí, con *path from curve*, Smart Components |
| Costo / licencia | Incluido con el robot | Licencia comercial (versión educativa) | Licencia; funciones básicas gratis |
| Ventajas | Integrado con el controlador, depuración en línea, jog y E/S desde el PC, `Jump` y `Pallet` nativos | Multimarca, rápida para prototipar, API Python | Máxima fidelidad con ABB (tiempos de ciclo reales), Smart Components |
| Limitaciones | Solo Epson; simulador gráfico más simple | El posprocesador puede no cubrir todas las instrucciones nativas | Solo ABB; curva de aprendizaje alta |
| Uso en el curso | Lab 3, T3-401S | Lab 2, Motoman MH6 | Lab 1, IRB 140 |

**Qué significa cada herramienta para nosotros.** **RobotStudio** es el gemelo digital de un robot ABB: lo que se simula es casi exactamente lo que hará el IRC5, ideal para validar celdas y tiempos de ciclo. **RoboDK** es la navaja suiza: sirve para cualquier marca y es la más cómoda para generar trayectorias por código (como la espiral y los nombres del Lab 2), pero depende de un posprocesador o driver. **EPSON RC+** es el entorno de trabajo del propio robot: no está pensado para diseñar celdas complejas, pero es la forma directa de programar, probar y operar el T3, con instrucciones hechas para *pick & place* (`Jump`, `Pallet`) que simplificaron mucho la rutina de los huevos.

---

## 8. Diseño del gripper neumático por vacío

### 8.1 Principio de funcionamiento

El gripper usa un **generador de vacío tipo venturi**. El aire comprimido entra al venturi y, al pasar por la garganta, acelera y baja su presión. La cámara conectada a la ventosa queda en vacío y el huevo se sujeta por succión. El aire sale por el escape. Así no se necesita bomba de vacío: basta la red de aire del laboratorio.

- **Salida `DO_09` en On** → la electroválvula 3/2 deja pasar aire al venturi → hay succión y la ventosa toma el huevo.
- **Salida `DO_09` en Off** → la 3/2 vuelve a su posición de reposo y corta el aire → el venturi deja de generar vacío y el huevo se suelta en el alvéolo.

### 8.2 Esquema

<img src="diagramas/esquema_gripper.png" width="950">

### 8.3 Componentes

| Componente | Función |
|---|---|
| Compresor y **UMA** (filtro + regulador con manómetro) | Suministra aire limpio y a presión estable |
| **Válvula reguladora** | Ajusta la alimentación del venturi: suficiente vacío para sostener el huevo sin deformar la ventosa |
| **Electroválvula 3/2 monoestable**, bobina 24 VDC | Abre o corta el aire al venturi según la salida digital del robot |
| **Venturi** (eyector de vacío) | Convierte el caudal de aire en vacío en el puerto de la ventosa |
| **Ventosa de fuelle Ø46 mm** | El fuelle se adapta a la curvatura del huevo y amortigua el contacto vertical |
| Soporte impreso **GripperEA_RC7** | Placa con abrazadera para el eje Ø16 mm del T3, tubo roscado de 1/2" con dos tuercas y racor a la ventosa |
| Mangueras neumáticas | Conexiones entre UMA, válvulas, venturi y ventosa (el T3 trae dos pasos neumáticos de Ø6 mm por el brazo) |

### 8.4 Diseño mecánico (CAD)

El ensamble está en [`cad/GripperEA_RC7.stp`](cad/GripperEA_RC7.stp). La placa se sujeta al eje del robot (J3/J4) con la abrazadera de Ø16 mm. La ventosa queda **desplazada unos 68 mm del eje J4** y unos 37 mm por debajo de la placa. Por eso el programa trabaja con **`Tool 1`**, que lleva el TCP al centro de la ventosa: los puntos del Pallet y los `Jump` se refieren al punto que toca el huevo, no al eje del robot. Con el TCP desplazado, el ángulo U de cada punto define hacia dónde apunta la placa (por eso `Origin`, `PointX` y `PointY` tienen distintos U).

<img src="imagenes/gripper_cad_vistas.png" width="950">

*Vistas del ensamble generadas a partir de las aristas del archivo STEP (`herramientas/step_wire.py`).*

### 8.5 Configuración de las E/S digitales

| Señal | Bit | Etiqueta (`IOLabels.dat`) | Uso |
|---|---|---|---|
| Salida | 9 | `DO_09` | Bobina de la electroválvula 3/2: `On DO_09` = succión, `Off DO_09` = soltar |
| Entrada | 9 | `DI_09` | Etiqueta reservada (el programa no la usa); sirve para un vacuostato que confirme la toma |

Se eligió el bit 9 porque en el controlador del T3 las salidas 0 y 8 están asignadas como **salidas remotas** del sistema y RC+ no deja manejarlas desde el programa (error 2342). Las salidas 9 a 12 están libres. El programa arranca con `Off DO_09` para asegurar que el gripper empiece sin succión, y espera `Wait 1` después de cada `On`/`Off` para que el vacío se forme o se rompa antes de moverse.

---

## 9. Estación en el simulador de EPSON RC+

Para que la simulación muestre la tarea real, se importaron al simulador los modelos de la carpeta [`cad/`](cad):

| Archivo | Contenido | Dimensiones |
|---|---|---|
| `cubeta_referencia_T30.wrl` | Cubeta de 30 huevos (6 × 5) | 298 × 253 × 35 mm, paso entre alvéolos 48 mm |
| `huevo.wrl` | Huevo (se cargó dos veces: `CAD_3` = huevo 1, `CAD_2` = huevo 2) | Ø42 × 57 mm |
| `GripperEA_RC7.stp` | Gripper de vacío montado en el robot | 112 × 52 × 80 mm aprox. |

<img src="imagenes/cubeta_huevos_modelos.png" width="750">

En el simulador el robot se llama **`Junior`**. Para que los huevos "viajen" con el gripper se usan las instrucciones de simulación:

- `SimSet Junior.Pick, CAD_3, 1` → el objeto `CAD_3` queda unido al robot y se mueve con la herramienta, como si la ventosa lo hubiera tomado.
- `SimSet Junior.Place, CAD_3` → el objeto se suelta y queda en la posición actual.

En el robot real estas líneas no tienen efecto físico: lo que toma y suelta el huevo es `On DO_09` / `Off DO_09`.

---

## 10. Trayectoria con patrón de salto de caballo

### 10.1 Planteamiento

- La cubeta se define como un **Pallet** de 6 columnas × 5 filas con tres puntos enseñados: `Pallet 1, Origin, PointX, PointY, 6, 5`. `Origin` es el centro del alvéolo 1, `PointX` el del alvéolo 6 (fin de la primera fila) y `PointY` el del alvéolo 25 (inicio de la última fila). `Pallet(1, n)` devuelve la posición del alvéolo `n`, numerado `n = (fila − 1)·6 + columna`.
- El **huevo 1** empieza en la posición **1** y el **huevo 2** en la **30** (esquinas opuestas).
- Cada movimiento es un **salto de caballo**: 2 casillas en una dirección y 1 en la otra.
- Los huevos se mueven **alternadamente** (huevo 1, huevo 2, huevo 1…) y nunca se deja un huevo en la casilla que ocupa el otro.
- Entre los dos huevos se ocupan **las 30 posiciones** de la cubeta: cada huevo recorre 15 casillas distintas, y los dos recorridos no comparten ninguna.

Con 14 saltos por huevo (28 movimientos en total), las 30 casillas quedan visitadas exactamente una vez:

| Huevo | Recorrido (índice del Pallet) |
|---|---|
| 1 (`CAD_3`) | 1 → 9 → 5 → 18 → 29 → 21 → 25 → 14 → 3 → 7 → 20 → 16 → 27 → 23 → 12 |
| 2 (`CAD_2`) | 30 → 17 → 6 → 10 → 2 → 13 → 26 → 22 → 11 → 24 → 28 → 15 → 19 → 8 → 4 |

<img src="diagramas/recorrido_caballo.png" width="650">

### 10.2 Verificación

El script [`herramientas/verificar_recorrido.py`](herramientas/verificar_recorrido.py) lee directamente las 28 llamadas `MoverHuevo` de `Main.prg` y comprueba las reglas:

```
$ python3 herramientas/verificar_recorrido.py
28 movimientos, todos son saltos de caballo y alternan.
Huevo 1: 1 -> 9 -> 5 -> 18 -> 29 -> 21 -> 25 -> 14 -> 3 -> 7 -> 20 -> 16 -> 27 -> 23 -> 12
Huevo 2: 30 -> 17 -> 6 -> 10 -> 2 -> 13 -> 26 -> 22 -> 11 -> 24 -> 28 -> 15 -> 19 -> 8 -> 4
Posiciones ocupadas entre los dos huevos: 30/30
```

### 10.3 Ciclo de cada movimiento (`MoverHuevo`)

1. `Jump Pallet(1, salida)`: el gripper sube, se traslada y baja sobre el huevo.
2. `On DO_09` y `Wait 1`: se activa la succión y se espera a que se forme el vacío.
3. `Jump Pallet(1, destino)`: sube con el huevo, se traslada en salto de caballo y baja en el alvéolo destino.
4. `Off DO_09` y `Wait 1`: se corta la succión y se espera a que el huevo quede apoyado antes de subir.

Al final, `Home` sube primero J3 y lleva el robot a su posición de reposo.

---

## 11. Diagrama de flujo

En `Main.prg` las 28 llamadas a `MoverHuevo` están escritas una tras otra. El diagrama las agrupa como una secuencia recorrida con el índice `k`, donde las llamadas impares mueven el huevo 1 y las pares el huevo 2.

<img src="diagramas/diagrama_flujo.png" width="480">

Fuente editable: [`diagramas/diagrama_flujo.mmd`](diagramas/diagrama_flujo.mmd) (Mermaid).

---

## 12. Plano de planta

<img src="diagramas/plano_planta.png" width="800">

- **Origen**: eje J1 en la base del T3-401S. Ejes del sistema Mundo del robot (+X hacia donde apunta el brazo en pulsos 0).
- **Cubeta**: ubicada sobre +Y, con su centro en (−10, 245) mm. Los centros de los alvéolos de las esquinas son los puntos enseñados: `Origin` (−130.2, 150.0), `PointX` (111.5, 148.1) y `PointY` (−130.3, 339.0), todos a Z = −102.2 mm con `Tool 1`.
- **Posiciones iniciales**: huevo 1 en el alvéolo 1 (junto a `Origin`) y huevo 2 en el alvéolo 30 (esquina opuesta).
- **Espacio de trabajo**: corona entre r ≈ 142 mm y 400 mm para el eje J4, limitada a J1 ± 132°. La cubeta queda dentro de ese alcance; el desplazamiento del TCP de unos 68 mm da margen adicional en los alvéolos cercanos a la base.
- La silueta de la base del robot es aproximada (borde punteado).

Generado con [`herramientas/generar_plano.py`](herramientas/generar_plano.py) a partir de `robot1.pts` y de las medidas de `cubeta_referencia_T30.wrl`.

---

## 13. Código (anexo)

El proyecto completo de EPSON RC+ 7.5.2 está en [`codigo/Junior03/`](codigo/Junior03):

| Archivo | Contenido |
|---|---|
| [`Main.prg`](codigo/Junior03/Main.prg) | Programa SPEL+: función `main` y función `MoverHuevo` |
| [`robot1.pts`](codigo/Junior03/robot1.pts) | Puntos `Origin`, `PointX`, `PointY` del Pallet |
| [`IOLabels.dat`](codigo/Junior03/IOLabels.dat) | Etiquetas `DO_09` y `DI_09` |
| `Junior03.sprj` y demás | Archivos de proyecto de RC+ (abrir con *Proyecto → Abrir*) |

Para usarlo, se copia la carpeta en `C:\EpsonRC70\Projects\`, se abre `Junior03.sprj`, se compila (Ctrl+B) y se ejecuta `main` desde la Ventana de ejecutar (F5). En el robot real debe estar definida la herramienta `Tool 1` (TCP en la ventosa) en *Administrador de robot → Herramientas*.

```vb
Function main
    Motor On
    Power High
    Tool 1
    Speed 100
    Accel 100, 100
    Off DO_09
    Pallet 1, Origin, PointX, PointY, 6, 5

    ' Huevo 1 = CAD_3. Huevo 2 = CAD_2.
    Call MoverHuevo(1, 1, 9)
    Call MoverHuevo(2, 30, 17)
    Call MoverHuevo(1, 9, 5)
    Call MoverHuevo(2, 17, 6)
    Call MoverHuevo(1, 5, 18)
    Call MoverHuevo(2, 6, 10)
    Call MoverHuevo(1, 18, 29)
    Call MoverHuevo(2, 10, 2)
    Call MoverHuevo(1, 29, 21)
    Call MoverHuevo(2, 2, 13)
    Call MoverHuevo(1, 21, 25)
    Call MoverHuevo(2, 13, 26)
    Call MoverHuevo(1, 25, 14)
    Call MoverHuevo(2, 26, 22)
    Call MoverHuevo(1, 14, 3)
    Call MoverHuevo(2, 22, 11)
    Call MoverHuevo(1, 3, 7)
    Call MoverHuevo(2, 11, 24)
    Call MoverHuevo(1, 7, 20)
    Call MoverHuevo(2, 24, 28)
    Call MoverHuevo(1, 20, 16)
    Call MoverHuevo(2, 28, 15)
    Call MoverHuevo(1, 16, 27)
    Call MoverHuevo(2, 15, 19)
    Call MoverHuevo(1, 27, 23)
    Call MoverHuevo(2, 19, 8)
    Call MoverHuevo(1, 23, 12)
    Call MoverHuevo(2, 8, 4)
    Home
Fend

Function MoverHuevo(huevo As Integer, salida As Integer, destino As Integer)
	Print "Huevo ", huevo, "  Recoger en ", salida, "  Dejar en ", destino
    Jump Pallet(1, salida)
    On DO_09
    If huevo = 1 Then
        SimSet Junior.Pick, CAD_3, 1
    Else
        SimSet Junior.Pick, CAD_2, 1
    EndIf
    Wait 1

    Jump Pallet(1, destino)
    Off DO_09
    If huevo = 1 Then
        SimSet Junior.Place, CAD_3
    Else
        SimSet Junior.Place, CAD_2
    EndIf
    Wait 1
Fend
```

---

## 14. Videos

Todos los videos comienzan con la introducción oficial del LabSIR.

| Video | Enlace |
|---|---|
| Simulación en EPSON RC+ 7.0 (trayectoria completa) e implementación física en el T3-401S | *Enlace pendiente* |
| Gripper neumático levantando un huevo | *Enlace pendiente* |

---

## 15. Estructura del repositorio

```
RoboticaLab3/
├── README.md
├── codigo/
│   └── Junior03/                  Proyecto EPSON RC+ 7.5.2 (Main.prg, robot1.pts, IOLabels.dat, ...)
├── cad/
│   ├── GripperEA_RC7.stp          Ensamble del gripper de vacío
│   ├── cubeta_referencia_T30.wrl  Cubeta 6 x 5 para el simulador
│   └── huevo.wrl                  Huevo para el simulador
├── diagramas/
│   ├── diagrama_flujo.mmd/.svg/.png
│   ├── esquema_gripper.dot/.svg/.png
│   ├── plano_planta.svg/.png
│   └── recorrido_caballo.png
├── imagenes/
│   ├── gripper_cad_vistas.png
│   ├── cubeta_huevos_modelos.png
│   └── evidencias_rc/             Capturas de EPSON RC+ (panel de control, jog, comando)
└── herramientas/
    ├── verificar_recorrido.py     Verifica las reglas del salto de caballo y dibuja el recorrido
    ├── generar_plano.py           Genera el plano de planta
    ├── step_wire.py               Extrae las aristas del STEP del gripper
    ├── render_gripper.py          Dibuja las vistas del gripper
    ├── render_cubeta.py           Dibuja la cubeta y los huevos desde los .wrl
    └── wrl.py                     Lector de mallas VRML
```

Los scripts de `herramientas/` necesitan Python 3 con `numpy`, `matplotlib` y `Pillow`.

---

## Referencias

- Seiko Epson. *T series Manipulator Manual*, sección 1.8 "Manipulator Specifications".
- Seiko Epson. *EPSON RC+ 7.0 (Ver. 7.5) User's Guide* y *SPEL+ Language Reference*.
- Epson Europa. Ficha técnica SCARA T3-B401S.
- RoboDK. Ficha del robot Epson T3-401S, https://robodk.com/robot/Epson/T3-401S
- Yaskawa. *Motoman MH6 – DX100*, hoja de datos.
- ABB. *IRB 140 Product specification* (PR10031EN).
- Guía del Laboratorio No. 03 – Robótica Industrial 2026-II, LabSIR, UNAL.
