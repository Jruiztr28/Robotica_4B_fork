# Actividad 3 - Medición del robot (PhantomX Pincher del KIT, con pinza)

Medidas tomadas con calibrador sobre el robot real en HOME (brazo recto, servos en 512), entre centros
de los tornillos de los horns de los AX-12A, con el robot visto de perfil. Se comparan con el modelo
oficial del KIT (`labsir-un/KIT_Phantom_X_Pincher_ROS2`, paquete `phantomx_pincher_description`).

## Cadena cinemática

| # | Magnitud | Medido [mm] | KIT (URDF) [mm] | Diferencia [mm] | Valor usado en el modelo |
|---|---|---|---|---|---|
| 1 | Superficie del pedestal → eje del hombro (motor 2) | 79.5 | 75.0 | +4.5 | 79.5 |
| 2 | Superficie del pedestal → disco del motor de la base (motor 1) | 38.2 | 40.0 | −1.8 | (no afecta la cinemática: eje vertical) |
| 3 | Hombro (motor 2) → codo (motor 3) | 106.0 | 99.5 | +6.5 | 106.0 |
| 4 | Codo (motor 3) → muñeca (motor 4) | 106.0 | 99.5 | +6.5 | 106.0 |
| 5 | Desfase horizontal hombro → codo | 0 (codo exactamente sobre el hombro) | 0 | 0 | 0 |
| 6 | Muñeca → base inferior de la pinza (donde se apoyan los dedos) | 65.5 | 64.5 | +1.0 | 65.5 |
| 7 | Muñeca → punta de los dedos | 110.0 | ~102 | +8 | 110.0 |
| 8 | Dedo: base inferior → fibra más lejana | 43.0 | ~37 | +6 | 43.0 |
| — | Muñeca → TCP (centro del dedo = 110 − 43/2) | 88.5 | 83.5 | +5.0 | 88.5 |

Con el brazo recto el TCP queda a 79.5 + 106 + 106 + 88.5 = **380 mm** sobre el pedestal
(punta de los dedos a 401.5 mm). Alcance del TCP desde el eje del hombro: 106 + 106 + 88.5 = **300.5 mm**.

Las diferencias de 6.5 mm por eslabón indican que el modelo del KIT no reproduce exactamente los
brackets de este robot. El modelo de RViz se ajustó a lo medido (`lab5_kit_urdf.py`).

## Pinza y plataforma

| # | Magnitud | Estado |
|---|---|---|
| 9 | Separación de los dedos totalmente abiertos | **35 mm** con `gripper` = −15.2° (apertura máxima; pasado ese ángulo la biela vuelve a cerrar) |
| 10 | Separación de los dedos cerrados | **13 mm** con `gripper` = −100.0° |
| 11 | Placa gris → superficie del pedestal | **47.2 mm** (KIT: 43; el modelo se ajustó a lo medido) |
| 12 | Centro de la zona blanca → eje de la base | 96 mm (valor del KIT, no medido) |
| 13 | Diámetro de la zona blanca | **145 mm** (KIT: 146) |

## Alturas y alcances derivados

| Magnitud | Valor [mm] |
|---|---|
| Placa → eje del hombro | 47.2 + 79.5 = 126.7 |
| Alcance horizontal del TCP a la altura del hombro (brazo estirado) | 106 + 106 + 88.5 = 300.5 |
| Alcance horizontal del TCP sobre la placa | √(300.5² − 126.7²) = 272.5 |
| Centro de la zona blanca → borde más lejano | 96 + 145/2 = 168.5 (dentro del alcance) |

## Plano de planta

![Plano de planta](act03_plano_planta.png)

## Límites articulares del KIT (referencia para la Actividad 6)

| Articulación | Límites [°] |
|---|---|
| Base | −150 a 150 |
| Hombro | −120 a 120 |
| Codo | −139 a 139 |
| Muñeca | −98 a 103 |
