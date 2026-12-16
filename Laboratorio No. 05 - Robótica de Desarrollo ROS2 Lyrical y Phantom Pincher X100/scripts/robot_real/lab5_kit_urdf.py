#!/usr/bin/env python3
"""Convierte el URDF del KIT (salida de xacro) al formato que usa el laboratorio:
- Renombra las articulaciones a los nombres del controlador del curso
  (waist, shoulder, elbow, wrist, gripper).
- Los dedos imitan a 'gripper' (calibrado: cerrada -100° = 13 mm, abierta -15.2° = 35 mm).
- Agrega los marcos 'world' (raíz del KIT) y 'tcp' (efector final del KIT).
Uso: lab5_kit_urdf.py entrada.urdf salida.xacro
"""
import re, sys
import xml.etree.ElementTree as ET

P = 'phantomx_pincher_'
NOMBRES = {P + 'arm_shoulder_pan_joint': 'waist', P + 'arm_shoulder_lift_joint': 'shoulder',
           P + 'arm_elbow_flex_joint': 'elbow', P + 'arm_wrist_flex_joint': 'wrist',
           P + 'gripper_joint': 'gripper'}
# Calibración medida (Act. 3): gripper -100.0° -> dedos separados 13 mm; -15.2° (máx.) -> 35 mm.
# En el modelo del KIT: separación [mm] = 2000*dedo[m] - 1.8  -> dedo 7.4 mm y 18.4 mm.
DEDO_M, DEDO_B = 0.0074322, 0.0203717   # dedo [m] = M * gripper [rad] + B

raiz = ET.parse(sys.argv[1]).getroot()

# Medidas del robot real (Actividad 3, 15/12/2026) aplicadas sobre la geometría del KIT.
# KIT: hombro->codo 99.5, codo->muñeca 99.5, muñeca->base de los dedos 64.5, base->centro del dedo 19 [mm]
# Medido: 106, 106, 65.5 y dedo de 43 mm desde la base -> centro a 23 mm (TCP a 88.5 mm de la muñeca).
AJUSTES_Z = {P + 'arm_shoulder_F3_0_joint': 0.106 - 0.0995,
             P + 'arm_elbow_F3_0_joint': 0.106 - 0.0995,
             P + 'arm_wrist_F3_0_joint': 0.0655 - 0.0645}
CENTRO_DEDO = {P + 'gripper_finger1_joint', P + 'gripper_finger2_joint', P + 'end_effector_virtual_joint'}
for j in raiz.findall('joint'):
    o = j.find('origin')
    if o is None:
        continue
    x, y, z = (float(v) for v in o.get('xyz', '0 0 0').split())
    if j.get('name') in AJUSTES_Z:
        o.set('xyz', f'{x} {y} {z + AJUSTES_Z[j.get("name")]:.6f}')
    elif j.get('name') in CENTRO_DEDO and abs(x - 0.019) < 1e-6:
        o.set('xyz', f'0.023 {y} {z}')
for j in raiz.findall('joint'):
    if j.get('name') in NOMBRES:
        j.set('name', NOMBRES[j.get('name')])
    m = j.find('mimic')
    if m is not None and m.get('joint') in NOMBRES:
        m.set('joint', NOMBRES[m.get('joint')])
    if j.get('name') == P + 'gripper_finger1_joint':
        if m is not None:
            j.remove(m)
        ET.SubElement(j, 'mimic', {'joint': 'gripper', 'multiplier': str(DEDO_M), 'offset': str(DEDO_B)})
faltan = set(NOMBRES.values()) - {j.get('name') for j in raiz.findall('joint')}
if faltan:
    sys.exit(f'Faltan articulaciones en el URDF del KIT: {faltan}')
links = {l.get('name') for l in raiz.findall('link')}
raiz_kit = (links - {j.find('child').get('link') for j in raiz.findall('joint')}).pop()
ET.SubElement(raiz, 'link', {'name': 'world'})
# 'world' = superficie de la placa del KIT, justo debajo del eje de la base (origen de la
# cinemática de px100_lab5). La raíz del KIT está bajo la placa (9 mm) y el eje de la base
# está 0.3125 mm adelante de su origen.
jw = ET.SubElement(raiz, 'joint', {'name': 'world_kit', 'type': 'fixed'})
ET.SubElement(jw, 'parent', {'link': 'world'}); ET.SubElement(jw, 'child', {'link': raiz_kit})
ET.SubElement(jw, 'origin', {'xyz': '-0.0003125 0 -0.009', 'rpy': '0 0 0'})
ET.SubElement(raiz, 'link', {'name': 'tcp'})
jt = ET.SubElement(raiz, 'joint', {'name': 'end_effector_tcp', 'type': 'fixed'})
ET.SubElement(jt, 'parent', {'link': P + 'end_effector'}); ET.SubElement(jt, 'child', {'link': 'tcp'})
# Orientación del TCP igual a la de la cinemática del laboratorio: x hacia donde apunta la
# pinza, y paralelo al eje de las articulaciones, z hacia arriba con la pinza horizontal.
ET.SubElement(jt, 'origin', {'xyz': '0 0 0', 'rpy': '0 -1.5707963267948966 3.141592653589793'})
texto = ET.tostring(raiz, encoding='unicode')
texto = re.sub(r'<robot([^>]*)>', r'<robot\1 xmlns:xacro="http://www.ros.org/wiki/xacro">\n'
               r'  <!-- Generado por lab5_kit_urdf.py desde el URDF del KIT (labsir-un/KIT_Phantom_X_Pincher_ROS2). -->\n'
               r'  <xacro:arg name="use_meshes" default="true"/>', texto, count=1)
open(sys.argv[2], 'w').write('<?xml version="1.0"?>\n' + texto + '\n')
print(f'URDF del KIT listo: {sys.argv[2]} (raíz {raiz_kit} bajo world)')
