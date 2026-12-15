#!/usr/bin/env python3
"""
grafo_rqt.py - Laboratorio 04.

Genera el grafo de computacion de ROS 2 con el MISMO generador que usa
rqt_graph (rqt_graph.dotcode.RosGraphDotcodeGenerator + rosgraph2_impl.Graph)
en la vista "Nodes/Topics", y lo guarda como .dot y .png usando Graphviz.

Sirve como respaldo cuando la ventana de rqt_graph abre pero no dibuja
(problema de renderizado de la interfaz grafica en WSLg). Debe ejecutarse con
los nodos del laboratorio corriendo:

    python3 scripts/grafo_rqt.py evidencias/08_rqt_graph
"""

import inspect
import subprocess
import sys
import time
import traceback

import rclpy
from qt_dotgraph.pydotfactory import PydotFactory
from rqt_graph import dotcode as rqt_dotcode
from rqt_graph.rosgraph2_impl import Graph


def main():
    base = sys.argv[1] if len(sys.argv) > 1 else 'grafo_rqt'
    rclpy.init()
    node = rclpy.create_node('lab4_grafo_rqt')
    # Esperar el descubrimiento del grafo (DDS)
    t_end = time.time() + 3.0
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)

    graph = Graph(node)
    graph.update()
    nodes = sorted(n for n in graph.nn_nodes
                   if 'lab4_grafo_rqt' not in str(n) and '_ros2cli' not in str(n))
    print('Nodos encontrados:', nodes)

    modo = getattr(rqt_dotcode, 'NODE_TOPIC_ALL_GRAPH', rqt_dotcode.NODE_TOPIC_GRAPH)
    # La firma cambia entre versiones de rqt_graph: en Lyrical recibe el nodo.
    try:
        generator = rqt_dotcode.RosGraphDotcodeGenerator(node)
    except TypeError:
        generator = rqt_dotcode.RosGraphDotcodeGenerator()
    kwargs = dict(
        rosgraphinst=graph,
        ns_filter='-/lab4_grafo_rqt.*,-/_ros2cli.*',
        topic_filter='/',
        graph_mode=modo,
        dotcode_factory=PydotFactory(),
        hide_single_connection_topics=False,
        hide_dead_end_topics=False,
        cluster_namespaces_level=0,
        accumulate_actions=True,
        orientation='LR',
        rankdir='LR',
        quiet=True,             # oculta /rosout y similares (como "Debug")
        hide_parameter_events=True)
    aceptados = inspect.signature(generator.generate_dotcode).parameters
    dot = generator.generate_dotcode(**{k: v for k, v in kwargs.items() if k in aceptados})
    with open(base + '.dot', 'w') as f:
        f.write(dot)
    subprocess.run(['dot', '-Tpng', '-Gdpi=150', base + '.dot', '-o', base + '.png'],
                   check=True)
    print('Grafo guardado en %s.png (%d caracteres de dotcode)' % (base, len(dot)))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except Exception:  # noqa: BLE001
        traceback.print_exc()
        sys.exit(1)
