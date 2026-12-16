"""Pruebas de cinemática, trayectorias y seguridad (pytest, sin ROS)."""

import math

import numpy as np
import pytest

from px100_lab5 import trajectories as tr
from px100_lab5.config import Config
from px100_lab5.kinematics import (Geometria, cinematica_directa, cinematica_inversa, fk_urdf,
                                   theta_mundo, transformadas)
from px100_lab5.safety import FueraDeLimites, Seguridad

G = Geometria()


def test_dh_coincide_con_urdf():
    rng = np.random.default_rng(0)
    for _ in range(500):
        q = rng.uniform(-2.5, 2.5, 4)
        assert np.allclose(transformadas(q, G)[-1], fk_urdf(q), atol=1e-12)


def test_home():
    f = cinematica_directa([0, 0, 0, 0], G)
    # q = 0: brazo recto hacia arriba
    assert f['x'] == pytest.approx(G.Lm, abs=1e-12) and f['y'] == pytest.approx(0, abs=1e-12)
    assert f['z'] == pytest.approx(G.d1 + G.L2 + G.L3 + G.L4)
    assert f['pitch'] == pytest.approx(-math.pi / 2)


def test_ik_ida_y_vuelta():
    rng = np.random.default_rng(1)
    for _ in range(1000):
        q = rng.uniform([-3, -2, -2, -2], [3, 2, 2, 2])
        f = cinematica_directa(q, G)
        if math.hypot(f['x'], f['y']) < 1e-3:
            continue
        sols = cinematica_inversa(f['x'], f['y'], f['z'], theta_mundo(q, G), G)
        qw = [(a + math.pi) % (2 * math.pi) - math.pi for a in q]
        assert any(np.allclose(s.q, qw, atol=1e-6) for s in sols)


def test_ik_inalcanzable():
    assert cinematica_inversa(0.5, 0.0, 0.1, 0.0, G) == []


def test_ik_codo_arriba_y_abajo():
    sols = cinematica_inversa(0.22, 0.0, 0.16, math.radians(45), G)
    assert {s.codo for s in sols if s.base == 'frente'} == {'arriba', 'abajo'}


@pytest.mark.parametrize('metodo', ['lineal', 'cubica', 'quintica'])
def test_trayectorias_extremos(metodo):
    t = tr.entre([0, 0, 0, 0, 0], [90, -45, 30, 10, 0], metodo, 0.01, 60)
    assert np.allclose(t.q[0], [0, 0, 0, 0, 0]) and np.allclose(t.q[-1], [90, -45, 30, 10, 0])
    assert np.max(np.abs(t.qd)) <= 60 + 1e-6


def test_quintica_suave():
    t = tr.quintica([0] * 5, [50] * 5, 2.0, 0.01)
    assert np.allclose(t.qd[[0, -1]], 0) and np.allclose(t.qdd[[0, -1]], 0)


def test_seguridad_rechaza():
    seg = Seguridad(Config())
    assert seg.es_segura([0, 0, 0, 0, 0])
    with pytest.raises(FueraDeLimites):
        seg.exigir([170, 0, 0, 0, 0])
    with pytest.raises(FueraDeLimites):
        seg.exigir([0, 90, 60, 0, 0])   # brazo horizontal y antebrazo hacia la mesa


def test_configuraciones_actividad7_seguras():
    """Las configuraciones del enunciado son seguras, o el programa las ajusta a una segura."""
    from px100_lab5.movimientos import revisar_configuraciones

    class _Robot:
        cfg = Config()
        seg = Seguridad(cfg)

    for _, q, _ in revisar_configuraciones(_Robot()):
        assert _Robot.seg.es_segura(q), (q, _Robot.seg.problemas(q))
