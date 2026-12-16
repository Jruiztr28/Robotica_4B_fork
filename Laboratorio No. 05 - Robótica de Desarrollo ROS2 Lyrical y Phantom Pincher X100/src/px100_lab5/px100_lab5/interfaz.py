"""Utilidades de consola: preguntas con valor por defecto y lectura de teclas."""

from __future__ import annotations

import os
import select
import sys
import termios
import tty
from contextlib import contextmanager
from typing import List, Optional, Sequence


def preguntar(texto: str, defecto: Optional[str] = None) -> str:
    sufijo = f' [{defecto}]' if defecto is not None else ''
    try:
        resp = input(f'{texto}{sufijo}: ').strip()
    except EOFError:
        resp = ''
    return resp if resp else (defecto or '')


def preguntar_float(texto: str, defecto: Optional[float] = None) -> Optional[float]:
    while True:
        resp = preguntar(texto, None if defecto is None else f'{defecto:g}')
        if resp == '':
            return defecto
        try:
            return float(resp.replace(',', '.'))
        except ValueError:
            print('  Escribe un número (por ejemplo 25 o -12.5).')


def tabla(filas: List[Sequence], encabezado: Sequence[str]) -> str:
    textos = [[str(c) for c in encabezado]] + [[str(c) for c in f] for f in filas]
    anchos = [max(len(t[i]) for t in textos) for i in range(len(encabezado))]
    lineas = [' | '.join(t[i].ljust(anchos[i]) for i in range(len(anchos))) for t in textos]
    lineas.insert(1, '-+-'.join('-' * a for a in anchos))
    return '\n'.join(lineas)


def tabla_md(filas: List[Sequence], encabezado: Sequence[str]) -> str:
    out = ['| ' + ' | '.join(str(c) for c in encabezado) + ' |',
           '|' + '|'.join('---' for _ in encabezado) + '|']
    out += ['| ' + ' | '.join(str(c) for c in f) + ' |' for f in filas]
    return '\n'.join(out)


class Teclado:
    """Lectura de teclas sin Enter (modo cbreak). Usar con 'with'."""

    def __init__(self) -> None:
        self.fd = sys.stdin.fileno() if sys.stdin.isatty() else None
        self._viejo = None

    def __enter__(self) -> 'Teclado':
        if self.fd is not None:
            self._viejo = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        return self

    def __exit__(self, *exc) -> None:
        self.restaurar()

    def restaurar(self) -> None:
        if self.fd is not None and self._viejo is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self._viejo)

    def activar(self) -> None:
        if self.fd is not None:
            tty.setcbreak(self.fd)

    def leer(self, espera: float = 0.0) -> Optional[str]:
        """Devuelve la tecla pulsada ('UP', 'DOWN', 'LEFT', 'RIGHT' o el carácter)."""
        if self.fd is None:
            return None
        r, _, _ = select.select([self.fd], [], [], espera)
        if not r:
            return None
        c = os.read(self.fd, 1).decode(errors='ignore')
        if c == '\x1b':
            r, _, _ = select.select([self.fd], [], [], 0.02)
            if r:
                seq = os.read(self.fd, 2).decode(errors='ignore')
                return {'[A': 'UP', '[B': 'DOWN', '[C': 'RIGHT', '[D': 'LEFT'}.get(seq, 'ESC')
            return 'ESC'
        return c

    @contextmanager
    def modo_linea(self):
        """Vuelve temporalmente al modo normal para escribir un texto."""
        self.restaurar()
        try:
            yield
        finally:
            self.activar()
