"""Pruebas de la geometria de las trayectorias y del almacenamiento CSV."""

import csv
import math
from pathlib import Path

import numpy as np
from practica1_cinematica.almacen_csv import AlmacenCsv
from practica1_cinematica.calculo_cinematico import MuestraCinematica
from practica1_cinematica.trayectorias import TrayectoriaCircular
import pytest

RADIO = 0.08
CENTRO = (0.3, -0.1)
PUNTOS = 72


def test_circunferencia_equidistante_del_centro_y_cerrada() -> None:
    """Todos los puntos estan a un radio del centro y el ultimo cierra la vuelta."""
    puntos = TrayectoriaCircular.puntos_circunferencia(CENTRO, RADIO, PUNTOS)
    assert len(puntos) == PUNTOS
    for x, y in puntos:
        assert math.dist((x, y), CENTRO) == pytest.approx(RADIO)
    assert puntos[-1] == pytest.approx((CENTRO[0] + RADIO, CENTRO[1]))


def test_cuerda_entre_puntos_menor_que_un_centimetro() -> None:
    """La discretizacion elegida mantiene las cuerdas por debajo del paso cartesiano."""
    puntos = TrayectoriaCircular.puntos_circunferencia(CENTRO, RADIO, PUNTOS)
    assert all(math.dist(a, b) < 0.01 for a, b in zip(puntos, puntos[1:]))


def test_almacen_csv_escribe_una_fila_por_muestra(tmp_path: Path) -> None:
    """El CSV tiene cabecera, una fila por muestra y tiempo relativo desde 0."""
    articulaciones = ['a', 'b']
    almacen = AlmacenCsv(tmp_path, articulaciones)
    muestras = [MuestraCinematica(10.0 + k, np.array([k, -k], dtype=float),
                                  np.ones(2), np.zeros(2)) for k in range(3)]
    ruta = almacen.guardar('lineal', muestras)

    assert ruta.name == '1_lineal.csv'
    with ruta.open() as fichero:
        filas = list(csv.reader(fichero))
    assert filas[0] == almacen.cabecera()
    assert len(filas) == 1 + len(muestras)
    assert float(filas[1][1]) == 0.0 and float(filas[-1][1]) == 2.0


def test_almacen_csv_rechaza_trayectoria_vacia(tmp_path: Path) -> None:
    """Guardar sin muestras es un error del llamante."""
    with pytest.raises(ValueError):
        AlmacenCsv(tmp_path, ['a']).guardar('vacia', [])
