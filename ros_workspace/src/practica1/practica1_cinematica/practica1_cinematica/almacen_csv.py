"""Persistencia de las muestras cinematicas en ficheros CSV (sin dependencias de ROS)."""

import csv
from pathlib import Path
from typing import Final, Sequence

from practica1_cinematica.calculo_cinematico import MuestraCinematica

COLUMNA_TIEMPO: Final[str] = 'tiempo_s'
COLUMNA_TIEMPO_RELATIVO: Final[str] = 'tiempo_relativo_s'
# Sufijos de columna por magnitud; se anaden al nombre de cada articulacion.
SUFIJO_POSICION: Final[str] = '_posicion_rad'
SUFIJO_VELOCIDAD: Final[str] = '_velocidad_rad_s'
SUFIJO_ACELERACION: Final[str] = '_aceleracion_rad_s2'
EXTENSION_CSV: Final[str] = '.csv'


class AlmacenCsv:
    """
    Guarda cada trayectoria registrada en su propio fichero CSV.

    Formato ancho: una fila por instante y, para cada articulacion, una columna de posicion,
    otra de velocidad y otra de aceleracion. Es el formato mas comodo para graficar o para
    abrirlo directamente en una hoja de calculo.
    """

    def __init__(self, directorio: Path, articulaciones: Sequence[str]) -> None:
        """
        Prepara el directorio de salida.

        :param directorio: carpeta donde se escribiran los CSV (se crea si no existe).
        :param articulaciones: nombres de las articulaciones, en el orden de los vectores.
        """
        self._directorio = directorio
        self._articulaciones = list(articulaciones)
        # El contador se antepone al nombre del fichero para conservar el orden de ejecucion
        # y para no sobrescribir si una misma trayectoria se ejecuta dos veces.
        self._numero_trayectoria: int = 0
        self._directorio.mkdir(parents=True, exist_ok=True)

    @property
    def directorio(self) -> Path:
        """Carpeta en la que se escriben los ficheros."""
        return self._directorio

    def cabecera(self) -> list[str]:
        """Devuelve los nombres de columna del CSV."""
        columnas = [COLUMNA_TIEMPO, COLUMNA_TIEMPO_RELATIVO]
        for articulacion in self._articulaciones:
            columnas += [articulacion + SUFIJO_POSICION,
                         articulacion + SUFIJO_VELOCIDAD,
                         articulacion + SUFIJO_ACELERACION]
        return columnas

    def guardar(self, nombre_trayectoria: str,
                muestras: Sequence[MuestraCinematica]) -> Path:
        """
        Escribe las muestras de una trayectoria en un nuevo CSV.

        :param nombre_trayectoria: nombre usado en el fichero (``<n>_<nombre>.csv``).
        :param muestras: muestras en orden temporal; no puede estar vacia.
        :return: ruta del fichero escrito.
        :raises ValueError: si no hay muestras.
        """
        if not muestras:
            raise ValueError(f'La trayectoria "{nombre_trayectoria}" no tiene muestras')
        self._numero_trayectoria += 1
        ruta = self._directorio / (
            f'{self._numero_trayectoria}_{nombre_trayectoria}{EXTENSION_CSV}')
        tiempo_inicial = muestras[0].tiempo
        with ruta.open('w', newline='', encoding='utf-8') as fichero:
            escritor = csv.writer(fichero)
            escritor.writerow(self.cabecera())
            for muestra in muestras:
                fila: list[float] = [muestra.tiempo, muestra.tiempo - tiempo_inicial]
                for posicion, velocidad, aceleracion in zip(
                        muestra.posiciones, muestra.velocidades, muestra.aceleraciones):
                    fila += [float(posicion), float(velocidad), float(aceleracion)]
                escritor.writerow(fila)
        return ruta
