"""
Genera graficas de posicion, velocidad y aceleracion a partir de los CSV registrados.

Uso::

    ros2 run practica1_cinematica graficar_cinematica <carpeta_con_csv>

Por cada ``<n>_<trayectoria>.csv`` crea ``<n>_<trayectoria>.png`` en la misma carpeta, con
tres subgraficas (posicion, velocidad y aceleracion) frente al tiempo relativo.
"""

import argparse
import csv
from pathlib import Path
from typing import Final, Optional

from matplotlib.figure import Figure
from practica1_cinematica.almacen_csv import (
    COLUMNA_TIEMPO_RELATIVO,
    EXTENSION_CSV,
    SUFIJO_ACELERACION,
    SUFIJO_POSICION,
    SUFIJO_VELOCIDAD,
)

EXTENSION_IMAGEN: Final[str] = '.png'
TAMANO_FIGURA_PULGADAS: Final[tuple[float, float]] = (12.0, 10.0)
RESOLUCION_DPI: Final[int] = 120
# (sufijo de columna, titulo del eje Y) de cada subgrafica, de arriba abajo.
MAGNITUDES: Final[list[tuple[str, str]]] = [
    (SUFIJO_POSICION, 'Posicion [rad]'),
    (SUFIJO_VELOCIDAD, 'Velocidad [rad/s]'),
    (SUFIJO_ACELERACION, 'Aceleracion [rad/s²]'),
]


def leer_csv(ruta: Path) -> dict[str, list[float]]:
    """Lee un CSV del registrador y lo devuelve como ``{columna: valores}``."""
    with ruta.open(newline='', encoding='utf-8') as fichero:
        lector = csv.DictReader(fichero)
        columnas: dict[str, list[float]] = {nombre: [] for nombre in lector.fieldnames or []}
        for fila in lector:
            for nombre, valor in fila.items():
                columnas[nombre].append(float(valor))
    return columnas


def graficar_trayectoria(ruta_csv: Path) -> Path:
    """
    Dibuja las tres magnitudes de todas las articulaciones de un CSV.

    :return: ruta de la imagen generada.
    """
    datos = leer_csv(ruta_csv)
    tiempo = datos[COLUMNA_TIEMPO_RELATIVO]
    # Se usa Figure directamente (sin pyplot): no abre ventanas ni depende de un backend
    # grafico, asi que el script funciona tambien sin escritorio.
    figura = Figure(figsize=TAMANO_FIGURA_PULGADAS)
    ejes = figura.subplots(len(MAGNITUDES), 1, sharex=True)
    for eje, (sufijo, titulo) in zip(ejes, MAGNITUDES):
        for columna, valores in datos.items():
            if columna.endswith(sufijo):
                eje.plot(tiempo, valores, label=columna.removesuffix(sufijo))
        eje.set_ylabel(titulo)
        eje.grid(True)
    ejes[0].legend(loc='upper right')
    ejes[-1].set_xlabel('Tiempo desde el inicio de la trayectoria [s]')
    figura.suptitle(f'Trayectoria: {ruta_csv.stem}')
    figura.tight_layout()

    ruta_imagen = ruta_csv.with_suffix(EXTENSION_IMAGEN)
    figura.savefig(ruta_imagen, dpi=RESOLUCION_DPI)
    return ruta_imagen


def main(args: Optional[list[str]] = None) -> None:
    """Punto de entrada: grafica todos los CSV de la carpeta indicada."""
    analizador = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    analizador.add_argument('carpeta', type=Path, help='carpeta con los CSV del registrador')
    # parse_known_args ignora los argumentos --ros-args que anade ros2 run/launch.
    argumentos, _ = analizador.parse_known_args(args)
    for ruta_csv in sorted(argumentos.carpeta.expanduser().glob(f'*{EXTENSION_CSV}')):
        print(f'{ruta_csv.name} -> {graficar_trayectoria(ruta_csv).name}')


if __name__ == '__main__':
    main()
