"""
Nodo que ejecuta las trayectorias Joint, Lineal y Circular y anuncia cual esta activa.

Antes de cada trayectoria lleva el robot a su configuracion inicial sin anunciarla, de
modo que esos movimientos de aproximacion no se mezclan con los datos registrados.
"""

import math
from typing import Final, Optional

from practica1_cinematica.cliente_moveit import ClienteMoveIt
from practica1_cinematica.comun import (
    FIN_TRAYECTORIA,
    QOS_TRAYECTORIA_ACTUAL,
    TOPIC_TRAYECTORIA_ACTUAL,
)
from practica1_cinematica.trayectorias import (
    CONFIGURACION_INICIAL,
    MEDIO_PI,
    Trayectoria,
    TrayectoriaCircular,
    TrayectoriaJoint,
    TrayectoriaLineal,
)
import rclpy
from std_msgs.msg import String

NOMBRE_NODO: Final[str] = 'ejecutor_trayectorias'

TERCIO_PI: Final[float] = math.pi / 3.0
CUARTO_PI: Final[float] = math.pi / 4.0

# Trayectoria Joint: barrido de la base a ambos lados combinado con giros de muneca, para
# que todas las articulaciones tengan velocidad y aceleracion apreciables.
OBJETIVOS_JOINT: Final[list[list[float]]] = [
    [TERCIO_PI, -2 * TERCIO_PI, -TERCIO_PI, -MEDIO_PI, MEDIO_PI, CUARTO_PI],
    [-TERCIO_PI, -MEDIO_PI, -MEDIO_PI, -2 * TERCIO_PI, MEDIO_PI, -CUARTO_PI],
    CONFIGURACION_INICIAL,
]

# Trayectoria Lineal: rectangulo horizontal de 10 x 10 cm recorrido en un unico camino.
LADO_RECTANGULO_M: Final[float] = 0.10
DESPLAZAMIENTOS_LINEALES_M: Final[list[tuple[float, float, float]]] = [
    (0.0, LADO_RECTANGULO_M, 0.0),
    (LADO_RECTANGULO_M, 0.0, 0.0),
    (0.0, -LADO_RECTANGULO_M, 0.0),
    (-LADO_RECTANGULO_M, 0.0, 0.0),
]

# Trayectoria Circular: circunferencia horizontal; 72 puntos (cada 5 grados) dan cuerdas
# de menos de 1 cm, por debajo del paso de interpolacion cartesiana.
RADIO_CIRCUNFERENCIA_M: Final[float] = 0.08
PUNTOS_CIRCUNFERENCIA: Final[int] = 72


def crear_trayectorias() -> list[Trayectoria]:
    """Devuelve, en orden de ejecucion, las trayectorias de la practica."""
    return [
        TrayectoriaJoint('joint', CONFIGURACION_INICIAL, OBJETIVOS_JOINT),
        TrayectoriaLineal('lineal', CONFIGURACION_INICIAL, DESPLAZAMIENTOS_LINEALES_M),
        TrayectoriaCircular('circular', CONFIGURACION_INICIAL,
                            RADIO_CIRCUNFERENCIA_M, PUNTOS_CIRCUNFERENCIA),
    ]


class EjecutorTrayectorias(ClienteMoveIt):
    """Ejecuta una lista de trayectorias publicando el inicio y el fin de cada una."""

    def __init__(self, trayectorias: list[Trayectoria]) -> None:
        """
        Crea el nodo.

        :param trayectorias: trayectorias a ejecutar, en orden.
        """
        super().__init__(NOMBRE_NODO)
        self._trayectorias = trayectorias
        self._publicador_trayectoria = self.create_publisher(
            String, TOPIC_TRAYECTORIA_ACTUAL, QOS_TRAYECTORIA_ACTUAL)

    def ejecutar_todas(self) -> bool:
        """
        Ejecuta todas las trayectorias; si una falla se informa y se continua con la siguiente.

        :return: ``True`` si todas se completaron con exito.
        """
        exitos = [self._ejecutar(trayectoria) for trayectoria in self._trayectorias]
        return all(exitos)

    def _ejecutar(self, trayectoria: Trayectoria) -> bool:
        """Aproxima el robot al inicio y ejecuta la trayectoria entre sus dos anuncios."""
        registro = self.get_logger()
        registro.info(f'Aproximando al inicio de "{trayectoria.nombre}"')
        if not trayectoria.ir_a_inicio(self):
            registro.error(f'No se pudo alcanzar el inicio de "{trayectoria.nombre}"')
            return False

        registro.info(f'Ejecutando trayectoria "{trayectoria.nombre}"')
        self._anunciar(trayectoria.nombre)
        try:
            exito = trayectoria.ejecutar(self)
        finally:
            # Se cierra siempre, incluso ante una excepcion, para que el registrador no
            # atribuya movimientos posteriores a esta trayectoria.
            self._anunciar(FIN_TRAYECTORIA)

        if exito:
            registro.info(f'Trayectoria "{trayectoria.nombre}" completada')
        else:
            registro.error(f'Fallo en la trayectoria "{trayectoria.nombre}"')
        return exito

    def _anunciar(self, nombre_trayectoria: str) -> None:
        """Publica la trayectoria activa (``FIN_TRAYECTORIA`` para indicar que no hay)."""
        self._publicador_trayectoria.publish(String(data=nombre_trayectoria))


def main(args: Optional[list[str]] = None) -> None:
    """Punto de entrada: ejecuta las trayectorias una vez y termina."""
    rclpy.init(args=args)
    ejecutor = EjecutorTrayectorias(crear_trayectorias())
    try:
        if ejecutor.ejecutar_todas():
            ejecutor.get_logger().info('Todas las trayectorias completadas')
        else:
            ejecutor.get_logger().error('Alguna trayectoria fallo; revisar el registro')
    except KeyboardInterrupt:
        pass
    finally:
        ejecutor.detener()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
