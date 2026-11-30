"""
Definicion de las trayectorias que ejecuta el robot para la toma de datos.

Cada trayectoria es una clase con la misma interfaz (patron *Strategy*): el ejecutor las
recorre sin conocer como se mueve el robot en cada una.

- :class:`TrayectoriaJoint`: interpolacion en espacio articular entre configuraciones.
- :class:`TrayectoriaLineal`: el efector recorre segmentos rectos (un rectangulo).
- :class:`TrayectoriaCircular`: el efector recorre una circunferencia completa.
"""

from abc import ABC, abstractmethod
import copy
import math
from typing import Final, Sequence

from geometry_msgs.msg import Pose
from practica1_cinematica.cliente_moveit import ClienteMoveIt

ConfiguracionArticular = Sequence[float]
Punto2D = tuple[float, float]

MEDIO_PI: Final[float] = math.pi / 2.0
VUELTA_COMPLETA_RAD: Final[float] = 2.0 * math.pi

# Configuracion de partida (la del ejemplo del profesor): brazo plegado en una zona amplia
# del espacio de trabajo, lejos de singularidades y del suelo.
CONFIGURACION_INICIAL: Final[list[float]] = [
    0.0, -MEDIO_PI, -MEDIO_PI, -MEDIO_PI, MEDIO_PI, 0.0]


class Trayectoria(ABC):
    """
    Trayectoria con nombre y configuracion articular desde la que debe empezar.

    Empezar siempre desde una configuracion conocida hace que los datos registrados sean
    repetibles entre ejecuciones.
    """

    def __init__(self, nombre: str, configuracion_inicial: ConfiguracionArticular) -> None:
        """
        Crea la trayectoria.

        :param nombre: identificador usado para etiquetar los datos y nombrar el CSV.
        :param configuracion_inicial: angulos articulares de partida [rad].
        """
        self.nombre: str = nombre
        self._configuracion_inicial: list[float] = list(configuracion_inicial)

    def ir_a_inicio(self, cliente: ClienteMoveIt) -> bool:
        """Lleva el robot a la configuracion inicial (este movimiento no se registra)."""
        return cliente.mover_articulaciones(self._configuracion_inicial)

    @abstractmethod
    def ejecutar(self, cliente: ClienteMoveIt) -> bool:
        """
        Ejecuta el movimiento propio de la trayectoria.

        :param cliente: cliente de MoveIt con el que mover el robot.
        :return: ``True`` si todos los movimientos se completaron con exito.
        """


class TrayectoriaJoint(Trayectoria):
    """
    Secuencia de movimientos en espacio articular (cada articulacion interpola su angulo).

    El efector final describe una curva no controlada; lo que se controla es que todas las
    articulaciones empiecen y terminen a la vez.
    """

    def __init__(self, nombre: str, configuracion_inicial: ConfiguracionArticular,
                 objetivos: Sequence[ConfiguracionArticular]) -> None:
        """
        Crea la trayectoria.

        :param objetivos: configuraciones articulares que se visitan en orden [rad].
        """
        super().__init__(nombre, configuracion_inicial)
        self._objetivos: list[list[float]] = [list(objetivo) for objetivo in objetivos]

    def ejecutar(self, cliente: ClienteMoveIt) -> bool:
        """Visita cada configuracion objetivo; se detiene en el primer fallo."""
        return all(cliente.mover_articulaciones(objetivo) for objetivo in self._objetivos)


class TrayectoriaLineal(Trayectoria):
    """El efector final recorre en linea recta una serie de desplazamientos relativos."""

    def __init__(self, nombre: str, configuracion_inicial: ConfiguracionArticular,
                 desplazamientos_m: Sequence[tuple[float, float, float]]) -> None:
        """
        Crea la trayectoria.

        :param desplazamientos_m: desplazamientos ``(dx, dy, dz)`` [m] encadenados, cada uno
            relativo al punto anterior. La orientacion del efector se mantiene constante.
        """
        super().__init__(nombre, configuracion_inicial)
        self._desplazamientos_m = list(desplazamientos_m)

    def ejecutar(self, cliente: ClienteMoveIt) -> bool:
        """Construye las esquinas a partir de la pose actual y ejecuta un unico camino."""
        pose = cliente.pose_actual()
        esquinas: list[Pose] = []
        for dx, dy, dz in self._desplazamientos_m:
            pose.position.x += dx
            pose.position.y += dy
            pose.position.z += dz
            esquinas.append(copy.deepcopy(pose))
        return cliente.mover_cartesiano(esquinas)


class TrayectoriaCircular(Trayectoria):
    """El efector final recorre una circunferencia horizontal que pasa por la pose inicial."""

    def __init__(self, nombre: str, configuracion_inicial: ConfiguracionArticular,
                 radio_m: float, puntos_por_vuelta: int) -> None:
        """
        Crea la trayectoria.

        :param radio_m: radio de la circunferencia [m].
        :param puntos_por_vuelta: puntos con los que se discretiza la circunferencia. MoveIt
            une puntos consecutivos con rectas, asi que mas puntos = curva mas fiel.
        """
        super().__init__(nombre, configuracion_inicial)
        self._radio_m = radio_m
        self._puntos_por_vuelta = puntos_por_vuelta

    @staticmethod
    def puntos_circunferencia(centro: Punto2D, radio: float, num_puntos: int,
                              angulo_inicial_rad: float = 0.0) -> list[Punto2D]:
        """
        Calcula puntos equiespaciados de una vuelta completa, terminando en el de partida.

        :param centro: centro ``(x, y)``.
        :param radio: radio de la circunferencia.
        :param num_puntos: numero de divisiones de la vuelta (se devuelven ``num_puntos``
            puntos; el primero esta un paso despues de ``angulo_inicial_rad`` y el ultimo
            coincide con el punto de partida, cerrando la curva).
        :param angulo_inicial_rad: angulo del punto de partida respecto al centro.
        """
        paso = VUELTA_COMPLETA_RAD / num_puntos
        return [
            (centro[0] + radio * math.cos(angulo_inicial_rad + paso * indice),
             centro[1] + radio * math.sin(angulo_inicial_rad + paso * indice))
            for indice in range(1, num_puntos + 1)
        ]

    def ejecutar(self, cliente: ClienteMoveIt) -> bool:
        """Recorre la circunferencia manteniendo altura y orientacion del efector."""
        pose_inicial = cliente.pose_actual()
        # El centro se situa a un radio en -x para que la pose actual (angulo 0) ya este
        # sobre la circunferencia y el robot no tenga que desplazarse antes de empezar.
        centro = (pose_inicial.position.x - self._radio_m, pose_inicial.position.y)
        poses: list[Pose] = []
        for x, y in self.puntos_circunferencia(centro, self._radio_m, self._puntos_por_vuelta):
            pose = copy.deepcopy(pose_inicial)
            pose.position.x = x
            pose.position.y = y
            poses.append(pose)
        return cliente.mover_cartesiano(poses)
