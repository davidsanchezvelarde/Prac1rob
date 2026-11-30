"""
Calculo cinematico independiente de ROS.

Este modulo no importa nada de ROS a proposito: asi la parte numerica se puede probar
con pytest sin lanzar la simulacion. El registrador solo se encarga de traducir mensajes
ROS a arrays de numpy y de llamar a estas clases.

Problema que resuelve: /joint_states (simulacion con mock hardware) publica la posicion
y una velocidad muy ruidosa, y no publica aceleracion. Derivar directamente esa velocidad
amplificaria el ruido, por eso se filtra antes y despues de derivar.

El ruido tiene dos componentes, y cada una se trata con un filtro distinto:
- Picos aislados de una sola muestra (el bucle de control del mock sufre retrasos
  puntuales y la velocidad que calcula se dispara): filtro de mediana.
- Ruido de alta frecuencia de pequena amplitud: filtro paso bajo.
"""

from collections import deque
from dataclasses import dataclass
import math
from typing import Optional

import numpy as np
import numpy.typing as npt

Vector = npt.NDArray[np.float64]


class FiltroPasoBajo:
    """
    Filtro paso bajo de primer orden (media movil exponencial) con paso de tiempo variable.

    Equivale a discretizar un sistema RC: ``alpha = dt / (tau + dt)`` con
    ``tau = 1 / (2*pi*fc)``. Recalcular ``alpha`` en cada muestra hace que el filtro se
    comporte igual aunque los mensajes no lleguen a una frecuencia perfectamente constante.
    """

    def __init__(self, frecuencia_corte_hz: float) -> None:
        """
        Crea el filtro.

        :param frecuencia_corte_hz: frecuencia a partir de la cual se atenua la senal.
        :raises ValueError: si la frecuencia no es positiva.
        """
        if frecuencia_corte_hz <= 0.0:
            raise ValueError('La frecuencia de corte debe ser positiva')
        self._constante_tiempo: float = 1.0 / (2.0 * math.pi * frecuencia_corte_hz)
        self._estado: Optional[Vector] = None

    def actualizar(self, valor: Vector, dt: float) -> Vector:
        """
        Incorpora una nueva muestra y devuelve la senal filtrada.

        :param valor: muestra actual.
        :param dt: tiempo transcurrido desde la muestra anterior [s].
        :return: valor filtrado (copia, para que el llamante no altere el estado interno).
        """
        if self._estado is None:
            # La primera muestra inicializa el filtro; partir de cero provocaria un
            # transitorio artificial al comienzo de cada registro.
            self._estado = valor.astype(np.float64, copy=True)
        else:
            alpha = dt / (self._constante_tiempo + dt)
            self._estado = self._estado + alpha * (valor - self._estado)
        return self._estado.copy()


class FiltroMediana:
    """
    Mediana movil de las ultimas ``tamano_ventana`` muestras, componente a componente.

    A diferencia del paso bajo, la mediana elimina por completo un pico aislado (un valor
    atipico nunca queda en el centro de la ventana ordenada) y no redondea los cambios de
    nivel legitimos, que se conservan con un retraso de media ventana.
    """

    def __init__(self, tamano_ventana: int) -> None:
        """
        Crea el filtro.

        :param tamano_ventana: numero de muestras; impar para que la mediana sea una muestra real.
        :raises ValueError: si el tamano no es un entero positivo impar.
        """
        if tamano_ventana < 1 or tamano_ventana % 2 == 0:
            raise ValueError('El tamano de la ventana de la mediana debe ser impar y positivo')
        self._ventana: deque[Vector] = deque(maxlen=tamano_ventana)

    def actualizar(self, valor: Vector) -> Vector:
        """
        Incorpora una muestra y devuelve la mediana de la ventana actual.

        Mientras la ventana se llena se usa la mediana de las muestras disponibles.
        """
        self._ventana.append(valor.astype(np.float64, copy=True))
        return np.median(np.stack(self._ventana), axis=0)


class Derivador:
    """
    Derivada numerica por diferencias finitas hacia atras: ``(x_k - x_{k-1}) / dt``.

    Se usa la diferencia hacia atras (y no la centrada) porque el calculo es en tiempo real:
    solo se conocen la muestra actual y las anteriores.
    """

    def __init__(self) -> None:
        """Crea un derivador sin historia previa."""
        self._valor_anterior: Optional[Vector] = None

    def actualizar(self, valor: Vector, dt: float) -> Vector:
        """
        Devuelve la derivada respecto a la muestra anterior.

        :param valor: muestra actual.
        :param dt: tiempo transcurrido desde la muestra anterior [s].
        :return: derivada estimada; cero en la primera muestra, cuando aun no hay historia.
        """
        if self._valor_anterior is None or dt <= 0.0:
            derivada = np.zeros_like(valor, dtype=np.float64)
        else:
            derivada = (valor - self._valor_anterior) / dt
        self._valor_anterior = valor.astype(np.float64, copy=True)
        return derivada


@dataclass(frozen=True)
class MuestraCinematica:
    """Posicion, velocidad y aceleracion de todas las articulaciones en un instante."""

    tiempo: float  # [s] marca de tiempo de la muestra de /joint_states
    posiciones: Vector  # [rad]
    velocidades: Vector  # [rad/s]
    aceleraciones: Vector  # [rad/s^2]


class EstimadorCinematico:
    """
    Obtiene velocidad y aceleracion filtradas a partir de las lecturas de articulaciones.

    Cadena de procesado por muestra::

        velocidad medida (o derivada de la posicion) -> mediana -> paso bajo
            -> derivada -> paso bajo

    El ultimo filtro es necesario porque derivar siempre amplifica el ruido de alta
    frecuencia que el primero no haya eliminado por completo.
    """

    def __init__(self, frecuencia_corte_hz: float, tamano_ventana_mediana: int) -> None:
        """
        Crea el estimador.

        :param frecuencia_corte_hz: frecuencia de corte de los filtros de velocidad y aceleracion.
        :param tamano_ventana_mediana: muestras de la mediana que elimina picos de velocidad.
        """
        self._filtro_picos = FiltroMediana(tamano_ventana_mediana)
        self._filtro_velocidad = FiltroPasoBajo(frecuencia_corte_hz)
        self._filtro_aceleracion = FiltroPasoBajo(frecuencia_corte_hz)
        self._derivador_posicion = Derivador()
        self._derivador_velocidad = Derivador()
        self._tiempo_anterior: Optional[float] = None

    def actualizar(self, tiempo: float, posiciones: Vector,
                   velocidades_medidas: Optional[Vector]) -> Optional[MuestraCinematica]:
        """
        Procesa una lectura de las articulaciones.

        :param tiempo: marca de tiempo de la lectura [s].
        :param posiciones: posiciones articulares [rad].
        :param velocidades_medidas: velocidades publicadas por el controlador, o ``None`` si
            el mensaje no las incluye (en ese caso se derivan de la posicion).
        :return: la muestra calculada, o ``None`` si la lectura es repetida o llega
            desordenada (dt <= 0 haria la derivada infinita o de signo erroneo).
        """
        if self._tiempo_anterior is None:
            dt = 0.0
        elif tiempo <= self._tiempo_anterior:
            return None
        else:
            dt = tiempo - self._tiempo_anterior
        self._tiempo_anterior = tiempo

        # El derivador de posicion se actualiza siempre para que tenga historia valida
        # si algun mensaje llegara sin velocidades.
        velocidad_derivada = self._derivador_posicion.actualizar(posiciones, dt)
        velocidad_bruta = (velocidades_medidas if velocidades_medidas is not None
                           else velocidad_derivada)
        velocidad_sin_picos = self._filtro_picos.actualizar(velocidad_bruta)
        velocidades = self._filtro_velocidad.actualizar(velocidad_sin_picos, dt)
        aceleracion_bruta = self._derivador_velocidad.actualizar(velocidades, dt)
        aceleraciones = self._filtro_aceleracion.actualizar(aceleracion_bruta, dt)

        return MuestraCinematica(
            tiempo=tiempo,
            posiciones=posiciones.astype(np.float64, copy=True),
            velocidades=velocidades,
            aceleraciones=aceleraciones,
        )


class DetectorMovimiento:
    """
    Decide si el robot esta en movimiento aplicando histeresis temporal.

    - Pasa a *en movimiento* en cuanto alguna articulacion supera el umbral de velocidad.
    - Vuelve a *parado* solo cuando todas llevan ``tiempo_reposo_s`` seguidos por debajo.

    La histeresis evita trocear un movimiento cuando la velocidad pasa un instante por cero,
    por ejemplo cuando una articulacion invierte su sentido de giro.
    """

    def __init__(self, umbral_velocidad: float, tiempo_reposo_s: float) -> None:
        """
        Crea el detector.

        :param umbral_velocidad: velocidad articular minima para considerar movimiento [rad/s].
        :param tiempo_reposo_s: tiempo por debajo del umbral necesario para declarar reposo [s].
        """
        self._umbral_velocidad = umbral_velocidad
        self._tiempo_reposo_s = tiempo_reposo_s
        self._en_movimiento: bool = False
        self._tiempo_ultimo_movimiento: float = 0.0

    @property
    def en_movimiento(self) -> bool:
        """Estado actual del detector."""
        return self._en_movimiento

    def actualizar(self, tiempo: float, velocidades: Vector) -> bool:
        """
        Actualiza el estado con una nueva muestra de velocidades.

        :param tiempo: marca de tiempo de la muestra [s].
        :param velocidades: velocidades articulares [rad/s].
        :return: ``True`` si el robot se considera en movimiento.
        """
        if float(np.max(np.abs(velocidades))) > self._umbral_velocidad:
            self._en_movimiento = True
            self._tiempo_ultimo_movimiento = tiempo
        elif (self._en_movimiento
              and tiempo - self._tiempo_ultimo_movimiento >= self._tiempo_reposo_s):
            self._en_movimiento = False
        return self._en_movimiento
