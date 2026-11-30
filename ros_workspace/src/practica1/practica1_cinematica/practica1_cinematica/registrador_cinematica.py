"""
Nodo que registra la cinematica articular del UR3e a partir de /joint_states.

Responsabilidades:

1. Suscribirse en tiempo real al estado de las articulaciones (requisito minimo 1).
2. Calcular posicion, velocidad y aceleracion de cada articulacion (requisito minimo 3).
3. Publicar las tres magnitudes juntas en un mensaje propio ``EstadoCinematico`` (opcional 1).
4. Procesar y guardar solo cuando el robot se mueve (opcional 2).
5. Guardar un CSV por cada trayectoria anunciada por el ejecutor (requisito minimo 3).
"""

from datetime import datetime
from pathlib import Path
from typing import Final, Optional

import numpy as np
from practica1_cinematica.almacen_csv import AlmacenCsv
from practica1_cinematica.calculo_cinematico import (
    DetectorMovimiento,
    EstimadorCinematico,
    MuestraCinematica,
    Vector,
)
from practica1_cinematica.comun import (
    ARTICULACIONES_UR3E,
    FIN_TRAYECTORIA,
    PROFUNDIDAD_COLA_DATOS,
    PROFUNDIDAD_COLA_ESTADO_ARTICULACIONES,
    QOS_TRAYECTORIA_ACTUAL,
    TOPIC_ESTADO_ARTICULACIONES,
    TOPIC_ESTADO_CINEMATICO,
    TOPIC_TRAYECTORIA_ACTUAL,
)
from practica1_interfaces.msg import EstadoCinematico
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

NOMBRE_NODO: Final[str] = 'registrador_cinematica'
NANOSEGUNDOS_POR_SEGUNDO: Final[float] = 1e9
FORMATO_CARPETA_EJECUCION: Final[str] = '%Y%m%d_%H%M%S'

# Valores por defecto de los parametros ROS (ajustables con --ros-args -p nombre:=valor).
# 10 Hz conserva la dinamica del brazo (las trayectorias duran segundos) y elimina el ruido
# de la velocidad del mock hardware, que cambia de muestra a muestra a 500 Hz.
FRECUENCIA_CORTE_HZ_DEFECTO: Final[float] = 10.0
# 5 muestras = 10 ms a 500 Hz: elimina picos de hasta 2 muestras consecutivas con un
# retraso despreciable frente a la duracion de las trayectorias.
TAMANO_VENTANA_MEDIANA_DEFECTO: Final[int] = 5
# Muy por encima del ruido residual en reposo (velocidad exactamente 0) y muy por debajo
# de las velocidades tipicas de una trayectoria (decimas de rad/s).
UMBRAL_VELOCIDAD_DEFECTO: Final[float] = 0.01
TIEMPO_REPOSO_DEFECTO_S: Final[float] = 0.2
DIRECTORIO_SALIDA_DEFECTO: Final[str] = '~/ros_workspace/datos_practica1'


class RegistradorCinematica(Node):
    """Suscriptor de /joint_states que calcula, publica y almacena la cinematica articular."""

    def __init__(self) -> None:
        """Declara parametros, crea suscripciones/publicadores y prepara el almacenamiento."""
        super().__init__(NOMBRE_NODO)

        self._articulaciones: list[str] = list(
            self.declare_parameter('articulaciones', ARTICULACIONES_UR3E).value)
        frecuencia_corte_hz = float(
            self.declare_parameter('frecuencia_corte_hz', FRECUENCIA_CORTE_HZ_DEFECTO).value)
        tamano_ventana_mediana = int(self.declare_parameter(
            'tamano_ventana_mediana', TAMANO_VENTANA_MEDIANA_DEFECTO).value)
        umbral_velocidad = float(
            self.declare_parameter('umbral_velocidad', UMBRAL_VELOCIDAD_DEFECTO).value)
        tiempo_reposo_s = float(
            self.declare_parameter('tiempo_reposo_s', TIEMPO_REPOSO_DEFECTO_S).value)
        directorio_base = Path(str(
            self.declare_parameter('directorio_salida', DIRECTORIO_SALIDA_DEFECTO).value
        )).expanduser()

        self._estimador = EstimadorCinematico(frecuencia_corte_hz, tamano_ventana_mediana)
        self._detector = DetectorMovimiento(umbral_velocidad, tiempo_reposo_s)
        # Una subcarpeta por ejecucion evita mezclar o sobrescribir registros anteriores.
        self._almacen = AlmacenCsv(
            directorio_base / datetime.now().strftime(FORMATO_CARPETA_EJECUCION),
            self._articulaciones)

        self._trayectoria_activa: str = FIN_TRAYECTORIA
        self._muestras_trayectoria: list[MuestraCinematica] = []

        self._publicador_estado = self.create_publisher(
            EstadoCinematico, TOPIC_ESTADO_CINEMATICO, PROFUNDIDAD_COLA_DATOS)
        self.create_subscription(
            JointState, TOPIC_ESTADO_ARTICULACIONES,
            self._al_recibir_estado_articulaciones, PROFUNDIDAD_COLA_ESTADO_ARTICULACIONES)
        self.create_subscription(
            String, TOPIC_TRAYECTORIA_ACTUAL,
            self._al_recibir_trayectoria, QOS_TRAYECTORIA_ACTUAL)

        self.get_logger().info(
            f'Registrando {len(self._articulaciones)} articulaciones en '
            f'{self._almacen.directorio}')

    def _al_recibir_estado_articulaciones(self, mensaje: JointState) -> None:
        """
        Procesa cada lectura de /joint_states.

        El filtro y el detector se actualizan con todas las lecturas del brazo, incluso en
        reposo, para que su estado interno sea continuo; la publicacion y el almacenamiento
        solo se hacen cuando el robot se mueve (ingesta inteligente).
        """
        lectura = self._extraer_lectura_brazo(mensaje)
        if lectura is None:
            return
        tiempo, posiciones, velocidades = lectura

        muestra = self._estimador.actualizar(tiempo, posiciones, velocidades)
        if muestra is None:
            return
        if not self._detector.actualizar(muestra.tiempo, muestra.velocidades):
            return

        self._publicar(muestra, mensaje)
        # Los movimientos de aproximacion entre trayectorias no tienen etiqueta y se descartan.
        if self._trayectoria_activa != FIN_TRAYECTORIA:
            self._muestras_trayectoria.append(muestra)

    def _extraer_lectura_brazo(
            self, mensaje: JointState) -> Optional[tuple[float, Vector, Optional[Vector]]]:
        """
        Extrae del mensaje los datos de las articulaciones del brazo, en el orden configurado.

        :return: ``(tiempo, posiciones, velocidades)``, con velocidades ``None`` si el mensaje
            no las trae; o ``None`` si el mensaje no contiene el brazo (p. ej. los de la
            pinza RG2, que publica en el mismo topic solo sus propias articulaciones).
        """
        try:
            indices = [mensaje.name.index(nombre) for nombre in self._articulaciones]
        except ValueError:
            return None

        tiempo = (mensaje.header.stamp.sec
                  + mensaje.header.stamp.nanosec / NANOSEGUNDOS_POR_SEGUNDO)
        posiciones = np.array([mensaje.position[i] for i in indices], dtype=np.float64)
        velocidades: Optional[Vector] = None
        if len(mensaje.velocity) == len(mensaje.name):
            velocidades = np.array([mensaje.velocity[i] for i in indices], dtype=np.float64)
        return tiempo, posiciones, velocidades

    def _publicar(self, muestra: MuestraCinematica, origen: JointState) -> None:
        """Publica la muestra como ``EstadoCinematico`` conservando la cabecera de origen."""
        estado = EstadoCinematico()
        estado.header = origen.header
        estado.trayectoria = self._trayectoria_activa
        estado.nombres = self._articulaciones
        estado.posiciones = muestra.posiciones.tolist()
        estado.velocidades = muestra.velocidades.tolist()
        estado.aceleraciones = muestra.aceleraciones.tolist()
        self._publicador_estado.publish(estado)

    def _al_recibir_trayectoria(self, mensaje: String) -> None:
        """Cierra la trayectoria en curso (si la hay) y comienza a etiquetar con la nueva."""
        if self._trayectoria_activa != FIN_TRAYECTORIA:
            self._guardar_trayectoria_activa()
        self._trayectoria_activa = mensaje.data
        if self._trayectoria_activa != FIN_TRAYECTORIA:
            self.get_logger().info(f'Inicio de trayectoria "{self._trayectoria_activa}"')

    def _guardar_trayectoria_activa(self) -> None:
        """Escribe en CSV las muestras de la trayectoria activa y vacia el buffer."""
        nombre = self._trayectoria_activa
        if not self._muestras_trayectoria:
            self.get_logger().warning(
                f'La trayectoria "{nombre}" termino sin muestras en movimiento; no se guarda')
            return
        ruta = self._almacen.guardar(nombre, self._muestras_trayectoria)
        self.get_logger().info(
            f'Trayectoria "{nombre}": {len(self._muestras_trayectoria)} muestras -> {ruta}')
        self._muestras_trayectoria = []

    def finalizar(self) -> None:
        """Guarda la trayectoria pendiente si el nodo se detiene a mitad de una."""
        if self._trayectoria_activa != FIN_TRAYECTORIA:
            self._guardar_trayectoria_activa()
            self._trayectoria_activa = FIN_TRAYECTORIA


def main(args: Optional[list[str]] = None) -> None:
    """Punto de entrada del nodo registrador."""
    rclpy.init(args=args)
    registrador = RegistradorCinematica()
    try:
        rclpy.spin(registrador)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C o parada desde ros2 launch: no es un error, se guarda lo pendiente.
        pass
    finally:
        registrador.finalizar()
        registrador.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
