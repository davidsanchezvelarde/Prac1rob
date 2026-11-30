"""
Constantes compartidas por los nodos de la practica.

Centralizar aqui los nombres de topics y el protocolo de anuncio de trayectorias
garantiza que el ejecutor y el registrador hablan exactamente el mismo idioma.
"""

from typing import Final

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# Articulaciones del brazo UR3e. /joint_states tambien publica las de la pinza RG2,
# por eso el registrador selecciona siempre por nombre y nunca por posicion en el mensaje.
ARTICULACIONES_UR3E: Final[list[str]] = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
]

TOPIC_ESTADO_ARTICULACIONES: Final[str] = '/joint_states'
TOPIC_ESTADO_CINEMATICO: Final[str] = '/estado_cinematico'

# El ejecutor publica en este topic el nombre de la trayectoria justo antes de empezarla
# y FIN_TRAYECTORIA al terminarla. Asi el registrador etiqueta cada muestra sin tener que
# adivinar a que trayectoria pertenece.
TOPIC_TRAYECTORIA_ACTUAL: Final[str] = '/trayectoria_actual'
FIN_TRAYECTORIA: Final[str] = ''

# Profundidad de cola para /joint_states (~500 Hz). Se han medido bloqueos puntuales de
# hasta 0.33 s en el contenedor; con 1000 mensajes (2 s) DDS no descarta muestras aunque
# el callback se retrase. Con una cola de 100 (0.2 s) se llego a perder el arranque de una
# trayectoria.
PROFUNDIDAD_COLA_ESTADO_ARTICULACIONES: Final[int] = 1000
PROFUNDIDAD_COLA_DATOS: Final[int] = 100
# QoS del topic de trayectoria actual. TRANSIENT_LOCAL hace que un suscriptor que se
# conecte tarde reciba igualmente el ultimo anuncio publicado, asi no importa que nodo
# arranque antes. Basta con guardar el ultimo valor (depth=1): solo interesa el estado actual.
QOS_TRAYECTORIA_ACTUAL: Final[QoSProfile] = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
