"""
Cliente minimo de MoveIt 2 para mover el UR3e.

Basado en ``ejemplos/control_robot.py`` del entorno de la asignatura, reducido a lo que
necesita la practica (movimiento articular y cartesiano) y adaptado a PEP-8.
Se comunica con ``move_group`` a traves de sus acciones y servicios estandar.
"""

import threading
import time
from typing import Any, Final, Sequence

from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PlanningScene,
    RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
from practica1_cinematica.comun import ARTICULACIONES_UR3E
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

# Configuracion de MoveIt del entorno (paquete launcher_robots_lab_robotica).
SISTEMA_REFERENCIA: Final[str] = 'world'
GRUPO_PLANIFICACION: Final[str] = 'robot'
EFECTOR_FINAL: Final[str] = 'wrist_3_link'

ACCION_MOVE_GROUP: Final[str] = 'move_action'
ACCION_EJECUTAR_TRAYECTORIA: Final[str] = 'execute_trajectory'
SERVICIO_CAMINO_CARTESIANO: Final[str] = 'compute_cartesian_path'
SERVICIO_ESCENA: Final[str] = 'apply_planning_scene'

FACTOR_ESCALA_DEFECTO: Final[float] = 0.2  # fraccion de la velocidad/aceleracion maximas
INTENTOS_PLANIFICACION: Final[int] = 10
TIEMPO_PLANIFICACION_S: Final[float] = 5.0
TOLERANCIA_ARTICULAR_RAD: Final[float] = 0.001
PESO_RESTRICCION: Final[float] = 1.0
# Distancia maxima entre puntos interpolados del camino cartesiano. 1 cm basta para que
# las rectas y los arcos se sigan con fidelidad sin generar trayectorias enormes.
PASO_CARTESIANO_M: Final[float] = 0.01
# 0 desactiva la comprobacion de saltos articulares (igual que el ejemplo del profesor).
UMBRAL_SALTO_ARTICULAR: Final[float] = 0.0
# Solo se ejecuta un camino cartesiano si se ha podido planificar completo.
FRACCION_CARTESIANA_MINIMA: Final[float] = 1.0
TIMEOUT_TF_S: Final[float] = 5.0
PERIODO_ESPERA_S: Final[float] = 0.01

# Suelo como caja de colision para que el planificador no lleve el brazo por debajo de la mesa.
NOMBRE_SUELO: Final[str] = 'suelo'
DIMENSIONES_SUELO_M: Final[tuple[float, float, float]] = (2.0, 2.0, 0.05)
ALTURA_CENTRO_SUELO_M: Final[float] = -0.026


class ClienteMoveIt(Node):
    """
    Nodo base que planifica y ejecuta movimientos del brazo con MoveIt 2.

    Los callbacks (TF, respuestas de acciones) se atienden en un hilo propio con un
    ``MultiThreadedExecutor``; asi los metodos de movimiento pueden bloquear hasta que el
    robot termina sin congelar la recepcion de mensajes.
    """

    def __init__(self, nombre_nodo: str) -> None:
        """
        Crea los clientes de MoveIt, arranca el hilo de callbacks y espera a ``move_group``.

        :param nombre_nodo: nombre con el que se registra el nodo en ROS.
        """
        super().__init__(nombre_nodo)
        self._factor_escala: float = float(
            self.declare_parameter('factor_escala', FACTOR_ESCALA_DEFECTO).value)

        self._buffer_tf = Buffer()
        self._escucha_tf = TransformListener(self._buffer_tf, self)
        self._cliente_move_group = ActionClient(self, MoveGroup, ACCION_MOVE_GROUP)
        self._cliente_ejecucion = ActionClient(
            self, ExecuteTrajectory, ACCION_EJECUTAR_TRAYECTORIA)
        self._cliente_cartesiano = self.create_client(
            GetCartesianPath, SERVICIO_CAMINO_CARTESIANO)
        self._cliente_escena = self.create_client(ApplyPlanningScene, SERVICIO_ESCENA)

        self._ejecutor = MultiThreadedExecutor()
        self._ejecutor.add_node(self)
        self._hilo_ejecutor = threading.Thread(target=self._ejecutor.spin, daemon=True)
        self._hilo_ejecutor.start()

        self.get_logger().info('Esperando a MoveIt (move_group)...')
        self._cliente_move_group.wait_for_server()
        self._cliente_ejecucion.wait_for_server()
        self._cliente_cartesiano.wait_for_service()
        self._cliente_escena.wait_for_service()
        self._anadir_suelo()
        self.get_logger().info('MoveIt listo')

    @staticmethod
    def _esperar(futuro: Future) -> Any:
        """Bloquea hasta que el futuro se resuelve (lo completa el hilo del ejecutor)."""
        while not futuro.done():
            time.sleep(PERIODO_ESPERA_S)
        return futuro.result()

    def mover_articulaciones(self, objetivo: Sequence[float]) -> bool:
        """
        Movimiento en espacio articular (tipo *Joint*/PTP) hasta la configuracion dada.

        :param objetivo: angulo objetivo de cada articulacion [rad], en el orden de
            ``ARTICULACIONES_UR3E``.
        :return: ``True`` si MoveIt planifico y ejecuto el movimiento con exito.
        """
        restricciones = Constraints()
        for nombre, valor in zip(ARTICULACIONES_UR3E, objetivo):
            restricciones.joint_constraints.append(JointConstraint(
                joint_name=nombre, position=float(valor),
                tolerance_above=TOLERANCIA_ARTICULAR_RAD,
                tolerance_below=TOLERANCIA_ARTICULAR_RAD,
                weight=PESO_RESTRICCION))

        objetivo_move_group = MoveGroup.Goal()
        peticion = objetivo_move_group.request
        peticion.group_name = GRUPO_PLANIFICACION
        peticion.num_planning_attempts = INTENTOS_PLANIFICACION
        peticion.allowed_planning_time = TIEMPO_PLANIFICACION_S
        peticion.max_velocity_scaling_factor = self._factor_escala
        peticion.max_acceleration_scaling_factor = self._factor_escala
        peticion.goal_constraints.append(restricciones)
        # is_diff=True: se parte del estado actual del robot que conoce move_group.
        peticion.start_state.is_diff = True
        opciones = objetivo_move_group.planning_options
        opciones.planning_scene_diff.is_diff = True
        opciones.planning_scene_diff.robot_state.is_diff = True
        opciones.plan_only = False

        manejador = self._esperar(self._cliente_move_group.send_goal_async(objetivo_move_group))
        if not manejador.accepted:
            return False
        resultado = self._esperar(manejador.get_result_async()).result
        return resultado.error_code.val == MoveItErrorCodes.SUCCESS

    def mover_cartesiano(self, poses: Sequence[Pose]) -> bool:
        """
        Mueve el efector final en linea recta entre la pose actual y cada pose de la lista.

        Con poses muy proximas entre si (p. ej. puntos de una circunferencia) se consigue
        cualquier curva, ya que MoveIt interpola en el espacio cartesiano.

        :param poses: poses consecutivas del efector final en ``SISTEMA_REFERENCIA``.
        :return: ``True`` si el camino se planifico completo y se ejecuto con exito.
        """
        peticion = GetCartesianPath.Request()
        peticion.header.frame_id = SISTEMA_REFERENCIA
        peticion.start_state.is_diff = True
        peticion.group_name = GRUPO_PLANIFICACION
        peticion.link_name = EFECTOR_FINAL
        peticion.waypoints = [self.pose_actual(), *poses]
        peticion.max_step = PASO_CARTESIANO_M
        peticion.jump_threshold = UMBRAL_SALTO_ARTICULAR
        peticion.avoid_collisions = True
        peticion.max_velocity_scaling_factor = self._factor_escala
        peticion.max_acceleration_scaling_factor = self._factor_escala
        respuesta = self._esperar(self._cliente_cartesiano.call_async(peticion))

        if respuesta.fraction < FRACCION_CARTESIANA_MINIMA:
            self.get_logger().error(
                f'Camino cartesiano incompleto: {respuesta.fraction:.0%} planificado')
            return False

        objetivo = ExecuteTrajectory.Goal()
        objetivo.trajectory = respuesta.solution
        manejador = self._esperar(self._cliente_ejecucion.send_goal_async(objetivo))
        if not manejador.accepted:
            return False
        resultado = self._esperar(manejador.get_result_async()).result
        return resultado.error_code.val == MoveItErrorCodes.SUCCESS

    def pose_actual(self) -> Pose:
        """Devuelve la pose actual del efector final, leida de TF."""
        transformada = self._buffer_tf.lookup_transform(
            SISTEMA_REFERENCIA, EFECTOR_FINAL, Time(),
            timeout=Duration(seconds=TIMEOUT_TF_S)).transform
        pose = Pose()
        pose.position.x = transformada.translation.x
        pose.position.y = transformada.translation.y
        pose.position.z = transformada.translation.z
        pose.orientation = transformada.rotation
        return pose

    def _anadir_suelo(self) -> None:
        """Anade el suelo a la escena de planificacion como obstaculo."""
        pose_suelo = Pose()
        pose_suelo.position.z = ALTURA_CENTRO_SUELO_M
        pose_suelo.orientation.w = 1.0

        suelo = CollisionObject()
        suelo.id = NOMBRE_SUELO
        suelo.header.frame_id = SISTEMA_REFERENCIA
        suelo.primitives.append(
            SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(DIMENSIONES_SUELO_M)))
        suelo.primitive_poses.append(pose_suelo)
        suelo.operation = CollisionObject.ADD

        peticion = ApplyPlanningScene.Request()
        peticion.scene = PlanningScene(is_diff=True, robot_state=RobotState(is_diff=True))
        peticion.scene.world.collision_objects.append(suelo)
        self._esperar(self._cliente_escena.call_async(peticion))

    def detener(self) -> None:
        """Detiene el hilo de callbacks y destruye el nodo."""
        self._ejecutor.shutdown()
        self.destroy_node()
