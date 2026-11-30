"""
Lanza el registrador de cinematica y el ejecutor de trayectorias.

Requiere la simulacion (o el robot) en marcha, por ejemplo::

    ros2 launch launcher_robots_lab_robotica sim_203.launch.py

Cuando el ejecutor termina sus trayectorias se cierra todo el lanzamiento; al recibir la
senal de parada el registrador guarda la trayectoria que tuviera pendiente.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PAQUETE = 'practica1_cinematica'


def generate_launch_description() -> LaunchDescription:
    """Describe los dos nodos de la practica y sus parametros configurables."""
    argumentos = [
        DeclareLaunchArgument('directorio_salida', default_value='~/ros_workspace/datos_practica1',
                              description='Carpeta base donde se guardan los CSV'),
        DeclareLaunchArgument('factor_escala', default_value='0.2',
                              description='Fraccion de la velocidad/aceleracion maximas'),
        DeclareLaunchArgument('frecuencia_corte_hz', default_value='10.0',
                              description='Frecuencia de corte de los filtros [Hz]'),
        DeclareLaunchArgument('tamano_ventana_mediana', default_value='5',
                              description='Muestras del filtro de mediana anti-picos'),
        DeclareLaunchArgument('umbral_velocidad', default_value='0.01',
                              description='Velocidad minima para considerar movimiento [rad/s]'),
    ]

    registrador = Node(
        package=PAQUETE,
        executable='registrador_cinematica',
        output='screen',
        parameters=[{
            'directorio_salida': LaunchConfiguration('directorio_salida'),
            'frecuencia_corte_hz': LaunchConfiguration('frecuencia_corte_hz'),
            'umbral_velocidad': LaunchConfiguration('umbral_velocidad'),
            'tamano_ventana_mediana': LaunchConfiguration('tamano_ventana_mediana'),
        }],
    )
    ejecutor = Node(
        package=PAQUETE,
        executable='ejecutor_trayectorias',
        output='screen',
        parameters=[{'factor_escala': LaunchConfiguration('factor_escala')}],
    )
    # Al acabar las trayectorias no queda nada que registrar: se cierra el lanzamiento.
    cerrar_al_terminar = RegisterEventHandler(
        OnProcessExit(target_action=ejecutor, on_exit=[EmitEvent(event=Shutdown())]))

    return LaunchDescription(argumentos + [registrador, ejecutor, cerrar_al_terminar])
