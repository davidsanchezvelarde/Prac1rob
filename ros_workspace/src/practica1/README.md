# Práctica 1 — Extracción y análisis de datos cinemáticos del UR3e con ROS 2

Robótica y Automatización Inteligente — Máster en Computación y Sistemas Inteligentes (Universidad de Deusto).

**Autores:** David Sánchez Velarde y Gorka Ruiz.

El robot UR3e simulado ejecuta tres trayectorias (**Joint**, **Lineal** y **Circular**). Mientras tanto, un nodo suscrito a `/joint_states` calcula la **posición, velocidad y aceleración** de cada articulación y las guarda con su marca de tiempo en un CSV distinto por trayectoria.

## Requisitos cubiertos

| Requisito | Dónde |
|---|---|
| Suscriptor en tiempo real del estado de las articulaciones | `registrador_cinematica.py` (`/joint_states`) |
| Tres trayectorias: Joint, Lineal y Circular | `trayectorias.py` + `ejecutor_trayectorias.py` |
| Posición, velocidad y aceleración con marca de tiempo, separadas por trayectoria | `calculo_cinematico.py` + `almacen_csv.py` (un CSV por trayectoria) |
| **Opcional:** mensaje ROS 2 propio con las tres magnitudes | `practica1_interfaces/msg/EstadoCinematico.msg`, publicado en `/estado_cinematico` |
| **Opcional:** ingesta solo con el robot en movimiento | `DetectorMovimiento` (umbral de velocidad + histéresis temporal) |
| Calidad: POO, docstrings, type hints, PEP-8, sin valores mágicos | Clases en todos los módulos, constantes con nombre o parámetros ROS; comprobado con los tests `flake8` y `pep257` |

## Estructura

```
practica1/
├── practica1_interfaces/          # paquete ament_cmake: solo el mensaje propio
│   └── msg/EstadoCinematico.msg
├── practica1_cinematica/          # paquete ament_python: nodos y lógica
│   ├── launch/practica1.launch.py
│   ├── practica1_cinematica/
│   │   ├── comun.py                   # topics, articulaciones y protocolo compartidos
│   │   ├── calculo_cinematico.py      # filtros, derivación y detector de movimiento (sin ROS)
│   │   ├── almacen_csv.py             # escritura de un CSV por trayectoria (sin ROS)
│   │   ├── registrador_cinematica.py  # NODO suscriptor / publicador de EstadoCinematico
│   │   ├── cliente_moveit.py          # cliente de MoveIt 2 (basado en el ejemplo de la asignatura)
│   │   ├── trayectorias.py            # clases TrayectoriaJoint / Lineal / Circular
│   │   ├── ejecutor_trayectorias.py   # NODO que ejecuta y anuncia las trayectorias
│   │   └── graficar_cinematica.py     # genera PNG a partir de los CSV
│   └── test/                          # pytest + flake8 + pep257
└── resultados_ejemplo/            # CSV y gráficas de una ejecución real
```

Hacen falta dos paquetes porque los `.msg` solo se pueden generar desde un paquete `ament_cmake`.

## Arquitectura

```
                       /trayectoria_actual (std_msgs/String)
 ejecutor_trayectorias ──────────────────────────────┐
        │ MoveIt 2 (move_action,                     ▼
        │ compute_cartesian_path,           registrador_cinematica ──► /estado_cinematico
        ▼ execute_trajectory)                        ▲                (EstadoCinematico)
   move_group ──► controlador ──► /joint_states ─────┘                       │
                                                                             ▼
                                                     datos_practica1/<fecha>/<n>_<trayectoria>.csv
```

- **Etiquetado de trayectorias**: justo antes de empezar cada trayectoria, el ejecutor publica su nombre en `/trayectoria_actual`; al terminarla, publica una cadena vacía. El registrador asigna cada muestra a la trayectoria activa. Los movimientos de aproximación entre trayectorias no se anuncian, así que no se guardan. El topic usa QoS `TRANSIENT_LOCAL`: un nodo que se conecte tarde recibe igualmente el último anuncio, así que da igual cuál arranque primero.
- **Las tres trayectorias** salen siempre de la misma configuración articular, para que los datos sean repetibles:
  - *Joint*: tres objetivos articulares con `MoveGroup`. Cada articulación interpola su ángulo con un perfil trapezoidal.
  - *Lineal*: un rectángulo de 10 × 10 cm en un plano horizontal, con `compute_cartesian_path`.
  - *Circular*: una circunferencia horizontal de 8 cm de radio, discretizada en 72 puntos (cuerdas de menos de 1 cm) y ejecutada como camino cartesiano. Hacemos así los movimientos lineal y circular porque en el entorno MoveIt solo tiene configurado el planificador OMPL.

## Cálculo de velocidad y aceleración

`sensor_msgs/JointState` no incluye la aceleración, y la velocidad del *mock hardware* es muy ruidosa: el bucle de control sufre retrasos puntuales. Por eso cada muestra pasa por esta cadena (`EstimadorCinematico`):

```
velocidad medida ─► mediana (5 muestras) ─► paso bajo 10 Hz ─► derivada ─► paso bajo 10 Hz ─► aceleración
                                                  └──────────────► velocidad
```

- **Mediana**: elimina los picos aislados de una sola muestra, cosa que un paso bajo no consigue sin deformar la señal.
- **Paso bajo de primer orden** (`alpha = dt / (tau + dt)`): se recalcula en cada muestra con el `dt` real, porque los mensajes no llegan a frecuencia constante.
- **Derivada hacia atrás**: es la única posible en tiempo real, ya que no se conocen las muestras futuras.
- **Coste**: el filtrado introduce un retraso de unos 30 ms, despreciable frente a trayectorias de varios segundos. Las gráficas muestran las mesetas de aceleración de ±1 rad/s², que son el límite de MoveIt (5 rad/s² × factor de escala 0.2).

Si un mensaje no trae velocidades, se obtienen derivando la posición.

**Ingesta inteligente**: se considera que el robot se mueve cuando alguna articulación supera 0.01 rad/s. Deja de considerarse en movimiento cuando todas llevan 0.2 s seguidos por debajo; esta histéresis evita partir un movimiento cuando una articulación invierte su sentido de giro. Los filtros se actualizan siempre para conservar un estado continuo, pero solo se publica y se guarda mientras hay movimiento.

## Uso

Dentro del contenedor del entorno (`./lab.sh terminal`):

```bash
cd ~/ros_workspace
colcon build --symlink-install --packages-select practica1_interfaces practica1_cinematica
source install/setup.bash

# Terminal 1: simulación del robot
ros2 launch launcher_robots_lab_robotica sim_203.launch.py

# Terminal 2: registrador + ejecutor (se cierra solo al acabar las trayectorias)
ros2 launch practica1_cinematica practica1.launch.py

# Gráficas de la última ejecución
ros2 run practica1_cinematica graficar_cinematica ~/ros_workspace/datos_practica1/<fecha>/
```

Los nodos también se pueden lanzar por separado: `ros2 run practica1_cinematica registrador_cinematica` y `ros2 run practica1_cinematica ejecutor_trayectorias`. Para inspeccionar los datos en vivo: `ros2 topic echo /estado_cinematico` y `rqt_graph`.

### Parámetros (argumentos del launch)

| Parámetro | Defecto | Significado |
|---|---|---|
| `directorio_salida` | `~/ros_workspace/datos_practica1` | carpeta base; cada ejecución crea una subcarpeta con su fecha |
| `factor_escala` | `0.2` | fracción de la velocidad y aceleración máximas del robot |
| `frecuencia_corte_hz` | `10.0` | frecuencia de corte de los filtros paso bajo |
| `tamano_ventana_mediana` | `5` | muestras del filtro de mediana |
| `umbral_velocidad` | `0.01` | velocidad mínima (rad/s) para considerar que el robot se mueve |

### Formato del CSV

Una fila por muestra: `tiempo_s` (marca de tiempo de `/joint_states`; es tiempo de reloj, porque la simulación usa *mock hardware* y no publica `/clock`), `tiempo_relativo_s` (desde el inicio de la trayectoria) y, por cada articulación, `<articulacion>_posicion_rad`, `<articulacion>_velocidad_rad_s` y `<articulacion>_aceleracion_rad_s2`.

## Tests

```bash
colcon test --packages-select practica1_cinematica && colcon test-result --verbose
```

Incluyen pruebas unitarias de los filtros, la derivación, el detector de movimiento, la geometría de la circunferencia y el CSV, además de los linters de ament (`flake8` con PEP-8 e imports, `pep257` para los docstrings).

## Resultados de ejemplo

`resultados_ejemplo/` contiene los CSV y las gráficas de una ejecución completa:

| Joint | Lineal | Circular |
|---|---|---|
| ![joint](resultados_ejemplo/1_joint.png) | ![lineal](resultados_ejemplo/2_lineal.png) | ![circular](resultados_ejemplo/3_circular.png) |
