# Estado cinematico de las articulaciones del brazo en un instante concreto.
# Los tres vectores estan alineados con `nombres`: el elemento i de cada uno
# corresponde a la articulacion nombres[i].

# Marca de tiempo de la muestra de /joint_states de la que procede el calculo
std_msgs/Header header

# Trayectoria que se estaba ejecutando ("" si el movimiento no pertenece a ninguna)
string trayectoria

string[] nombres
float64[] posiciones     # [rad]
float64[] velocidades    # [rad/s]   (filtradas)
float64[] aceleraciones  # [rad/s^2] (derivada numerica de la velocidad, filtrada)
