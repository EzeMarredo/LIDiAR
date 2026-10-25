# Detección de un cubo (rojo, verde o azul). Se publica un mensaje por cubo visto.
# header.frame_id: frame de 'position' (normalmente base_link)
std_msgs/Header header

bool found                      # false si no hay cubo en la imagen
string color                    # "red" | "green" | "blue"

# Bounding box en la imagen (píxeles)
int32 u                         # esquina superior izquierda
int32 v
int32 width
int32 height

# Posición proyectada al piso (metros, en header.frame_id)
bool position_valid             # false si la proyección no es confiable
geometry_msgs/Point position

float32 confidence              # 0.0 - 1.0