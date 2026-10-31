# Detección de un cubo (rojo, verde o azul). Se publica un mensaje por cubo visto
# en /perception/cube (el más cercano primero). Si en un cuadro no hay ninguno se
# publica uno con found = false. Todos juntos van también en /perception/cubes.
# header.frame_id: frame de 'position' (normalmente base_link)
std_msgs/Header header

bool found                      # false si no hay cubo en la imagen
string color                    # "red" | "green" | "blue"

# Bounding box en la imagen (píxeles)
int32 u                         # esquina superior izquierda
int32 v
int32 width
int32 height

# Centro 3D del cubo (metros, en header.frame_id). Con cube.ranging = size se estima
# por la altura aparente (cubo sobre plataforma); con ground, apoyado en el piso.
bool position_valid             # false si la estimación no es confiable
geometry_msgs/Point position

float32 confidence              # 0.0 - 1.0
