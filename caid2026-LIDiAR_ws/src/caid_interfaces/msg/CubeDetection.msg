# Detección de UN cubo (el objetivo actual, o el más cercano si no hay objetivo).
# Todos los cubos vistos en el frame van en CubeDetectionArray (/perception/cubes).
# header.frame_id: frame de 'position' (normalmente base_link)

# Colores (mismos valores en todos los mensajes de percepción)
uint8 COLOR_RED     = 0
uint8 COLOR_GREEN   = 1
uint8 COLOR_BLUE    = 2
uint8 COLOR_OTHER   = 3
uint8 COLOR_UNKNOWN = 255

std_msgs/Header header

bool found                      # false si no hay cubo en la imagen
uint8 color                     # COLOR_*  (NUEVO)

# Bounding box en la imagen (píxeles)
int32 u                         # esquina superior izquierda
int32 v
int32 width
int32 height

# Posición proyectada al piso (metros, en header.frame_id)
bool position_valid             # false si la proyección no es confiable
geometry_msgs/Point position    # centro del cubo apoyado en el piso

float32 confidence              # 0.0 - 1.0
