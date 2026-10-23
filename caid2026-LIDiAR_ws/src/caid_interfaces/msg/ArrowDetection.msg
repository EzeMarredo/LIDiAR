# Una flecha detectada en la pared.
uint8 FORWARD = 0
uint8 LEFT    = 1
uint8 RIGHT   = 2
uint8 BACK    = 3
uint8 UNKNOWN = 255

# Colores (mismos valores que CubeDetection)
uint8 COLOR_RED     = 0
uint8 COLOR_GREEN   = 1
uint8 COLOR_BLUE    = 2
uint8 COLOR_OTHER   = 3
uint8 COLOR_UNKNOWN = 255

# Clase de largo del cuerpo = segmentos rectos que siguen (NUEVO)
uint8 LENGTH_UNKNOWN = 0
uint8 LENGTH_1       = 1        # "cerca":  L = 30 mm
uint8 LENGTH_2       = 2        # "normal": L = 60 mm
uint8 LENGTH_3       = 3        # "lejos":  L = 100 mm (3 o más segmentos)

uint8 direction                 # relativa al robot al momento de la detección
float32 angle                   # ángulo de la flecha en la imagen, rad (0 = derecha, +pi/2 = arriba)

uint8 color                     # COLOR_*  (NUEVO)
uint8 length_class              # LENGTH_* (NUEVO)
float32 tip_fraction            # largo de la punta / largo total, medido (NUEVO, debug)

int32 u
int32 v
int32 width
int32 height

bool position_valid
geometry_msgs/Point position    # en el frame del header del array

float32 confidence
