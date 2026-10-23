# Bandeja / zona de depósito.
uint8 COLOR_RED     = 0
uint8 COLOR_GREEN   = 1
uint8 COLOR_BLUE    = 2
uint8 COLOR_OTHER   = 3
uint8 COLOR_UNKNOWN = 255

std_msgs/Header header

bool found
uint8 deposit_id                # 1 = rojo, 2 = verde, 3 = azul, 0 = desconocido (NUEVO)
uint8 color                     # COLOR_* con que se identificó (NUEVO)

int32 u
int32 v
int32 width
int32 height

bool position_valid
geometry_msgs/Point position

float32 confidence
