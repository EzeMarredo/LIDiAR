# Una flecha detectada en la pared del laberinto.
uint8 FORWARD = 0
uint8 LEFT    = 1
uint8 RIGHT   = 2
uint8 BACK    = 3
uint8 UNKNOWN = 255

uint8 direction                 # relativa al robot al momento de la detección
float32 angle                   # ángulo de la flecha en rad (más fino que direction)

string color                    # "red" | "green" | "blue"
uint8 segments                  # largo: 1 (L=30 mm), 2 (L=60 mm), 3 (L=100 mm, tres o más)

int32 u
int32 v
int32 width
int32 height

bool position_valid
geometry_msgs/Point position    # en el frame del header del array (base_link)

float32 confidence