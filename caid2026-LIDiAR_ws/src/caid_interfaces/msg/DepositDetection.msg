# Depósito de un cubo (afuera del laberinto).
std_msgs/Header header

bool found
string color                    # color del cubo que va en este depósito
int32 u
int32 v
int32 width
int32 height

bool position_valid
geometry_msgs/Point position

float32 confidence