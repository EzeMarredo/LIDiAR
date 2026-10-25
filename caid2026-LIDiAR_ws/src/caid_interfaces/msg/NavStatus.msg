# Estado de caid_navigation.
uint8 HOLDING         = 0
uint8 EXPLORING       = 1
uint8 APPROACHING     = 2
uint8 RETURNING       = 3
uint8 GOING           = 4
uint8 AT_START        = 5
uint8 AT_GOAL         = 6
uint8 APPROACH_DONE   = 7
uint8 APPROACH_FAILED = 8
uint8 EXPLORED_ALL    = 9
uint8 NO_ROUTE        = 10
uint8 TARGET_FOUND    = 11

std_msgs/Header header
uint8 state
string detail
string target_color
int32 cell_x
int32 cell_y
uint8 heading                   # 0 = hacia adentro del laberinto, 1 = der, 2 = atrás, 3 = izq
uint32 cells_visited