# Orden de caid_mission a caid_navigation.
uint8 HOLD     = 0              # quieto
uint8 EXPLORE  = 1              # buscar el cubo de target_color
uint8 APPROACH = 2              # acercarse al cubo de target_color hasta la distancia de agarre
uint8 RETURN   = 3              # volver a la zona de inicio (celda 0,0)
uint8 GOTO     = 4              # ir a la celda (goal_x, goal_y)
uint8 DEPOSIT  = 5              # en el inicio: acercarse al canasto de target_color (APPROACH_DONE)

uint8 mode
string target_color             # EXPLORE / APPROACH: "red" | "green" | "blue"
int32 goal_x                    # GOTO
int32 goal_y
bool reset_map                  # borra el mapa: solo al empezar la prueba
bool reset_pose                 # el robot está en el inicio mirando al laberinto (mantiene el mapa)