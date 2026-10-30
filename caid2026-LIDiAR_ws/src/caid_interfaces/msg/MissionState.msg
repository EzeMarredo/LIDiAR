# Estado de la máquina de estados de caid_mission.
uint8 IDLE      = 0
uint8 EXPLORE   = 1
uint8 APPROACH  = 2
uint8 GRASP     = 3
uint8 DELIVER   = 4
uint8 DEPOSIT   = 5
uint8 RETURN    = 6
uint8 DONE      = 7
uint8 ERROR     = 255

std_msgs/Header header
uint8 state
string target_color             # cubo que se está buscando o llevando
string detail                   # texto libre para debug ("cubo perdido", etc.)