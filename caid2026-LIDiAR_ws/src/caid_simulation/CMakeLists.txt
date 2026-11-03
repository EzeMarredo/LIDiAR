cmake_minimum_required(VERSION 3.8)
project(caid_simulation)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch mazes worlds rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/caid_04_a_world.py
  scripts/caid_05_generar_laberinto.py
  scripts/caid_05_rviz.py
  scripts/caid_06_probar_laberinto.py
  scripts/json_maze.py
  scripts/probar_navegacion.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
