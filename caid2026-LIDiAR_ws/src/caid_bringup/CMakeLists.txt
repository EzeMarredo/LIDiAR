cmake_minimum_required(VERSION 3.8)
project(caid_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/sim_batch.sh scripts/sim_montecarlo.sh scripts/generar_laberintos.py
        DESTINATION lib/${PROJECT_NAME})
ament_package()
