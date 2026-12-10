cmake_minimum_required(VERSION 3.8)
project(drone_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Volo di prova: un pianificatore finto a percorso fisso (vedi lo script).
install(PROGRAMS scripts/volo_prova.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
