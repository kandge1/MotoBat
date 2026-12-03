cmake_minimum_required(VERSION 3.8)
project(motobat_bringup)

find_package(ament_cmake REQUIRED)

# Launch + YAML only (project_structure.md §3): nothing depends on this package.
install(DIRECTORY launch worlds rviz DESTINATION share/${PROJECT_NAME})
# the line's equipment and pallets as RViz markers (line.launch.py rviz:=true)
install(PROGRAMS scripts/line_scene.py DESTINATION lib/${PROJECT_NAME})

ament_package()
