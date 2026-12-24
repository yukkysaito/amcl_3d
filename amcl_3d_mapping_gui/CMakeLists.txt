cmake_minimum_required(VERSION 3.16)
project(amcl_3d_mapping_gui NONE)

# Nothing to build: the Godot project and the command that runs it
# (`ros2 run amcl_3d_mapping_gui mapping_gui`).
find_package(ament_cmake REQUIRED)

install(FILES project.godot main.tscn DESTINATION share/${PROJECT_NAME}/project)
install(DIRECTORY src shaders DESTINATION share/${PROJECT_NAME}/project)
install(PROGRAMS mapping_gui DESTINATION lib/${PROJECT_NAME})

ament_package()
