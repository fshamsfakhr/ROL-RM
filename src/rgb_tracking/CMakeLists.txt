cmake_minimum_required(VERSION 3.16)
project(rgb_tracking)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ObjectTracking.action"
  DEPENDENCIES geometry_msgs vision_msgs
)

# rosidl installs the package and its action module. Install the Python
# implementation alongside it without replacing its generated __init__.py.
ament_get_python_install_dir(PYTHON_DIR)
install(DIRECTORY src/ DESTINATION ${PYTHON_DIR}/${PROJECT_NAME}
  PATTERN "__init__.py" EXCLUDE
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/object_tracking scripts/track_2d DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime geometry_msgs vision_msgs)
ament_package()
