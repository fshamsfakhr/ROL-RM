cmake_minimum_required(VERSION 3.16)
project(isaac_bringup)

find_package(ament_cmake REQUIRED)

# Isaac runs in an isolated Python environment. Install the runtime and its
# entry point together under lib/isaac_bringup for both Python interpreters.
install(PROGRAMS scripts/fr3_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY src/ DESTINATION lib/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
install(DIRECTORY launch config sim DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
