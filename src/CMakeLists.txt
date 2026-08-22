cmake_minimum_required(VERSION 3.8)
project(agrospot_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Install the Python module
ament_python_install_package(${PROJECT_NAME})

# Install python executable nodes
install(PROGRAMS
  agrospot_sim/weed_detector.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME weed_detector
)

install(PROGRAMS
  agrospot_sim/spray_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME spray_controller
)

install(PROGRAMS
  agrospot_sim/spray_visualizer.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME spray_visualizer
)

install(PROGRAMS
  agrospot_sim/row_navigator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME row_navigator
)

# Install resource directories
install(DIRECTORY
  launch
  urdf
  worlds
  meshes
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
