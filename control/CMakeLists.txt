cmake_minimum_required(VERSION 3.5)
project(base_software_control)

# Compile options

## Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()
## Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
## Add compiler's flags
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# Dependencies
find_package(rosidl_default_generators   REQUIRED)
find_package(custom_msgs                 REQUIRED)
find_package(rclcpp                      REQUIRED)
find_package(rclcpp_components           REQUIRED)

# List sources
set(PACKAGE_SRC
  src/control_node.cpp
)

# List headers
set(PACKAGE_HEADERS
  include/control/control_node.hpp
  include/control/datatypes.hpp
)

# Create a library
set(PACKAGE_LIB base_software_control)
ament_auto_add_library(${PACKAGE_LIB} SHARED
  ${PACKAGE_SRC}
  ${PACKAGE_HEADERS}
)

# Create the node executable linking the library
rclcpp_components_register_node(${PACKAGE_LIB}
  PLUGIN "polimove::control::ControlNode"
  EXECUTABLE ${PACKAGE_LIB}_exe
)

# Create Executor
add_executable(control_exe
  src/control_executor.cpp
  ${PACKAGE_SRC}
)
target_include_directories(control_exe PUBLIC include)

ament_target_dependencies(
  control_exe
  rclcpp
  custom_msgs
  rclcpp_components
)

install(TARGETS
  control_exe
  DESTINATION lib/${PROJECT_NAME}
)

# Fetch the environment variable
if(DEFINED ENV{CAR_NAME})
  set(CAR_NAME $ENV{CAR_NAME})
endif()

# ament package generation and installing
ament_auto_package(INSTALL_TO_SHARE param launch USE_SCOPED_HEADER_INSTALL_DIR)