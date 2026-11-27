cmake_minimum_required(VERSION 3.8)

project(robot_control_c LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencias ROS2

find_package(ament_cmake REQUIRED)
find_package(rcl REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(rmw REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_runtime_c REQUIRED)

# Dependencias HMI

find_package(PkgConfig REQUIRED)

pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)
pkg_check_modules(FREETYPE REQUIRED IMPORTED_TARGET freetype2)

# 1. Robot Control

add_executable(robot_control src/main.c)

ament_target_dependencies(robot_control
  rcl
  std_msgs
  geometry_msgs
  nav_msgs
  rosgraph_msgs
  rmw
  std_srvs
  rosidl_runtime_c
)

target_link_libraries(robot_control m)

# 2. Permission Manager

add_executable(permission_manager src/gestor.c)

ament_target_dependencies(permission_manager
  rcl
  std_srvs
  rmw
  rosidl_runtime_c
)

# 3. Interfaz grafica HMI

add_executable(hmi src/hmi.c)

ament_target_dependencies(hmi
  rcl
  std_msgs
  rosidl_runtime_c
)

target_link_libraries(hmi
  PkgConfig::SDL2
  PkgConfig::FREETYPE
)

# Instalacion

install(TARGETS
  robot_control
  permission_manager
  hmi
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
