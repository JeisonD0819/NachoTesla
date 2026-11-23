cmake_minimum_required(VERSION 3.8)
project(heading_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Buscar las dependencias
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

# 2. Crear el ejecutable a partir del .cpp
add_executable(heading_pid_node src/heading_pid_controller.cpp)

# 3. Decirle dónde están las cabeceras (.hpp)
target_include_directories(heading_pid_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(heading_pid_node PUBLIC cxx_std_17)

# 4. Enlazar las librerías de ROS 2
ament_target_dependencies(heading_pid_node
  rclcpp sensor_msgs geometry_msgs std_msgs rcl_interfaces)

# 5. Instalar el ejecutable y las cabeceras
install(TARGETS heading_pid_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()