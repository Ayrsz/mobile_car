cmake_minimum_required(VERSION 3.8)
project(lidar)

# Boas práticas de compilação
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Encontrar dependências gerais
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)     
find_package(tf2_ros REQUIRED)
find_package(ydlidar_sdk REQUIRED)

# Inclusão de diretórios (SDK do YDLidar)
include_directories(
  include
  /usr/local/include
  /usr/local/include/src
)

# =========================================================
# ALVO 1: O Driver do LiDAR (Publisher)
# =========================================================
add_executable(lidar_teste src/lidar_teste.cpp)

ament_target_dependencies(lidar_teste
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
)

target_link_libraries(lidar_teste 
  ydlidar_sdk
  pthread 
)

# =========================================================
# ALVO 2: O Leitor de Dados (Subscriber)
# =========================================================
add_executable(lidar_listener src/lidar_listener.cpp)

ament_target_dependencies(lidar_listener
  rclcpp
  sensor_msgs
)

# =========================================================
# ALVO 3: O Gravador CSV (Csv Saver)
# =========================================================
# Nota: Este nó só precisa de rclcpp e sensor_msgs, pois ele
# lê do tópico ROS e usa bibliotecas padrão C++ (fstream)
add_executable(lidar_csv_saver src/lidar_csv_saver.cpp)

ament_target_dependencies(lidar_csv_saver
  rclcpp
  sensor_msgs
)

# =========================================================
# Instalação (Instalar TODOS os executáveis)
# =========================================================
install(TARGETS 
  lidar_teste 
  lidar_listener
  lidar_csv_saver
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()