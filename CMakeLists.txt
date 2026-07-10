cmake_minimum_required(VERSION 3.8)
project(lifecycle_component)

# 默认 C++17 标准（ROS2 Jazzy 推荐）
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find_package 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)

# ============================================================================
# 组件目标：lifecycle_image_publisher
# 通过 rclcpp_components_register_nodes 注册为可被容器动态加载的组件
# ============================================================================
add_library(lifecycle_image_publisher SHARED
  src/lifecycle_image_publisher.cpp
)
# 让目标能找到 include/lifecycle_component/*.hpp
target_include_directories(lifecycle_image_publisher PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(lifecycle_image_publisher
  rclcpp
  rclcpp_lifecycle
  rclcpp_components
  std_msgs
  sensor_msgs
  lifecycle_msgs
)
# 注册组件，让组件容器能够通过类名加载它
rclcpp_components_register_nodes(lifecycle_image_publisher
  "lifecycle_component::LifecycleImagePublisher"
)

# ============================================================================
# 组件目标：lifecycle_imu_publisher
# ============================================================================
add_library(lifecycle_imu_publisher SHARED
  src/lifecycle_imu_publisher.cpp
)
target_include_directories(lifecycle_imu_publisher PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(lifecycle_imu_publisher
  rclcpp
  rclcpp_lifecycle
  rclcpp_components
  std_msgs
  sensor_msgs
  lifecycle_msgs
)
rclcpp_components_register_nodes(lifecycle_imu_publisher
  "lifecycle_component::LifecycleImuPublisher"
)

# ============================================================================
# 组件目标：lifecycle_image_inverter
# 订阅图像话题，对像素取反后发布，演示生命周期订阅者组件
# ============================================================================
add_library(lifecycle_image_inverter SHARED
  src/lifecycle_image_inverter.cpp
)
target_include_directories(lifecycle_image_inverter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(lifecycle_image_inverter
  rclcpp
  rclcpp_lifecycle
  rclcpp_components
  std_msgs
  sensor_msgs
  lifecycle_msgs
)
rclcpp_components_register_nodes(lifecycle_image_inverter
  "lifecycle_component::LifecycleImageInverter"
)

# 导出 include 目录（本示例简单起见，头文件与实现放在一起，仍保留导出规范）
install(
  DIRECTORY include/
  DESTINATION include/
)

# 安装共享库
install(
  TARGETS lifecycle_image_publisher lifecycle_imu_publisher lifecycle_image_inverter
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# 安装 launch 文件
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
