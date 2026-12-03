cmake_minimum_required(VERSION 3.8)
project(bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Установка директорий launch и config в share/ijkbot_bringup
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/brush_driver.py scripts/sensor_supervisor.py scripts/robot_monitor.py scripts/mapping_camera_preview.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/web_guard.py DESTINATION lib/${PROJECT_NAME})

ament_package()

