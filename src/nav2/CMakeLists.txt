cmake_minimum_required(VERSION 3.8)
project(nav2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/start_marker.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME start_marker
)

install(PROGRAMS scripts/start_after_localization.py DESTINATION lib/${PROJECT_NAME})

# Установка каталогов config, launch и maps в share/ijkbot_nav2
install(DIRECTORY
  config
  launch
  maps
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

