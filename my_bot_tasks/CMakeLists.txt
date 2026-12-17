cmake_minimum_required(VERSION 3.8)
project(my_bot_tasks)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/object_bay_detector.py
  scripts/autonomous_delivery.py
  scripts/visual_push.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
