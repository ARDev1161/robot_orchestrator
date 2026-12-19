cmake_minimum_required(VERSION 3.5)
project(robot_llm_orchestrator)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(PROGRAMS cmcr_shadow/cmcr_shadow_node cmcr_shadow/goal_preview_node
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES cmcr_shadow/cmcr_bridge.py cmcr_shadow/goal_preview.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
