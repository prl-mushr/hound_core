cmake_minimum_required(VERSION 3.8)
project(hound_core)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME}
  SCRIPTS_DESTINATION lib/${PROJECT_NAME}
)

# console_scripts in setup.py are ignored by ament_python_install_package.
install(PROGRAMS
  scripts/bag_replay
  scripts/wheel_odom_node
  scripts/hal_monitor_node
  scripts/bag_recorder
  scripts/tts_node
  scripts/setup_tts.sh
  scripts/mission_pose_builder
  scripts/wait_for_topic_hz.py
  scripts/livox_ekf_imu_rpy.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
