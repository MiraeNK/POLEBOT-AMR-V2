cmake_minimum_required(VERSION 3.8)
project(polebot_sensors)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(
  PROGRAMS
    scripts/cubebatt_bms_node.py
    scripts/pzem017_battery_node.py
    scripts/lidar_scan_filter_node.py
    scripts/bmi160_imu_node.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
