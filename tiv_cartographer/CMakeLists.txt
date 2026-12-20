cmake_minimum_required(VERSION 3.8)
project(tiv_cartographer)
find_package(ament_cmake REQUIRED)
# Installs only into share/ (never into /var/amr/config).
install(DIRECTORY launch config  DESTINATION share/${PROJECT_NAME})
ament_package()
