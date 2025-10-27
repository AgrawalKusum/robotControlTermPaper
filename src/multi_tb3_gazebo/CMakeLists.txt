cmake_minimum_required(VERSION 3.8)
project(multi_tb3_gazebo)

find_package(ament_cmake REQUIRED)

# Install world files and launch files
install(DIRECTORY worlds
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
