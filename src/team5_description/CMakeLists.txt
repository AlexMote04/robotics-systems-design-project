cmake_minimum_required(VERSION 3.8)
project(team5_description)

find_package(ament_cmake REQUIRED)

# Nothing to compile: just copy the URDF and launch files into the install folder,
# so `$(find team5_description)` and `ros2 launch team5_description ...` can find them.
install(DIRECTORY urdf launch DESTINATION share/${PROJECT_NAME})

ament_package()
