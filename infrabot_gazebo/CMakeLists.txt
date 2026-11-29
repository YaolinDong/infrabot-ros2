cmake_minimum_required(VERSION 3.16)
project(infrabot_gazebo)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch urdf worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_joint_step.py TIMEOUT 300
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
  ament_add_pytest_test(test_gazebo_config test/test_gazebo_config.py)
endif()
ament_package()
