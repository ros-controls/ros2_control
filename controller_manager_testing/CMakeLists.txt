cmake_minimum_required(VERSION 3.16)
project(controller_manager_testing NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_test_utils test/test_test_utils.py)
  ament_add_pytest_test(test_check_controllers_running test/test_check_controllers_running.py)
endif()

ament_package()
