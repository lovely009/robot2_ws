cmake_minimum_required(VERSION 3.8)
project(robot_description)

find_package(ament_cmake REQUIRED)

# One asset tree shared by MCU bringup, TF, planning, simulation and the web UI.
# CAD exports are reference sources, not nested packages to build.
install(DIRECTORY models config DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "package.xml" EXCLUDE
  PATTERN "CMakeLists.txt" EXCLUDE
  PATTERN "全身带头2" EXCLUDE)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_installed_models test/test_installed_models.py)
  ament_add_pytest_test(test_full_body_robot test/test_full_body_robot.py)
  ament_add_pytest_test(test_full_body_hil test/test_full_body_hil.py)
  ament_add_pytest_test(test_hil_output_transmission test/test_hil_output_transmission.py)
  ament_add_pytest_test(test_full_body_native test/test_full_body_native.py)
  ament_add_pytest_test(test_step_alignment test/test_step_alignment.py)
  ament_add_pytest_test(test_step_linkages test/test_step_linkages.py)
  ament_add_pytest_test(test_hips_mounting test/test_hips_mounting.py)
  ament_add_pytest_test(test_full_body_geometry_limits test/test_full_body_geometry_limits.py)
  ament_add_pytest_test(test_full_body_torque_collision test/test_full_body_torque_collision.py)
  ament_add_pytest_test(test_full_body_with_neck test/test_full_body_with_neck.py)
endif()

ament_package()
