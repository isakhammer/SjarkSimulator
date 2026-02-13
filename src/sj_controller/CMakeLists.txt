cmake_minimum_required(VERSION 3.20)
project(sj_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment thhe following section in order to fill in
# further dependencies manually.

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  sj_controller/controller_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME controller_node)

install(PROGRAMS
  sj_controller/acados_smoke_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME acados_smoke_node)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_pytest_test(test_mpc_controller test/test_mpc_controller.py)
  ament_add_pytest_test(
    test_controller_command_safety
    test/test_controller_command_safety.py
  )
  ament_add_pytest_test(
    test_acados_smoke_node_launch
    test/test_acados_smoke_node_launch.py
  )
endif()

ament_package()
