cmake_minimum_required(VERSION 3.8)
project(hande_driver)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# ament_python（setup.py）は使わない。純粋なロジックは ROS 無しの pytest で試す。
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/hande_driver scripts/fake_hande DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # ROS の要らないテスト：Modbus、換算、指の規則、偽物、TCP の回線。
  foreach(name modbus registers fingers tcp_link security node_goals)
    ament_add_pytest_test(test_${name} test/test_${name}.py
      APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
      TIMEOUT 180)
  endforeach()
  # 端から端まで：ノードを別のプロセスで 偽物に向けて立て、各サービスとアクションを呼ぶ。
  ament_add_pytest_test(test_node_e2e test/test_node_e2e.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300)
endif()

ament_package()
