cmake_minimum_required(VERSION 3.22)
project(motobat_coordination)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/s1_station.py scripts/correction_node.py scripts/loop_controller.py scripts/loop_report.py
        scripts/latency_report.py scripts/latency_bench.py scripts/line_rules.py scripts/line_decision.py
        scripts/decision_check.py scripts/decision_replay.py scripts/line_check.py scripts/station_server.py
        scripts/line_model.py scripts/line_cycle.py scripts/record_joint_states.py scripts/stack_press.py
        scripts/cell_buffer.py scripts/weld_aim.py scripts/scan_light.py
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_loop_controller test/test_loop_controller.py)
  ament_add_pytest_test(test_line_rules test/test_line_rules.py)
  ament_add_pytest_test(test_line_model test/test_line_model.py)
  ament_add_pytest_test(test_stack_press test/test_stack_press.py)
  ament_add_pytest_test(test_cell_buffer test/test_cell_buffer.py)
  ament_add_pytest_test(test_weld_aim test/test_weld_aim.py)
  ament_add_pytest_test(test_scan_light test/test_scan_light.py)
endif()

ament_package()
