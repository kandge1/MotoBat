cmake_minimum_required(VERSION 3.22)
project(motobat_safety)

find_package(ament_cmake REQUIRED)

#   ros2 run motobat_safety ssm_design.py --plot data/safety/ssm_design.png
#   ros2 run motobat_safety ssm_sim.py --plot data/safety/ssm_sim.png
#   ros2 run motobat_safety laser_interlock.py      (task 3.5b)
#   ros2 run motobat_safety interlock_live.py       (S1b's or S4b's interlock on the running station)
install(PROGRAMS scripts/ssm.py scripts/ssm_design.py scripts/ssm_sim.py scripts/laser_interlock.py
        scripts/interlock_live.py
        scripts/ssm_supervisor.py scripts/ssm_live.py scripts/pfl_compare.py scripts/pl_estimate.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_ssm test/test_ssm.py TIMEOUT 300)
  ament_add_pytest_test(test_laser_interlock test/test_laser_interlock.py TIMEOUT 300)
  ament_add_pytest_test(test_pl_estimate test/test_pl_estimate.py)
endif()

ament_package()
