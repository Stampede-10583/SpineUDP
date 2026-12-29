cmake_minimum_required(VERSION 3.20)
project(spine_bringup NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
# T4 / D1 tripwire measurement of the session relay hop (run by hand, not a test).
install(PROGRAMS scripts/measure_relay_hop.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  # Fake RIO <-> companion + synthetic pose node over loopback UDP.
  add_launch_test(test/test_bench_integration.py TIMEOUT 120)
  # Session handshake end to end: fake RIO + NT4 + spine_stats + companion + fake TavSLAM over shm.
  add_launch_test(test/test_session_integration.py TIMEOUT 180)
endif()

ament_package()
