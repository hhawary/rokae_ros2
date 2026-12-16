cmake_minimum_required(VERSION 3.8)
project(rokae_isaac_sim VERSION 0.0.4)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/real_to_isaac_relay.py
  scripts/make_fastdds_profile.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
