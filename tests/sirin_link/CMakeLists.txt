cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sirin_link_contracts LANGUAGES C CXX)
target_sources(app PRIVATE
  src/main.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../../lib/robotics/sirin_link.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../../lib/robotics/sirin_link_protocol.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../../lib/robotics/sirin_link_catalog.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../../lib/robotics/sirin_link_params.cpp
)
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../include)

