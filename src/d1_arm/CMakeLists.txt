cmake_minimum_required(VERSION 3.16)
project(d1_arm)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)

set(UNITREE_SDK2 "$ENV{HOME}/unitree_sdk2" CACHE PATH "unitree_sdk2 source tree")
set(unitree_sdk2_DIR "$ENV{HOME}/unitree_local_cmake/unitree_sdk2" CACHE PATH "unitree_sdk2 cmake config")
find_package(unitree_sdk2 REQUIRED)

add_library(d1_arm_idl STATIC third_party/ArmString_.cpp)
target_include_directories(d1_arm_idl PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party
  ${UNITREE_SDK2}/include
  ${UNITREE_SDK2}/thirdparty/include
  ${UNITREE_SDK2}/thirdparty/include/ddscxx
)
target_link_libraries(d1_arm_idl PUBLIC unitree_sdk2)

add_executable(d1 src/d1_cli.cpp)
target_link_libraries(d1 PRIVATE d1_arm_idl)
# RPATH, not RUNPATH: a login shell exports LD_LIBRARY_PATH with an older
# libddsc (ROS / /usr/local) that must not win over the SDK copy.
target_link_options(d1 PRIVATE "-Wl,--disable-new-dtags")
set_target_properties(d1 PROPERTIES
  BUILD_RPATH "${UNITREE_SDK2}/thirdparty/lib/aarch64"
  INSTALL_RPATH "${UNITREE_SDK2}/thirdparty/lib/aarch64"
)

install(TARGETS d1 DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/d1_bridge.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
