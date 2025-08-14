cmake_minimum_required(VERSION 3.0.2)
project(Test)

add_definitions(-std=c++14)
set(CMAKE_BUILD_TYPE Release)

find_package(catkin_simple REQUIRED)
catkin_simple(ALL_DEPS_REQUIRED)

include_directories(
  ${catkin_INCLUDE_DIRS}
)


cs_add_executable(pbmap_test src/pbmap_test.cpp)

target_link_libraries(pbmap_test
    ${catkin_LIBRARIES})

cs_add_executable(pbmap_test_cast src/pbmap_test_cast.cpp)

target_link_libraries(pbmap_test_cast
    ${catkin_LIBRARIES})


cs_add_executable(skateboarding src/skateboarding.cpp)

target_link_libraries(skateboarding
    ${catkin_LIBRARIES})

cs_add_executable(accuracy_check src/accuracy_check.cpp)

target_link_libraries(accuracy_check
    ${catkin_LIBRARIES})
##########
# EXPORT #
##########
cs_install()
cs_export()

