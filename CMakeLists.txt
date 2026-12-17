cmake_minimum_required(VERSION 3.16)
project(flight_computer CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror)

# The part that would run on the rocket.
add_library(flight_core STATIC src/flight_computer.cpp)
target_include_directories(flight_core PUBLIC include)
target_compile_options(flight_core PRIVATE -fno-exceptions -fno-rtti)

add_library(sim STATIC host/sim.cpp)
target_include_directories(sim PUBLIC host)
target_link_libraries(sim PUBLIC flight_core)

foreach(tool campaign replay)
  add_executable(${tool} host/${tool}.cpp)
  target_link_libraries(${tool} PRIVATE sim)
endforeach()

enable_testing()
add_executable(test_runner tests/test_main.cpp)
target_link_libraries(test_runner PRIVATE sim)
add_test(NAME tests COMMAND test_runner)
