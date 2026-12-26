cmake_minimum_required(VERSION 3.20)
project(kinetra LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG")

set(KINETRA_SANITIZE "" CACHE STRING "Sanitizers, e.g. address;undefined or thread")

set(TP ${CMAKE_SOURCE_DIR}/third_party)
set(MUJOCO_DIR ${TP}/mujoco-4.2.0)
set(EIGEN_DIR ${TP}/eigen-3.4.0)
if(NOT EXISTS ${MUJOCO_DIR} OR NOT EXISTS ${EIGEN_DIR})
  message(FATAL_ERROR "Run scripts/fetch_deps.sh first")
endif()

add_library(mujoco_imported SHARED IMPORTED)
set_target_properties(mujoco_imported PROPERTIES
  IMPORTED_LOCATION ${MUJOCO_DIR}/lib/libmujoco.so.4.2.0
  IMPORTED_SONAME libmujoco.so.4.2.0
  INTERFACE_INCLUDE_DIRECTORIES ${MUJOCO_DIR}/include)

file(GLOB KINETRA_SRC ${CMAKE_SOURCE_DIR}/src/*.cpp)
add_library(kinetra_core STATIC ${KINETRA_SRC})
target_include_directories(kinetra_core PUBLIC ${CMAKE_SOURCE_DIR}/include)
target_include_directories(kinetra_core SYSTEM PUBLIC ${EIGEN_DIR})
target_link_libraries(kinetra_core PUBLIC mujoco_imported pthread)
target_compile_options(kinetra_core PUBLIC -Wall -Wextra -Wno-unused-parameter)
set_target_properties(kinetra_core PROPERTIES BUILD_RPATH ${MUJOCO_DIR}/lib)

if(KINETRA_SANITIZE)
  string(REPLACE ";" "," SAN_LIST "${KINETRA_SANITIZE}")
  target_compile_options(kinetra_core PUBLIC -fsanitize=${SAN_LIST} -fno-omit-frame-pointer -g)
  target_link_options(kinetra_core PUBLIC -fsanitize=${SAN_LIST})
endif()

function(kinetra_exe name)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} PRIVATE kinetra_core)
  set_target_properties(${name} PROPERTIES BUILD_RPATH ${MUJOCO_DIR}/lib)
endfunction()

file(GLOB APP_SRC ${CMAKE_SOURCE_DIR}/apps/*.cpp)
foreach(f ${APP_SRC})
  get_filename_component(n ${f} NAME_WE)
  kinetra_exe(${n} ${f})
endforeach()

enable_testing()
file(GLOB TEST_SRC ${CMAKE_SOURCE_DIR}/tests/*.cpp)
if(TEST_SRC)
  add_executable(kinetra_tests ${TEST_SRC})
  target_link_libraries(kinetra_tests PRIVATE kinetra_core)
  target_include_directories(kinetra_tests SYSTEM PRIVATE ${TP}/doctest)
  target_include_directories(kinetra_tests PRIVATE ${CMAKE_SOURCE_DIR}/tests)
  set_target_properties(kinetra_tests PROPERTIES BUILD_RPATH ${MUJOCO_DIR}/lib)
  add_test(NAME kinetra_tests COMMAND kinetra_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
endif()
