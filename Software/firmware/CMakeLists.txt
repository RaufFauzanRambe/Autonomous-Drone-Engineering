cmake_minimum_required(VERSION 3.16)

project(ade_firmware LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ADE_FIRMWARE_TARGET "Cross-compile for ADE-FC-H743" OFF)
option(ADE_HOST_BUILD       "Build host unit tests (default when not targeting hardware)" ON)

file(GLOB ADE_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")
list(FILTER ADE_SOURCES EXCLUDE REGEX "src/main\\.cpp$")

if(ADE_FIRMWARE_TARGET)
  # Cross build: STM32H743, Cortex-M7 with double-precision FPU.
  if(NOT CMAKE_TOOLCHAIN_FILE)
    message(FATAL_ERROR "ADE_FIRMWARE_TARGET requires CMAKE_TOOLCHAIN_FILE")
  endif()
  add_executable(ade_firmware src/main.cpp ${ADE_SOURCES})
  target_include_directories(ade_firmware PRIVATE include drivers)
  target_compile_options(ade_firmware PRIVATE
    -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb)
  target_compile_definitions(ade_firmware PRIVATE ADE_TARGET_BUILD=1)
else()
  add_library(ade_firmware_lib STATIC ${ADE_SOURCES})
  target_include_directories(ade_firmware_lib PUBLIC include drivers)
  target_compile_definitions(ade_firmware_lib PUBLIC ADE_HOST_BUILD=1)
  target_compile_options(ade_firmware_lib PRIVATE -Wall -Wextra)

  enable_testing()
  foreach(tcase configuration system_status)
    add_executable(test_${tcase} tests/test_${tcase}.cpp ade_firmware_lib)
    target_compile_options(test_${tcase} PRIVATE -Wall -Wextra)
    add_test(NAME test_${tcase} COMMAND test_${tcase})
  endforeach()
endif()
