# ---------------------------------------------------------------------------
# ade-simulation C++ interface library (header-only).
#
# The Python models are self-contained; these headers define the C++ bridge
# used when embedding the simulation into firmware-in-the-loop builds
# (pybind11 wrapper to be added in a future revision).
# ---------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.16)

project(ade_simulation_interfaces LANGUAGES CXX)

add_library(ade_sim_interfaces INTERFACE)
add_library(ade::sim_interfaces ALIAS ade_sim_interfaces)

target_include_directories(ade_sim_interfaces
  INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/interfaces>)

target_compile_features(ade_sim_interfaces INTERFACE cxx_std_17)

option(ADE_SIM_PYBIND "Build the pybind11 bridge module" OFF)
if(ADE_SIM_PYBIND)
  find_package(pybind11 QUIET)
  if(NOT pybind11_FOUND)
    message(WARNING "ADE_SIM_PYBIND=ON but pybind11 not found; skipping bridge")
  else()
    pybind11_add_module(ade_sim_bridge interfaces/bridge_stub.cpp)
    target_link_libraries(ade_sim_bridge PRIVATE ade::sim_interfaces)
  endif()
endif()

message(STATUS "ade-simulation: interface library configured (pybind: ${ADE_SIM_PYBIND})")
