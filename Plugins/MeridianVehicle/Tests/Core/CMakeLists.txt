# Builds and runs MeridianVehicleCore's tests without Unreal.
#
#   cmake -S Plugins/MeridianVehicle/Tests/Core -B <build dir> -G Ninja \
#     -DMERIDIAN_LIB_DIR=<meridian-drive>/target/ffi
#   cmake --build <build dir>
#   <build dir>/core_tests <meridian-drive>/crates/vehicle/cars/sample-coupe.json <reference hash>
cmake_minimum_required(VERSION 3.20)
project(MeridianVehicleCoreTests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(MERIDIAN_LIB_DIR "" CACHE PATH "Folder with the meridian_vehicle shared library (target/ffi)")
if(NOT MERIDIAN_LIB_DIR)
  message(FATAL_ERROR "Set MERIDIAN_LIB_DIR to meridian-drive's target/ffi")
endif()

set(PLUGIN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../..)

if(WIN32)
  # Link the DLL's import library (cargo names it meridian_vehicle.dll.lib).
  find_library(MERIDIAN_VEHICLE_LIB NAMES meridian_vehicle.dll.lib PATHS ${MERIDIAN_LIB_DIR} NO_DEFAULT_PATH REQUIRED)
else()
  find_library(MERIDIAN_VEHICLE_LIB NAMES meridian_vehicle PATHS ${MERIDIAN_LIB_DIR} NO_DEFAULT_PATH REQUIRED)
endif()

add_executable(core_tests
  CoreTests.cpp
  ${PLUGIN_DIR}/Source/MeridianVehicleCore/Private/MeridianVehicleCore.cpp)
target_include_directories(core_tests PRIVATE
  ${PLUGIN_DIR}/Source/MeridianVehicleCore/Public
  ${PLUGIN_DIR}/Source/ThirdParty/MeridianVehicleLib/include)
target_link_libraries(core_tests PRIVATE ${MERIDIAN_VEHICLE_LIB})
set_target_properties(core_tests PROPERTIES BUILD_RPATH ${MERIDIAN_LIB_DIR})
if(WIN32)
  # Windows finds DLLs next to the executable.
  add_custom_command(TARGET core_tests POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${MERIDIAN_LIB_DIR}/meridian_vehicle.dll $<TARGET_FILE_DIR:core_tests>)
endif()

if(MSVC)
  target_compile_options(core_tests PRIVATE /W4 /WX /fp:strict)
else()
  # No fused multiply-adds: the raw-ABI test must match Meridian's hash bit for bit.
  target_compile_options(core_tests PRIVATE -Wall -Wextra -Werror -ffp-contract=off)
endif()
