cmake_minimum_required(VERSION 3.15)
project(ae352_native LANGUAGES CXX)

set(DITS_CTRL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../dits" CACHE PATH
    "Directory with dits C++ controller headers")

add_library(ae352_native SHARED native.cpp)
target_compile_features(ae352_native PRIVATE cxx_std_17)
target_include_directories(ae352_native PRIVATE "${DITS_CTRL_DIR}")
if(NOT MSVC)
    target_compile_options(ae352_native PRIVATE -fno-fast-math -ffp-contract=off)
endif()
set_target_properties(ae352_native PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
