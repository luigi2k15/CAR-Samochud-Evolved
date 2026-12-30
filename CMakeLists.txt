cmake_minimum_required(VERSION 3.12)

project(CarSamochudEvolved LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

file(GLOB SOURCES CONFIGURE_DEPENDS "src/*.cpp" "*.cpp")

if(NOT SOURCES)
    message(FATAL_ERROR "No .cpp files found. Source dir is: ${CMAKE_CURRENT_SOURCE_DIR}. Check your folder layout.")
endif()

add_executable(CarSamochudEvolved ${SOURCES}
    include/AE.h)
target_include_directories(CarSamochudEvolved PRIVATE include)
