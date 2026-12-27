cmake_minimum_required(VERSION 3.10)
project(CarSamochudEvolved)

set(CMAKE_CXX_STANDARD 17)

# Point to your header files folder
include_directories(include)

# Grab all .cpp files
file(GLOB SOURCES "src/*.cpp" "*.cpp")

add_executable(CarSamochudEvolved ${SOURCES})
