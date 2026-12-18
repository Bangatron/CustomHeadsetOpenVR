cmake_minimum_required(VERSION 3.14)
project(PoseStabilizerTests CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_executable(PoseStabilizerTests
	PoseStabilizerTests.cpp
	../CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.cpp)