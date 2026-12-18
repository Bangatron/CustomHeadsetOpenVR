cmake_minimum_required(VERSION 3.14)
project(PoseStabilizerTests CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_executable(PoseStabilizerTests
	PoseStabilizerTests.cpp
	../CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.cpp)
add_executable(ControllerPoseSmoothingTests
	ControllerPoseSmoothingTests.cpp
	../CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.cpp)
target_include_directories(ControllerPoseSmoothingTests PRIVATE ../ThirdParty/openvr/headers)
add_executable(ConfigPersistenceTests ConfigPersistenceTests.cpp)
target_include_directories(ConfigPersistenceTests PRIVATE ../ThirdParty/json/include)