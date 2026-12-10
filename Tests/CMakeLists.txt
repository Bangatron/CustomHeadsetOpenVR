cmake_minimum_required(VERSION 3.14)
project(PoseStabilizerTests CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# The stabilizer has no OpenVR / PVR / DirectX dependency, so this builds on any platform.
add_executable(PoseStabilizerTests
	PoseStabilizerTests.cpp
	../CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.cpp
	../CustomHeadsetOpenVR/src/Tracking/PoseDiagnostics.cpp)
find_package(Threads REQUIRED)
target_link_libraries(PoseStabilizerTests Threads::Threads)
enable_testing()
add_test(NAME PoseStabilizerTests COMMAND PoseStabilizerTests)
