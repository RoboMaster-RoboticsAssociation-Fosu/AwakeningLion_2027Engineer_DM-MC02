cmake_minimum_required(VERSION 3.29)
project(RightArmVR LANGUAGES CXX)

find_package(Qt6 6.12 REQUIRED COMPONENTS Core Network)
find_package(CoRigSdk REQUIRED)
corig_add_plugin(RightArmVR MANIFEST plugin.json SOURCES right_arm_vr.cpp)
target_link_libraries(RightArmVR PRIVATE Qt6::Network)
