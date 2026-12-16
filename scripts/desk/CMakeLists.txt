cmake_minimum_required(VERSION 3.16)
project(ArmDesk LANGUAGES CXX)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_CXX_STANDARD 17)
find_package(Qt5 REQUIRED COMPONENTS Core Gui Qml Quick)
find_package(ignition-gui6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
add_library(ArmDesk SHARED ArmDesk.cc ArmDesk.qrc)
target_link_libraries(ArmDesk PRIVATE Qt5::Quick Qt5::Qml ignition-gui6::core ignition-plugin1::register)

# QML keeps type metadata until the engine exits. Do not unload this Linux
# plugin before Qt releases its last property cache on window close.
target_link_options(ArmDesk PRIVATE "LINKER:-z,nodelete")
