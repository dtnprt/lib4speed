cmake_minimum_required(VERSION 3.16)
project(lib4speed LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(LIB4SPEED_BUILD_LAUNCHER "Build the Dear ImGui launcher" ON)
option(LIB4SPEED_BUILD_TOOLS "Build the track loader checks" ON)

find_package(SDL3 REQUIRED)
find_package(OpenGL REQUIRED)
if(TARGET SDL3::SDL3)
    set(SDL3_LIB_TARGET SDL3::SDL3)
else()
    include_directories(${SDL3_INCLUDE_DIRS})
    set(SDL3_LIB_TARGET ${SDL3_LIBRARIES})
endif()
if(TARGET SDL3::SDL3main)
    set(SDL3_MAIN_TARGET SDL3::SDL3main)
else()
    set(SDL3_MAIN_TARGET "")
endif()

# LibOpenNFS (MIT): loaders for the original track, car and texture files
add_subdirectory(third_party/LibOpenNFS EXCLUDE_FROM_ALL)

# lib4speed engine + NFS III viewer
file(GLOB LIB4SPEED_SOURCES CONFIGURE_DEPENDS src/lib4speed/*.cpp src/lib4speed/physics/*.cpp)
add_executable(lib4speed-viewer ${LIB4SPEED_SOURCES})
# the physics reproduces the original's single precision float behaviour: no fused multiply-add
if(MSVC)
    target_compile_options(lib4speed-viewer PRIVATE /fp:precise)
else()
    target_compile_options(lib4speed-viewer PRIVATE -Wall -Wextra -ffp-contract=off)
endif()
target_include_directories(lib4speed-viewer PRIVATE src/lib4speed)
target_link_libraries(lib4speed-viewer PRIVATE LibOpenNFS ${SDL3_MAIN_TARGET} ${SDL3_LIB_TARGET} OpenGL::GL)
set_target_properties(lib4speed-viewer PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)

if(LIB4SPEED_BUILD_TOOLS)
    add_executable(nfs3-trackinfo tools/trackinfo/nfs3.cpp)
    add_executable(nfs2se-trackinfo tools/trackinfo/main.cpp)
    foreach(t nfs3-trackinfo nfs2se-trackinfo)
        target_link_libraries(${t} PRIVATE LibOpenNFS)
        set_target_properties(${t} PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
    endforeach()
endif()

if(LIB4SPEED_BUILD_LAUNCHER)
    set(IMGUI_DIR "${CMAKE_SOURCE_DIR}/third_party/imgui")
    set(IMGUI_SOURCES
        ${IMGUI_DIR}/imgui.cpp ${IMGUI_DIR}/imgui_draw.cpp ${IMGUI_DIR}/imgui_tables.cpp ${IMGUI_DIR}/imgui_widgets.cpp
        ${IMGUI_DIR}/backends/imgui_impl_sdl3.cpp ${IMGUI_DIR}/backends/imgui_impl_sdlrenderer3.cpp)
    add_executable(lib4speed-launcher tools/launcher/launcher.cpp ${IMGUI_SOURCES})
    target_include_directories(lib4speed-launcher PRIVATE ${IMGUI_DIR})
    target_link_libraries(lib4speed-launcher PRIVATE ${SDL3_MAIN_TARGET} ${SDL3_LIB_TARGET})
    set_target_properties(lib4speed-launcher PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
endif()
