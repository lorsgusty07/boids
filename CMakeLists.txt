cmake_minimum_required(VERSION 3.10)
project(Lab10-Boids)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenGL REQUIRED)
find_package(GLUT REQUIRED)

add_executable(lab10
    main.cpp
    Boid.cpp
)

target_include_directories(lab10 PRIVATE
    ${OPENGL_INCLUDE_DIRS}
    ${GLUT_INCLUDE_DIRS}
    ${CMAKE_SOURCE_DIR}
)

target_link_libraries(lab10
    ${OPENGL_LIBRARIES}
    ${GLUT_LIBRARIES}
)
