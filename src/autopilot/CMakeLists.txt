# if used as a component in another project, PROJECT_NAME will already be set
if(PROJECT_NAME)
    message(STATUS "COMPILE AUTOPILOT")

    file(GLOB_RECURSE all_srcs "src/*.cpp")

    idf_component_register(
        SRCS ${all_srcs}
        INCLUDE_DIRS "src"
        REQUIRES cbor
    )
else()
    message(STATUS "COMPILE TEST_RUNNER")
    cmake_minimum_required(VERSION 3.16)

    set(EXTRA_COMPONENT_DIRS "." "test_runner")
    set(TEST_COMPONENTS "autopilot" CACHE STRING "List of components to test")

    include($ENV{IDF_PATH}/tools/cmake/project.cmake)
    project(autopilot_test_runner)
endif()
