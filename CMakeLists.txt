cmake_minimum_required(VERSION 3.16)
project(ainstec_spatial LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/utf-8 /W3)
endif()

option(AINSTEC_BUILD_PYTHON "Build Python bindings" ON)
option(AINSTEC_BUILD_TESTS "Build C++ tests" ON)
option(AINSTEC_WITH_CAMSDK "Build the optional vendor camera adapter" ON)
set(AINSTEC_CAMSDK_ROOT "C:/3DCameraViewer/CamSDK/CamSDK_CPP" CACHE PATH "Vendor CamSDK root")

set(AINSTEC_CORE_SOURCES
    src/status.cpp
    src/clock.cpp
    src/convert.cpp
    src/transform.cpp
    src/validate.cpp
    src/frame.cpp
    src/runtime.cpp
    src/geometry.cpp
    src/providers/mock.cpp
    src/providers/acam.cpp
)

add_library(ainstec_spatial_core STATIC ${AINSTEC_CORE_SOURCES})
set_target_properties(ainstec_spatial_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(ainstec_spatial_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_definitions(ainstec_spatial_core PRIVATE _CRT_SECURE_NO_WARNINGS)
if(WIN32)
    target_compile_definitions(ainstec_spatial_core PRIVATE NOMINMAX)
endif()

set(AINSTEC_CAMSDK_ENABLED OFF)
if(AINSTEC_WITH_CAMSDK AND EXISTS "${AINSTEC_CAMSDK_ROOT}/include/Camera.h"
   AND EXISTS "${AINSTEC_CAMSDK_ROOT}/lib/win/CameraPro.lib")
    set(AINSTEC_CAMSDK_ENABLED ON)
    target_sources(ainstec_spatial_core PRIVATE src/providers/camsdk.cpp)
    target_include_directories(ainstec_spatial_core PRIVATE "${AINSTEC_CAMSDK_ROOT}/include")
    target_compile_definitions(ainstec_spatial_core PUBLIC AINSTEC_WITH_CAMSDK)
    target_link_libraries(ainstec_spatial_core PUBLIC "${AINSTEC_CAMSDK_ROOT}/lib/win/CameraPro.lib")
endif()

if(AINSTEC_BUILD_TESTS)
    enable_testing()
    add_executable(test_spatial tests/test_spatial.cpp)
    target_link_libraries(test_spatial PRIVATE ainstec_spatial_core)
    target_include_directories(test_spatial PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    add_test(NAME spatial_core COMMAND test_spatial)
    if(AINSTEC_CAMSDK_ENABLED AND WIN32)
        add_custom_command(TARGET test_spatial POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${AINSTEC_CAMSDK_ROOT}/bin/CameraPro.dll"
                $<TARGET_FILE_DIR:test_spatial>)
    endif()
endif()

add_executable(example_capture examples/capture.cpp)
target_link_libraries(example_capture PRIVATE ainstec_spatial_core)

if(AINSTEC_BUILD_PYTHON)
    find_package(Python COMPONENTS Interpreter Development.Module REQUIRED)
    execute_process(
        COMMAND "${Python_EXECUTABLE}" -c "import pybind11; print(pybind11.get_cmake_dir())"
        OUTPUT_VARIABLE pybind11_DIR
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE pybind11_found)
    if(NOT pybind11_found EQUAL 0)
        message(FATAL_ERROR "pybind11 is required for Python bindings")
    endif()
    find_package(pybind11 CONFIG REQUIRED)
    pybind11_add_module(ainstec_spatial_py bindings/python/module.cpp)
    set_target_properties(ainstec_spatial_py PROPERTIES OUTPUT_NAME ainstec_spatial)
    target_link_libraries(ainstec_spatial_py PRIVATE ainstec_spatial_core)
    set_target_properties(ainstec_spatial_py PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/python
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/python)
    if(AINSTEC_CAMSDK_ENABLED AND WIN32)
        add_custom_command(TARGET ainstec_spatial_py POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${AINSTEC_CAMSDK_ROOT}/bin/CameraPro.dll"
                ${CMAKE_BINARY_DIR}/python)
    endif()
endif()

install(TARGETS ainstec_spatial_core ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY python/ DESTINATION python)
install(FILES README.md DESTINATION .)
