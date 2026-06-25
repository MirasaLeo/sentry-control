cmake_minimum_required(VERSION 3.20)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_C_STANDARD 11)

if(NOT DEFINED APP_SOURCE_ROOT)
    get_filename_component(APP_SOURCE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
endif()

if(NOT DEFINED APP_TARGET)
    message(FATAL_ERROR "APP_TARGET is required, expected one of: gimbal, chassis")
endif()

option(APP_AUTO_GENERATE_CODE "Enable generated code refresh before build" ON)

if(NOT DEFINED BOARD)
    message(FATAL_ERROR "BOARD is required")
endif()

set(APP_SOURCE_DIR "${APP_SOURCE_ROOT}/src/${APP_TARGET}")
if(NOT EXISTS "${APP_SOURCE_DIR}")
    message(FATAL_ERROR "Unknown APP_TARGET='${APP_TARGET}'")
endif()

set(APP_CONFIG_DIR "${APP_SOURCE_ROOT}/config/${APP_TARGET}")
if(NOT EXISTS "${APP_CONFIG_DIR}")
    message(FATAL_ERROR "Missing config directory for target '${APP_TARGET}'")
endif()

if(NOT DEFINED APP_GENERATED_ROOT)
    set(APP_GENERATED_ROOT "${CMAKE_BINARY_DIR}/generated")
endif()

if(APPLE)
    set(CMAKE_OSX_ARCHITECTURES "" CACHE STRING "" FORCE)
    set(CMAKE_OSX_SYSROOT "" CACHE PATH "" FORCE)
    set(CMAKE_OSX_DEPLOYMENT_TARGET "" CACHE STRING "" FORCE)
    set(ENV{SDKROOT} "")
    set(ENV{MACOSX_DEPLOYMENT_TARGET} "")
    set(ENV{CMAKE_OSX_ARCHITECTURES} "")
    set(ENV{CMAKE_OSX_SYSROOT} "")
    set(ENV{CMAKE_OSX_DEPLOYMENT_TARGET} "")
endif()

set(APP_PARAM_GEN_DIR "${APP_GENERATED_ROOT}/param")
set(APP_CAN_GEN_DIR "${APP_GENERATED_ROOT}/can")
set(APP_TASK_GEN_DIR "${APP_GENERATED_ROOT}/task")
set(APP_TOPIC_ECHO_GENERATED "${APP_GENERATED_ROOT}/debug/shell/topic_echo_generated.inc")
set(APP_USER_CACHE_DIR "${CMAKE_BINARY_DIR}/user_cache")

function(app_resolve_conf_file out_var)
    if(DEFINED CONF_FILE AND EXISTS "${CONF_FILE}")
        set(${out_var} "${CONF_FILE}" PARENT_SCOPE)
        return()
    endif()

    set(board_specific_conf "${APP_CONFIG_DIR}/prj_${BOARD}.conf")
    if(EXISTS "${board_specific_conf}")
        set(${out_var} "${board_specific_conf}" PARENT_SCOPE)
        return()
    endif()

    set(default_conf "${APP_CONFIG_DIR}/prj.conf")
    if(EXISTS "${default_conf}")
        set(${out_var} "${default_conf}" PARENT_SCOPE)
        return()
    endif()

    message(FATAL_ERROR "No prj config found for target '${APP_TARGET}' and board '${BOARD}'")
endfunction()

function(app_resolve_overlay_file out_var)
    if(DEFINED DTC_OVERLAY_FILE AND EXISTS "${DTC_OVERLAY_FILE}")
        set(${out_var} "${DTC_OVERLAY_FILE}" PARENT_SCOPE)
        return()
    endif()

    set(default_overlay "${APP_CONFIG_DIR}/app.overlay")
    if(EXISTS "${default_overlay}")
        set(${out_var} "${default_overlay}" PARENT_SCOPE)
        return()
    endif()

    set(${out_var} "" PARENT_SCOPE)
endfunction()

function(app_find_eigen_include out_var)
    if(DEFINED APP_EIGEN_INCLUDE_DIR AND EXISTS "${APP_EIGEN_INCLUDE_DIR}/Eigen/Core")
        set(${out_var} "${APP_EIGEN_INCLUDE_DIR}" PARENT_SCOPE)
        return()
    endif()

    if(NOT DEFINED APP_XMAKE_PACKAGE_ROOT OR APP_XMAKE_PACKAGE_ROOT STREQUAL "")
        set(APP_XMAKE_PACKAGE_ROOT "$ENV{HOME}/.xmake/packages")
    endif()

    file(GLOB eigen_candidates LIST_DIRECTORIES true
        "${APP_XMAKE_PACKAGE_ROOT}/e/eigen/*/*/include/eigen3"
    )

    if(eigen_candidates)
        list(SORT eigen_candidates COMPARE NATURAL ORDER DESCENDING)
        foreach(candidate IN LISTS eigen_candidates)
            if(EXISTS "${candidate}/Eigen/Core")
                set(${out_var} "${candidate}" PARENT_SCOPE)
                return()
            endif()
        endforeach()
    endif()

    message(FATAL_ERROR
        "Eigen headers not found. "
        "Install with xmake first or pass -DAPP_EIGEN_INCLUDE_DIR=/path/to/eigen3"
    )
endfunction()

app_resolve_conf_file(APP_CONF_FILE)
app_resolve_overlay_file(APP_OVERLAY_FILE)
app_find_eigen_include(APP_EIGEN_INCLUDE_DIR_RESOLVED)

set(CONF_FILE "${APP_CONF_FILE}" CACHE STRING "Zephyr project configuration file" FORCE)
if(APP_OVERLAY_FILE)
    set(DTC_OVERLAY_FILE "${APP_OVERLAY_FILE}" CACHE STRING "Zephyr devicetree overlay file" FORCE)
endif()
set(USER_CACHE_DIR "${APP_USER_CACHE_DIR}" CACHE PATH "Zephyr user cache directory" FORCE)
set(ZEPHYR_TOOLCHAIN_CAPABILITY_CACHE_DIR "${USER_CACHE_DIR}/ToolchainCapabilityDatabase" CACHE PATH "Zephyr toolchain capability cache directory" FORCE)
file(MAKE_DIRECTORY "${USER_CACHE_DIR}")
file(MAKE_DIRECTORY "${ZEPHYR_TOOLCHAIN_CAPABILITY_CACHE_DIR}")

set(APP_KCONFIG_ROOT "${APP_SOURCE_ROOT}/Kconfig")
if(NOT EXISTS "${APP_KCONFIG_ROOT}")
    message(FATAL_ERROR "Missing application Kconfig root: ${APP_KCONFIG_ROOT}")
endif()
set(KCONFIG_ROOT "${APP_KCONFIG_ROOT}" CACHE FILEPATH "Application Kconfig root" FORCE)
set(NO_BUILD_TYPE_WARNING ON CACHE BOOL "Suppress Zephyr build type warning" FORCE)

set(APP_COMMON_DEFINES
    ""
)

set(APP_COMMON_INCLUDE_DIRS
    "${APP_SOURCE_ROOT}/lib"
    "${APP_SOURCE_ROOT}/lib/algorithm"
    "${APP_SOURCE_DIR}"
    "${APP_GENERATED_ROOT}"
    "${APP_PARAM_GEN_DIR}"
    "${APP_CAN_GEN_DIR}"
    "${APP_TASK_GEN_DIR}"
    "${APP_EIGEN_INCLUDE_DIR_RESOLVED}"
)

set(APP_EXTRA_DEFINES ${APP_EXTRA_DEFINES})
set(APP_EXTRA_INCLUDE_DIRS ${APP_EXTRA_INCLUDE_DIRS})
set(APP_EXTRA_LINK_DIRS ${APP_EXTRA_LINK_DIRS})
set(APP_EXTRA_LINK_LIBS ${APP_EXTRA_LINK_LIBS})

list(APPEND DTS_ROOT "${APP_SOURCE_ROOT}")
list(APPEND BOARD_ROOT "${APP_SOURCE_ROOT}")

find_package(Python3 REQUIRED COMPONENTS Interpreter)

file(GLOB APP_GENERATOR_SOURCES CONFIGURE_DEPENDS
    "${APP_SOURCE_ROOT}/scripts/generation_tool/*.py"
)

set(APP_GENERATION_SCRIPT "${APP_SOURCE_ROOT}/scripts/generation_tool/main.py")
set(APP_PARAM_INPUT_DIR "${APP_CONFIG_DIR}/gen_cfg/param")
file(GLOB APP_PARAM_CONFIGS CONFIGURE_DEPENDS
    "${APP_PARAM_INPUT_DIR}/*.toml"
)
set(APP_CAN_CONFIG "${APP_CONFIG_DIR}/gen_cfg/can_config.toml")
set(APP_TASK_CONFIG "${APP_CONFIG_DIR}/gen_cfg/task_config.toml")
set(APP_PACKAGE_HPP "${APP_SOURCE_ROOT}/lib/topic_package/package.hpp")
set(APP_TOPIC_ECHO_MANUAL "${APP_SOURCE_ROOT}/lib/debug/shell/topic_echo_manual.inc")

set(APP_PARAM_GENERATED_HPP "${APP_PARAM_GEN_DIR}/param_generated.hpp")
set(APP_PARAM_REGISTRY_GENERATED_HPP "${APP_PARAM_GEN_DIR}/param_registry_generated.hpp")
set(APP_CAN_GENERATED_HPP "${APP_CAN_GEN_DIR}/can_generated.hpp")
set(APP_CAN_GENERATED_CC "${APP_CAN_GEN_DIR}/can_generated.cc")
set(APP_TASK_GENERATED_HPP "${APP_TASK_GEN_DIR}/task_generated.hpp")
set(APP_TASK_GENERATED_CC "${APP_TASK_GEN_DIR}/task_generated.cc")

if(APP_AUTO_GENERATE_CODE)
    add_custom_command(
        OUTPUT
            "${APP_PARAM_GENERATED_HPP}"
            "${APP_PARAM_REGISTRY_GENERATED_HPP}"
            "${APP_CAN_GENERATED_HPP}"
            "${APP_CAN_GENERATED_CC}"
            "${APP_TASK_GENERATED_HPP}"
            "${APP_TASK_GENERATED_CC}"
            "${APP_TOPIC_ECHO_GENERATED}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${APP_PARAM_GEN_DIR}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${APP_CAN_GEN_DIR}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${APP_TASK_GEN_DIR}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${APP_GENERATED_ROOT}/debug/shell"
        COMMAND "${Python3_EXECUTABLE}" "${APP_GENERATION_SCRIPT}"
            "${APP_PARAM_INPUT_DIR}" "${APP_CAN_CONFIG}" "${APP_TASK_CONFIG}"
            "${APP_PARAM_GEN_DIR}" "${APP_CAN_GEN_DIR}" "${APP_TASK_GEN_DIR}"
        COMMAND "${Python3_EXECUTABLE}" "${APP_GENERATION_SCRIPT}"
            topic-echo "${APP_PACKAGE_HPP}" "${APP_TOPIC_ECHO_MANUAL}" "${APP_TOPIC_ECHO_GENERATED}"
        DEPENDS
            "${APP_GENERATION_SCRIPT}"
            ${APP_PARAM_CONFIGS}
            "${APP_CAN_CONFIG}"
            "${APP_TASK_CONFIG}"
            "${APP_PACKAGE_HPP}"
            "${APP_TOPIC_ECHO_MANUAL}"
            ${APP_GENERATOR_SOURCES}
        VERBATIM
        COMMENT "Generating code for ${APP_TARGET}"
    )

    add_custom_target(app_generate ALL
        DEPENDS
            "${APP_PARAM_GENERATED_HPP}"
            "${APP_PARAM_REGISTRY_GENERATED_HPP}"
            "${APP_CAN_GENERATED_HPP}"
            "${APP_CAN_GENERATED_CC}"
            "${APP_TASK_GENERATED_HPP}"
            "${APP_TASK_GENERATED_CC}"
            "${APP_TOPIC_ECHO_GENERATED}"
    )
else()
    add_custom_target(app_generate ALL
        COMMAND "${CMAKE_COMMAND}" -E echo "Skipping code generation for ${APP_TARGET}"
        VERBATIM
    )
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(control_${APP_TARGET} LANGUAGES C CXX)

file(GLOB_RECURSE APP_LIB_SOURCES CONFIGURE_DEPENDS
    "${APP_SOURCE_ROOT}/lib/*.c"
    "${APP_SOURCE_ROOT}/lib/*.cc"
)

file(GLOB_RECURSE APP_SOURCES CONFIGURE_DEPENDS
    "${APP_SOURCE_DIR}/*.cc"
)

add_library(app_lib STATIC ${APP_LIB_SOURCES})
add_dependencies(app_lib app_generate)
add_dependencies(app_lib
    offsets_h
    version_h
    syscall_list_h_target
    driver_validation_h_target
    kobj_types_h_target
    device_api_ld_target
)
target_link_libraries(app_lib PUBLIC zephyr_interface ${APP_EXTRA_LINK_LIBS})
if(APP_EXTRA_LINK_DIRS)
    target_link_directories(app_lib PUBLIC ${APP_EXTRA_LINK_DIRS})
endif()
target_include_directories(app_lib PUBLIC ${APP_COMMON_INCLUDE_DIRS} ${APP_EXTRA_INCLUDE_DIRS})
target_compile_definitions(app_lib PUBLIC ${APP_COMMON_DEFINES} ${APP_EXTRA_DEFINES})

add_dependencies(app app_generate)
target_sources(app PRIVATE
    ${APP_SOURCES}
    "${APP_CAN_GENERATED_CC}"
    "${APP_TASK_GENERATED_CC}"
)
target_include_directories(app PRIVATE ${APP_COMMON_INCLUDE_DIRS} ${APP_EXTRA_INCLUDE_DIRS})
target_compile_definitions(app PRIVATE ${APP_COMMON_DEFINES} ${APP_EXTRA_DEFINES})
target_link_libraries(app PRIVATE app_lib)

add_subdirectory("${APP_SOURCE_ROOT}/drivers" "${CMAKE_BINARY_DIR}/drivers")

if(DEFINED BOARD)
    message(STATUS "Building for board: ${BOARD}")
    if("${BOARD}" STREQUAL "mc_02")
        zephyr_linker_sources(SECTIONS "${APP_SOURCE_ROOT}/boards/ST/mc_02/mc_02.ld")
    endif()
endif()
