cmake_minimum_required(VERSION 3.10)
project(test)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Find Dependency
set(BOOST_ROOT $ENV{BOOST_ROOT} CACHE PATH "Path to Boost Root")
set(SYSTEMC_HOME $ENV{SYSTEMC_HOME} CACHE PATH "Path to SystemC Home")

if(SYSTEMC_HOME)
    list(APPEND CMAKE_PREFIX_PATH ${SYSTEMC_HOME})
endif()

if(BOOST_ROOT)
    list(APPEND CMAKE_PREFIX_PATH ${BOOST_ROOT})
endif()

find_package(Boost COMPONENTS system filesystem QUIET)    # Optional
find_package(SystemCLanguage CONFIG QUIET)

# 发行版自带的 SystemC（如 Ubuntu libsystemc-dev）不提供 Config.cmake，按头文件和库文件查找
if(NOT SystemCLanguage_FOUND)
    find_path(SYSTEMC_INCLUDE_DIR NAMES systemc HINTS ${SYSTEMC_HOME}/include)
    find_library(SYSTEMC_LIBRARY NAMES systemc HINTS ${SYSTEMC_HOME}/lib ${SYSTEMC_HOME}/lib-linux64 ${SYSTEMC_HOME}/lib64)
    if(NOT SYSTEMC_INCLUDE_DIR OR NOT SYSTEMC_LIBRARY)
        message(FATAL_ERROR "SystemC not found, set SYSTEMC_HOME")
    endif()
    add_library(SystemC::systemc UNKNOWN IMPORTED)
    set_target_properties(SystemC::systemc PROPERTIES
        IMPORTED_LOCATION "${SYSTEMC_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${SYSTEMC_INCLUDE_DIR}")
    message(STATUS "SystemC found: ${SYSTEMC_LIBRARY}")
else()
    message(STATUS "SystemC found: ${SystemCLanguage_DIR}")
endif()

if(Boost_FOUND)
    message(STATUS "Optional: Boost found: ${Boost_DIR}")
endif()

# 可选：未定义行为检查（UBSan），默认关闭
option(AES_UBSAN "Build with -fsanitize=undefined" OFF)

# Compile and Link
add_compile_options(-g -Wall -Werror)
if(AES_UBSAN)
    add_compile_options(-fsanitize=undefined -fno-sanitize-recover=all)
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fsanitize=undefined")
endif()

aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR} TESTBENCH)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/../source SRC)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../include)

enable_testing()

set(JSON_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../json/aes_spi256.json)
set(FIXTURE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/fixtures)

foreach(tb IN LISTS TESTBENCH)
    get_filename_component(tb_name "${tb}" NAME_WE)
    add_executable(${tb_name} ${tb} ${SRC})
    target_link_libraries(${tb_name} PRIVATE SystemC::systemc)
    add_test(NAME ${tb_name}
             COMMAND ${tb_name} ${JSON_FILE} ${FIXTURE_DIR}
             WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
    # 负对照：期望值被改坏一位时测试台必须失败
    add_test(NAME ${tb_name}_negative_control
             COMMAND ${tb_name} ${JSON_FILE} ${FIXTURE_DIR} inject
             WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
    set_tests_properties(${tb_name}_negative_control PROPERTIES WILL_FAIL TRUE)
endforeach()
