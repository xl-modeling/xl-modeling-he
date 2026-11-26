cmake_minimum_required(VERSION 3.10)
project(rng90_test CXX)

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

# Compile and Link
add_compile_options(-g -Wall -Werror)

# 可选：UBSan 版本（cmake -DRNG90_UBSAN=ON），与普通版本使用同一测试集
option(RNG90_UBSAN "Build with UndefinedBehaviorSanitizer" OFF)

set(MODEL_DIR ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(RNG90_SRC ${MODEL_DIR}/source/rng90.cpp)
include_directories(${MODEL_DIR}/include)

enable_testing()

add_executable(rng90_tb rng90_tb.cpp ${RNG90_SRC})
target_link_libraries(rng90_tb PRIVATE SystemC::systemc)
if(RNG90_UBSAN)
    target_compile_options(rng90_tb PRIVATE -fsanitize=undefined -fno-sanitize-recover=all)
    target_link_options(rng90_tb PRIVATE -fsanitize=undefined)
endif()

# 典型档：默认 json；最大档：test/fixtures 中的第二份配置
add_test(NAME rng90_typical
         COMMAND rng90_tb ${MODEL_DIR}/json/rng90.json --profile typical
         WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
add_test(NAME rng90_maximum
         COMMAND rng90_tb ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/rng90_max.json --profile maximum
         WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
# 负对照：故意改坏一个期望值，测试必须失败（返回非零）
add_test(NAME rng90_negative_control
         COMMAND rng90_tb ${MODEL_DIR}/json/rng90.json --profile typical --negative-control
         WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
set_tests_properties(rng90_negative_control PROPERTIES WILL_FAIL TRUE)
