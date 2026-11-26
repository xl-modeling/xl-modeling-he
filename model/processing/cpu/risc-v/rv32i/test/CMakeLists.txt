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

# Compile and Link
add_compile_options(-g -Wall -Werror)

aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR} TESTBENCH)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/../source SRC)

# RV32I 核心：Verilator 生成的 SystemC 周期模型及其运行时（不在 source/ 顶层，需显式列出）
set(MODEL_DIR ${CMAKE_CURRENT_SOURCE_DIR}/..)
file(GLOB RTL_GENERATED ${MODEL_DIR}/source/generated/*.cpp)
set(VERILATOR_RUNTIME
    ${MODEL_DIR}/source/verilator/verilated.cpp
    ${MODEL_DIR}/source/verilator/verilated_threads.cpp)

find_package(Threads REQUIRED)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../include
                    ${MODEL_DIR}/source/generated
                    ${MODEL_DIR}/source/verilator)

enable_testing()

foreach(tb IN LISTS TESTBENCH)
    get_filename_component(tb_name "${tb}" NAME_WE)
    add_executable(${tb_name} ${tb} ${SRC} ${RTL_GENERATED} ${VERILATOR_RUNTIME})
    target_compile_definitions(${tb_name} PRIVATE VM_SC=1 VM_COVERAGE=0 VM_TRACE=0 VM_TRACE_FST=0 VM_TRACE_VCD=0)
    target_link_libraries(${tb_name} PRIVATE SystemC::systemc Threads::Threads)
endforeach()

# 按用例注册：协议测试、11 个定向程序、畸形镜像拒绝。默认模式（只给 json）依次运行全部用例，
# 不注册为 ctest，以免重复执行。
set(config "${MODEL_DIR}/json/rv32i.json")
set(fixtures "${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
function(rv32i_case name trap result pause repeats)
    add_test(NAME "rv32i_${name}" COMMAND rv32i_tb
        "${config}" "${fixtures}/${name}.hex" "${name}"
        "${trap}" "${result}" "${pause}" "${repeats}")
    set_tests_properties("rv32i_${name}" PROPERTIES TIMEOUT 300)
endfunction()
add_test(NAME rv32i_protocol COMMAND rv32i_tb "${config}" protocol)
set_tests_properties(rv32i_protocol PROPERTIES TIMEOUT 300)
rv32i_case(integer_control 0 0 1 2)
rv32i_case(memory_width_capacity 0 0 1 2)
rv32i_case(imem_last_word 0 0 0 1)
rv32i_case(trap_dmem_below 1 ffffffff 0 1)
rv32i_case(trap_dmem_above 1 ffffffff 0 1)
rv32i_case(trap_load_unaligned 1 ffffffff 0 1)
rv32i_case(trap_store_unaligned 1 ffffffff 0 1)
rv32i_case(trap_imem_above 1 ffffffff 0 1)
rv32i_case(trap_jalr_unaligned 1 ffffffff 0 1)
rv32i_case(trap_unsupported_m 1 ffffffff 0 1)
rv32i_case(trap_rom_write 1 ffffffff 0 1)

add_test(NAME rv32i_malformed_image COMMAND "${CMAKE_COMMAND}"
    "-DTEST_EXE=$<TARGET_FILE:rv32i_tb>"
    "-DTEST_CONFIG=${config}"
    "-DTEST_IMAGE=${fixtures}/malformed.hex"
    -P "${CMAKE_CURRENT_SOURCE_DIR}/malformed_image.cmake")
set_tests_properties(rv32i_malformed_image PROPERTIES TIMEOUT 300)
