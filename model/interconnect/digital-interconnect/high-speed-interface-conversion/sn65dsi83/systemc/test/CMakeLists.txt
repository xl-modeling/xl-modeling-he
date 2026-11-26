# Build entry for the sn65dsi83 SystemC model.
# Based on xl-modeling-he/template/CMakeLists.txt: C++17, -Wall -Werror, gold linker, one executable per test/*.cpp.
# Differences from the template: digital model, so SystemC-AMS and Boost are not required; tests are also
# registered with ctest so that `ctest` runs every case in one command. CMake 3.10 compatible.
cmake_minimum_required(VERSION 3.10)
project(sn65dsi83 CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(SYSTEMC_HOME $ENV{SYSTEMC_HOME} CACHE PATH "Path to SystemC Home")
if(SYSTEMC_HOME)
    list(APPEND CMAKE_PREFIX_PATH ${SYSTEMC_HOME})
endif()
find_package(SystemCLanguage CONFIG REQUIRED)
find_package(SystemCTLM CONFIG REQUIRED)

add_compile_options(-g -Wall -Werror)
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fuse-ld=gold")

aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR} TESTBENCH)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/../source SRC)
# ../include also holds the bundled nlohmann/json 3.12.0 header (include/nlohmann/json.hpp)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../include)

foreach(tb IN LISTS TESTBENCH)
    get_filename_component(tb_name "${tb}" NAME_WE)
    add_executable(${tb_name} ${tb} ${SRC})
    target_link_libraries(${tb_name} PRIVATE SystemC::systemc)
endforeach()

# ctest: timed run (datasheet timing) and functional run (all delays 0)
enable_testing()
add_test(NAME sn65dsi83_timed COMMAND sn65dsi83_tb ${CMAKE_CURRENT_SOURCE_DIR}/../json/sn65dsi83.json)
add_test(NAME sn65dsi83_untimed COMMAND sn65dsi83_tb ${CMAKE_CURRENT_SOURCE_DIR}/../json/sn65dsi83.json --untimed)
add_test(NAME sn65dsi83_addr1 COMMAND sn65dsi83_tb ${CMAKE_CURRENT_SOURCE_DIR}/../json/sn65dsi83.json --addr1)
