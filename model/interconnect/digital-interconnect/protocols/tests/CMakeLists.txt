cmake_minimum_required(VERSION 3.10)
project(interconnect_protocol_tests LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
list(APPEND CMAKE_PREFIX_PATH "$ENV{SYSTEMC_HOME}")
find_package(SystemCLanguage CONFIG REQUIRED)
enable_testing()

# Each executable links the production model sources and receives their default
# JSON files as arguments in the same order as the model directories below.
function(protocol_test protocol)
    add_executable(${protocol} ${protocol}.cpp)
    target_link_libraries(${protocol} PRIVATE SystemC::systemc)
    target_compile_options(${protocol} PRIVATE -Wall -Werror)
    set(configs)
    foreach(path IN LISTS ARGN)
        get_filename_component(model "${path}" NAME)
        set(dir "${CMAKE_CURRENT_SOURCE_DIR}/../../${path}/systemc")
        target_include_directories(${protocol} PRIVATE "${dir}/include")
        target_sources(${protocol} PRIVATE "${dir}/source/${model}.cpp")
        list(APPEND configs "${dir}/json/${model}.json")
    endforeach()
    add_test(NAME ${protocol} COMMAND ${protocol} ${configs})
endfunction()

protocol_test(ethernet single-protocol-switching/ksz9477 single-protocol-switching/ksz9897s)
protocol_test(spi low-speed-interface-conversion/sc18is606 low-speed-bus-extension/mcp23s17)
protocol_test(usb single-protocol-switching/usb2514b mixed-protocol-switching/usb4604)
protocol_test(i2c low-speed-interface-conversion/sc18is604 low-speed-bus-extension/pca9548a
                  low-speed-bus-extension/pca9555 low-speed-interface-conversion/ds2482)
protocol_test(usb_reset mixed-protocol-switching/usb4604 low-speed-interface-conversion/convertchip)
protocol_test(usb_attach mixed-protocol-switching/usb4604 single-protocol-switching/usb2514b
                         mixed-protocol-switching/lan9514)
