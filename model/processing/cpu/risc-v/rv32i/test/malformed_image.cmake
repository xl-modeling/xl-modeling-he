execute_process(
    COMMAND "${TEST_EXE}" "${TEST_CONFIG}" "${TEST_IMAGE}" malformed_image 0 0 0 1
    RESULT_VARIABLE status
    OUTPUT_VARIABLE output
    ERROR_VARIABLE error
)
if(NOT status STREQUAL "2" OR NOT error MATCHES "image must contain 16384 valid words")
    message(FATAL_ERROR "Malformed image was not rejected: ${status}\n${output}\n${error}")
endif()
message(STATUS "SYSTEMC_NEGATIVE_PASS malformed_image")
