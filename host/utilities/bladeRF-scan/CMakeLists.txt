cmake_minimum_required(VERSION 3.10...3.27)
project(bladeRF-scan LANGUAGES C)

# Host side for the bladeRF 2.0 micro "scan" FPGA revision (rx_hop).
include_directories(${libbladeRF_SOURCE_DIR}/include)

add_executable(${PROJECT_NAME} src/bladerf_scan.c)

target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra)
target_link_libraries(${PROJECT_NAME} libbladerf_shared m pthread)

install(TARGETS ${PROJECT_NAME} DESTINATION ${BIN_INSTALL_DIR})
