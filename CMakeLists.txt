cmake_minimum_required(VERSION 3.10)

project(RFID_temp_reading LANGUAGES C CXX)
# set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_BUILD_TYPE Release)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_definitions(_CRT_NO_TIME_T)

set(SOURCES
    # src/main_adapt.c
    ${PROJECT_SOURCE_DIR}/src/main_rssi_temp.c

    # src/readallmembanks-GEN2.c
    # Add any other .c or .cpp files specific to YOUR application here, e.g.:
    # src/my_utility_functions.c
    # src/another_module.cpp
)
add_executable(${PROJECT_NAME} ${SOURCES})
target_compile_definitions(${PROJECT_NAME} PRIVATE TMR_ENABLE_UHF)

# Include directories
target_include_directories(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

# Include headers
include_directories(${PROJECT_SOURCE_DIR}/mercuryapi-1.37.2.24/c/src/api)
include_directories(${PROJECT_SOURCE_DIR}/mercuryapi-1.37.2.24/c/src/api/ltkc_win32/inc)
include_directories(${PROJECT_SOURCE_DIR}/mercuryapi-1.37.2.24/c/src/arch/win32/include)
include_directories(${PROJECT_SOURCE_DIR}/include)



set(MERCURYAPI_LIB "${PROJECT_SOURCE_DIR}/mercuryapi-1.37.2.24/c/proj/MercuryAPI/Release/MercuryAPI.lib")

target_link_libraries(${PROJECT_NAME}
    PRIVATE
    "${MERCURYAPI_LIB}"
    Ws2_32.lib
)

# Optional: dump per-tag calibration lines for temp_cali_data.h (see src/main_cali_read.c)
add_executable(RFID_cali_read ${PROJECT_SOURCE_DIR}/src/main_cali_read.c)
target_compile_definitions(RFID_cali_read PRIVATE TMR_ENABLE_UHF)
target_include_directories(RFID_cali_read PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(RFID_cali_read PRIVATE "${MERCURYAPI_LIB}" Ws2_32.lib)
