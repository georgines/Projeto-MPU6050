add_library(Mpu6050 STATIC
    Mpu6050.cpp
)

target_include_directories(Mpu6050 PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(Mpu6050 PUBLIC
    pico_stdlib
    hardware_i2c
    hardware_gpio
)
