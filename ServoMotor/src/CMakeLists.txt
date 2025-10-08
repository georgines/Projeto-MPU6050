add_library(ServoMotor STATIC
    ServoMotor.cpp
)

target_include_directories(ServoMotor PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(ServoMotor PUBLIC
    pico_stdlib
    hardware_pwm
    hardware_gpio
)
