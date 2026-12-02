add_library(pico_audio_pwm_multi INTERFACE)

target_sources(pico_audio_pwm_multi INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/audio_pwm_multi.c
        ${CMAKE_CURRENT_LIST_DIR}/pwm_mod.c
)

target_include_directories(pico_audio_pwm_multi INTERFACE ${CMAKE_CURRENT_LIST_DIR}/include)
target_link_libraries(pico_audio_pwm_multi INTERFACE hardware_dma hardware_pwm hardware_irq hardware_gpio hardware_sync hardware_timer hardware_clocks)
