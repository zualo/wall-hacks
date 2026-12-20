idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_driver_spi esp_driver_uart heap
)

target_link_libraries(${COMPONENT_LIB} PRIVATE m)
