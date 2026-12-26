idf_component_register(SRCS "air_quality.c" "button.c" "fonts.c" "ui.c" "scd40.c" "led.c" "orientation.c" "matter_app.cpp" "main.c"
                       INCLUDE_DIRS ".")

target_compile_options(${COMPONENT_LIB} PRIVATE "-DCHIP_HAVE_CONFIG_H")
