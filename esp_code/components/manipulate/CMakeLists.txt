idf_component_register(
    SRCS "manip.c" "manip_config.c"
    INCLUDE_DIRS "."
    REQUIRES 
        robotic_arm
        websocket
)