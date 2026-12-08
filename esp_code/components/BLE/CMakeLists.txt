idf_component_register(
    SRCS "ble.c"
    INCLUDE_DIRS "."
    REQUIRES 
        driver 
        bt 
        manipulate
        websocket
)