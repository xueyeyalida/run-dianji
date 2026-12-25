idf_component_register(
    SRCS
        "main.c"
        "dm_motor.c"
        "twai_bus.c"
        "dm_link.c"
        "trajectory.c"
        "console_cmds.c"
        "telemetry.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_twai
        esp_partition
        esp_hw_support
        console
        esp_timer
)
