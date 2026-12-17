idf_component_register(
    SRCS "tasks.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES controller wifi nvs_flash
)
