target_sources_ifdef(CONFIG_ZMK_ADAPTIVE_FEEDBACK_SHELL app PRIVATE adaptive_feedback_shell.c)

if(CONFIG_ZMK_ADAPTIVE_FEEDBACK_SHELL)
    set_property(
        SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/adaptive_feedback_shell.c"
        TARGET_DIRECTORY app
        APPEND PROPERTY COMPILE_OPTIONS -Os
    )
endif()
