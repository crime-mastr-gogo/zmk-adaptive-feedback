add_subdirectory(shell)
add_subdirectory(behaviors)
target_sources_ifdef(CONFIG_ZMK_ADAPTIVE_FEEDBACK app PRIVATE adaptive_feedback.c)

if(CONFIG_ZMK_ADAPTIVE_FEEDBACK)
    set_property(
        SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/adaptive_feedback.c"
        TARGET_DIRECTORY app
        APPEND PROPERTY COMPILE_OPTIONS -Os
    )
endif()
