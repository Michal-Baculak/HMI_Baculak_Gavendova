# Bez WIN32 flagu: aplikacia ma konzolu, takze std::cout (napr. vystup z AMCL)
# je vidno.
add_executable(demoRMR
    main.cpp
    balldetector.cpp
    balldetector.h
    geometry.h
    mainwindow.cpp
    mainwindow.h
    mapgrid.cpp
    mapgrid.h
    mapview.cpp
    mapview.h
    mission.cpp
    mission.h
    missioncontroller.cpp
    missioncontroller.h
    outcomeoverlay.cpp
    outcomeoverlay.h
    recording.cpp
    recording.h
    replaypage.cpp
    replaypage.h
    resources.qrc
    robot.cpp
    robot.h
    scan.cpp
    scan.h
    sensorview.cpp
    sensorview.h
    theme.cpp
    theme.h
)

target_include_directories(demoRMR PRIVATE
    "${PROJECT_SOURCE_DIR}/librobot"
    "${PROJECT_SOURCE_DIR}/amcl/include"
)

target_link_libraries(demoRMR PRIVATE
    demoRMR_build_options
    librobot
    Qt${QT_VERSION_MAJOR}::Core
    Qt${QT_VERSION_MAJOR}::Gui
    Qt${QT_VERSION_MAJOR}::Widgets
)

if(NOT DISABLE_AMCL)
    target_link_libraries(demoRMR PRIVATE amcl)
endif()

# Development mode shows the manual drive pad (and arrow-key driving).
# AUTO = on in Debug builds, off in Release ("production") builds.
set(HMI_DEV_MODE "AUTO" CACHE STRING "Manual drive controls: AUTO (Debug only), ON or OFF")
set_property(CACHE HMI_DEV_MODE PROPERTY STRINGS AUTO ON OFF)
if(HMI_DEV_MODE STREQUAL "AUTO")
    target_compile_definitions(demoRMR PRIVATE $<$<CONFIG:Debug>:HMI_DEV_MODE>)
elseif(HMI_DEV_MODE)
    target_compile_definitions(demoRMR PRIVATE HMI_DEV_MODE)
endif()

# Bundled maps for the map selection screen (bin/maps): the lab map and the
# simulator world (generated from priestor.txt by maps/priestor_to_map.py).
add_custom_command(TARGET demoRMR POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E make_directory "$<TARGET_FILE_DIR:demoRMR>/maps"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/mapa.txt"
        "${CMAKE_CURRENT_SOURCE_DIR}/maps/simulator.txt"
        "$<TARGET_FILE_DIR:demoRMR>/maps"
    VERBATIM
)

if(NOT DISABLE_OPENCV)
    target_link_libraries(demoRMR PRIVATE demoRMR_opencv)
endif()

if(NOT DISABLE_JOYSTICK)
    target_link_libraries(demoRMR PRIVATE QJoysticks)
endif()

if(WIN32)
    target_link_libraries(demoRMR PRIVATE ws2_32 winmm)

    if(NOT DISABLE_AMCL)
        add_custom_command(TARGET demoRMR POST_BUILD
            COMMAND "${CMAKE_COMMAND}" -E copy_if_different
                "$<TARGET_FILE:amcl>"
                "$<TARGET_FILE_DIR:demoRMR>/amcl.dll"
            VERBATIM
        )
    endif()

    if(TARGET QJoysticks_SDL2)
        add_custom_command(TARGET demoRMR POST_BUILD
            COMMAND "${CMAKE_COMMAND}" -E copy_if_different
                "$<TARGET_FILE:QJoysticks_SDL2>"
                "$<TARGET_FILE_DIR:demoRMR>"
            VERBATIM
        )
    endif()
endif()

set_target_properties(demoRMR PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)

install(TARGETS demoRMR RUNTIME DESTINATION bin)
