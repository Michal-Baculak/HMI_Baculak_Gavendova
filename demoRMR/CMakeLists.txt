add_subdirectory(navigation)

add_executable(demoRMR
    main.cpp
    parameters.h
    mainwindow.cpp
    mainwindow.h
    mainwindow.ui
    robot.cpp
    robot.h
    navigation_log.h navigation_log.cpp
    controller.hpp
    controller.cpp
    gesture.hpp
    gesture.cpp
    navigation_worker.h
    navigation_worker.cpp
    lidar_view.h
    lidar_view.cpp
    velocity_joystick.h
    velocity_joystick.cpp
    planning_worker.h planning_worker.cpp
    theme.h theme.cpp
    connectionwindow.h connectionwindow.cpp
    camerawindow.h camerawindow.cpp
    camera_path.h camera_path.cpp
    gesturecontrolview.h gesturecontrolview.cpp
)

target_include_directories(demoRMR PRIVATE
    "${PROJECT_SOURCE_DIR}/librobot"
    "${PROJECT_SOURCE_DIR}/amcl/include"
)

target_link_libraries(demoRMR PRIVATE
    demoRMR_build_options
    navigation_layers
    librobot
    Qt${QT_VERSION_MAJOR}::Core
    Qt${QT_VERSION_MAJOR}::Gui
    Qt${QT_VERSION_MAJOR}::Widgets
)

target_compile_definitions(demoRMR PRIVATE NAVIGATION_LOG_ROOT="${PROJECT_SOURCE_DIR}/log")

if(NOT DISABLE_AMCL)
    target_link_libraries(demoRMR PRIVATE amcl)
endif()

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
                "$<TARGET_FILE_DIR:demoRMR>"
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

option(DEMORMR_BUILD_TESTS "Build live lidar integration tests" OFF)
if(DEMORMR_BUILD_TESTS)
    enable_testing()
    get_target_property(frontend_test_sources demoRMR SOURCES)
    list(REMOVE_ITEM frontend_test_sources main.cpp)
    add_executable(frontend_integration_tests tests/frontend_integration_tests.cpp ${frontend_test_sources})
    target_include_directories(frontend_integration_tests PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}" "$<TARGET_PROPERTY:demoRMR,INCLUDE_DIRECTORIES>")
    target_link_libraries(frontend_integration_tests PRIVATE "$<TARGET_PROPERTY:demoRMR,LINK_LIBRARIES>")
    target_compile_definitions(frontend_integration_tests PRIVATE NAVIGATION_LOG_ROOT="${CMAKE_CURRENT_BINARY_DIR}/test-logs")
    set_target_properties(frontend_integration_tests PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
    add_test(NAME frontend_integration COMMAND frontend_integration_tests "${CMAKE_CURRENT_BINARY_DIR}/frontend-preview")
    set_tests_properties(frontend_integration PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
    add_executable(robot_snapshot_tests tests/robot_snapshot_tests.cpp
        robot.h robot.cpp controller.cpp gesture.cpp navigation_log.cpp
        navigation_worker.h navigation_worker.cpp planning_worker.h planning_worker.cpp)
    get_target_property(robot_test_includes demoRMR INCLUDE_DIRECTORIES)
    get_target_property(robot_test_libraries demoRMR LINK_LIBRARIES)
    target_include_directories(robot_snapshot_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" ${robot_test_includes})
    target_link_libraries(robot_snapshot_tests PRIVATE ${robot_test_libraries})
    target_compile_definitions(robot_snapshot_tests PRIVATE NAVIGATION_LOG_ROOT="${CMAKE_CURRENT_BINARY_DIR}/test-logs")
    add_test(NAME robot_snapshot_concurrency COMMAND robot_snapshot_tests)
    add_executable(navigation_log_tests tests/navigation_log_tests.cpp navigation_log.cpp)
    target_include_directories(navigation_log_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    target_compile_definitions(navigation_log_tests PRIVATE NAVIGATION_LOG_ROOT="${CMAKE_CURRENT_BINARY_DIR}/test-logs")
    target_link_libraries(navigation_log_tests PRIVATE demoRMR_build_options Qt${QT_VERSION_MAJOR}::Core)
    add_test(NAME navigation_debug_log COMMAND navigation_log_tests)
    add_executable(live_lidar_tests
        theme.h theme.cpp
        tests/live_lidar_tests.cpp
        navigation_worker.h navigation_worker.cpp
        lidar_view.h lidar_view.cpp
        velocity_joystick.h velocity_joystick.cpp
        planning_worker.h planning_worker.cpp
    )
    target_include_directories(live_lidar_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(live_lidar_tests PRIVATE navigation_layers librobot
        Qt${QT_VERSION_MAJOR}::Widgets)
    add_test(NAME live_lidar_integration COMMAND live_lidar_tests)
    set_tests_properties(live_lidar_integration PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
endif()
