# Task 5 build. Use INSTEAD OF include(app/app.cmake) in the top CMakeLists.txt.
option(NAV_TEST_HOOKS "Serial fault injection and simulated encoders" ON)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/nav_app.c
    ${CMAKE_CURRENT_LIST_DIR}/nav_storage.c
    ${CMAKE_CURRENT_LIST_DIR}/nav_fsm.c
    ${CMAKE_CURRENT_LIST_DIR}/nav_safety.c
    ${CMAKE_CURRENT_LIST_DIR}/nav_recovery.c
    ${CMAKE_CURRENT_LIST_DIR}/nav_monitor.c)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../app)
if(NAV_TEST_HOOKS)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE NAV_TEST_HOOKS)
endif()
