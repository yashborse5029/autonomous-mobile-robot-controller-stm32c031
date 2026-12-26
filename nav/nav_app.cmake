# Task 5/6 build. TEST_HOOKS is OFF unless asked for: cmake --preset Release -DTEST_HOOKS=ON
option(TEST_HOOKS "UART test console and fault injection" OFF)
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
if(TEST_HOOKS)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/test_hooks.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE TEST_HOOKS)
endif()
