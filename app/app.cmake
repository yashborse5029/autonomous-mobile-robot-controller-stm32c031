# Include from the top-level CMakeLists.txt:  include(app/app.cmake)
option(INVERSION_DEMO "Use a lock without priority inheritance" OFF)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/app.c
    ${CMAKE_CURRENT_LIST_DIR}/rtos_storage.c
    ${CMAKE_CURRENT_LIST_DIR}/../bus/src/os_bus.c)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../bus/inc)
if(INVERSION_DEMO)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE INVERSION_DEMO)
endif()
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../nav/nav_fsm.c ${CMAKE_CURRENT_LIST_DIR}/../nav/nav_safety.c ${CMAKE_CURRENT_LIST_DIR}/../nav/nav_recovery.c)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../nav)
