add_library(librecam_validate_lib STATIC solvers.cpp)
target_include_directories(librecam_validate_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_include_directories(librecam_validate_lib PRIVATE ${PROJECT_SOURCE_DIR}/src/core)
target_link_libraries(librecam_validate_lib PUBLIC librecam::core)

add_executable(librecam-validate main.cpp)
target_link_libraries(librecam-validate PRIVATE librecam_validate_lib)
