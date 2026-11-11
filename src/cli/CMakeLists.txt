add_executable(librecam main.cpp track_cmd.cpp)
target_link_libraries(librecam PRIVATE librecam::core librecam::track)
