add_executable(librecam main.cpp track_cmd.cpp batch_cmd.cpp pipeline_cmd.cpp)
target_link_libraries(librecam PRIVATE librecam::core librecam::track librecam::batch librecam::gpu)

install(TARGETS librecam RUNTIME DESTINATION bin)
if(NOT WIN32)
  set_target_properties(librecam PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
endif()
