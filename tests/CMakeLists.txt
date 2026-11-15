find_package(Catch2 3 CONFIG REQUIRED)

add_executable(librecam_tests
  core/cache_test.cpp
  export/alembic_test.cpp
  export/dcc_test.cpp
  export/exporter_test.cpp
  fuzz/loaders_fuzz_test.cpp
  stress/long_shot_test.cpp
  export/json_csv_test.cpp
  export/lens_export_test.cpp
  export/nuke_test.cpp
  export/s15_dump_test.cpp
  export/usd_test.cpp
  core/graph_test.cpp
  core/nodes_test.cpp
  core/camera_model_test.cpp
  core/constraints_test.cpp
  core/covariance_test.cpp
  core/solver_perf_test.cpp
  core/filmback_test.cpp
  core/degenerate_test.cpp
  core/focal_init_test.cpp
  core/global_sfm_test.cpp
  core/gravity_test.cpp
  core/gauge_test.cpp
  core/geometry_test.cpp
  core/identifiability_test.cpp
  core/image_source_test.cpp
  core/lens_anamorphic_test.cpp
  core/lens_breathing_test.cpp
  core/lens_brown_test.cpp
  core/lens_division_test.cpp
  core/lens_warp_test.cpp
  core/metadata_test.cpp
  core/nonrigid_test.cpp
  core/lens_bundle_test.cpp
  core/lens_stage_test.cpp
  core/lens_fisheye_test.cpp
  core/lens_inverse_test.cpp
  core/lens_model_test.cpp
  core/lens_profile_test.cpp
  core/lens_tilt_test.cpp
  core/loss_test.cpp
  core/metrics_test.cpp
  core/model_select_test.cpp
  core/param_state_test.cpp
  core/pipeline_test.cpp
  core/colour_config_test.cpp
  core/prior_test.cpp
  core/proxy_test.cpp
  core/rig_test.cpp
  core/prior_resolve_test.cpp
  core/problem_test.cpp
  core/project_test.cpp
  core/residuals_test.cpp
  core/rolling_shutter_test.cpp
  core/solve_log_test.cpp
  core/nodal_test.cpp
  core/object_group_test.cpp
  core/path_edit_test.cpp
  core/photometric_test.cpp
  core/photometric_eval_test.cpp
  core/path_filter_test.cpp
  core/path_prior_test.cpp
  core/reference_stills_test.cpp
  core/sfm_test.cpp
  core/solve_profile_test.cpp
  core/solver_test.cpp
  core/surface_test.cpp
  calib/grid_calib_test.cpp
  calib/pool_test.cpp
  core/alignment_test.cpp
  core/bad_tracks_test.cpp
  core/calib_profile_test.cpp
  core/database_test.cpp
  core/line_constraint_test.cpp
  core/squeeze_test.cpp
  core/staging_test.cpp
  core/track_export_test.cpp
  core/tracker_test.cpp
  core/two_view_test.cpp
  core/stmap_test.cpp
  core/version_test.cpp
  core/zoom_test.cpp
  validate/solvers_test.cpp
  track/autotrack_test.cpp
  track/driver_test.cpp
  track/klt_test.cpp
  track/error_gate_test.cpp
  track/modes_test.cpp
  track/quality_test.cpp
  track/profile_test.cpp
  track/template_update_test.cpp
  track/zncc_test.cpp
  gpu/device_test.cpp
  gpu/zncc_parity_test.cpp
  gpu/klt_parity_test.cpp
  ofx/render_test.cpp
  ofx/plugin_test.cpp
  gpu/warp_parity_test.cpp
  gpu/scheduler_test.cpp
)
target_include_directories(librecam_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${PROJECT_SOURCE_DIR}/src/core)
target_link_libraries(librecam_tests PRIVATE librecam::core librecam::calib librecam::track librecam::exporters librecam::gpu librecam_ofx_layer librecam_validate_lib Catch2::Catch2WithMain)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_directories(librecam_tests PRIVATE ${CMAKE_BINARY_DIR}/vcpkg_installed/x64-linux/debug/lib)
endif()

target_compile_definitions(librecam_tests PRIVATE LIBRECAM_SOURCE_DIR="${PROJECT_SOURCE_DIR}")

# The Qt-free logic of the desktop application (src/app) is tested here without Qt.
if(LIBRECAM_BUILD_GUI)
  target_sources(librecam_tests PRIVATE
    app/alignment_tools_test.cpp
    app/autotrack_panel_test.cpp
    app/camera_panel_test.cpp
    app/command_registry_test.cpp
    app/curve_editor_test.cpp
    app/display_transform_test.cpp
    app/view_transform_test.cpp
    app/db_browser_test.cpp
    app/deviation_browser_test.cpp
    app/export_action_test.cpp
    app/graph_editor_test.cpp
    app/health_panel_test.cpp
    app/rig_panel_test.cpp
    app/s11_parity_test.cpp
    app/session_test.cpp
    app/stabilise_panel_test.cpp
    app/tracking_bridge_test.cpp
    app/wizard_test.cpp
    app/job_system_test.cpp
    app/key_edit_test.cpp
    app/lens_panel_test.cpp
    app/lens_curves_test.cpp
    app/node_plugin_host_test.cpp
    app/overlay_test.cpp
    app/pane_manager_test.cpp
    app/path_tools_test.cpp
    app/pattern_viewer_test.cpp
    app/playback_test.cpp
    app/frame_store_test.cpp
    app/project_actions_test.cpp
    app/properties_test.cpp
    app/proxy_panel_test.cpp
    app/range_gating_test.cpp
    app/solve_actions_test.cpp
    app/theme_test.cpp
    app/timeline_test.cpp
    app/track_actions_test.cpp
    app/track_health_test.cpp
    app/tracker_list_test.cpp
    app/tracker_tool_test.cpp
    app/uncertainty_overlay_test.cpp
    app/undo_test.cpp
    app/view3d_test.cpp
    app/preview_test.cpp
    app/viewer_test.cpp
    app/workspaces_test.cpp
  )
  target_link_libraries(librecam_tests PRIVATE
    librecam::jobs librecam::panes librecam::theme librecam::viewer librecam::timeline librecam::model librecam::overlays librecam::props librecam::tracking librecam::playback librecam::commands librecam::project librecam::camera librecam::solve librecam::qa librecam::curves librecam::view3d librecam::graph librecam::lens librecam::python_host librecam::session)
endif()

include(Catch)
# Catch tags become CTest labels; tests tagged [slow] are excluded by the default test presets.
catch_discover_tests(librecam_tests ADD_TAGS_AS_LABELS)
