# This program source code file is part of PCBuddy, a fork of KiCad.
#
# This program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public License
# as published by the Free Software Foundation; either version 3
# of the License, or (at your option) any later version.

add_executable( qa_pcbuddy
    ${CMAKE_SOURCE_DIR}/qa/mocks/kicad/common_mocks.cpp
    test_module.cpp
    test_footprint_mover.cpp
    test_sse_parser.cpp
    test_agent.cpp
    test_gated_dispatcher.cpp
    test_chat_store.cpp
    test_provider_store.cpp
    test_clearance_check.cpp
    test_rules_table.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test_track_builder.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test_finding_store.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test_rules_geometry.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test_rules_footprint.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test_rules_plane.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test_report.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test_routing_tools.cpp
    test_findings_summary.cpp
    test_guideline_lookup.cpp
    test_datasheet_tools.cpp
    test_web_tools.cpp
    test_digikey_tools.cpp
    test_proposal.cpp
    test_pcb_tools.cpp
    test_feature_tools.cpp
    test_placement_tools.cpp
    test_rules_edit_tools.cpp
    test_diff_pair_router.cpp
    test_net_router.cpp
    test_footprint_gen.cpp
    test_library_tools.cpp
    test_output_tools.cpp
    test_view_tools.cpp
    test_zone_tools.cpp
    test_copper_sim.cpp
    test_rf_sim.cpp
    test_heat_sim.cpp
    test_power_sim.cpp
    test_topo_mesh.cpp
    test_topo_lanes.cpp
    test_topo_plan.cpp
    test_pcb_review.cpp
    test_routing_acceptance.cpp
    test_routing_lab.cpp
    test_agent_lab.cpp
    test_pcbuddy_session.cpp
    test_mentions.cpp
    test_mcp_client.cpp
)

target_compile_definitions( qa_pcbuddy PRIVATE PCBNEW )

add_dependencies( qa_pcbuddy pcbnew )

target_include_directories( qa_pcbuddy PRIVATE
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/common
    ${CMAKE_SOURCE_DIR}/pcbnew
    ${CMAKE_SOURCE_DIR}/pcbnew/router
    ${CMAKE_SOURCE_DIR}/qa/qa_utils
    ${CMAKE_SOURCE_DIR}/qa/mocks/include
    ${CMAKE_SOURCE_DIR}/thirdparty/nlohmann_json
)

target_link_libraries( qa_pcbuddy
    kipcbuddy
    pcbuddy_pcb
    pcbuddy_model
    qa_pcbnew_utils
    pcbnew_kiface_objects
    3d-viewer
    connectivity
    pcbcommon
    pnsrouter
    gal
    common
    gal
    qa_utils
    dxflib_qcad
    tinyspline_lib
    nanosvg
    planegcs
    markdown_lib
    ${PCBNEW_IO_LIBRARIES}
    ${wxWidgets_LIBRARIES}
    Boost::headers
    Boost::unit_test_framework
    ${PCBNEW_EXTRA_LIBS}
)

if( NOT KICAD_BUILD_QA_TESTS )
    set_target_properties( qa_pcbuddy PROPERTIES EXCLUDE_FROM_ALL TRUE )
endif()


# Schematic tools: a second binary, since the eeschema kiface objects and the pcbnew ones each carry
# their own copy of common's symbols and cannot link into one executable
add_executable( qa_pcbuddy_sch
    ${CMAKE_SOURCE_DIR}/qa/mocks/kicad/common_mocks.cpp
    test_module_sch.cpp
    test_sch_review.cpp
    test_sch_tools.cpp
    test_sch_edit_tools.cpp
    test_sch_structure_tools.cpp
    test_sch_library_tools.cpp
    test_agent_lab_sch.cpp
    test_sourcing_tools.cpp
)

target_compile_definitions( qa_pcbuddy_sch PRIVATE EESCHEMA )

add_dependencies( qa_pcbuddy_sch eeschema )

target_include_directories( qa_pcbuddy_sch BEFORE PRIVATE
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/pcbnew
    ${CMAKE_SOURCE_DIR}/common
    ${CMAKE_SOURCE_DIR}/eeschema
    ${CMAKE_SOURCE_DIR}/qa/qa_utils
    ${CMAKE_SOURCE_DIR}/qa/schematic_utils
    ${CMAKE_SOURCE_DIR}/qa/mocks/include
    ${CMAKE_SOURCE_DIR}/thirdparty/nlohmann_json
)

target_link_libraries( qa_pcbuddy_sch
    kipcbuddy
    pcbuddy_sch
    pcbuddy_model
    eeschema_kiface_objects
    common
    kicommon
    pads_common
    kimath
    qa_utils
    qa_schematic_utils
    markdown_lib
    ${GDI_PLUS_LIBRARIES}
    ${wxWidgets_LIBRARIES}
    Boost::headers
    Boost::unit_test_framework
)

if( NOT KICAD_BUILD_QA_TESTS )
    set_target_properties( qa_pcbuddy_sch PROPERTIES EXCLUDE_FROM_ALL TRUE )
endif()
