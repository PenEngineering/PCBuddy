# This program source code file is part of PCBuddy, a fork of KiCad.
#
# This program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public License
# as published by the Free Software Foundation; either version 3
# of the License, or (at your option) any later version.

# Code that touches the board or schematic model (COMMIT, EDA_ITEM) cannot live in a shared
# library: the kifaces link common statically and its symbols are hidden.  It is a static
# library the kifaces link, so each editor has its own copy.

# MSVC must import nlohmann::json from kicommon, or the kifaces get it twice at link time
if( MSVC )
    add_compile_options( /FIjson_common.h )
endif()

add_library( pcbuddy_model STATIC
    core/proposal.cpp
    core/guideline_lookup.cpp
    core/datasheet_tools.cpp
    core/sourcing_tools.cpp
    core/web_tools.cpp
    core/digikey_tools.cpp
    editor/frame_dispatcher.cpp
    ui/model_picker.cpp
    ui/chat_view.cpp
    ui/mentions.cpp
)

set_target_properties( pcbuddy_model PROPERTIES POSITION_INDEPENDENT_CODE ON )

# The chat view feeds its page through a WebKit URI scheme on GTK (see chat_view.cpp)
if( UNIX AND NOT APPLE )
    find_package( PkgConfig REQUIRED )
    pkg_check_modules( WEBKIT2GTK REQUIRED IMPORTED_TARGET webkit2gtk-4.1 )
    target_link_libraries( pcbuddy_model PRIVATE PkgConfig::WEBKIT2GTK )
    target_compile_definitions( pcbuddy_model PRIVATE PCBUDDY_CHAT_SCHEME=1 )
endif()

# Knowledge files are found beside the binary once installed; this is the source tree fallback
target_compile_definitions( pcbuddy_model PRIVATE
    PCBUDDY_KNOWLEDGE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/knowledge" )

install( FILES prompts/system.md DESTINATION ${KICAD_DATA}/pcbuddy COMPONENT resources )

install( DIRECTORY knowledge DESTINATION ${KICAD_DATA}/pcbuddy
    COMPONENT resources FILES_MATCHING PATTERN "*.md" )

# Headers only: the library that provides the symbols is the kiface's own static common
target_include_directories( pcbuddy_model PUBLIC
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/include
    $<TARGET_PROPERTY:kicommon,INTERFACE_INCLUDE_DIRECTORIES>
)

# The agent loop knows no editor.  One copy is shared by the kifaces, so one agent can serve a project.
# PCB tools, rules and review: need BOARD, so they link into the kiface (and qa_pcbuddy), never into kipcbuddy
add_library( pcbuddy_pcb STATIC
    pcb/footprint_mover.cpp
    pcb/clearance_check.cpp
    pcb/rules_table.cpp
    pcb/net_roles.cpp
    pcb/track_builder.cpp
    pcb/finding_store.cpp
    pcb/rule_engine.cpp
    pcb/rules/geometry_rules.cpp
    pcb/rules/footprint_rules.cpp
    pcb/rules/plane_rules.cpp
    pcb/report.cpp
    ui/pcbuddy_panel.cpp
    ui/dialog_copper_sim.cpp
    ui/rf_sim_page.cpp
    ui/sim_overlay.cpp
    pcb/board_tools.cpp
    pcb/rules_edit_tools.cpp
    pcb/feature_tools.cpp
    pcb/footprint_gen.cpp
    pcb/library_tools.cpp
    pcb/view_tools.cpp
    pcb/zone_tools.cpp
    pcb/diff_pair_router.cpp
    pcb/net_router.cpp
    pcb/board_router.cpp
    pcb/length_tuner.cpp
    pcb/routing_tools.cpp
    pcb/output_tools.cpp
    pcb/pcb_tools.cpp
    pcb/pcb_review.cpp
    pcb/pcb_mentions.cpp
    pcb/findings_summary.cpp
    pcb/rules_prompt.cpp
    pcb/rules/register_first_set.cpp
    pcb/placement_tools.cpp
    pcb/review_tools.cpp
    pcb/copper_sim.cpp
    pcb/rf_sim.cpp
    pcb/heat_sim.cpp
    pcb/power_sim.cpp
    pcb/topo/lanes.cpp
    pcb/topo/draw_plan.cpp
    pcb/topo/ball_vias.cpp
    pcb/topo/pin_rows.cpp
    pcb/topo/roads.cpp
    pcb/topo/room_map.cpp
    pcb/topo/plan.cpp
    pcb/topo/sketch.cpp
    pcb/topo/topo_mesh.cpp
)
set_target_properties( pcbuddy_pcb PROPERTIES POSITION_INDEPENDENT_CODE ON )
target_compile_definitions( pcbuddy_pcb PRIVATE PCBNEW )
target_include_directories( pcbuddy_pcb PUBLIC
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/pcbnew
    ${CMAKE_SOURCE_DIR}/thirdparty/nlohmann_json
    $<TARGET_PROPERTY:kicommon,INTERFACE_INCLUDE_DIRECTORIES>
)
target_link_libraries( pcbuddy_pcb PUBLIC pcbuddy_model kipcbuddy eigen delaunator )

# Schematic tools: need SCHEMATIC, so they link into the eeschema kiface (and qa_pcbuddy_sch)
add_library( pcbuddy_sch STATIC
    sch/sch_review.cpp
    sch/sch_tools.cpp
    sch/sch_mentions.cpp
    sch/sch_edit_tools.cpp
    sch/sch_structure_tools.cpp
    sch/sch_library_tools.cpp
    sch/sch_part_tools.cpp
    sch/sch_view_tools.cpp
    sch/sch_sim_tools.cpp
    ui/sch_pcbuddy_panel.cpp
)
set_target_properties( pcbuddy_sch PROPERTIES POSITION_INDEPENDENT_CODE ON )
target_compile_definitions( pcbuddy_sch PRIVATE EESCHEMA )
target_include_directories( pcbuddy_sch PUBLIC
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/eeschema
    ${CMAKE_SOURCE_DIR}/thirdparty/nlohmann_json
    $<TARGET_PROPERTY:kicommon,INTERFACE_INCLUDE_DIRECTORIES>
)
target_link_libraries( pcbuddy_sch PUBLIC pcbuddy_model kipcbuddy )

add_library( kipcbuddy SHARED
    agent/agent.cpp
    agent/script_runner.cpp
    llm/llm_client.cpp
    core/pcbuddy_session.cpp
    core/mcp_client.cpp
)

set_target_properties( kipcbuddy PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    OUTPUT_NAME kipcbuddy
)

target_compile_definitions( kipcbuddy PRIVATE KIPCBUDDY_DLL=1 )

target_include_directories( kipcbuddy PUBLIC
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/include
)

target_link_libraries( kipcbuddy PUBLIC kicommon )

install( TARGETS kipcbuddy
    RUNTIME DESTINATION ${KICAD_LIB}
    LIBRARY DESTINATION ${KICAD_LIB}
    COMPONENT binary
)
