find_package(Qt6 6.5 QUIET COMPONENTS Test)
find_package(Python3 QUIET COMPONENTS Interpreter)

if(NOT Qt6Test_FOUND)
    message(STATUS "Qt6::Test not found -- skipping tests")
    return()
endif()
if(NOT Python3_Interpreter_FOUND)
    message(STATUS "python3 not found -- skipping tests (needed to generate STL fixtures)")
    return()
endif()

# Generate the STL fixtures at configure time so the test binary always has
# matching data and nothing needs to be committed or downloaded.
set(SUSPKIN_TEST_DATA_DIR "${CMAKE_CURRENT_BINARY_DIR}/data")
foreach(_gen make_test_stl make_test_xlsx)
    execute_process(
        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/../tools/${_gen}.py"
                "${SUSPKIN_TEST_DATA_DIR}"
        RESULT_VARIABLE _gen_result
        OUTPUT_VARIABLE _gen_output
        ERROR_VARIABLE _gen_output)
    if(NOT _gen_result EQUAL 0)
        message(FATAL_ERROR "${_gen} fixture generation failed:\n${_gen_output}")
    endif()
    # A new fixture added to a generator reconfigures, and so is written, rather
    # than the test looking for a file the last configure never made.
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/../tools/${_gen}.py")
endforeach()
message(STATUS "Test fixtures generated in ${SUSPKIN_TEST_DATA_DIR}")

qt_add_executable(test_stl_reader test_stl_reader.cpp)
target_link_libraries(test_stl_reader PRIVATE suspkin_core Qt6::Test)
target_compile_definitions(test_stl_reader PRIVATE
    SUSPKIN_TEST_DATA_DIR="${SUSPKIN_TEST_DATA_DIR}")

add_test(NAME stl_reader COMMAND test_stl_reader)

qt_add_executable(test_xlsx_hardpoints test_xlsx_hardpoints.cpp)
target_link_libraries(test_xlsx_hardpoints PRIVATE suspkin_core Qt6::Test)
target_compile_definitions(test_xlsx_hardpoints PRIVATE
    SUSPKIN_TEST_DATA_DIR="${SUSPKIN_TEST_DATA_DIR}")
add_test(NAME xlsx_hardpoints COMMAND test_xlsx_hardpoints)

qt_add_executable(test_hardpoint_mirror test_hardpoint_mirror.cpp)
target_link_libraries(test_hardpoint_mirror PRIVATE suspkin_core Qt6::Test)
add_test(NAME hardpoint_mirror COMMAND test_hardpoint_mirror)

qt_add_executable(test_wheels test_wheels.cpp)
target_link_libraries(test_wheels PRIVATE suspkin_core Qt6::Test)
add_test(NAME wheels COMMAND test_wheels)

# The window used to hold the solve inside itself, where it could only be
# reached through a QMainWindow. It is core now, so posing a car is checked the
# same way every measure under it is.
# Clearances between members and to the chassis over a travel: segment
# geometry over a few tables, so no window is needed.
qt_add_executable(test_collision test_collision.cpp)
target_link_libraries(test_collision PRIVATE suspkin_core Qt6::Test)
add_test(NAME collision COMMAND test_collision)

# Which ends of the travel a posed export writes, and that what it writes
# reads back as the solved car.
qt_add_executable(test_pose_export test_pose_export.cpp)
target_link_libraries(test_pose_export PRIVATE suspkin_core Qt6::Test)
add_test(NAME pose_export COMMAND test_pose_export)

qt_add_executable(test_simulation test_simulation.cpp)
target_link_libraries(test_simulation PRIVATE suspkin_core Qt6::Test)
add_test(NAME simulation COMMAND test_simulation)

qt_add_executable(test_edit_history test_edit_history.cpp)
target_link_libraries(test_edit_history PRIVATE suspkin_core Qt6::Test)
add_test(NAME edit_history COMMAND test_edit_history)

qt_add_executable(test_hardpoint_config test_hardpoint_config.cpp)
target_link_libraries(test_hardpoint_config PRIVATE suspkin_core Qt6::Test)
add_test(NAME hardpoint_config COMMAND test_hardpoint_config)

# The table model is application code, but it holds no widgets -- it is a
# QAbstractTableModel over the core types -- so the store and its validation
# boundary are testable the same way everything under it is.
qt_add_executable(test_hardpoint_model
    test_hardpoint_model.cpp
    ../src/app/HardpointModel.cpp)
target_link_libraries(test_hardpoint_model PRIVATE suspkin_core Qt6::Test)
target_include_directories(test_hardpoint_model PRIVATE ../src)
add_test(NAME hardpoint_model COMMAND test_hardpoint_model)

# The template editor: its draft, its tabs and the dialog, over the same model
# and delegates the hardpoint dock uses. Widgets, so offscreen.
qt_add_executable(test_template_editor
    test_template_editor.cpp
    ../src/app/TemplateDraft.cpp
    ../src/app/TemplateEditorDialog.cpp
    ../src/app/TemplatePartsTab.cpp
    ../src/app/TemplatePointsTab.cpp
    ../src/app/TemplateSettingsTab.cpp
    ../src/app/TemplateGraphicsTab.cpp
    ../src/app/PartDialogs.cpp
    ../src/app/HardpointDelegates.cpp
    ../src/app/ExpressionSpinBox.cpp
    ../src/app/HardpointModel.cpp)
target_link_libraries(test_template_editor PRIVATE suspkin_core Qt6::Widgets Qt6::Test)
target_include_directories(test_template_editor PRIVATE ../src)
add_test(NAME template_editor COMMAND test_template_editor)
set_tests_properties(template_editor PROPERTIES ENVIRONMENT QT_QPA_PLATFORM=offscreen)

# The dialogs that design points -- Generate, Rocker, Pushrod and Damper -- for
# what their own fields do. The plans behind them are the core's, tested there.
qt_add_executable(test_design_dialogs
    test_design_dialogs.cpp
    ../src/app/GenerateDialog.cpp
    ../src/app/PushrodDialog.cpp
    ../src/app/RockerDialog.cpp
    ../src/app/RockerSketch.cpp
    ../src/app/HardpointDelegates.cpp
    ../src/app/ExpressionSpinBox.cpp
    ../src/app/HardpointModel.cpp)
target_link_libraries(test_design_dialogs PRIVATE suspkin_core Qt6::Widgets Qt6::Test)
target_include_directories(test_design_dialogs PRIVATE ../src)
add_test(NAME design_dialogs COMMAND test_design_dialogs)
set_tests_properties(design_dialogs PROPERTIES ENVIRONMENT QT_QPA_PLATFORM=offscreen)

# The session layer: the live state a project is unfolded into, with no widget
# in it. The model is compiled in beside it because a document owns one. The
# wait cursor is QtGui's, so the platform is offscreen like the icons'.
qt_add_executable(test_session
    test_session.cpp
    ../src/app/session/ProjectSession.cpp
    ../src/app/session/ChassisDocument.cpp
    ../src/app/session/HardpointDocument.cpp
    ../src/app/session/LinkageDocument.cpp
    ../src/app/session/SimulationRunner.cpp
    ../src/app/session/WheelsDocument.cpp
    ../src/app/HardpointModel.cpp)
target_link_libraries(test_session PRIVATE suspkin_core Qt6::Test)
target_include_directories(test_session PRIVATE ../src)
target_compile_definitions(test_session PRIVATE
    SUSPKIN_TEST_DATA_DIR="${SUSPKIN_TEST_DATA_DIR}")
add_test(NAME session COMMAND test_session)
set_tests_properties(session PROPERTIES ENVIRONMENT QT_QPA_PLATFORM=offscreen)

# The icons are application code too, but they need a palette and QtSvg, not a
# window. The test embeds the same SUSPKIN_ICONS list the application does,
# which is what ties that list to the table in Icons.cpp. Offscreen, so it never
# opens anything on a developer's desktop -- and so a build chroot with no
# display can run it at all.
qt_add_executable(test_icons
    test_icons.cpp
    ../src/app/Icons.cpp)
target_link_libraries(test_icons PRIVATE Qt6::Gui Qt6::Svg Qt6::Test)
target_include_directories(test_icons PRIVATE ../src)
qt_add_resources(test_icons "icons"
    PREFIX "/icons"
    BASE "${SUSPKIN_ICONS_DIR}"
    FILES ${SUSPKIN_ICONS})
target_compile_definitions(test_icons PRIVATE
    SUSPKIN_ICONS_DIR="${SUSPKIN_ICONS_DIR}")
add_test(NAME icons COMMAND test_icons)
set_tests_properties(icons PROPERTIES ENVIRONMENT QT_QPA_PLATFORM=offscreen)

# The licence texts, read out of the binary exactly as the dialog reads them:
# the same three qt_add_resources calls as in the top-level CMakeLists, so what
# this test walks is what the application ships. A licence missing here means a
# licence missing from every copy handed out.
qt_add_executable(test_licenses
    test_licenses.cpp
    ../src/app/LicensesDialog.cpp)
target_link_libraries(test_licenses PRIVATE Qt6::Widgets Qt6::Test)
target_include_directories(test_licenses PRIVATE ../src)
qt_add_resources(test_licenses "license_own"
    PREFIX "/licenses"
    BASE "${CMAKE_SOURCE_DIR}"
    FILES "${CMAKE_SOURCE_DIR}/LICENSE")
qt_add_resources(test_licenses "license_texts"
    PREFIX "/licenses"
    BASE "${CMAKE_SOURCE_DIR}/licenses"
    FILES
        "${CMAKE_SOURCE_DIR}/licenses/THIRD-PARTY-NOTICES.md"
        "${CMAKE_SOURCE_DIR}/licenses/LGPL-3.0.txt"
        "${CMAKE_SOURCE_DIR}/licenses/LGPL-2.1.txt"
        "${CMAKE_SOURCE_DIR}/licenses/OCCT-exception.txt"
        "${CMAKE_SOURCE_DIR}/licenses/qt-third-party.txt"
        "${CMAKE_SOURCE_DIR}/licenses/zlib.txt"
        "${CMAKE_SOURCE_DIR}/licenses/mesa-llvmpipe.txt")
qt_add_resources(test_licenses "license_icons"
    PREFIX "/licenses"
    BASE "${SUSPKIN_ICONS_DIR}"
    FILES "${SUSPKIN_ICONS_DIR}/LICENSE-tabler.txt")
add_test(NAME licenses COMMAND test_licenses)
set_tests_properties(licenses PROPERTIES ENVIRONMENT QT_QPA_PLATFORM=offscreen)

# Real docks in a real main window, because what it tests is how Qt reports a
# dock tabbed behind another -- which no mock would say anything true about.
qt_add_executable(test_panel_action
    test_panel_action.cpp
    ../src/app/PanelAction.cpp)
target_link_libraries(test_panel_action PRIVATE Qt6::Widgets Qt6::Test)
target_include_directories(test_panel_action PRIVATE ../src)
add_test(NAME panel_action COMMAND test_panel_action)
set_tests_properties(panel_action PROPERTIES ENVIRONMENT QT_QPA_PLATFORM=offscreen)

# Putting a floating panel back: a drag on its native title bar, ended by the
# release Qt synthesises on Windows, and a double-click. Offscreen gives
# floating docks a native frame, as Windows does, so this is the path a Windows
# title bar takes -- which on Linux itself never happens.
qt_add_executable(test_dock_redock
    test_dock_redock.cpp
    ../src/app/DockDragEnd.cpp)
target_link_libraries(test_dock_redock PRIVATE Qt6::Widgets Qt6::Test)
target_include_directories(test_dock_redock PRIVATE ../src)
add_test(NAME dock_redock COMMAND test_dock_redock)
set_tests_properties(dock_redock PROPERTIES ENVIRONMENT QT_QPA_PLATFORM=offscreen)

# The commands are application code, but a QAction needs a palette and an
# icon, not a window -- so what each command says about itself and the one place
# that decides which of them can be used are both checkable offscreen. The docks
# are real, because the panel toggles are built against them.
# The layer features register their commands into. No window and no features
# here -- what is checked is the registry itself and the ribbon it describes,
# which is what every feature depends on behaving the same way.
qt_add_executable(test_commands
    test_commands.cpp
    ../src/app/framework/CommandRegistry.cpp
    ../src/app/framework/RibbonPages.cpp
    ../src/app/Icons.cpp
    ../src/app/Ribbon.cpp)
target_link_libraries(test_commands PRIVATE
    suspkin_core Qt6::Widgets Qt6::Svg Qt6::Test)
target_include_directories(test_commands PRIVATE ../src)
qt_add_resources(test_commands "commands_icons"
    PREFIX "/icons"
    BASE "${SUSPKIN_ICONS_DIR}"
    FILES ${SUSPKIN_ICONS})
add_test(NAME commands COMMAND test_commands)
set_tests_properties(commands PROPERTIES ENVIRONMENT QT_QPA_PLATFORM=offscreen)

qt_add_executable(test_linkage test_linkage.cpp)
target_link_libraries(test_linkage PRIVATE suspkin_core Qt6::Test)
add_test(NAME linkage COMMAND test_linkage)

qt_add_executable(test_kinematics test_kinematics.cpp)
target_link_libraries(test_kinematics PRIVATE suspkin_core Qt6::Test)
add_test(NAME kinematics COMMAND test_kinematics)

# The closed-form corner solve as it was, kept as the reference the solve built
# from the configuration is held to.
qt_add_executable(test_graph_solver test_graph_solver.cpp support/ReferenceCorner.cpp)
target_include_directories(test_graph_solver PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(test_graph_solver PRIVATE suspkin_core Qt6::Test)
add_test(NAME graph_solver COMMAND test_graph_solver)

qt_add_executable(test_hardpoint_generator test_hardpoint_generator.cpp)
target_link_libraries(test_hardpoint_generator PRIVATE suspkin_core Qt6::Test)
add_test(NAME hardpoint_generator COMMAND test_hardpoint_generator)

qt_add_executable(test_mesh_query test_mesh_query.cpp)
target_link_libraries(test_mesh_query PRIVATE suspkin_core Qt6::Test)
add_test(NAME mesh_query COMMAND test_mesh_query)

qt_add_executable(test_rocker_design test_rocker_design.cpp)
target_link_libraries(test_rocker_design PRIVATE suspkin_core Qt6::Test)
add_test(NAME rocker_design COMMAND test_rocker_design)

qt_add_executable(test_pushrod_design test_pushrod_design.cpp)
target_link_libraries(test_pushrod_design PRIVATE suspkin_core Qt6::Test)
add_test(NAME pushrod_design COMMAND test_pushrod_design)

qt_add_executable(test_project test_project.cpp)
target_link_libraries(test_project PRIVATE suspkin_core Qt6::Test)
add_test(NAME project COMMAND test_project)

qt_add_executable(test_camera test_camera.cpp)
target_link_libraries(test_camera PRIVATE suspkin_core Qt6::Test)
add_test(NAME camera COMMAND test_camera)

# The arrows a selected hardpoint is dragged by. Screen geometry over the
# camera, so what a drag comes to in millimetres is checked here rather than by
# somebody dragging a point across a window.
qt_add_executable(test_move_gizmo test_move_gizmo.cpp)
target_link_libraries(test_move_gizmo PRIVATE suspkin_core Qt6::Test)
add_test(NAME move_gizmo COMMAND test_move_gizmo)

# The viewport's half of moving a point: that an arrow takes the press instead
# of orbiting, that a drag reports how far it went rather than where to, and
# that a posed mechanism offers neither. The widget is never shown -- the events
# go in by hand and nothing paints -- so it needs no graphics context, only the
# offscreen platform a QWidget always wants.
qt_add_executable(test_viewport_editing
    test_viewport_editing.cpp
    ../src/render/ViewportWidget.cpp
    ../src/render/GpuMesh.cpp
    ../src/render/GpuPoints.cpp
    ../src/render/GpuLines.cpp
    ../src/render/NavGizmo.cpp
    ../src/render/ModeSelector.cpp)
target_link_libraries(test_viewport_editing PRIVATE
    suspkin_core Qt6::Widgets Qt6::OpenGLWidgets Qt6::Test)
target_include_directories(test_viewport_editing PRIVATE ../src)
add_test(NAME viewport_editing COMMAND test_viewport_editing)
set_tests_properties(viewport_editing PROPERTIES ENVIRONMENT QT_QPA_PLATFORM=offscreen)

# Arithmetic in a coordinate field, including what a field half-typed must not
# be read as.
qt_add_executable(test_expression test_expression.cpp)
target_link_libraries(test_expression PRIVATE suspkin_core Qt6::Test)
add_test(NAME expression COMMAND test_expression)

qt_add_executable(test_update test_update.cpp)
target_link_libraries(test_update PRIVATE suspkin_core Qt6::Test)
add_test(NAME update COMMAND test_update)

# STEP fixtures are committed rather than generated: producing one needs Open
# CASCADE, which not every build has.
if(SUSPKIN_STEP_ENABLED)
    qt_add_executable(test_step_reader test_step_reader.cpp)
    target_link_libraries(test_step_reader PRIVATE suspkin_core Qt6::Test)
    target_compile_definitions(test_step_reader PRIVATE
        SUSPKIN_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
    add_test(NAME step_reader COMMAND test_step_reader)
endif()
