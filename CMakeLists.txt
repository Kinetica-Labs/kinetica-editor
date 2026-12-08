cmake_minimum_required(VERSION 3.22)
project(KineticaEditor VERSION 0.3.1 LANGUAGES C CXX)

# Kinetica Editor: a robotics editor - a robot arm, a drone, a wheeled robot, their joints, motors and
# imperfect sensors - on top of a world-class rigid-body engine (Box3D). The parts:
#   src/     kecore: the robot's world without Qt - math, devices, sensors, scene, the running world, and the
#            contracts plugins implement (docs/contracts), the physics engine's among them (src/physics);
#   plugins/ the implementations of contracts: plugins/physics/box3d, the only place that includes Box3D;
#   editor/  kinetica, the Qt 6 window;
#   tests/   ke_tests: kecore against exact answers;
#   extern/  every git submodule (Box3D).
#   git clone --recurse-submodules git@github.com:Kinetica-Labs/kinetica-editor.git
#   cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
#   cmake --build build -j && build/ke_tests
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

option(KE_TESTS  "Build ke_tests" ON)
set(KE_MUJOCO_DIR "" CACHE PATH "Folder with include/mujoco and libmujoco.so: builds the MuJoCo engine (plugins/physics/mujoco)")
set(KE_PHYSX_LIB_DIR "" CACHE PATH "Folder with PhysX's static libraries (extern/physx built by its CMake): builds the PhysX engine (plugins/physics/physx)")
option(KE_DOUBLE "ke::Real is double in the whole core (default float)" OFF)

# Box3D as a subproject builds only its library: its samples, tests and validation are top-level only.
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/extern/box3d/CMakeLists.txt")
  message(FATAL_ERROR "extern/box3d is empty: git submodule update --init")
endif()
add_subdirectory(extern/box3d)

# kinetica-physics builds only its library, and only its facade sees the engine's headers: they are named as ours
# (<math/Quaternion.h>), so the facade is a library of its own between the two (plugins/physics/kinetica/KpFacade.h).
find_package(Threads REQUIRED)
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/extern/kinetica-physics/src/CMakeLists.txt")
  message(FATAL_ERROR "extern/kinetica-physics is empty: git submodule update --init")
endif()
add_subdirectory(extern/kinetica-physics/src ${CMAKE_CURRENT_BINARY_DIR}/kinetica-physics)
if(MSVC) # its flags are GCC's and Clang's (MSVC stops at -Wextra); its sources and headers are UTF-8; a lambda of it reads
  # a constexpr it does not capture (the standard lambda processor, /Zc:lambda, allows it); a builtin it calls (KpMsvc.h)
  set_target_properties(kinetica-physics PROPERTIES INTERFACE_COMPILE_OPTIONS "/utf-8"
    COMPILE_OPTIONS "/utf-8;/Zc:lambda;/FI${CMAKE_CURRENT_SOURCE_DIR}/plugins/physics/kinetica/KpMsvc.h")
endif()
add_library(ke_kp_facade STATIC plugins/physics/kinetica/KpFacade.h plugins/physics/kinetica/KpFacade.cpp)
target_link_libraries(ke_kp_facade PRIVATE kinetica-physics)

# ---------------------------------------------------------------------------
# kecore: standard C++17 and the physics engine only - never Qt (it must build and run headless).
# ---------------------------------------------------------------------------
add_library(kecore STATIC
  src/math/Math.h src/math/Real.h src/math/AABB.h
  src/math/ElementaryFunctions.h src/math/ElementaryFunctions.cpp
  src/math/Vector2.h src/math/Vector3.h src/math/Quaternion.h
  src/math/Matrix3x3.h
  src/core/Format.h        src/core/Format.cpp
  src/core/Value.h         src/core/Value.cpp
  src/core/Json.h          src/core/Json.cpp
  src/core/Units.h         src/core/Units.cpp
  src/core/Field.h         src/core/Field.cpp
  src/core/Probe.h         src/core/Probe.cpp
  src/core/Random.h
  src/core/Mesh.h          src/core/Mesh.cpp
  src/core/RuntimePolicy.h src/core/RuntimePolicy.cpp
  src/core/SurfaceTexture.h
  src/spatial/BVH.h        src/spatial/BVH.cpp
  src/spatial/HullPoints.h src/spatial/ConvexParts.h src/spatial/ConvexParts.cpp
  src/devices/PinEdge.h
  src/devices/Encoder.h    src/devices/Encoder.cpp
  src/devices/Signal.h     src/devices/Signal.cpp
  src/devices/Imu.h        src/devices/Imu.cpp
  src/devices/Sonar.h      src/devices/Sonar.cpp
  src/devices/Lidar.h      src/devices/Lidar.cpp
  src/devices/ForceTorque.h src/devices/ForceTorque.cpp
  src/electro/Battery.h    src/electro/Battery.cpp
  src/scene/JointModel.h   src/scene/JointModel.cpp src/scene/Visuals.h
  src/scene/SceneGraph.h   src/scene/SceneGraph.cpp src/scene/SceneHierarchy.cpp src/scene/SceneFiles.h src/scene/SceneFiles.cpp src/scene/EntityShapes.cpp
  src/scene/SceneEdits.h   src/scene/SceneEdits.cpp
  src/scene/Document.h     src/scene/Document.cpp
  src/scene/LiveEdit.h     src/scene/LiveEdit.cpp
  src/scene/ArgsSchema.h   src/scene/ArgsSchema.cpp
  src/scene/SceneActions.h src/scene/SceneActions.cpp src/scene/SceneActionsTree.cpp
  src/scene/Assembly.h     src/scene/Assembly.cpp src/scene/AssemblyPresets.cpp
  src/scene/CameraHousing.h src/scene/CameraHousing.cpp
  src/scene/Collider.h     src/scene/Collider.cpp
  src/scene/Kinematics.h   src/scene/Kinematics.cpp
  src/scene/Describe.h     src/scene/Describe.cpp
  src/scene/SensorSpec.h   src/scene/SensorSpec.cpp
  src/scene/SceneOps.h     src/scene/SceneOps.cpp src/scene/SceneOpsActions.cpp src/scene/SceneOpsAssembly.cpp
  src/scene/SceneOpsKinematics.cpp src/scene/SceneOpsControllers.cpp src/scene/SceneOpsAnimation.cpp
  src/scene/Animation.h    src/scene/Animation.cpp
  src/scene/PhysicsSettings.h src/physics/PhysicsWorld.h
  plugins/physics/Engines.cpp
  plugins/physics/box3d/Box3dWorld.cpp
  plugins/physics/kinetica/KineticaWorld.cpp
  src/sim/Frame.h          src/sim/RobotWorld.h src/sim/RobotWorld.cpp src/sim/RobotControllers.cpp src/sim/RobotPower.cpp
  src/sim/LiveSensors.h    src/sim/LiveSensors.cpp
  src/sim/Channels.h       src/sim/Channels.cpp
  src/sim/Simulation.h     src/sim/Simulation.cpp
  src/sim/WorldOps.h       src/sim/WorldOps.cpp
  src/api/Scene.h          src/api/Scene.cpp
  src/api/Wire.h           src/api/Wire.cpp
)
if(KE_MUJOCO_DIR)
  file(GLOB KE_MUJOCO_LIB "${KE_MUJOCO_DIR}/libmujoco.so*" "${KE_MUJOCO_DIR}/libmujoco*.dylib" "${KE_MUJOCO_DIR}/mujoco.lib")
  list(GET KE_MUJOCO_LIB 0 KE_MUJOCO_LIB)
  target_sources(kecore PRIVATE plugins/physics/mujoco/MujocoWorld.cpp)
  target_include_directories(kecore PRIVATE "${KE_MUJOCO_DIR}/include")
  target_compile_definitions(kecore PUBLIC KE_HAVE_MUJOCO)
  target_link_libraries(kecore PRIVATE "${KE_MUJOCO_LIB}")
  set(CMAKE_BUILD_RPATH "${KE_MUJOCO_DIR}")
endif()
if(KE_PHYSX_LIB_DIR)
  target_sources(kecore PRIVATE plugins/physics/physx/PhysxWorld.cpp)
  target_include_directories(kecore PRIVATE extern/physx/physx/include)
  target_compile_definitions(kecore PUBLIC KE_HAVE_PHYSX PRIVATE PX_PHYSX_STATIC_LIB PX_SUPPORT_PVD=0)
  set(KE_PHYSX_CUDA "")
  if(EXISTS "${KE_PHYSX_LIB_DIR}/libPhysXCudaContextManager_static.a") # a build with the GPU projects: KE_PHYSX_GPU=1 runs on the card
    set(KE_PHYSX_CUDA "${KE_PHYSX_LIB_DIR}/libPhysXCudaContextManager_static.a")
  endif()
  target_link_libraries(kecore PRIVATE -Wl,--start-group ${KE_PHYSX_CUDA}
    "${KE_PHYSX_LIB_DIR}/libPhysXExtensions_static.a" "${KE_PHYSX_LIB_DIR}/libPhysX_static.a" "${KE_PHYSX_LIB_DIR}/libPhysXPvdSDK_static.a"
    "${KE_PHYSX_LIB_DIR}/libPhysXCommon_static.a" "${KE_PHYSX_LIB_DIR}/libPhysXFoundation_static.a" -Wl,--end-group ${CMAKE_DL_LIBS})
  list(APPEND CMAKE_BUILD_RPATH "${KE_PHYSX_LIB_DIR}")
endif()
# ke/Config.h: the options that change the core's types, one header for the library and its programs.
configure_file(src/Config.h.in ${CMAKE_CURRENT_BINARY_DIR}/generated/ke/Config.h)
target_include_directories(kecore PUBLIC src ${CMAKE_CURRENT_BINARY_DIR}/generated)
target_link_libraries(kecore PUBLIC Threads::Threads PRIVATE box3d::box3d ke_kp_facade)
get_target_property(KE_CORE_LIBS kecore LINK_LIBRARIES)
string(REGEX REPLACE "\\$<LINK_ONLY:([^>]*)>" "\\1" KE_CORE_LIBS "${KE_CORE_LIBS}")
if(NOT KE_MUJOCO_DIR AND NOT KE_PHYSX_LIB_DIR AND NOT KE_CORE_LIBS STREQUAL "Threads::Threads;box3d::box3d;ke_kp_facade")
  message(FATAL_ERROR "kecore must depend on the C++ standard library and the physics engines only, got: ${KE_CORE_LIBS}")
endif()
if(MSVC)
  target_compile_options(kecore PRIVATE /W4 /wd4100 /utf-8)
  target_compile_definitions(kecore PUBLIC _CRT_SECURE_NO_WARNINGS) # std::getenv and std::fopen are standard C++, not "unsafe"
else()
  target_compile_options(kecore PRIVATE -Wall -Wextra -Wno-unused-parameter)
  # ke::sin and the others give the same bits in every build: Dekker's exact product inside breaks
  # under a fused multiply-add.
  set_source_files_properties(src/math/ElementaryFunctions.cpp PROPERTIES COMPILE_OPTIONS -ffp-contract=off)
endif()

# ---------------------------------------------------------------------------
# kinetica-core: the windowless host (JSON lines on stdin / stdout); ke-hello: the same operations called from C++.
# ---------------------------------------------------------------------------
add_executable(kinetica-core src/host/Main.cpp)
target_link_libraries(kinetica-core PRIVATE kecore)
target_compile_definitions(kinetica-core PRIVATE KE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}" KE_VERSION="${PROJECT_VERSION}")
add_executable(ke-hello examples/cpp/hello.cpp)
target_link_libraries(ke-hello PRIVATE kecore)
if(MSVC)
  target_compile_options(kinetica-core PRIVATE /W4 /wd4100 /utf-8)
  target_compile_options(ke-hello PRIVATE /W4 /wd4100 /utf-8)
else()
  target_compile_options(kinetica-core PRIVATE -Wall -Wextra -Wno-unused-parameter)
  target_compile_options(ke-hello PRIVATE -Wall -Wextra -Wno-unused-parameter)
endif()

# ---------------------------------------------------------------------------
# kinetica: the Qt 6 window, a client of kecore. Built when Qt is found (-DCMAKE_PREFIX_PATH=<Qt>/gcc_64).
# ---------------------------------------------------------------------------
# The window links OpenGL as Qt's own libraries do - libGL.so.1, there wherever a GL driver is - not GLVND's
# libOpenGL.so.0, which a clean Ubuntu lacks (the package libopengl0): the one-folder program would not start.
set(OpenGL_GL_PREFERENCE LEGACY)
find_package(Qt6 COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets Network Svg)
if(Qt6_FOUND)
  find_package(Qt6 REQUIRED COMPONENTS LinguistTools)
  qt_standard_project_setup()
  qt_add_executable(kinetica WIN32
    editor/main.cpp
    editor/UiLanguage.h editor/UiLanguage.cpp
    editor/MainWindow.h      editor/MainWindow.cpp editor/MainWindowStart.cpp editor/MainWindowControls.cpp
    editor/MainWindowToolbar.cpp editor/MainWindowLayout.cpp editor/MainWindowPlay.cpp editor/MainWindowApi.cpp
    editor/MainWindowPlots.cpp editor/MainWindowLab.cpp
    editor/UiWindowSpace.h   editor/KeyPlace.h editor/RuPlural.h
    editor/EditorRuntime.h   editor/EditorRuntime.cpp editor/EditorOpsRuntime.cpp editor/EditorOpsAssistants.cpp
    editor/AgentInstanceGuard.h editor/AgentInstanceGuard.cpp
    editor/EditorOps.h       editor/EditorOps.cpp editor/EditorOpsCore.cpp editor/EditorOpsAssembly.cpp
    editor/EditorOpsState.cpp editor/EditorOpsInput.cpp editor/EditorOpsSim.cpp
    editor/EditorJournal.cpp editor/EditorJournalRestore.cpp
    editor/EditorServer.h    editor/EditorServer.cpp
    editor/ApiConsole.h      editor/ApiConsole.cpp
    editor/SceneBuilder.h    editor/SceneBuilder.cpp editor/SceneBuilderPanels.cpp editor/SceneBuilderObjects.cpp
    editor/SceneBuilderClone.cpp editor/SceneBuilderMulti.cpp editor/SceneBuilderLights.cpp editor/SceneBuilderForces.cpp editor/SceneBuilderKeep.cpp
    editor/SceneBuilderSequence.cpp editor/EditorOpsRecord.cpp editor/ControllerKeys.h editor/ControllerKeys.cpp
    editor/ScriptRunner.h editor/ScriptRunner.cpp
    editor/PluginHost.h editor/PluginHost.cpp editor/RunHooks.h editor/RunHooks.cpp editor/PluginPanel.h editor/PluginPanel.cpp editor/MainWindowPlugins.cpp editor/PythonRuntime.h editor/Resources.h editor/SequencerPanel.h editor/SequencerPanel.cpp
    editor/SequencerViews.h editor/SequencerTimeline.cpp editor/SequencerCurves.cpp
    editor/SceneBuilderSelection.cpp editor/SceneBuilderApi.cpp editor/SceneBuilderCode.cpp
    editor/SceneBuilderColliders.cpp editor/SceneBuilderComponents.cpp editor/SceneBuilderJoints.cpp editor/SceneBuilderActuators.cpp
    editor/SceneBuilderSensors.cpp editor/SceneBuilderDevices.cpp
    editor/SceneBuilderControllers.cpp
    editor/ObjectInspector.h editor/ObjectInspector.cpp
    editor/InspectorWidgets.h editor/InspectorWidgets.cpp
    editor/RoleBar.h         editor/RoleBar.cpp
    editor/Icons.h           editor/Icons.cpp
    editor/ManyPanels.h      editor/ManyPanels.cpp
    editor/ClonePopover.h    editor/ClonePopover.cpp
    editor/ColliderGuides.h  editor/ColliderGuides.cpp
    editor/WorldPanel.h      editor/WorldPanel.cpp
    editor/TexturePanel.h    editor/TexturePanel.cpp editor/TextureBumpPanel.cpp
    editor/MagnetController.h editor/MagnetController.cpp editor/JointTool.h editor/JointTool.cpp editor/AssemblyGhost.h editor/AssemblyGhost.cpp
    editor/PieMenu.h         editor/PieMenu.cpp
    editor/IkSolverView.h    editor/IkSolverView.cpp
    editor/CommandSearch.h   editor/CommandSearch.cpp
    editor/CameraPicker.h    editor/CameraPicker.cpp
    editor/FirstStartHint.h  editor/FirstStartHint.cpp
    editor/SimulationBar.h   editor/SimulationBar.cpp
    editor/ExamplesGallery.h editor/ExamplesGallery.cpp
    editor/PlotPanel.h       editor/PlotPanel.cpp
    editor/PlotChannels.h    editor/PlotChannels.cpp
    editor/PlotSeries.h      editor/PlotSeries.cpp
    editor/ChannelList.h     editor/ChannelList.cpp
    editor/TrackChart.h      editor/TrackChart.cpp
    editor/LabPanel.h        editor/LabPanel.cpp
    editor/LabLayers.h       editor/LabLayers.cpp
    editor/LabCard.h         editor/LabCard.cpp
    editor/ProfilerBar.h     editor/ProfilerBar.cpp
    editor/SimController.h   editor/SimController.cpp
    editor/EditView.h        editor/EditView.cpp
    editor/Viewport.h        editor/Viewport.cpp editor/ViewportInput.cpp editor/ViewportLights.cpp editor/ViewportFills.cpp editor/ViewportJoints.cpp editor/ViewportShadows.cpp
    editor/ViewportPlay.cpp  editor/ViewportHud.cpp editor/ViewportLab.cpp editor/ViewportTextures.cpp editor/ViewportTextureDrop.cpp
    editor/ViewportTools.h   editor/ViewportTools.cpp
    editor/OrbitCamera.h     editor/OrbitCamera.cpp
    editor/ControlScheme.h   editor/ControlScheme.cpp
    editor/NavCube.h         editor/NavCube.cpp
    editor/Shaders.h         editor/Shaders.cpp
    editor/MeshNormals.h     editor/MeshNormals.cpp
    editor/JointGlyphs.h     editor/JointGlyphs.cpp
    editor/SensorGlyphs.h    editor/SensorGlyphs.cpp
    editor/SceneMarkers.h    editor/SceneMarkers.cpp
    editor/Gizmo.h           editor/Gizmo.cpp
    editor/SelfTest.h        editor/SelfTest.cpp editor/SelfTestSupport.h
    editor/SelfTestControls.cpp editor/SelfTestComponents.cpp editor/SelfTestMany.cpp editor/SelfTestLights.cpp editor/SelfTestForces.cpp
    editor/SelfTestSequencer.cpp editor/SelfTestPlugins.cpp editor/SelfTestPluginPanels.cpp editor/SelfTestScripts.cpp
    editor/SelfTestShadows.cpp editor/SelfTestTextures.cpp editor/SelfTestBump.cpp editor/SelfTestPlay.cpp
    editor/SelfTestLayout.cpp editor/SelfTestLab.cpp editor/SelfTestPlots.cpp editor/SelfTestJournal.cpp
    editor/SelfTestGoal.cpp editor/SelfTestWorld.cpp editor/SelfTestHosts.cpp
    editor/SelfTestShaders.cpp editor/SelfTestCreate.cpp
  )
  qt_add_translations(kinetica
    TS_FILES translations/kinetica_en.ts
    SOURCE_TARGETS kinetica
    SOURCES src/scene/AssemblyPresets.cpp src/scene/SceneActions.cpp src/scene/SensorSpec.cpp src/sim/Channels.cpp
    RESOURCE_PREFIX /i18n
    NO_GENERATE_PLURALS_TS_FILE
    LUPDATE_OPTIONS -source-language ru -no-obsolete -tr-function-alias
      "translate+=uiText,QT_TRANSLATE_NOOP+=KE_UI_LABEL")
  # Package Qt's Russian labels for built-in dialogs alongside the editor's catalog.
  get_target_property(ke_qtpaths Qt6::qtpaths IMPORTED_LOCATION)
  execute_process(COMMAND "${ke_qtpaths}" --query QT_INSTALL_TRANSLATIONS
    OUTPUT_VARIABLE ke_qt_translations OUTPUT_STRIP_TRAILING_WHITESPACE)
  if(EXISTS "${ke_qt_translations}/qtbase_ru.qm")
    qt_add_resources(kinetica qt_ru PREFIX "/i18n" BASE "${ke_qt_translations}"
      FILES "${ke_qt_translations}/qtbase_ru.qm")
  endif()
  qt_add_resources(kinetica shaders PREFIX "/shaders" BASE shaders FILES
    shaders/background.vert shaders/background.frag shaders/outline.frag shaders/mesh.vert shaders/mesh.frag
    shaders/shadow.vert shaders/shadow.frag shaders/shadow-distance.vert shaders/shadow-distance.frag shaders/lines.vert shaders/lines.frag shaders/wire.vert shaders/wire.frag)
  # The application's icon is embedded, so a launch from a terminal has it too; so are the pictures of the four forces and the lidar.
  qt_add_resources(kinetica app_identity PREFIX "/app" BASE resources FILES
    resources/icons/kinetica-16.png resources/icons/kinetica-24.png resources/icons/kinetica-32.png resources/icons/kinetica-48.png
    resources/icons/kinetica-64.png resources/icons/kinetica-128.png resources/icons/kinetica-256.png
    resources/icons/menu-arrow.png resources/icons/menu-arrow@2x.png
    resources/icons/force-push.png
    resources/icons/lidar.png)
  if(WIN32) # the program's own icon: what Explorer, the taskbar and a shortcut show
    target_sources(kinetica PRIVATE resources/kinetica.rc)
  endif()
  target_link_libraries(kinetica PRIVATE kecore Qt6::Core Qt6::Gui Qt6::GuiPrivate Qt6::Widgets Qt6::OpenGL Qt6::OpenGLWidgets Qt6::Network Qt6::Svg)
  # examples/, data/ and clients/python/ of the source tree when the program runs from the build (resourceDir).
  target_compile_definitions(kinetica PRIVATE KE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  if(MSVC)
    target_compile_options(kinetica PRIVATE /W4 /utf-8)
  else()
    target_compile_options(kinetica PRIVATE -Wall -Wextra)
  endif()
endif()

# ---------------------------------------------------------------------------
# Tests: build/ke_tests, exit code = number of failures; KE_TEST=<substring> runs only the matching ones.
# ---------------------------------------------------------------------------
if(KE_TESTS)
  enable_testing()
  add_executable(ke_tests
    tests/main.cpp tests/TestRunner.h tests/Tests.h
    tests/MathTests.cpp
    tests/JsonTests.cpp tests/ArgsSchemaTests.cpp tests/DocumentTests.cpp
    tests/LiveEditTests.cpp
    tests/CoreTests.cpp
    tests/RuntimePolicyTests.cpp
    tests/DeviceTests.cpp
    tests/ElectroTests.cpp
    tests/PhysicsTests.cpp tests/SimTests.cpp tests/ColliderTests.cpp tests/ForceTests.cpp tests/MetamorphicTests.cpp
    tests/GraphTests.cpp tests/AblationTests.cpp
    tests/ArrayTests.cpp
    tests/SceneActionTests.cpp
    tests/AssemblyTests.cpp
    tests/WorldOpsTests.cpp tests/SceneApiTests.cpp tests/WireTests.cpp
  )
  target_link_libraries(ke_tests PRIVATE kecore)
  target_compile_definitions(ke_tests PRIVATE KE_EXAMPLES="${CMAKE_CURRENT_SOURCE_DIR}/examples"
                                               KE_DATA="${CMAKE_CURRENT_SOURCE_DIR}/data"
                                               KE_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")
  if(MSVC)
    target_compile_options(ke_tests PRIVATE /W4 /wd4100 /utf-8)
  else()
    target_compile_options(ke_tests PRIVATE -Wall -Wextra -Wno-unused-parameter)
  endif()
  add_test(NAME ke_tests COMMAND ke_tests)
endif()
