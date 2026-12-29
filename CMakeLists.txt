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
# One result on any compiler: a fused multiply-add rounds a * b + c once where the code rounds twice, and GCC and Clang
# fuse wherever the target has the instruction (Apple Silicon always) - CI's Linux and macOS builds read every sensor a
# bit apart from the local one. MSVC does not fuse at its default /fp:precise.
if(NOT MSVC)
  add_compile_options(-ffp-contract=off)
endif()
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

option(KE_TESTS  "Build ke_tests" ON)
option(KE_DOUBLE "ke::Real is double in the whole core (default float)" OFF)

# Position-independent everywhere: the core also goes into a shared library (kinetica_c, the C facade), and every static
# library under it must be fit for one. Executables are PIE by default on today's toolchains, so it costs them nothing new.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Box3D as a subproject builds only its library: its samples, tests and validation are top-level only.
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/extern/box3d/CMakeLists.txt")
  message(FATAL_ERROR "extern/box3d is empty: git submodule update --init")
endif()
add_subdirectory(extern/box3d)

# libvterm (extern/libvterm, MIT; the generated encoding tables ship with it): the screen of a program on the editor's
# «Терминал» from the bytes it writes - colours, cursor, the redraws of a full-screen program.
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/extern/libvterm/src/vterm.c")
  message(FATAL_ERROR "extern/libvterm is empty: git submodule update --init")
endif()
add_library(vterm STATIC
  extern/libvterm/src/encoding.c extern/libvterm/src/keyboard.c extern/libvterm/src/mouse.c extern/libvterm/src/parser.c
  extern/libvterm/src/pen.c extern/libvterm/src/screen.c extern/libvterm/src/state.c extern/libvterm/src/unicode.c
  extern/libvterm/src/vterm.c)
target_include_directories(vterm PUBLIC extern/libvterm/include PRIVATE extern/libvterm/src)
set_target_properties(vterm PROPERTIES C_STANDARD 99 POSITION_INDEPENDENT_CODE ON)

# kinetica-physics builds only its library, and only its facade sees the engine's headers: they are named as ours
# (<math/Quaternion.h>), so the facade is a library of its own between the two (plugins/physics/kinetica/KpFacade.h).
find_package(Threads REQUIRED)
set(kp_root "${CMAKE_CURRENT_SOURCE_DIR}/extern/kinetica-physics")
if(NOT EXISTS "${kp_root}/src/CMakeLists.txt")
  message(FATAL_ERROR "extern/kinetica-physics is empty: git submodule update --init")
endif()
add_subdirectory("${kp_root}/src" ${CMAKE_CURRENT_BINARY_DIR}/kinetica-physics)
if(MSVC) # its flags are GCC's and Clang's (MSVC stops at -Wextra); its sources and headers are UTF-8; a lambda of it reads
  # a constexpr it does not capture (the standard lambda processor, /Zc:lambda, allows it); a builtin it calls (KpMsvc.h)
  set_target_properties(kinetica-physics PROPERTIES INTERFACE_COMPILE_OPTIONS "/utf-8"
    COMPILE_OPTIONS "/utf-8;/Zc:lambda;/FI${CMAKE_CURRENT_SOURCE_DIR}/plugins/physics/kinetica/KpMsvc.h")
endif()
add_library(ke_kp_facade STATIC plugins/physics/kinetica/KpFacade.h plugins/physics/kinetica/KpFacade.cpp)
target_link_libraries(ke_kp_facade PRIVATE kinetica-physics)
# Older engine revisions lack the reaction API. Keep the known gap only for those builds.
if(EXISTS "${kp_root}/src/joints/JointReaction.hpp" OR EXISTS "${kp_root}/include/joints/JointReaction.h")
  set_property(SOURCE plugins/physics/kinetica/KpFacade.cpp tests/main.cpp APPEND PROPERTY COMPILE_DEFINITIONS KE_KP_JOINT_REACTION)
endif()
if(EXISTS "${kp_root}/include/kphysics.hpp")
  # dev_clear and the legacy mass solver export incompatible definitions in namespace kp.
  set(KE_KP_STEP_METHOD ON)
  target_compile_definitions(ke_kp_facade PRIVATE KE_KP_STEP_METHOD)
  # The published dev_clear snapshot predates the force API. Reconfigure on a submodule switch.
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${kp_root}/src/world/World.hpp" "${kp_root}/src/joints/TetherJoint.hpp")
  file(STRINGS "${kp_root}/src/world/World.hpp" kp_point_forces REGEX "contactForces[(]const World")
  file(STRINGS "${kp_root}/src/joints/TetherJoint.hpp" kp_tether_limit REGEX "Real maxForce")
  if(kp_point_forces)
    set_property(SOURCE plugins/physics/kinetica/KpFacade.cpp tests/main.cpp tests/PhysicsTests.cpp tests/SensorSimTests.cpp editor/SelfTestLab.cpp
      APPEND PROPERTY COMPILE_DEFINITIONS KE_KP_POINT_FORCES)
  endif()
  if(kp_tether_limit)
    set_property(SOURCE plugins/physics/kinetica/KpFacade.cpp tests/main.cpp APPEND PROPERTY COMPILE_DEFINITIONS KE_KP_TETHER_LIMIT)
  endif()
  if(KE_KP_GPU)
    message(WARNING "This kinetica-physics revision is CPU-only. Ignoring the legacy KE_KP_GPU setting.")
  endif()
else()
  option(KE_KP_GPU "Build the optional kinetica-physics CUDA backend (clang PTX)" OFF)
  if(KE_KP_GPU)
    include(plugins/physics/kinetica/Gpu.cmake)
  endif()
endif()

# ---------------------------------------------------------------------------
# kecore: standard C++17 and the physics engine only - never Qt (it must build and run headless).
# ---------------------------------------------------------------------------
add_library(kecore STATIC
  src/math/Math.h src/math/Real.h src/math/AABB.h
  src/math/ElementaryFunctions.h src/math/ElementaryFunctions.cpp
  src/math/Vector2.h src/math/Vector3.h src/math/Quaternion.h src/math/KalmanAxis.h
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
  src/devices/Attitude.h   src/devices/Attitude.cpp
  src/devices/HeadingControl.h src/devices/HeadingControl.cpp
  src/devices/BalanceControl.h src/devices/BalanceControl.cpp
  src/devices/StereoPilot.h src/devices/StereoPilot.cpp
  src/devices/GroundFilter.h src/devices/GroundFilter.cpp src/devices/PositionFusion.h
  src/devices/Sonar.h      src/devices/Sonar.cpp
  src/devices/OpticalFlow.h src/devices/OpticalFlow.cpp
  src/devices/Barometer.h src/devices/Barometer.cpp
  src/devices/CurrentSensor.h src/devices/CurrentSensor.cpp
  src/devices/Gnss.h src/devices/Gnss.cpp
  src/devices/Lidar.h      src/devices/Lidar.cpp
  src/devices/Lens.h
  src/devices/ForceTorque.h src/devices/ForceTorque.cpp
  src/electro/Battery.h    src/electro/Battery.cpp
  src/scene/JointModel.h   src/scene/JointModel.cpp src/scene/Visuals.h
  src/scene/SceneGraph.h   src/scene/SceneGraph.cpp src/scene/SceneHierarchy.cpp src/scene/SceneFiles.h src/scene/SceneFiles.cpp src/scene/EntityShapes.cpp
  src/scene/EntityChannels.h src/scene/EntityChannels.cpp
  src/scene/GraphSignal.h   src/scene/GraphSignal.cpp
  src/scene/GraphOrder.h    src/scene/GraphOrder.cpp
  src/scene/GraphPlan.h     src/scene/GraphPlan.cpp src/scene/GraphPorts.h
  src/api/GraphSession.h    src/api/GraphSession.cpp
  src/sim/GraphRuntime.h    src/sim/GraphRuntime.cpp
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
  src/scene/Suggest.h src/scene/Suggest.cpp
  src/scene/SceneOpsKinematics.cpp src/scene/SceneOpsControllers.cpp src/scene/SceneOpsAnimation.cpp
  src/scene/Animation.h    src/scene/Animation.cpp
  src/scene/PhysicsSettings.h src/physics/PhysicsWorld.h
  plugins/physics/Engines.cpp
  src/render/RayTracer.h src/render/RayTracer.cpp src/render/SurfacePattern.h src/render/SurfacePattern.cpp
  src/devices/StereoMatcher.h plugins/vision/StereoMatchers.cpp plugins/vision/neural/NeuralStereo.cpp
  src/devices/ModelRecipe.h src/devices/ModelRecipe.cpp
  src/devices/Inference.h plugins/infer/InferenceEngines.cpp plugins/infer/reference/ReferenceEngine.cpp
  plugins/physics/box3d/Box3dWorld.cpp
  plugins/physics/kinetica/KineticaWorld.cpp
  src/sim/Frame.h          src/sim/RobotWorld.h src/sim/RobotWorld.cpp src/sim/ContactEvents.cpp src/sim/RobotControllers.cpp src/sim/RobotCar.cpp src/sim/RobotDrone.cpp src/sim/RobotPower.cpp
  src/sim/LiveSensors.h    src/sim/LiveSensors.cpp
  src/sim/Channels.h       src/sim/Channels.cpp
  src/sim/Simulation.h     src/sim/Simulation.cpp
  src/sim/WorldOps.h       src/sim/WorldOps.cpp
  src/sim/Preview.h        src/sim/Preview.cpp
  src/api/Scene.h          src/api/Scene.cpp
  src/api/Wire.h           src/api/Wire.cpp
  src/api/kinetica.h       src/api/CApi.cpp src/api/SprintApi.cpp
)
# ke/Config.h: the options that change the core's types, one header for the library and its programs.
configure_file(src/Config.h.in ${CMAKE_CURRENT_BINARY_DIR}/generated/ke/Config.h)
target_include_directories(kecore PUBLIC src ${CMAKE_CURRENT_BINARY_DIR}/generated)
target_link_libraries(kecore PUBLIC Threads::Threads PRIVATE box3d::box3d ke_kp_facade)
if(KE_KP_STEP_METHOD)
  target_compile_definitions(kecore PUBLIC KE_KP_STEP_METHOD)
endif()
# The engine lab (dev-physics only, docs/physics-manifest.md): MuJoCo and PhysX, each built when its folder is given.
set(KE_MUJOCO_DIR "" CACHE PATH "Folder with include/mujoco and libmujoco.so: builds the MuJoCo engine (plugins/physics/mujoco)")
set(KE_PHYSX_LIB_DIR "" CACHE PATH "Folder with PhysX's static libraries (extern/physx built by its CMake): builds the PhysX engine (plugins/physics/physx)")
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
  if(EXISTS "${KE_PHYSX_LIB_DIR}/libPhysXCudaContextManager_static.a") # a build with the GPU projects: the physics line's gpu 1 runs on the card
    set(KE_PHYSX_CUDA "${KE_PHYSX_LIB_DIR}/libPhysXCudaContextManager_static.a")
    target_compile_definitions(kecore PRIVATE KE_HAVE_PHYSX_GPU) # «На видеокарте» in the world panel (physicsGpuEngines)
  endif()
  target_link_libraries(kecore PRIVATE -Wl,--start-group ${KE_PHYSX_CUDA}
    "${KE_PHYSX_LIB_DIR}/libPhysXExtensions_static.a" "${KE_PHYSX_LIB_DIR}/libPhysX_static.a" "${KE_PHYSX_LIB_DIR}/libPhysXPvdSDK_static.a"
    "${KE_PHYSX_LIB_DIR}/libPhysXCommon_static.a" "${KE_PHYSX_LIB_DIR}/libPhysXFoundation_static.a" -Wl,--end-group ${CMAKE_DL_LIBS})
  list(APPEND CMAKE_BUILD_RPATH "${KE_PHYSX_LIB_DIR}")
endif()
get_target_property(KE_CORE_LIBS kecore LINK_LIBRARIES)
string(REGEX REPLACE "\\$<LINK_ONLY:([^>]*)>" "\\1" KE_CORE_LIBS "${KE_CORE_LIBS}")
if(NOT KE_MUJOCO_DIR AND NOT KE_PHYSX_LIB_DIR AND NOT KE_CORE_LIBS STREQUAL "Threads::Threads;box3d::box3d;ke_kp_facade")
  message(FATAL_ERROR "kecore must depend on the C++ standard library and the physics engines only, got: ${KE_CORE_LIBS}")
endif()
# The stereo matchers (plugins/vision): the table is always built; the matcher on OpenCV joins it when CMake finds OpenCV with the
# modules it uses (the system's, 4.x: calib3d for StereoSGBM, contrib's ximgproc for the filter).
option(KE_OPENCV "Build the OpenCV stereo matcher (plugins/vision/opencv) when OpenCV is found" ON)
if(KE_OPENCV)
  find_package(OpenCV QUIET COMPONENTS core imgproc calib3d ximgproc)
endif()
if(KE_OPENCV AND OpenCV_FOUND)
  target_sources(kecore PRIVATE plugins/vision/opencv/OpencvStereo.cpp)
  target_include_directories(kecore PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_compile_definitions(kecore PRIVATE KE_HAVE_OPENCV)
  target_link_libraries(kecore PRIVATE ${OpenCV_LIBS})
  message(STATUS "OpenCV ${OpenCV_VERSION}: the stereo matcher on it is built")
endif()
# The inference engines (plugins/infer): the table and the reference engine are always built; TensorRT joins when CMake finds it with a CUDA
# runtime (KE_TENSORRT_ROOT, else ~/libs/TensorRT-*, else the system's).
option(KE_TENSORRT "Build the TensorRT inference engine (plugins/infer/tensorrt) when TensorRT and CUDA are found" ON)
if(KE_TENSORRT)
  file(GLOB KE_TRT_HINTS "$ENV{HOME}/libs/TensorRT-*")
  find_path(KE_TRT_INCLUDE NvInfer.h HINTS ${KE_TENSORRT_ROOT}/include ${KE_TRT_HINTS} PATH_SUFFIXES include)
  find_library(KE_TRT_LIB nvinfer HINTS ${KE_TENSORRT_ROOT}/lib ${KE_TRT_HINTS} PATH_SUFFIXES lib)
  find_path(KE_CUDA_INCLUDE cuda_runtime_api.h HINTS /usr/local/cuda/include /usr/local/cuda-11.8/include)
  find_library(KE_CUDART cudart HINTS /usr/local/cuda/lib64 /usr/local/cuda-11.8/lib64)
endif()
if(KE_TENSORRT AND KE_TRT_INCLUDE AND KE_TRT_LIB AND KE_CUDA_INCLUDE AND KE_CUDART)
  target_sources(kecore PRIVATE plugins/infer/tensorrt/TensorrtEngine.cpp)
  target_include_directories(kecore PRIVATE ${KE_TRT_INCLUDE} ${KE_CUDA_INCLUDE})
  target_compile_definitions(kecore PRIVATE KE_HAVE_TENSORRT)
  target_link_libraries(kecore PRIVATE ${KE_TRT_LIB} ${KE_CUDART})
  get_filename_component(KE_TRT_LIBDIR ${KE_TRT_LIB} DIRECTORY)
  set_target_properties(kecore PROPERTIES BUILD_RPATH "${KE_TRT_LIBDIR}")
  message(STATUS "TensorRT (${KE_TRT_LIB}): the inference engine on it is built")
endif()
# OpenVINO (Intel): the same, from KE_OPENVINO_ROOT or the pip package's folders (a build tree needs no download); its C API, which does not depend on the standard library the wheel was built with.
option(KE_OPENVINO "Build the OpenVINO inference engine (plugins/infer/openvino) when OpenVINO is found" ON)
if(KE_OPENVINO)
  file(GLOB KE_OV_HINTS "$ENV{HOME}/.local/lib/python3*/site-packages/openvino")
  find_path(KE_OV_INCLUDE openvino/c/openvino.h HINTS ${KE_OPENVINO_ROOT}/include ${KE_OV_HINTS} PATH_SUFFIXES include runtime/include)
  find_library(KE_OV_LIB NAMES openvino_c libopenvino_c.so.2460 libopenvino_c.so.2450 HINTS ${KE_OPENVINO_ROOT}/lib ${KE_OPENVINO_ROOT}/runtime/lib/intel64 ${KE_OV_HINTS} PATH_SUFFIXES libs lib)
endif()
if(KE_OPENVINO AND KE_OV_INCLUDE AND KE_OV_LIB)
  target_sources(kecore PRIVATE plugins/infer/openvino/OpenvinoEngine.cpp)
  target_include_directories(kecore PRIVATE ${KE_OV_INCLUDE})
  target_compile_definitions(kecore PRIVATE KE_HAVE_OPENVINO)
  target_link_libraries(kecore PRIVATE ${KE_OV_LIB})
  get_filename_component(KE_OV_LIBDIR ${KE_OV_LIB} DIRECTORY)
  set_property(TARGET kecore APPEND PROPERTY BUILD_RPATH "${KE_OV_LIBDIR}")
  message(STATUS "OpenVINO (${KE_OV_LIB}): the inference engine on it is built")
endif()
if(MSVC)
  target_compile_options(kecore PRIVATE /W4 /wd4100 /utf-8)
  target_compile_definitions(kecore PUBLIC _CRT_SECURE_NO_WARNINGS) # std::getenv and std::fopen are standard C++, not "unsafe"
else()
  target_compile_options(kecore PRIVATE -Wall -Wextra -Wno-unused-parameter)
endif()

# ---------------------------------------------------------------------------
# kinetica-core: the windowless host (JSON lines on stdin / stdout); ke-hello: the same operations called from C++.
# ---------------------------------------------------------------------------
add_executable(kinetica-core src/host/Main.cpp)
target_link_libraries(kinetica-core PRIVATE kecore)
target_compile_definitions(kinetica-core PRIVATE KE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}" KE_VERSION="${PROJECT_VERSION}")
add_executable(ke-hello examples/cpp/hello.cpp)
target_link_libraries(ke-hello PRIVATE kecore)
# kinetica_c: the core as a shared library behind the C interface (src/api/kinetica.h) - what Rust, C#, Julia, Go or
# ctypes load; ke-hello-c is the same first rung in plain C, built every time so that the header stays C.
add_library(kinetica_c SHARED src/api/CApi.cpp src/api/SprintApi.cpp)
target_link_libraries(kinetica_c PRIVATE kecore)
target_include_directories(kinetica_c PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/api)
set_target_properties(kinetica_c PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
add_executable(ke-hello-c examples/c/hello.c)
target_link_libraries(ke-hello-c PRIVATE kinetica_c)
set_target_properties(ke-hello-c PROPERTIES C_STANDARD 99)
# kinetica_jni: Java's bridge to kinetica_c (clients/java), when a JDK is there; its classes go to build/java.
find_package(JNI QUIET)
find_package(Java QUIET COMPONENTS Development)
if(JNI_FOUND AND Java_FOUND)
  add_library(kinetica_jni SHARED clients/java/kinetica_jni.c)
  target_include_directories(kinetica_jni PRIVATE ${JNI_INCLUDE_DIRS})
  target_link_libraries(kinetica_jni PRIVATE kinetica_c)
  set_target_properties(kinetica_jni PROPERTIES C_STANDARD 99)
  set(KE_JAVA clients/java/kinetica/Scene.java clients/java/kinetica/Ops.java clients/java/kinetica/Json.java)
  list(TRANSFORM KE_JAVA PREPEND ${CMAKE_CURRENT_SOURCE_DIR}/)
  add_custom_command(OUTPUT ${CMAKE_BINARY_DIR}/java/kinetica/Scene.class
    COMMAND ${Java_JAVAC_EXECUTABLE} -encoding UTF-8 -d ${CMAKE_BINARY_DIR}/java ${KE_JAVA} DEPENDS ${KE_JAVA})
  add_custom_target(kinetica_java ALL DEPENDS ${CMAKE_BINARY_DIR}/java/kinetica/Scene.class)
endif()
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
  set_property(SOURCE editor/NodeCode.cpp APPEND PROPERTY COMPILE_DEFINITIONS
    KE_C_LIBRARY_NAME="$<TARGET_FILE_NAME:kinetica_c>")
  # Optional, display-free fitness evaluation using the editor's actual graph runtime.
  add_executable(ke_slalom_eval EXCLUDE_FROM_ALL
    tools/SlalomEval.cpp editor/CoreJson.cpp editor/NodeGraph.cpp editor/NodeGraphPreview.cpp
    editor/NodeCode.cpp editor/UiLanguage.cpp)
  target_include_directories(ke_slalom_eval PRIVATE editor)
  target_compile_definitions(ke_slalom_eval PRIVATE KE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(ke_slalom_eval PRIVATE kecore Qt6::Core Qt6::Gui Qt6::Network)
  add_dependencies(ke_slalom_eval kinetica_c)
  if(MSVC)
    target_compile_options(ke_slalom_eval PRIVATE /utf-8)
  endif()
  qt_add_executable(kinetica WIN32
    editor/main.cpp
    editor/UiLanguage.h editor/UiLanguage.cpp
    editor/MainWindow.h      editor/MainWindow.cpp editor/MainWindowStart.cpp editor/MainWindowControls.cpp
    editor/MainWindowToolbar.cpp editor/MainWindowLayout.cpp editor/MainWindowPlay.cpp editor/MainWindowApi.cpp editor/MainWindowShots.cpp
    editor/GraphScriptRows.cpp editor/GraphScriptRows.h
    editor/NodeGraphPanel.cpp editor/NodeGraphPanel.h editor/GraphOverlay.cpp editor/GraphOverlay.h editor/NodeGraph.cpp editor/NodeGraph.h
    editor/GraphCanvas.cpp editor/GraphCanvas.h editor/GraphCommands.cpp
    editor/GraphAssembly.cpp editor/GraphAssembly.h
    editor/GraphCodeView.cpp editor/GraphCodeView.h
    editor/NetworkView.cpp editor/NetworkView.h
    editor/NodeGraphPreview.cpp editor/NodeGraphPreview.h editor/NodeCode.cpp editor/NodeCode.h
    editor/MainWindowPlots.cpp editor/MainWindowLab.cpp
    editor/UiWindowSpace.h   editor/KeyPlace.h editor/RuPlural.h
    editor/EditorRuntime.h   editor/EditorRuntime.cpp editor/EditorOpsRuntime.cpp editor/EditorOpsAssistants.cpp
    editor/AgentInstanceGuard.h editor/AgentInstanceGuard.cpp
    editor/CoreJson.cpp editor/CoreJson.h
    editor/EditorOps.h       editor/EditorOps.cpp editor/EditorOpsCore.cpp editor/EditorOpsAssembly.cpp
    editor/EditorOpsState.cpp editor/EditorOpsInput.cpp editor/EditorOpsSim.cpp editor/EditorOpsRender.cpp
    editor/EditorJournal.cpp editor/EditorJournalRestore.cpp
    editor/EditorServer.h    editor/EditorServer.cpp
    editor/ApiConsole.h      editor/ApiConsole.cpp
    editor/TerminalPty.h     editor/TerminalView.h     editor/TerminalView.cpp     editor/MainWindowTerminal.cpp
    editor/SceneBuilder.h    editor/SceneBuilder.cpp editor/SceneBuilderPanels.cpp editor/SceneBuilderObjects.cpp
    editor/SceneBuilderClone.cpp editor/SceneBuilderMulti.cpp editor/SceneBuilderLights.cpp editor/SceneBuilderForces.cpp editor/SceneBuilderKeep.cpp
    editor/SceneBuilderSequence.cpp editor/EditorOpsRecord.cpp editor/ControllerKeys.h editor/ControllerKeys.cpp editor/Gamepad.h editor/GlDesktopNames.h editor/TouchSticks.h editor/TouchSticks.cpp
    editor/ScriptRunner.h editor/ScriptRunner.cpp
    editor/CodeEditor.h editor/CodeEditor.cpp
    editor/Settings.h editor/Settings.cpp editor/SettingsDialog.h editor/SettingsDialog.cpp editor/EditorOpsSettings.cpp
    editor/PluginHost.h editor/PluginHost.cpp editor/RunHooks.h editor/RunHooks.cpp editor/PluginPanel.h editor/PluginPanel.cpp editor/MainWindowPlugins.cpp editor/PythonRuntime.h editor/Resources.h editor/SequencerPanel.h editor/SequencerPanel.cpp
    editor/SequencerViews.h editor/SequencerTimeline.cpp editor/SequencerCurves.cpp
    editor/SceneBuilderSelection.cpp editor/SceneBuilderApi.cpp editor/SceneBuilderCode.cpp
    editor/SceneBuilderColliders.cpp editor/SceneBuilderComponents.cpp editor/SceneBuilderJoints.cpp editor/SceneBuilderActuators.cpp
    editor/SceneBuilderSensors.cpp editor/SceneBuilderDevices.cpp
    editor/SceneBuilderControllers.cpp
    editor/ObjectInspector.h editor/ObjectInspector.cpp
    editor/InspectorWidgets.h editor/InspectorWidgets.cpp
    editor/NumberField.h editor/NumberField.cpp
    editor/PhysicsRoleUi.h   editor/PhysicsRoleUi.cpp
    editor/Icons.h           editor/Icons.cpp
    editor/ManyPanels.h      editor/ManyPanels.cpp
    editor/ClonePopover.h    editor/ClonePopover.cpp
    editor/ColliderGuides.h  editor/ColliderGuides.cpp
    editor/WorldPanel.h      editor/WorldPanel.cpp
    editor/StereoPanel.h     editor/StereoPanel.cpp
    editor/SignalPanel.h     editor/SignalPanel.cpp
    editor/PostChain.h        editor/PostChain.cpp
    editor/TexturePanel.h    editor/TexturePanel.cpp editor/TextureBumpPanel.cpp
    editor/MagnetController.h editor/MagnetController.cpp editor/SurfaceMagnet.h editor/SurfaceMagnet.cpp editor/NextHint.h editor/NextHint.cpp editor/EditTrace.h editor/EditTrace.cpp editor/JointTool.h editor/JointTool.cpp editor/AssemblyGhost.h editor/AssemblyGhost.cpp
    editor/PieMenu.h         editor/PieMenu.cpp
    editor/IkSolverView.h    editor/IkSolverView.cpp
    editor/CommandSearch.h   editor/CommandSearch.cpp
    editor/KeySheet.h   editor/KeySheet.cpp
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
    editor/ViewportLayout.cpp
    editor/ViewportPlay.cpp  editor/ViewportStereo.cpp editor/ViewportLens.cpp editor/TracedFrame.h editor/TracedFrame.cpp editor/AnimationRender.h editor/AnimationRender.cpp  editor/ViewportHud.cpp editor/ViewportLab.cpp editor/ViewportTextures.cpp editor/ViewportTextureDrop.cpp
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
    editor/SelfTestLayout.cpp editor/SelfTestGraph.cpp editor/SelfTestLab.cpp editor/SelfTestPlots.cpp editor/SelfTestJournal.cpp
    editor/SelfTestGoal.cpp editor/SelfTestTerminal.cpp editor/SelfTestStereo.cpp editor/SelfTestAnimation.cpp editor/SelfTestWorld.cpp editor/SelfTestHosts.cpp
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
    shaders/shadow.vert shaders/shadow.frag shaders/shadow-distance.vert shaders/shadow-distance.frag shaders/lines.vert shaders/lines.frag
    shaders/lens.frag shaders/post.vert shaders/post-ao.frag shaders/post-aoblur.frag shaders/post-bright.frag shaders/post-blur.frag shaders/post-composite.frag shaders/post-fxaa.frag)
  # Embed the application and toolbar icons so they travel with the executable.
  qt_add_resources(kinetica app_identity PREFIX "/app" BASE resources FILES
    resources/icons/kinetica-16.png resources/icons/kinetica-24.png resources/icons/kinetica-32.png resources/icons/kinetica-48.png
    resources/icons/kinetica-64.png resources/icons/kinetica-128.png resources/icons/kinetica-256.png
    resources/icons/menu-arrow.png resources/icons/menu-arrow@2x.png
    resources/icons/force-push.png
    resources/icons/lidar.png
    resources/icons/role-collider.png resources/icons/role-rigid.png resources/icons/collider-box.png
    resources/icons/body-dynamic.png resources/icons/body-kinematic.png resources/icons/body-static.png)
  if(WIN32) # the program's own icon: what Explorer, the taskbar and a shortcut show
    target_sources(kinetica PRIVATE resources/kinetica.rc)
  endif()
  # the GPU clock's: desktop OpenGL's timer queries, none on a phone's OpenGL ES - whose names come from GLES 3's header
  # (Qt's include GLES 2's)
  if(ANDROID)
    target_sources(kinetica PRIVATE editor/ViewportGpuClock_es.cpp)
    target_compile_options(kinetica PRIVATE -include GLES3/gl3.h)
    # the package carries data/ and the scene it plays (KE_GAME: game.kscene) as assets:/kinetica - unpackShipped
    # (Resources.h) puts them where the program reads files
    set(KE_GAME "" CACHE FILEPATH "the scene an Android package plays at its start")
    set(package ${CMAKE_CURRENT_BINARY_DIR}/android-package)
    file(REMOVE_RECURSE ${package}/assets/kinetica)
    file(COPY data DESTINATION ${package}/assets/kinetica)
    configure_file(packaging/android/AndroidManifest.xml ${package}/AndroidManifest.xml COPYONLY) # held sideways
    configure_file(packaging/android/src/org/kinetica/game/GameActivity.java ${package}/src/org/kinetica/game/GameActivity.java COPYONLY) # a pad's sticks
    if(KE_GAME) # and its files/ beside it, as build-game.sh packs them
      configure_file(${KE_GAME} ${package}/assets/kinetica/game.kscene COPYONLY)
      get_filename_component(game_dir ${KE_GAME} DIRECTORY)
      if(EXISTS ${game_dir}/files)
        file(COPY ${game_dir}/files DESTINATION ${package}/assets/kinetica)
      endif()
    endif()
    set_target_properties(kinetica PROPERTIES QT_ANDROID_PACKAGE_SOURCE_DIR ${package})
  else()
    target_sources(kinetica PRIVATE editor/ViewportGpuClock.cpp)
  endif()
  # a game controller's platform half (Gamepad.h)
  if(ANDROID)
    target_sources(kinetica PRIVATE editor/Gamepad_android.cpp)
  elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_sources(kinetica PRIVATE editor/Gamepad_linux.cpp)
  else()
    target_sources(kinetica PRIVATE editor/Gamepad_none.cpp)
  endif()
  # the pseudo-terminal's platform half: one file each, no #ifdef (TerminalPty.h)
  if(WIN32)
    target_sources(kinetica PRIVATE editor/TerminalPty_win.cpp)
  else()
    target_sources(kinetica PRIVATE editor/TerminalPty_posix.cpp)
  endif()
  # a plugin and what it starts, one group (ProcessGroup.h)
  if(WIN32)
    target_sources(kinetica PRIVATE editor/ProcessGroup_win.cpp)
  elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_sources(kinetica PRIVATE editor/ProcessGroup_linux.cpp)
  else()
    target_sources(kinetica PRIVATE editor/ProcessGroup_posix.cpp)
  endif()
  target_link_libraries(kinetica PRIVATE kecore vterm Qt6::Core Qt6::Gui Qt6::GuiPrivate Qt6::Widgets Qt6::OpenGL Qt6::OpenGLWidgets Qt6::Network Qt6::Svg)
  add_dependencies(kinetica kinetica_c)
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
    tests/DeviceTests.cpp tests/StereoTests.cpp tests/InferenceTests.cpp tests/RenderTests.cpp
    tests/ElectroTests.cpp
    tests/PhysicsTests.cpp tests/SimTests.cpp tests/DriveTests.cpp tests/SensorSimTests.cpp tests/ColliderTests.cpp tests/ForceTests.cpp tests/MetamorphicTests.cpp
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
  # Keep the transcript's assembly_save out of the user's assembly library.
  set_tests_properties(ke_tests PROPERTIES ENVIRONMENT "APPDATA=${CMAKE_CURRENT_BINARY_DIR}/Testing/user-data")
  # Optional: normal editor and test builds do not require Lean or download tools.
  set(KE_LAKE_EXECUTABLE "lake" CACHE STRING "Lake command for the optional graph proof")
  add_custom_target(ke_graph_proof
    COMMAND "${CMAKE_COMMAND}" -E env MATHLIB_NO_CACHE_ON_UPDATE=1 "${KE_LAKE_EXECUTABLE}" --log-level=error build GraphOrder
    COMMAND "${CMAKE_COMMAND}" -E env "KE_TEST=orders and cycle witnesses"
            "KE_GRAPH_WITNESSES=${CMAKE_CURRENT_BINARY_DIR}/graph-witnesses.txt" "$<TARGET_FILE:ke_tests>"
    COMMAND "${KE_LAKE_EXECUTABLE}" env lean -DwarningAsError=true --run CheckGraphOrder.lean "${CMAKE_CURRENT_BINARY_DIR}/graph-witnesses.txt"
    COMMAND "${KE_LAKE_EXECUTABLE}" env lean -DwarningAsError=true --run DepthGuard.lean
            "${CMAKE_CURRENT_SOURCE_DIR}/examples/scenes/depz/depz_depth_guard.kscene.graph.json"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/formal"
    BYPRODUCTS "${CMAKE_CURRENT_BINARY_DIR}/graph-witnesses.txt"
    DEPENDS ke_tests
    VERBATIM)
endif()
