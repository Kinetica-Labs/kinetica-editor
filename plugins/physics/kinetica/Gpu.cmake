# Build only the mass solver. Use clang for PTX even in a GCC editor build.
find_program(KE_KP_CLANG NAMES clang++ REQUIRED)
set(KE_KP_ARCH sm_86 CACHE STRING "PTX architecture for the Kinetica backend")
set(kp_root "${CMAKE_CURRENT_SOURCE_DIR}/extern/kinetica-physics")
set(kp_gpu "${kp_root}/gpu")
file(GLOB_RECURSE kp_headers CONFIGURE_DEPENDS
  "${kp_root}/include/*.h" "${kp_root}/src/*.h" "${kp_gpu}/kernels/*.h" "${kp_gpu}/kernels/*.cu")
set(kp_ptx "${CMAKE_CURRENT_BINARY_DIR}/kinetica-physics/KernelsFloat.ptx")
add_custom_command(OUTPUT "${kp_ptx}"
  COMMAND "${KE_KP_CLANG}" -x cuda --cuda-device-only --cuda-gpu-arch=${KE_KP_ARCH} -nocudainc -nocudalib
    -std=c++17 -O3 -ffp-contract=off -fno-math-errno -DKP_REAL=float -include cstdlib
    "-I${kp_root}/include" "-I${kp_root}/src" -S -o "${kp_ptx}" "${kp_gpu}/kernels/Kernels.cu"
  DEPENDS ${kp_headers} VERBATIM)
add_custom_command(OUTPUT "${kp_ptx}.cpp"
  COMMAND "${CMAKE_COMMAND}" "-DIN=${kp_ptx}" "-DOUT=${kp_ptx}.cpp" -DNAME=kKernelsFloatPtx -P "${kp_gpu}/embed.cmake"
  DEPENDS "${kp_ptx}" "${kp_gpu}/embed.cmake" VERBATIM)

set(kp_sources CubeSystem CubeSystemBroadPhase CubeSystemColors CubeSystemIslands CubeSystemManifolds
  CubeSystemReport CubeSystemSolver CubeJoints CubeSleep CubeBodies CubeWide ShapeTable Device CudaDriver
  host/HostDriver host/HostKernels)
list(TRANSFORM kp_sources PREPEND "${kp_gpu}/")
list(TRANSFORM kp_sources APPEND ".cpp")
add_library(ke_kp_mass STATIC ${kp_sources} "${kp_ptx}.cpp")
target_include_directories(ke_kp_mass PUBLIC "${kp_gpu}" PRIVATE "${kp_root}/src")
target_compile_options(ke_kp_mass PRIVATE -O3 -ffp-contract=off -fno-math-errno -Wno-unknown-pragmas -Wno-attributes)
set_source_files_properties("${kp_gpu}/host/HostKernels.cpp" PROPERTIES OBJECT_DEPENDS "${kp_headers}")
target_link_libraries(ke_kp_mass PUBLIC kinetica-physics ${CMAKE_DL_LIBS})
target_link_libraries(ke_kp_facade PRIVATE ke_kp_mass)
target_compile_definitions(ke_kp_facade PRIVATE KE_KP_GPU)
