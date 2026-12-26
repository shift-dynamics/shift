core_src = files(
  'assembly.cc',
  'base.cc',
  'checkpoint.cc',
  'context.cc',
  'exception.cc',
  'factory.cc',
  'follow_camera.cc',
  'frame.cc',
  'jacobian.cc',
  'linearization.cc',
  'log.cc',
  'model_parameters.cc',
  'sparse_symmetric.cc',
  'substructure.cc',
  'supernodal.cc',
  'topology.cc',
  'units.cc',
  'utility.cc',
)

subdir('controller')
subdir('environment')
subdir('body')
subdir('cad')
subdir('collision_geometry')
subdir('constraint')
subdir('dem')
subdir('fea')
subdir('force_module')
subdir('geometry')
subdir('gpu')
subdir('integrator')
subdir('joint')
subdir('light')
subdir('logger')
subdir('overlay')
subdir('parameter')
subdir('sensor')
subdir('sound')
subdir('solver')
subdir('sph')
subdir('terrain')

core_deps = [
  ksl_dep,
  jsoncpp_dep,
  yaml_dep,
  assimp_dep,
  gvc_dep,
  cgraph_dep,
  hdf5_dep,
  cblas_dep,
  lapacke_dep,
  amd_dep,
  threads_dep,
  openmp_dep,
  qhull_dep,
  tiff_dep,
  step_dep,
  vulkan_dep,
]
if fea_found
  core_deps += [eigen_dep, spectra_dep, nglib_dep]
endif

# all of src/core is one library; modules register themselves with the
# factory from static initializers and Modules::is_initialized() keeps them
# linked in
shift_core = static_library(
  'shift_core',
  core_src,
  shift_config_h,
  include_directories: shift_inc,
  implicit_include_directories: false,
  dependencies: core_deps,
)

shift_core_dep = declare_dependency(
  link_with: shift_core,
  include_directories: shift_inc,
  dependencies: core_deps,
  sources: shift_config_h,
)
