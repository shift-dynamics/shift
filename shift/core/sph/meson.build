core_src += files(
  'body_markers.cc',
  'cpu_solver.cc',
  'gpu_solver.cc',
  'sph.cc',
  'still_waves.cc',
  'surface_markers.cc',
)

# the compute shaders of the SPH soil, compiled to SPIR-V as C initializers
# (shift/core/sph/<name>.comp.inc)
if gpu_found
  foreach name : ['sph_bodies', 'sph_cell_sort', 'sph_count', 'sph_gather',
                  'sph_lift', 'sph_marker_targets', 'sph_markers',
                  'sph_momentum', 'sph_move_markers', 'sph_rates',
                  'sph_scatter', 'sph_travel_markers', 'sph_sweep',
                  'sph_height_scatter']
    core_src += custom_target(
      name + '_spirv',
      input: 'shaders' / name + '.comp',
      output: name + '.comp.inc',
      depend_files: files('shaders/sph_common.glsl'),
      command: [glslc, '--target-env=vulkan1.2', '-O', '-mfmt=c',
                '-I', meson.current_source_dir() / 'shaders',
                '-o', '@OUTPUT@', '@INPUT@'],
    )
  endforeach
endif
