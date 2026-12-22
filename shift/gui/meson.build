# Qt 6 RHI (Vulkan) viewer; built as a static library linked into `shift`
qt6_dep = dependency('qt6', modules: ['Core', 'Gui', 'Widgets'], version: '>=6.7',
                     required: get_option('gui'))

shift_gui_dep = disabler()
if not qt6_dep.found()
  subdir_done()
endif

qt6 = import('qt6')

# video export encodes in process with the FFmpeg libraries
ffmpeg_dep = [
  dependency('libavformat'),
  dependency('libavcodec', version: '>=61.13'), # avcodec_get_supported_config
  dependency('libavutil'),
  dependency('libswscale'),
]

# sound: the run's sound sensors played as heard from the camera, with Qt
# Multimedia (LGPL, linked as a shared library), optional: without it the
# viewer is silent
audio_dep = dependency('qt6', modules: ['Multimedia'], required: false)
audio_sources = []
if audio_dep.found()
  audio_sources += 'audio_player.cc'
endif

# HDR sky images (OpenEXR), optional: without it a sky image is drawn as the
# gradient sky
openexr_dep = dependency('OpenEXR', required: false)
gui_cpp_args = []
if audio_dep.found()
  gui_cpp_args += '-DSHIFT_HAVE_AUDIO'
endif

# NVIDIA DLSS Super Resolution for the ray traced view (dlss.h), from the
# NVIDIA DLSS SDK subproject (subprojects/dlss.wrap), whose libraries exist
# for Linux on x86_64 and aarch64 only. The viewer checks at run time that
# the GPU and driver support it.
dlss_opt = get_option('dlss').disable_auto_if(
  host_machine.system() != 'linux' or
  host_machine.cpu_family() not in ['x86_64', 'aarch64'])
dlss_dep = dependency('dlss', required: dlss_opt, allow_fallback: true)
if dlss_dep.found()
  gui_cpp_args += [
    '-DSHIFT_HAVE_DLSS',
    '-DSHIFT_DLSS_LIBRARY_DIR="' + dlss_dep.get_variable('runtime_dir') + '"',
  ]
endif
if openexr_dep.found()
  gui_cpp_args += '-DSHIFT_HAVE_OPENEXR'
endif

# The RHI headers live in a versioned private include directory
qt_include_dir = run_command('pkg-config', '--variable=includedir', 'Qt6Core',
                             check: true).stdout().strip()
rhi_dir = qt_include_dir / 'QtGui' / qt6_dep.version() / 'QtGui'
if not fs.is_dir(rhi_dir)
  # a framework build of Qt (macOS) keeps them inside QtGui.framework
  qt_lib_dir = run_command('pkg-config', '--variable=libdir', 'Qt6Core',
                           check: true).stdout().strip()
  rhi_dir = qt_lib_dir / 'QtGui.framework/Headers' / qt6_dep.version() / 'QtGui'
endif
rhi_inc = include_directories(rhi_dir, is_system: true)

# Qt host tools (qsb, rcc) are not always in PATH
qt_tool_candidates = {'qsb': [], 'rcc': []}
foreach variable : ['host_bins', 'bindir', 'libexecdir']
  dir = run_command('pkg-config', '--variable=' + variable, 'Qt6Core',
                    check: false).stdout().strip()
  if dir != ''
    qt_tool_candidates = {
      'qsb': qt_tool_candidates['qsb'] + [dir / 'qsb'],
      'rcc': qt_tool_candidates['rcc'] + [dir / 'rcc'],
    }
  endif
endforeach
qsb = find_program(qt_tool_candidates['qsb'] + ['qsb6', 'qsb'])
rcc = find_program(qt_tool_candidates['rcc'] + ['rcc6', 'rcc'])

# GLSL -> Qt shader bundles, packed into a resource
shader_bundles = []
foreach shader : ['mesh.vert', 'mesh.frag', 'particle.vert',
                  'fluid_depth.vert', 'fluid_depth.frag', 'fluid_blur.frag',
                  'liquid_copy.frag', 'liquid_thickness.frag',
                  'fullscreen.vert', 'sky.frag', 'stars.vert', 'stars.frag',
                  'floor.vert', 'floor.frag', 'blit.frag', 'upscale.frag',
                  'raytrace.comp', 'liquid_clear.comp', 'liquid_scatter.comp',
                  'liquid_wet.comp', 'liquid_finalize.comp', 'liquid_bricks.comp',
                  'svgf_temporal.comp', 'svgf_variance.comp', 'svgf_atrous.comp',
                  'svgf_composite.comp', 'svgf_taa.comp', 'sun_shadow.comp',
                  'dlss_prepare.comp', 'rr_prepare.comp', 'rr_tonemap.comp',
                  'blur_motion.comp', 'blur_tile_max.comp',
                  'blur_neighbor_max.comp', 'motion_blur.comp',
                  'axes.vert',
                  'axes.frag', 'mesh_edges.vert', 'mesh_edges.frag',
                  'mesh_points.vert', 'mesh_points.frag', 'spider.frag',
                  'flex_deform.comp', 'flex_normals.comp', 'flex_peak.comp',
                  'flex_refit.comp',
                  'flex_field.comp', 'dust_light.comp', 'dust_view.comp',
                  'wet_touch.comp', 'wet_update.comp']
  shader_bundles += custom_target(
    shader.replace('.', '_') + '_qsb',
    input: 'shaders' / shader,
    output: shader + '.qsb',
    command: [qsb, '--glsl', '310 es,430', '-o', '@OUTPUT@', '@INPUT@'],
    depend_files: files('shaders/lights.glsl', 'shaders/cad_common.glsl',
                        'shaders/surfaces.glsl', 'shaders/environment.glsl',
                        'shaders/dust.glsl', 'shaders/dust_common.glsl',
                        'shaders/ground.glsl', 'shaders/water.glsl',
                        'shaders/fluid_common.glsl',
                        'shaders/liquid.glsl', 'shaders/liquid_field.glsl',
                        'shaders/hex_tiling.glsl',
                        'shaders/flex_common.glsl', 'shaders/tonemap.glsl',
                        'shaders/camera_lod.glsl',
                        'shaders/dlss_motion.glsl',
                        'shaders/blur_uniforms.glsl',
                        'shaders/wet_common.glsl', 'shaders/wet.glsl'),
  )
endforeach

# the soil surface over SPH particles: fluid.frag is mesh.frag shading it
shader_bundles += custom_target(
  'fluid_frag_qsb',
  input: 'shaders/mesh.frag',
  output: 'fluid.frag.qsb',
  command: [qsb, '--glsl', '310 es,430', '-DFLUID', '-o', '@OUTPUT@',
            '@INPUT@'],
  depend_files: files('shaders/lights.glsl', 'shaders/fluid_common.glsl',
                      'shaders/dust.glsl',
                      'shaders/hex_tiling.glsl', 'shaders/tonemap.glsl'),
)

# the surface of a clear liquid over SPH particles: liquid.frag is mesh.frag
# shading it; liquid_thickness.vert is fluid_depth.vert over the reach of
# the particles' Gaussians
shader_bundles += custom_target(
  'liquid_thickness_vert_qsb',
  input: 'shaders/fluid_depth.vert',
  output: 'liquid_thickness.vert.qsb',
  command: [qsb, '--glsl', '310 es,430', '-DTHICKNESS', '-o', '@OUTPUT@',
            '@INPUT@'],
  depend_files: files('shaders/fluid_common.glsl'),
)
shader_bundles += custom_target(
  'liquid_frag_qsb',
  input: 'shaders/mesh.frag',
  output: 'liquid.frag.qsb',
  command: [qsb, '--glsl', '310 es,430', '-DFLUID', '-DLIQUID', '-o',
            '@OUTPUT@', '@INPUT@'],
  depend_files: files('shaders/lights.glsl', 'shaders/fluid_common.glsl',
                      'shaders/dust.glsl',
                      'shaders/hex_tiling.glsl', 'shaders/tonemap.glsl'),
)

# terrain tessellation (Vulkan only, so SPIR-V only: GLSL ES 3.1 has no
# tessellation stages)
foreach shader : ['terrain.vert', 'terrain.tesc', 'terrain.tese']
  shader_bundles += custom_target(
    shader.replace('.', '_') + '_qsb',
    input: 'shaders' / shader,
    output: shader + '.qsb',
    command: [qsb, '-o', '@OUTPUT@', '@INPUT@'],
    depend_files: files('shaders/terrain_common.glsl'),
  )
endforeach

# CAD faces, tessellated from their exact surfaces (Vulkan only, as the
# terrain); cad.frag is mesh.frag with the trim test of CAD faces;
# cad_triangulate.comp makes their triangles for ray tracing and picking
foreach shader : ['cad.vert', 'cad.tesc', 'cad.tese', 'cad_triangulate.comp']
  shader_bundles += custom_target(
    shader.replace('.', '_') + '_qsb',
    input: 'shaders' / shader,
    output: shader + '.qsb',
    command: [qsb, '-o', '@OUTPUT@', '@INPUT@'],
    depend_files: files('shaders/cad_common.glsl', 'shaders/cad_uniforms.glsl',
                        'shaders/flex_field.glsl'),
  )
endforeach
# the ray tracer's triangles of a flexible body's CAD, deformed; with GLSL
# for the GPU test on OpenGL
shader_bundles += custom_target(
  'flex_cad_comp_qsb',
  input: 'shaders/flex_cad.comp',
  output: 'flex_cad.comp.qsb',
  command: [qsb, '--glsl', '430', '-o', '@OUTPUT@', '@INPUT@'],
  depend_files: files('shaders/cad_common.glsl', 'shaders/flex_field.glsl'),
)
# the surface of a terrain drawn by tessellation (Vulkan only, as the
# terrain): terrain.frag is mesh.frag with the terrain's surface, which
# hides the lights past a crest from the faces of pavement markers
shader_bundles += custom_target(
  'terrain_frag_qsb',
  input: 'shaders/mesh.frag',
  output: 'terrain.frag.qsb',
  command: [qsb, '-DTERRAIN', '-o', '@OUTPUT@', '@INPUT@'],
  depend_files: files('shaders/terrain_common.glsl', 'shaders/lights.glsl',
                      'shaders/surfaces.glsl', 'shaders/environment.glsl',
                        'shaders/dust.glsl', 'shaders/dust_common.glsl',
                      'shaders/ground.glsl', 'shaders/water.glsl',
                      'shaders/hex_tiling.glsl', 'shaders/tonemap.glsl'),
)
shader_bundles += custom_target(
  'cad_frag_qsb',
  input: 'shaders/mesh.frag',
  output: 'cad.frag.qsb',
  command: [qsb, '-DCAD', '-o', '@OUTPUT@', '@INPUT@'],
  depend_files: files('shaders/cad_common.glsl', 'shaders/lights.glsl',
                      'shaders/surfaces.glsl', 'shaders/environment.glsl',
                        'shaders/dust.glsl', 'shaders/dust_common.glsl',
                      'shaders/ground.glsl', 'shaders/water.glsl',
                      'shaders/hex_tiling.glsl', 'shaders/tonemap.glsl'),
)

# ray tracing in hardware (hardware_ray_tracing.h): raytrace.comp with ray
# queries, compiled to SPIR-V as a C initializer that the source includes;
# without glslc the viewer traces rays in compute shaders only
gui_sources = []
if glslc.found()
  gui_sources += custom_target(
    'raytrace_hardware_spirv',
    input: 'shaders/raytrace.comp',
    output: 'raytrace_hardware.comp.inc',
    command: [glslc, '--target-env=vulkan1.2', '-O', '-mfmt=c',
              '-DHARDWARE_RAY_QUERY', '-fshader-stage=compute',
              '-o', '@OUTPUT@', '@INPUT@'],
    depend_files: files('shaders/lights.glsl', 'shaders/cad_common.glsl',
                        'shaders/surfaces.glsl', 'shaders/environment.glsl',
                        'shaders/dust.glsl', 'shaders/dust_common.glsl',
                        'shaders/ground.glsl', 'shaders/water.glsl',
                        'shaders/flex_common.glsl',
                        'shaders/camera_lod.glsl', 'shaders/liquid.glsl'),
  )
  # the instances of its top level acceleration structure, written on the
  # device in every frame
  gui_sources += custom_target(
    'rt_instances_spirv',
    input: 'shaders/rt_instances.comp',
    output: 'rt_instances.comp.inc',
    command: [glslc, '--target-env=vulkan1.2', '-O', '-mfmt=c',
              '-fshader-stage=compute', '-o', '@OUTPUT@', '@INPUT@'],
    depend_files: files('shaders/camera_lod.glsl'),
  )
  gui_cpp_args += '-DSHIFT_HAVE_HARDWARE_RAY_TRACING'
endif

# rcc resolves the bundle paths relative to the qrc, so it lives next to them;
# it lists every bundle built above, so none can be left out of it
shader_qrc_files = ''
foreach bundle : shader_bundles
  shader_qrc_files += ('    <file>' + bundle.full_path().split('/')[-1] +
                       '</file>\n')
endforeach
shader_qrc = configure_file(input: 'shaders/shaders.qrc.in',
                            output: 'shaders.qrc',
                            configuration: {'FILES': shader_qrc_files})
shader_resources = custom_target(
  'shader_resources',
  input: shader_qrc,
  output: 'qrc_shaders.cc',
  command: [rcc, '--name', 'shaders', '-o', '@OUTPUT@', '@INPUT@'],
  depends: shader_bundles,
)

icon_resources = qt6.compile_resources(
  name: 'icons',
  sources: files('../../assets/icons/icons.qrc'),
)

# textures, pages and geometry any model can name, e.g.
# "texture_filename": "qrc:/textures/asphalt.jpg"
asset_resources = []
foreach asset : ['textures', 'html', 'geometry']
  asset_resources += qt6.compile_resources(
    name: asset,
    sources: files('../../assets' / asset / asset + '.qrc'),
  )
endforeach

# Inter, the typeface of the overlay, from the inter subproject
# (subprojects/inter.wrap, the release of the Inter project, SIL Open Font
# License 1.1), which copies the fonts next to the resource file it makes.
# Without it the overlay is drawn in the system's sans serif.
inter_proj = subproject('inter', required: false)
if inter_proj.found()
  asset_resources += custom_target(
    'font_resources',
    input: inter_proj.get_variable('inter_qrc'),
    output: 'qrc_fonts.cc',
    command: [rcc, '--name', 'fonts', '-o', '@OUTPUT@', '@INPUT@'],
    depend_files: inter_proj.get_variable('inter_copies'),
  )
endif

gui_moc = qt6.compile_moc(
  headers: ['playback_slider.h', 'video_trimmer.h', 'viewport.h', 'workspace.h'],
  include_directories: shift_inc,
  dependencies: qt6_dep,
)

shift_gui_lib = static_library(
  'shift_gui',
  'bvh.cc',
  'cad_scene.cc',
  'camera.cc',
  'dlss.cc',
  'drone.cc',
  'dust.cc',
  'dust_volume.cc',
  'flames.cc',
  'environment.cc',
  'flex_gpu.cc',
  'hardware_ray_tracing.cc',
  'liquid_optics.cc',
  'mode_window.cc',
  'opacity_micromap.cc',
  'overlay_layer.cc',
  'ocean_waves.cc',
  'playback_slider.cc',
  'scene.cc',
  'color_map.cc',
  'settings.cc',
  'simulation.cc',
  'sound_tracks.cc',
  'terrain_tree.cc',
  'video_encoder.cc',
  'video_trimmer.cc',
  'viewport.cc',
  'wet_surfaces.cc',
  'workspace.cc',
  gui_moc,
  gui_sources,
  audio_sources,
  include_directories: [shift_inc, rhi_inc],
  implicit_include_directories: false,
  cpp_args: gui_cpp_args,
  dependencies: [shift_core_dep, qt6_dep, ffmpeg_dep, openexr_dep, dlss_dep,
                 audio_dep],
)

# resources are compiled into the executable so their static initializers
# are not dropped by the linker
shift_gui_dep = declare_dependency(
  sources: [shader_resources, icon_resources, asset_resources],
  link_with: shift_gui_lib,
  include_directories: [shift_inc, rhi_inc],
  dependencies: [shift_core_dep, qt6_dep, ffmpeg_dep, openexr_dep, dlss_dep,
                 audio_dep],
  compile_args: gui_cpp_args, # SHIFT_HAVE_OPENEXR for the tests
)
