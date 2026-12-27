gtest_dep = dependency('gtest', main: false, required: get_option('tests'))
if not gtest_dep.found()
  subdir_done()
endif

test_sources = [
  'main.cc',
  'options.cc',
  'test_bitfield.cc',
  'test_examples.cc',
  'test_frame_orientation.cc',
  'test_excavator.cc',
  'test_specified_coordinates.cc',
  'contact/contact_record.cc',
  'contact/test_collision_geometry_input.cc',
  'contact/test_contact_force.cc',
  'contact/test_environment_contact.cc',
  'test_environment.cc',
  'test_follow_camera.cc',
  'test_stars.cc',
  'test_free_body.cc',
  'test_mass_properties.cc',
  'contact/test_contact_geometry.cc',
  'contact/test_contact_primitives.cc',
  'test_mesh_sharing.cc',
  'test_tire_iowa.cc',
  'test_tire_pac2002.cc',
  'terramechanics/test_scm.cc',
  'terramechanics/test_soil_contact.cc',
  'test_terrain.cc',
  'test_unique_names.cc',
  'test_find_file.cc',
  'test_include.cc',
  'test_joint_axis.cc',
  'test_screw_gear_joints.cc',
  'test_rigid_joint.cc',
  'test_elastic_coordinates.cc',
  'test_flex_body.cc',
  'test_nodal_body.cc',
  'test_ancf_body.cc',
  'test_beam_benchmarks.cc',
  'test_ancf_shell.cc',
  'test_ancf_layered_shell.cc',
  'test_ancf_bicubic_shell.cc',
  'test_ancf_implicit.cc',
  'test_ancf_tire.cc',
  'test_cable_contact.cc',
  'test_sparse_symmetric.cc',
  'test_fea_mesh.cc',
  'test_fea_reduction.cc',
  'test_flex_step.cc',
  'test_flex_mesh.cc',
  'test_flex_sliding.cc',
  'test_cad_triangulate.cc',
  'test_floating_joint.cc',
  'test_half_turn_loop.cc',
  'test_consistent_velocities.cc',
  'test_tree_solvers.cc',
  'test_light.cc',
  'test_beam.cc',
  'test_belt.cc',
  'test_refactor_criterion.cc',
  'test_implicit_residual.cc',
  'test_alpha_integrator.cc',
  'test_tangents.cc',
  'test_mesh_scale.cc',
  'test_simplify.cc',
  'test_aerodynamics.cc',
  'test_sound.cc',
  'test_applied_load.cc',
  'test_sensors.cc',
  'test_bushing.cc',
  'test_hydraulic_cylinder.cc',
  'test_rubber_mount.cc',
  'test_step_reader.cc',
  'test_cad_repair.cc',
  'contact/test_cad_contact.cc',
  'contact/test_cad_line_contact.cc',
  'contact/test_cad_round_contact.cc',
  'contact/test_cad_hard_contact.cc',
  'contact/test_cad_conformal_contact.cc',
  'contact/test_ray_cast.cc',
  'contact/test_terrain_contact.cc',
  'terramechanics/test_terramechanics.cc',
  'test_schedule.cc',
  'test_map.cc',
  'test_driver.cc',
  'test_interior_point.cc',
  'test_minimum_time.cc',
  'test_slide_equilibrium.cc',
  'test_scenery.cc',
  'test_load_progress.cc',
  'test_linearization.cc',
  'test_component_io.cc',
  'test_signal_chain.cc',
  'test_electric_motor.cc',
  'test_logger_outputs.cc',
  'test_checkpoint.cc',
  'test_overlay.cc',
  'test_lead_screw.cc',
  'test_yaml.cc',
  'test_gear_mesh.cc',
  'test_joint_force.cc',
  'test_journal_bearing.cc',
  'terramechanics/test_soil_tool.cc',
  'test_spline.cc',
  'test_spring_damper.cc',
  'test_thrust_collar.cc',
  'contact/test_stick_slip.cc',
  'test_powertrain.cc',
  'gpu/test_gpu.cc',
  'terramechanics/test_sph.cc',
  'fluid/test_sph_fluid.cc',
  'fluid/test_sph_fluid_terrain.cc', 'fluid/test_sph_fluid_scm.cc',
  'fluid/test_sph_fluid_load_filter.cc', 'fluid/test_sph_fluid_walls.cc',
  'fluid/test_still_waves.cc',
  'terramechanics/test_sph_terrain.cc',
  'dem/test_dem.cc',
  'dem/test_dem_model.cc',
  'dem/test_dem_gravity.cc',
  'dem/test_dem_aggregates.cc',
]
# the compute shader of the GPU tests, as a C initializer of SPIR-V words
if gpu_found
  test_sources += custom_target(
    'test_axpy_spirv',
    input: 'gpu/axpy.comp',
    output: 'axpy.comp.inc',
    command: [glslc, '--target-env=vulkan1.2', '-O', '-mfmt=c',
              '-o', '@OUTPUT@', '@INPUT@'],
  )
endif
# argagg_dep (shift/main): shift-test's own options (test/options.h)
test_deps = [shift_core_dep, gtest_dep, argagg_dep]

# tests of the viewer library, when it is built (option gui)
if not is_disabler(shift_gui_dep)
  test_sources += ['test_instance_bvh.cc', 'test_video_encoder.cc',
                   'test_embedded_texture.cc', 'test_camera.cc', 'test_liquid_optics.cc', 'test_drone.cc', 'test_log_model_save.cc', 'test_lamp_shadow.cc', 'test_dust.cc', 'test_dust_playback.cc', 'test_ground_look.cc', 'test_flames.cc',
                   'test_cad_scene.cc', 'test_video_trimmer.cc',
                   'terramechanics/test_scm_playback.cc', 'test_shader_layouts.cc',
                   'dem/test_dem_playback.cc',
                   'test_workspace_tree.cc', 'test_surface_noise.cc',
                   'test_opacity_micromap.cc',
                   'test_light_glow.cc', 'test_sky.cc', 'test_scene_placement.cc',
                   'test_overlay_playback.cc',
                   'test_ocean_waves.cc', 'test_flex_playback.cc', 'test_tire_conform.cc', 'test_tire_ring.cc',
                   'test_sparse_terrain_scene.cc', 'test_terrain_tree.cc',
                   'test_flex_gpu.cc', 'test_sound_tracks.cc',
                   'test_liquid_field.cc', 'test_wetness.cc', 'test_vegetation.cc',
                   'fluid/test_sph_fluid_playback.cc',
                   'fluid/test_still_waves_playback.cc',
                   'test_resume_playback.cc', 'test_liquid_crossing.cc']
  # shaders of the tests alone, beside the viewer's (shift/gui/shaders), whose
  # files they include; packed into a resource as the viewer's are
  test_shader_bundles = [custom_target(
    'test_liquid_crossing_qsb',
    input: '../shift/gui/shaders/test_liquid_crossing.comp',
    output: 'test_liquid_crossing.comp.qsb',
    command: [qsb, '--glsl', '310 es,430', '-o', '@OUTPUT@', '@INPUT@'],
    depend_files: files('../shift/gui/shaders/liquid.glsl',
                        '../shift/gui/shaders/still_waves.glsl'),
  )]
  test_shader_qrc = configure_file(
    input: '../shift/gui/shaders/shaders.qrc.in',
    output: 'test_shaders.qrc',
    configuration: {'FILES': '    <file>test_liquid_crossing.comp.qsb</file>\n'})
  test_sources += custom_target(
    'test_shader_resources',
    input: test_shader_qrc,
    output: 'qrc_test_shaders.cc',
    command: [rcc, '--name', 'test_shaders', '-o', '@OUTPUT@', '@INPUT@'],
    depends: test_shader_bundles,
  )
  test_deps += [shift_gui_dep]
endif

shift_test = executable(
  'shift-test',
  test_sources,
  dependencies: test_deps,
  implicit_include_directories: false,
)

# the contact tests that take longest (15 s to 2 min each, in a release
# build): run as the benchmark contact_heavy, not with the regular tests
heavy_contact_tests = [
  'Faces/CurvedOnCurved.TiltedFlanksHaveNoJump/*',
  'Faces/CurvedOnCurved.FlanksHaveNoJump/*',
  'CadContact.TrackBenchmarksDoNotStall',
  'CadContact.LinksSettleOnTheSprocket',
  'CadRound.CornerOffAnEdgeHasNoStep',
]

# the DEM's simulations of particles settling, of a plate settling on them and
# of a wedge splitting them (2 s to 45 s each in a debug build): run as the
# benchmark dem_heavy. The regular tests keep the DEM's checks of single
# contacts, of the GPU against the CPU over a few steps, and a short run of
# a plate resting on particles in a model (DemModel.PlateRestsOnParticles)
heavy_dem_tests = [
  'Dem.ParticlesSettleInBox',
  'DemNsc.ParticlesSettleInBox',
  'DemNsc.StackRestsWithoutOverlap',
  'DemNsc.GpuParticlesSettleInBox',
  'DemHull.RocksSettleInBox',
  'DemModel.PlateSettlesOnParticles',
  'DemModel.NscPlateSettlesOnParticles',
  'DemModel.GpuNscPlateSettlesOnParticles',
  'DemModel.GpuMatchesCpu',
  'DemModel.SettledParticlesStayAtRest',
  'DemModel.WedgeHullSplitsParticles',
  'DemModel.NscWedgeHullSplitsParticles',
]

# the SPH soil's long runs on the GPU (10 s to 75 s each, in a release
# build), against measurements and at rest: run as the benchmark sph_heavy.
# The regular tests keep short runs of the soil (SphTerrain.StaysAtRest,
# PlateRestsOnTheSoil, SpilledSoilLandsOnTheScm; Sph.GpuMatchesCpu,
# BodyPressesIntoTheSoil)
heavy_sph_tests = [
  'Sph.BlockCarriesItsWeight',
  'Sph.ColumnCollapseRunout',
  'Sph.HeapSettlesNearTheFrictionAngle',
  'SphTerrain.PlateSettlesOnTheSoil',
]

# everything except the per-model cases, which are registered one by one
# below, the speed benchmarks and the heavy tests, split into shards that
# meson runs in parallel (gtest's sharding: shard k runs every
# shift_test_shards-th test from the k-th); each shard has its own temporary
# directory (main.cc)
shift_test_shards = 24
foreach k : range(shift_test_shards)
  test('shift-test-@0@'.format(k), shift_test,
       args: ['--gtest_filter=-Examples/*:CadSpeed.*:DemSpeed.*:SolverSpeed.*:'
              + ':'.join(heavy_contact_tests + heavy_dem_tests
                       + heavy_sph_tests)],
       env: ['GTEST_TOTAL_SHARDS=@0@'.format(shift_test_shards),
             'GTEST_SHARD_INDEX=@0@'.format(k)],
       suite: 'unit',
       timeout: 3600)
endforeach

benchmark('contact_heavy', shift_test,
          args: ['--gtest_filter=' + ':'.join(heavy_contact_tests)],
          timeout: 0)
benchmark('dem_heavy', shift_test,
          args: ['--gtest_filter=' + ':'.join(heavy_dem_tests)],
          timeout: 0)
benchmark('sph_heavy', shift_test,
          args: ['--gtest_filter=' + ':'.join(heavy_sph_tests)],
          timeout: 0)

# the time contact of CAD surfaces takes, in the hard cases of
# test/contact/test_cad_hard_contact.cc
benchmark('cad_contact_speed', shift_test,
          args: ['--gtest_filter=CadSpeed.*'], timeout: 0)

# the speed of the GPU DEM solver (test/dem/test_dem.cc)
benchmark('dem_speed', shift_test,
          args: ['--gtest_filter=DemSpeed.Gpu'], timeout: 0)

# the speed of the particles' gravity on the GPU (test/dem/test_dem_gravity.cc)
benchmark('dem_gravity', shift_test,
          args: ['--gtest_filter=DemSpeed.GravityTree'], timeout: 0)

# smooth against non-smooth contact on the CPU (test/dem/test_dem.cc)
benchmark('dem_nsc', shift_test,
          args: ['--gtest_filter=DemSpeed.NscAgainstSmc'], timeout: 0)

# the non-smooth method on the GPU against the CPU (test/dem/test_dem.cc)
benchmark('dem_nsc_gpu', shift_test,
          args: ['--gtest_filter=DemSpeed.NscGpu'], timeout: 0)

# a rock (the convex hull of a mesh) thrown into 186,000 particles, and a
# million particles falling into place, on the GPU (test/dem/test_dem_model.cc)
benchmark('dem_rock', shift_test,
          args: ['--gtest_filter=DemSpeed.RockInParticles'], timeout: 0)
benchmark('dem_million', shift_test,
          args: ['--gtest_filter=DemSpeed.MillionParticles'], timeout: 0)
# 100,000 convex hull rocks settling, and a block dropped on them, on the
# GPU (test/dem/test_dem_model.cc)
benchmark('dem_rocks', shift_test,
          args: ['--gtest_filter=DemSpeed.BlockOnRocks'], timeout: 0)

# the time of one evaluation of the equations of motion of trees without
# closed loops by the rnca, aba and dca solvers (test/test_tree_solvers.cc)
benchmark('solver_speed', shift_test,
          args: ['--gtest_filter=SolverSpeed.*'], timeout: 0)

# the GPU tests on Mesa's software Vulkan driver, lavapipe, so that they run
# without a GPU (on Arch Linux: the vulkan-swrast package)
if gpu_found
  lavapipe_icd = ''
  foreach d : ['/usr/share/vulkan/icd.d', '/usr/local/share/vulkan/icd.d',
               '/etc/vulkan/icd.d']
    foreach f : ['lvp_icd.x86_64.json', 'lvp_icd.aarch64.json', 'lvp_icd.json']
      if lavapipe_icd == '' and fs.exists(d / f)
        lavapipe_icd = d / f
      endif
    endforeach
  endforeach
  if lavapipe_icd != ''
    # the Vulkan loader reads which drivers to load from the environment
    test('gpu-lavapipe', shift_test,
         args: ['--gtest_filter=Gpu.*', '--gpu-device', 'llvmpipe',
                '--gpu-required'],
         env: ['VK_DRIVER_FILES=' + lavapipe_icd,
               'VK_ICD_FILENAMES=' + lavapipe_icd],
         timeout: 600)
  else
    message('lavapipe (Mesa\'s software Vulkan driver) not found: no '
            + 'gpu-lavapipe test')
  endif
endif

# the viewer's compute shaders of flexible bodies and of the ray traced
# liquid's field on Mesa's software OpenGL (llvmpipe), so that they run
# without a GPU; skipped without OpenGL 4.3
if not is_disabler(shift_gui_dep)
  test('flex-gpu-llvmpipe', shift_test,
       args: ['--gtest_filter=FlexGpu.*:LiquidField.*'],
       env: ['LIBGL_ALWAYS_SOFTWARE=1', '__GLX_VENDOR_LIBRARY_NAME=mesa'],
       timeout: 300)
endif

# one meson test per model in examples/ (test_examples.cc discovers the same
# files at run time); re-run `meson setup --reconfigure` after adding a model
example_models = run_command(
  find_program('find'), shift_examples_dir, '(', '-name', '*.json', '-o',
  '-name', '*.yaml', '-o', '-name', '*.yml', ')',
  check: true,
).stdout().strip().split('\n')

# models that are demonstrations only, never tests nor benchmarks: the
# gravity cloud is a long n-body run, and even three of its output
# intervals take hours in a debug build (keep in step with NotTests() in test/test_examples.cc)
not_tests = [
  'dem/gravity_cloud/gravity_cloud.json',
]

# models known not to run yet; they are expected to fail so the suite stays
# green, and meson reports an unexpected pass once they are fixed
known_failures = {}

# large stress models, too slow for the regular suite in a debug build; run
# them with `meson test -C build --benchmark`
stress_models = [
  'collision/collision_test_50.json',
  'collision/collision_test_50_free.json',
  'collision/collision_test_500.json',
  'collision/collision_test_5000.json',
  'collision/collision_test_500_free.json',
  'collision/collision_test_skull_50.json',
  'collision/collision_test_skull_50_free.json',
  'collision/collision_test_skull_500.json',
  'collision/collision_test_skull_5000.json',
  'collision/collision_test_skull_500_free.json',
  'cad/track_frame.json',
  'cad/track_loop.json',
  # the simulations of CadRound.TorusRollsAlongTheChannel and
  # CadRound.ThreadedTorusSlidesAlongTheTube, for the viewer
  'cad/torus_channel.json',
  'cad/torus_tube.json',
  # a frictionless nut screwing itself down a bolt (CadHard): each step
  # evaluates the whole helical thread of contact
  'cad/nut_on_bolt.json',
  'terramechanics/track_frame_scm.json',
  'terramechanics/track_frame_scm_fine.json',
  # SPH soil on the GPU
  'terramechanics/sph_blade.json',
  # the excavator driving on its tracks of STEP links over dry sand
  'excavator/excavator_drive.json',
]

# models whose implicit steps are costly (each solves the condensed carcass
# from its tangents): run for their first three output intervals, 3 ms of
# the tire's free fall, about 20 s (bilinear) and 60 s (bicubic) here
short_models = [
  # the HMMWV's ANCF tire, 5400 elastic coordinates (AncfTire.HmmwvExample
  # evaluates its state derivatives)
  'ancf_tire/ancf_tire.json',
  # the same tire bicubic, 6930 (AncfTire.HmmwvBicubicExample)
  'ancf_tire/ancf_tire_bicubic.json',
]

foreach model_path : example_models
  model = model_path.replace(shift_examples_dir + '/', '')
  case = model
  foreach c : ['/', '.', '-']
    case = case.replace(c, '_')
  endforeach
  args = ['--gtest_filter=Examples/Model.Simulates/' + case]
  if model in not_tests
    # not a test
  elif model in stress_models
    benchmark(model, shift_test, args: args, suite: 'examples', timeout: 0)
  elif model in short_models
    test(
      model,
      shift_test,
      args: args + ['--time-span', '0.001'],
      suite: 'examples',
      timeout: 600,
    )
  else
    test(
      model,
      shift_test,
      args: args + ['--time-span', '0.1'],
      suite: 'examples',
      should_fail: known_failures.has_key(model),
      timeout: 600,
    )
  endif
endforeach
