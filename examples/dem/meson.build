# the generator of the self-gravitating cloud of rocks (see readme.rst); not
# installed
executable(
  'dem-gravity-cloud',
  'make_gravity_cloud.cc',
  dependencies: [shift_core_dep, argagg_dep],
  implicit_include_directories: false,
  install: false,
)

# the aggregates of a recording of particles under their own gravity: their
# shapes, spins and orbits, and the energy
executable(
  'dem-aggregates',
  'report_aggregates.cc',
  dependencies: [shift_core_dep, argagg_dep, hdf5_dep],
  implicit_include_directories: false,
  install: false,
)

# the gravity and contact of the DEM against theory
executable(
  'dem-gravity-check',
  'check_gravity.cc',
  dependencies: [shift_core_dep, argagg_dep],
  implicit_include_directories: false,
  install: false,
)
