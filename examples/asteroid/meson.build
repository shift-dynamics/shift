# the generator of the asteroid regolith bed (see readme.rst); not installed
executable(
  'asteroid-bed',
  'make_bed.cc',
  dependencies: [shift_core_dep, argagg_dep],
  implicit_include_directories: false,
  install: false,
)

# how a bed of asteroid-bed lies: its surface, solid fraction and motion
executable(
  'asteroid-report',
  'report_bed.cc',
  dependencies: [shift_core_dep, argagg_dep],
  implicit_include_directories: false,
  install: false,
)

# a saved bed of asteroid-bed written again at rest, between its models
executable(
  'asteroid-rest',
  'rest_bed.cc',
  dependencies: [shift_core_dep, argagg_dep],
  implicit_include_directories: false,
  install: false,
)
