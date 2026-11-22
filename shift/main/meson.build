argagg_dep = dependency('argagg')

# shift_cli and shift_viewer, for projects that take shift as a subproject
# (such as model collections that run their models in their tests)
shift_cli = executable(
  'shift-cli',
  'shift_cli.cc',
  dependencies: [shift_core_dep, argagg_dep],
  implicit_include_directories: false,
  install: true,
)
meson.override_find_program('shift-cli', shift_cli)

if shift_gui_dep.found()
  shift_viewer = executable(
    'shift',
    'shift.cc',
    dependencies: shift_gui_dep,
    implicit_include_directories: false,
    install: true,
  )
  meson.override_find_program('shift', shift_viewer)
endif
