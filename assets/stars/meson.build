# the star catalog of the environment's stars (core::environment::Stars):
# the HYG database v4.0 (https://www.astronexus.com/hyg, Creative Commons
# Attribution-ShareAlike 4.0), not part of Shift's sources. Meson's wraps
# unpack what they download, and the catalog is a gzipped table, not an
# archive, so it is downloaded here instead: once, at configure time, into
# subprojects/packagecache as the wraps' downloads are, checked by its
# SHA-256 hash, then unzipped into the build tree. A model's stars without a
# catalog of their own use it. Without it (offline, or -Dstars=disabled) the
# sky is drawn without stars.
star_catalog = ''
if get_option('stars').allowed()
  python = find_program('python3', 'python')
  fetch = files('fetch.py')
  url = 'https://raw.githubusercontent.com/astronexus/HYG-Database/' + \
        'c7f7f883fe678cc7680169a50ccd7dcc49b060ce/hyg/CURRENT/hygdata_v40.csv.gz'
  hash = '8e3ff9e67445e558a759b117910850cff1b1d4d492f45f715c2ee2db3d869bac'
  cached = meson.project_source_root() / 'subprojects' / 'packagecache' / \
           'hygdata_v40.csv.gz'
  r = run_command(python, fetch, 'download', url, hash, cached, check: false)
  if r.returncode() == 0
    catalog = custom_target(
      'star_catalog',
      output: 'hygdata_v40.csv',
      # the cached file only changes with its hash, here
      command: [python, fetch, 'gunzip', cached, '@OUTPUT@'],
      build_by_default: true,
      install: true,
      install_dir: get_option('datadir') / 'shift',
    )
    star_catalog = catalog.full_path()
  elif get_option('stars').enabled()
    error('star catalog: ' + r.stderr().strip())
  else
    warning('star catalog: ' + r.stderr().strip() +
            '; the sky is drawn without stars')
  endif
endif
