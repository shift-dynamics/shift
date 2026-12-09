# Inter, the typeface of the viewer's overlay (shift/gui/overlay_layer.h),
# under the SIL Open Font License 1.1 (LICENSE.txt of the release): the
# regular, semibold and bold weights with the license, copied next to a Qt
# resource file that lists them (inter_qrc), which the viewer compiles into
# its resources (prefix /fonts) so that a rendered overlay does not depend
# on the fonts installed
project('inter', version: '4.1', license: 'OFL-1.1')

inter_copies = []
inter_qrc_files = ''
foreach font : ['Inter-Regular.ttf', 'Inter-SemiBold.ttf', 'Inter-Bold.ttf']
  inter_copies += configure_file(input: 'extras' / 'ttf' / font, output: font,
                                 copy: true)
  inter_qrc_files += '    <file>' + font + '</file>\n'
endforeach
inter_copies += configure_file(input: 'LICENSE.txt',
                               output: 'Inter-LICENSE.txt', copy: true)
inter_qrc_files += '    <file>Inter-LICENSE.txt</file>\n'
inter_qrc = configure_file(
  output: 'fonts.qrc',
  command: ['python3', '-c',
            'import sys; open(sys.argv[1], "w").write(' +
            '"<RCC>\\n  <qresource prefix=\\"/fonts\\">\\n" + sys.argv[2] + ' +
            '"  </qresource>\\n</RCC>\\n")',
            '@OUTPUT@', inter_qrc_files],
)

inter_dep = declare_dependency()
meson.override_dependency('inter', inter_dep)
