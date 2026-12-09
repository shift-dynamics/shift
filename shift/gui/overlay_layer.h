#ifndef SHIFT_GUI_OVERLAY_LAYER_H_
#define SHIFT_GUI_OVERLAY_LAYER_H_

#include <QImage>
#include <QRectF>
#include <QSize>
#include <QString>

#include <vector>

#include "shift/gui/scene.h"

namespace shift {
namespace gui {

/*!
@brief The overlay of a model drawn as an image the size of the frame, which
the viewport blends over what it rendered, after tone mapping

Each readout (SceneReadout) is drawn on one baseline: its label, its number
and its units (OverlayText), the number at size times the height of the
frame in the readout's weight, with tabular figures (OpenType feature tnum)
so that it keeps its width as its digits change, the label in capitals and
the units in the regular weight at label_size and units_size of it. The
readout stands on a rounded panel of its background, its corners rounded by
a quarter of the height of the number and padded by a third of it, or, where
the background is transparent, over a shadow of the text. The panel is placed
by its anchor at the readout's position, fractions of the width and height of
the frame from its top left.

The text is set in Inter, which the viewer holds in its resources (the inter
subproject, SIL Open Font License 1.1), or the family a readout names; without
Inter, in the system's sans serif. The image is premultiplied RGBA, the
colors as given, in sRGB.
*/
class OverlayLayer {
public:
  /*! \brief the image of the readouts with their texts, of size size */
  static QImage Draw(const std::vector<SceneReadout>& readouts,
                     const std::vector<OverlayText>& texts, const QSize& size);

  /*! \brief the rectangle (pixels) of the panel of readout with text in a
   * frame of size size */
  static QRectF Bounds(const SceneReadout& readout, const OverlayText& text,
                       const QSize& size);

  /*! \brief the family the readouts are set in by default: Inter, loaded from
   * the resources once, or the system's sans serif without it */
  static QString DefaultFamily();
};

} // namespace gui
} // namespace shift

#endif // SHIFT_GUI_OVERLAY_LAYER_H_
