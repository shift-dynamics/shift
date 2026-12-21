#include "shift/gui/overlay_layer.h"

#include <QColor>
#include <QFont>
#include <QFontDatabase>
#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>
#include <QStringList>

#include <algorithm>
#include <cmath>

namespace shift {
namespace gui {

QString shift::gui::OverlayLayer::DefaultFamily() {
  static const QString family = [] {
    QString loaded;
    for(const char* file : {":/fonts/Inter-Regular.ttf",
                            ":/fonts/Inter-SemiBold.ttf",
                            ":/fonts/Inter-Bold.ttf"}) {
      const int id = QFontDatabase::addApplicationFont(file);
      const QStringList families =
        id >= 0 ? QFontDatabase::applicationFontFamilies(id) : QStringList();
      if(loaded.isEmpty() && !families.isEmpty()) {
        loaded = families.front();
      }
    }
    return loaded.isEmpty()
             ? QFontDatabase::systemFont(QFontDatabase::GeneralFont).family()
             : loaded;
  }();
  return family;
}

static QColor ToColor(const float rgba[4]) {
  return QColor::fromRgbF(std::clamp(rgba[0], 0.f, 1.f),
                          std::clamp(rgba[1], 0.f, 1.f),
                          std::clamp(rgba[2], 0.f, 1.f),
                          std::clamp(rgba[3], 0.f, 1.f));
}

/* the font of a part of a readout, of pixel height pixels */
static QFont PartFont(const shift::gui::SceneReadout& readout, double pixels,
                      int weight, bool capitals) {
  QFont font(readout.font.empty()
               ? shift::gui::OverlayLayer::DefaultFamily()
               : QString::fromStdString(readout.font));
  font.setPixelSize(std::max(1, int(std::lround(pixels))));
  font.setWeight(QFont::Weight(weight));
  font.setFeature(QFont::Tag("tnum"), 1);
  font.setHintingPreference(QFont::PreferNoHinting);
  if(capitals) {
    font.setCapitalization(QFont::AllUppercase);
  }
  return font;
}

/* the parts of a readout laid out on one baseline */
struct OverlayParts {
  QFont label, number, units;
  QString label_text, number_text, units_text;
  double label_width = 0.0, number_width = 0.0, units_width = 0.0;
  double ascent = 0.0, descent = 0.0; /* of the number */
  double padding = 0.0, radius = 0.0;
  QRectF panel;     /* pixels */
  QPointF baseline; /* the start of the label on the baseline */
};

static OverlayParts Layout(const shift::gui::SceneReadout& readout,
                           const shift::gui::OverlayText& text,
                           const QSize& size) {
  OverlayParts parts;
  const double height = double(readout.size) * size.height();
  parts.label = PartFont(readout, height * readout.label_size, 400, true);
  parts.number = PartFont(readout, height, readout.weight, false);
  parts.units = PartFont(readout, height * readout.units_size, 400, false);
  parts.label_text = QString::fromStdString(text.label);
  parts.number_text = QString::fromStdString(text.number);
  parts.units_text = QString::fromStdString(text.units);
  const QFontMetricsF label(parts.label), number(parts.number),
    units(parts.units);
  parts.label_width = label.horizontalAdvance(parts.label_text);
  parts.number_width = number.horizontalAdvance(parts.number_text);
  parts.units_width = units.horizontalAdvance(parts.units_text);
  /* the height of the figures and of the descenders of the units */
  parts.ascent = number.capHeight();
  parts.descent = std::max(units.descent(), label.descent()) * 0.5;
  parts.padding = height / 3.0;
  parts.radius = height / 4.0;
  const double width = parts.label_width + parts.number_width +
                       parts.units_width + 2.0 * parts.padding;
  const double panel_height =
    parts.ascent + parts.descent + 2.0 * parts.padding;
  const double x = readout.position[0] * size.width() -
                   0.5 * (readout.anchor[0] + 1) * width;
  const double y = readout.position[1] * size.height() -
                   0.5 * (readout.anchor[1] + 1) * panel_height;
  parts.panel = QRectF(x, y, width, panel_height);
  parts.baseline = QPointF(x + parts.padding, y + parts.padding + parts.ascent);
  return parts;
}

QRectF shift::gui::OverlayLayer::Bounds(const SceneReadout& readout,
                                        const OverlayText& text,
                                        const QSize& size) {
  return Layout(readout, text, size).panel;
}

QImage shift::gui::OverlayLayer::Draw(const std::vector<SceneReadout>& readouts,
                                      const std::vector<OverlayText>& texts,
                                      const QSize& size) {
  QImage image(size, QImage::Format_RGBA8888_Premultiplied);
  image.fill(Qt::transparent);
  QPainter painter(&image);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.setRenderHint(QPainter::TextAntialiasing);
  const size_t n = std::min(readouts.size(), texts.size());
  for(size_t r = 0; r < n; r++) {
    const SceneReadout& readout = readouts[r];
    const OverlayParts parts = Layout(readout, texts[r], size);
    const bool panel = readout.background[3] > 0.f;
    if(panel) {
      QPainterPath path;
      path.addRoundedRect(parts.panel, parts.radius, parts.radius);
      painter.fillPath(path, ToColor(readout.background));
    }
    /* the parts along the baseline, over their shadow where there is no
    panel: offset down and right by a twentieth of the height of the number,
    at least a pixel */
    const double offset =
      std::max(1.0, double(readout.size) * size.height() / 20.0);
    const int passes = panel ? 1 : 2;
    for(int pass = 0; pass < passes; pass++) {
      const bool shadow = pass + 1 < passes;
      const QPointF shift = shadow ? QPointF(offset, offset) : QPointF();
      QPointF at = parts.baseline + shift;
      painter.setFont(parts.label);
      painter.setPen(ToColor(shadow ? readout.shadow : readout.label_color));
      painter.drawText(at, parts.label_text);
      at.rx() += parts.label_width;
      painter.setFont(parts.number);
      painter.setPen(ToColor(shadow ? readout.shadow : readout.color));
      painter.drawText(at, parts.number_text);
      at.rx() += parts.number_width;
      painter.setFont(parts.units);
      painter.drawText(at, parts.units_text);
    }
  }
  painter.end();
  return image;
}

} // namespace gui
} // namespace shift
