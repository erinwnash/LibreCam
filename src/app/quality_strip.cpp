#include "quality_strip.hpp"

#include <QPainter>
#include <algorithm>

namespace LibreCam {

QualityStrip::QualityStrip(QWidget* parent) : QWidget(parent) {
  setToolTip(tr("How well the tracker matches its pattern as it works. Green is a good match; red is near the point "
                "where it gives up. A track going red wants a fresh pattern: step back to where it was good and "
                "press G."));
  setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
}

QSize QualityStrip::sizeHint() const {
  return QSize(300, 30);
}

QSize QualityStrip::minimumSizeHint() const {
  return sizeHint();
}

QColor QualityStrip::colourFor(double severity) {
  const double t = std::clamp(severity, 0.0, 1.0);
  // Hue 120 (green) through yellow to 0 (red); the middle is held a little long so "getting worse" shows.
  return QColor::fromHsvF((1.0 - t) / 3.0, 0.85, 0.95);
}

void QualityStrip::setScores(const std::vector<double>& scores, double stopScore, const QString& label) {
  m_scores = scores;
  m_stop = stopScore;
  m_label = label;
  update();
}

void QualityStrip::paintEvent(QPaintEvent*) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing, false);
  const QRect all = rect().adjusted(0, 0, -1, -1);
  p.fillRect(all, palette().color(QPalette::Base));
  p.setPen(palette().color(QPalette::Mid));
  p.drawRect(all);
  if (m_scores.empty()) {
    p.setPen(palette().color(QPalette::PlaceholderText));
    p.drawText(all.adjusted(6, 0, 0, 0), Qt::AlignVCenter | Qt::AlignLeft, tr("tracking quality: nothing tracked yet"));
    return;
  }
  const double limit = std::max(1e-3, 1.0 - m_stop);  // the error at which the tracker stops
  const auto severity = [limit](double score) { return std::clamp((1.0 - score) / limit, 0.0, 1.0); };
  const double now = severity(m_scores.back());
  // The bar: the filled part is how far the error is towards the limit.
  const QRect bar(all.left() + 2, all.top() + 2, all.width() - 4, 11);
  p.fillRect(bar, palette().color(QPalette::AlternateBase));
  p.fillRect(QRect(bar.left(), bar.top(), std::max(2, static_cast<int>(bar.width() * now)), bar.height()),
             colourFor(now));
  p.setPen(QColor(0, 0, 0, 160));
  p.drawText(bar.adjusted(4, 0, 0, 0), Qt::AlignVCenter | Qt::AlignLeft,
             tr("%1  match %2  error %3%").arg(m_label).arg(m_scores.back(), 0, 'f', 2).arg((1.0 - m_scores.back()) * 100.0, 0, 'f', 1));
  // The strip: one column per recent frame, taller and redder as the error grows.
  const QRect strip(all.left() + 2, bar.bottom() + 3, all.width() - 4, all.bottom() - bar.bottom() - 4);
  const int shown = std::min<int>(static_cast<int>(m_scores.size()), strip.width());
  for (int i = 0; i < shown; ++i) {
    const double s = severity(m_scores[m_scores.size() - static_cast<std::size_t>(shown) + static_cast<std::size_t>(i)]);
    const int h = std::max(1, static_cast<int>(strip.height() * std::max(0.12, s)));
    p.fillRect(QRect(strip.right() - shown + 1 + i, strip.bottom() - h + 1, 1, h), colourFor(s));
  }
}

}  // namespace LibreCam
