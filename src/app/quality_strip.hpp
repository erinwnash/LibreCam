#pragma once

#include <QString>
#include <QWidget>
#include <vector>

namespace LibreCam {

// How well a tracker is matching its pattern, as it tracks: a bar that fills and goes from green
// to red as the perceived error (1 - match score) nears the limit where the tracker gives up, over a
// strip of the last frames, one column each. A track that is turning red wants a new pattern (G).
class QualityStrip : public QWidget {
  Q_OBJECT

 public:
  explicit QualityStrip(QWidget* parent = nullptr);
  /// The match scores of the latest frames (1 perfect), oldest first, and the score under which the
  /// tracker stops. Empty scores clear the strip. `label` says whose they are.
  void setScores(const std::vector<double>& scores, double stopScore, const QString& label);
  [[nodiscard]] QSize sizeHint() const override;
  [[nodiscard]] QSize minimumSizeHint() const override;

  /// Green (0 error) to red (1 = at the limit), as one colour.
  [[nodiscard]] static QColor colourFor(double severity);

 protected:
  void paintEvent(QPaintEvent* event) override;

 private:
  std::vector<double> m_scores;
  double m_stop = 0.75;
  QString m_label;
};

}  // namespace LibreCam
