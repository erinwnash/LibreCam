#include "track_panel.hpp"

#include <QSignalBlocker>
#include <algorithm>
#include <cmath>

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QEvent>
#include <QHeaderView>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSpinBox>
#include <QItemSelectionModel>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <optional>

namespace {
// Selects just this row. QTableView::selectRow reads the keys held at that moment and, with Shift down (as
// when Shift+Left/Right step a point and the list is refilled), extends the selection from the anchor to the
// row instead: that swept up most of the points.
void select_only_row(QTableWidget* table, int row) {
  const QModelIndex index = table->model()->index(row, 0);
  table->selectionModel()->select(index, QItemSelectionModel::ClearAndSelect | QItemSelectionModel::Rows);
  table->selectionModel()->setCurrentIndex(index, QItemSelectionModel::NoUpdate);
}
}  // namespace

namespace LibreCam {

namespace {

enum Column { kId, kName, kFrames, kRange, kError, kWeight, kState, kColumns };

// A cell that sorts by a number kept beside its text, so "10" comes after "2" and "-" (no value)
// sorts as the lowest.
class NumberItem : public QTableWidgetItem {
 public:
  NumberItem(const QString& text, double key) : QTableWidgetItem(text) {
    setData(Qt::UserRole + 1, key);
  }
  bool operator<(const QTableWidgetItem& other) const override {
    return data(Qt::UserRole + 1).toDouble() < other.data(Qt::UserRole + 1).toDouble();
  }
};

QString ranges_text(const std::vector<librecam::FrameRange>& ranges) {
  QStringList parts;
  for (const librecam::FrameRange& r : ranges) {
    parts << (r.first == r.last ? QString::number(r.first) : QStringLiteral("%1-%2").arg(r.first).arg(r.last));
  }
  return parts.isEmpty() ? QStringLiteral("-") : parts.join(QStringLiteral(", "));
}

QString state_text(const librecam::TrackRow& r) {
  if (r.weight <= 0.0) {
    if (r.off_reason == "vetting") {
      return QObject::tr("off: failed the check");
    }
    if (r.off_reason == "moving") {
      return QObject::tr("off: moving object");
    }
    return QObject::tr("off");
  }
  if (r.disabled > 0) {
    return r.off_reason == "moving" ? QObject::tr("on, moving stretch off")
                                    : QObject::tr("on, %1 frames off").arg(r.disabled);
  }
  if (r.bad) {
    return r.rms_px < 0.0 ? QObject::tr("BAD: no 3D point") : QObject::tr("BAD");
  }
  if (r.solved) {
    return QObject::tr("solved");
  }
  return r.length == 0 ? QObject::tr("not tracked") : QObject::tr("tracked");
}

}  // namespace

QString TrackPanel::describe(const librecam::TrackRow& r) {
  QString text;
  text += tr("%1 usable frames, %2 to %3\n").arg(r.length).arg(r.first_frame).arg(r.last_frame);
  text += tr("runs: %1\n").arg(ranges_text(r.ranges));
  QStringList keys;
  for (const int k : r.key_frames) {
    keys << QString::number(k);
  }
  text += tr("keys (decided by you or placed as start/end): %1\n").arg(keys.isEmpty() ? QStringLiteral("-") : keys.join(QStringLiteral(", ")));
  text += tr("matched %1, filled in %2, lost %3, outdated %4, switched off %5\n")
              .arg(r.tracked)
              .arg(r.interpolated)
              .arg(r.invalid)
              .arg(r.outdated)
              .arg(r.disabled);
  if (r.rms_px >= 0.0) {
    text += tr("error at the last solve: %1 px RMS, worst %2 px, biggest jump %3 px\n")
                .arg(r.rms_px, 0, 'f', 3)
                .arg(r.max_px, 0, 'f', 3)
                .arg(r.jump_px, 0, 'f', 3);
  } else {
    text += r.solved ? tr("error: not measured\n")
                     : tr("error: no 3D point from this track (solve, or it did not triangulate)\n");
  }
  text += r.mean_quality >= 0.0 ? tr("match quality: %1 on average (1 is best)\n").arg(r.mean_quality, 0, 'f', 2)
                                : tr("match quality: not scored\n");
  if (r.bad) {
    text += tr("The solve judged it bad. It has not been removed; weight 0 leaves it out.\n");
  }
  if (r.weight <= 0.0 && r.off_reason == "vetting") {
    text += tr("Switched off because tracking it forward and backward gave different answers. "
               "Press X to switch it back on.\n");
  } else if (r.off_reason == "moving") {
    text += tr("Switched off because it moves by itself (a person, a car), not with the scene. "
               "Press X to switch it back on; it is not judged again.\n");
  } else if (r.disabled > 0) {
    text += tr("%1 frames are switched off for the solve (Frames in the solve, in the Point menu, brings them back).\n")
                .arg(r.disabled);
  }
  return text;
}

TrackPanel::TrackPanel(QWidget* parent) : QWidget(parent) {
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(2, 2, 2, 2);
  m_table = new QTableWidget(0, kColumns, this);
  m_table->setHorizontalHeaderLabels({tr("#"), tr("Name"), tr("Frames"), tr("Range"), tr("Error px"), tr("Weight"), tr("State")});
  m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
  m_table->setSelectionMode(QAbstractItemView::ExtendedSelection);  // Shift and Ctrl pick several
  m_table->setContextMenuPolicy(Qt::CustomContextMenu);
  m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
  m_table->verticalHeader()->setVisible(false);
  m_table->installEventFilter(this);
  m_table->setSortingEnabled(true);  // click a header; worst error first is one click
  // Sorting moves rows under their hidden flags; the filter is applied again once it has.
  connect(m_table->horizontalHeader(), &QHeaderView::sortIndicatorChanged, this, [this] { applyFilter(); });
  m_table->horizontalHeader()->setStretchLastSection(true);
  m_table->setMinimumHeight(140);
  layout->addWidget(m_table, 3);

  m_form = new QWidget(this);
  auto* form = new QFormLayout(m_form);
  form->setContentsMargins(0, 0, 0, 0);
  m_name = new QLineEdit(m_form);
  m_weight = new QDoubleSpinBox(m_form);
  m_weight->setRange(0.0, 10.0);
  m_weight->setSingleStep(0.1);
  m_weight->setDecimals(2);
  m_weight->setToolTip(tr("How hard the solve leans on this track. 1 is normal, 0.5 doubtful, 0 leaves it out."));
  m_mode = new QComboBox(m_form);
  m_mode->addItems({tr("Pattern"), tr("Marker (symmetric spot)"), tr("Corner")});
  m_pattern = new QSpinBox(m_form);
  m_pattern->setRange(2, 200);
  m_pattern->setSuffix(tr(" px half size"));
  m_search = new QSpinBox(m_form);
  m_search->setRange(3, 400);
  m_search->setSuffix(tr(" px half size"));
  form->addRow(tr("Name"), m_name);
  form->addRow(tr("Weight"), m_weight);
  form->addRow(tr("Mode"), m_mode);
  form->addRow(tr("Pattern"), m_pattern);
  form->addRow(tr("Search"), m_search);
  layout->addWidget(m_form);

  auto* buttons = new QHBoxLayout();
  m_retrack = new QPushButton(tr("Track again (Shift+T)"), this);
  m_delete = new QPushButton(tr("Delete"), this);
  buttons->addWidget(m_retrack);
  buttons->addWidget(m_delete);
  layout->addLayout(buttons);
  m_details = new QLabel(this);
  m_details->setTextInteractionFlags(Qt::TextSelectableByMouse);
  m_details->setWordWrap(true);
  m_details->setAlignment(Qt::AlignTop | Qt::AlignLeft);
  layout->addWidget(m_details, 2);
  m_form->setEnabled(false);
  m_retrack->setEnabled(false);
  m_delete->setEnabled(false);

  connect(m_table, &QTableWidget::itemSelectionChanged, this, [this] {
    if (m_filling) {
      return;
    }
    const int id = selectedId();
    showDetails(id);
    emit selected(id);
    const std::vector<int> all = selectedIds();
    emit selectionChanged(QList<int>(all.begin(), all.end()));
  });
  connect(m_table, &QTableWidget::customContextMenuRequested, this, [this](const QPoint& at) {
    const QModelIndex under = m_table->indexAt(at);
    if (under.isValid() && !m_table->selectionModel()->isRowSelected(under.row())) {
      select_only_row(m_table, under.row());  // right click on a row outside the selection picks just it
    }
    emit contextRequested(m_table->viewport()->mapToGlobal(at));
  });
  connect(m_table, &QTableWidget::cellDoubleClicked, this, [this](int row, int) {
    const int id = m_table->item(row, kId)->data(Qt::UserRole).toInt();
    const auto found = std::find_if(m_rows.begin(), m_rows.end(), [&](const librecam::TrackRow& r) { return r.id == id; });
    if (found != m_rows.end() && found->first_frame >= 0) {
      emit frameRequested(found->first_frame);
    }
  });
  connect(m_weight, &QDoubleSpinBox::valueChanged, this, [this](double w) {
    if (!m_filling && selectedId() >= 0) {
      emit weightEdited(selectedId(), w);
    }
  });
  connect(m_name, &QLineEdit::editingFinished, this, [this] { emitSettings(); });
  connect(m_mode, &QComboBox::activated, this, [this] { emitSettings(); });
  connect(m_pattern, &QSpinBox::editingFinished, this, [this] {
    // The search box follows a pattern change in proportion (1.5 times the pattern: 10 px more pattern is 15 px more
    // search); set the search afterwards to change it on its own.
    const int p = m_pattern->value();
    if (m_patternWas > 0 && p != m_patternWas) {
      const double ratio = static_cast<double>(m_searchWas) / static_cast<double>(m_patternWas);
      const int search = std::max(p + 1, static_cast<int>(std::lround(m_searchWas + (p - m_patternWas) * ratio)));
      const QSignalBlocker quiet(m_search);
      m_search->setValue(search);
    }
    m_patternWas = p;
    m_searchWas = m_search->value();
    emitSettings();
  });
  connect(m_search, &QSpinBox::editingFinished, this, [this] {
    m_search->setValue(std::max(m_search->value(), m_pattern->value() + 1));
    m_searchWas = m_search->value();
    emitSettings();
  });
  connect(m_retrack, &QPushButton::clicked, this, [this] {
    if (selectedId() >= 0) {
      emit retrackRequested(selectedId());
    }
  });
  connect(m_delete, &QPushButton::clicked, this, [this] {
    if (selectedId() >= 0) {
      emit deleteRequested(selectedId());
    }
  });
}

bool TrackPanel::eventFilter(QObject* watched, QEvent* event) {
  if (watched == m_table && event->type() == QEvent::ShortcutOverride) {
    const auto* key = static_cast<QKeyEvent*>(event);
    if (key->key() == Qt::Key_Left || key->key() == Qt::Key_Right) {
      event->ignore();  // not the list's: a window shortcut may take it
      return true;
    }
  }
  return QWidget::eventFilter(watched, event);
}

int TrackPanel::selectedId() const {
  const auto rows = m_table->selectionModel()->selectedRows();
  if (rows.isEmpty()) {
    return -1;
  }
  const int current = m_table->currentRow();
  for (const QModelIndex& row : rows) {
    if (row.row() == current) {
      return m_table->item(current, kId)->data(Qt::UserRole).toInt();
    }
  }
  return m_table->item(rows.first().row(), kId)->data(Qt::UserRole).toInt();
}

std::vector<int> TrackPanel::selectedIds() const {
  std::vector<int> out;
  QList<QModelIndex> rows = m_table->selectionModel()->selectedRows();
  std::sort(rows.begin(), rows.end(), [](const QModelIndex& a, const QModelIndex& b) { return a.row() < b.row(); });
  for (const QModelIndex& row : rows) {
    out.push_back(m_table->item(row.row(), kId)->data(Qt::UserRole).toInt());
  }
  return out;
}

void TrackPanel::setFilter(librecam::PointFilter filter) {
  m_filter = filter;
  applyFilter();
}

void TrackPanel::applyFilter() {
  for (int row = 0; row < m_table->rowCount(); ++row) {
    const QTableWidgetItem* item = m_table->item(row, kId);
    if (item == nullptr) {
      continue;
    }
    const int id = item->data(Qt::UserRole).toInt();
    const auto found = std::find_if(m_rows.begin(), m_rows.end(), [&](const librecam::TrackRow& r) { return r.id == id; });
    m_table->setRowHidden(row, found != m_rows.end() && !librecam::matches_filter(*found, m_filter));
  }
}

void TrackPanel::stepSelection(int delta) {
  const int rows = m_table->rowCount();
  if (rows == 0) {
    return;
  }
  const auto selected = m_table->selectionModel()->selectedRows();
  int row = delta > 0 ? 0 : rows - 1;
  if (!selected.isEmpty()) {
    int current = m_table->currentRow();
    if (!m_table->selectionModel()->isRowSelected(current)) {
      current = selected.first().row();
    }
    row = ((current + delta) % rows + rows) % rows;
  }
  // Rows the filter hides are skipped.
  const int direction = delta > 0 ? 1 : -1;
  for (int tried = 0; tried < rows && m_table->isRowHidden(row); ++tried) {
    row = ((row + direction) % rows + rows) % rows;
  }
  select_only_row(m_table, row);
  m_table->scrollToItem(m_table->item(row, 0));
}

void TrackPanel::setSelection(const std::vector<int>& ids, int primary) {
  const bool was = m_filling;
  m_filling = true;
  m_table->clearSelection();
  int current = -1;
  for (int row = 0; row < m_table->rowCount(); ++row) {
    const int id = m_table->item(row, kId)->data(Qt::UserRole).toInt();
    if (std::find(ids.begin(), ids.end(), id) != ids.end()) {
      m_table->selectionModel()->select(m_table->model()->index(row, 0),
                                        QItemSelectionModel::Select | QItemSelectionModel::Rows);
      if (id == primary || current < 0) {
        current = row;
      }
    }
  }
  if (current >= 0) {
    m_table->setCurrentCell(current, 0, QItemSelectionModel::NoUpdate);
  }
  m_filling = was;
  const int id = selectedId();
  showDetails(id);
  emit selected(id);
  const std::vector<int> all = selectedIds();
  emit selectionChanged(QList<int>(all.begin(), all.end()));
}

void TrackPanel::setTrackingEnabled(bool enabled) {
  if (m_trackingEnabled == enabled) {
    return;
  }
  m_trackingEnabled = enabled;
  showDetails(selectedId());
}

void TrackPanel::select(int id) {
  for (int row = 0; row < m_table->rowCount(); ++row) {
    if (m_table->item(row, kId)->data(Qt::UserRole).toInt() == id) {
      select_only_row(m_table, row);
      return;
    }
  }
  m_table->clearSelection();
}

void TrackPanel::emitSettings() {
  if (m_filling || selectedId() < 0) {
    return;
  }
  emit settingsEdited(selectedId(), m_name->text(), m_mode->currentIndex(), m_pattern->value(), m_search->value());
}

void TrackPanel::setRows(const std::vector<librecam::TrackRow>& rows) {
  const int keep = selectedId();
  const std::vector<int> keep_all = selectedIds();
  m_filling = true;
  m_table->setSortingEnabled(false);  // rows are filled by index; sorting is put back after
  m_rows = rows;
  m_table->setRowCount(static_cast<int>(rows.size()));
  for (int i = 0; i < static_cast<int>(rows.size()); ++i) {
    const librecam::TrackRow& r = rows[static_cast<std::size_t>(i)];
    const auto put = [&](int column, const QString& text, std::optional<double> key = std::nullopt) {
      auto* item = key.has_value() ? new NumberItem(text, *key) : new QTableWidgetItem(text);
      item->setData(Qt::UserRole, r.id);
      if (r.bad) {
        item->setForeground(QColor(255, 120, 110));
      } else if (r.weight <= 0.0) {
        item->setForeground(QColor(165, 165, 165));
      }
      m_table->setItem(i, column, item);
    };
    put(kId, QString::number(r.id), r.id);
    put(kName, QString::fromStdString(r.name));
    put(kFrames, QString::number(r.length), r.length);
    put(kRange, r.first_frame < 0 ? QStringLiteral("-") : QStringLiteral("%1-%2").arg(r.first_frame).arg(r.last_frame));
    put(kError, r.rms_px < 0.0 ? QStringLiteral("-") : QString::number(r.rms_px, 'f', 3), r.rms_px);
    put(kWeight, QString::number(r.weight, 'g', 3), r.weight);
    put(kState, state_text(r));
  }
  m_table->resizeColumnsToContents();
  m_table->setSortingEnabled(true);
  applyFilter();
  m_filling = false;
  if (keep_all.size() > 1) {
    setSelection(keep_all, keep);
  } else {
    select(keep);
  }
  showDetails(selectedId());
}

void TrackPanel::showDetails(int id) {
  const auto found = std::find_if(m_rows.begin(), m_rows.end(), [&](const librecam::TrackRow& r) { return r.id == id; });
  const bool any = found != m_rows.end();
  m_form->setEnabled(any);
  m_retrack->setEnabled(any && found->has_tracker && m_trackingEnabled);
  m_delete->setEnabled(any);
  if (!any) {
    m_details->setText(tr("No track selected."));
    return;
  }
  const bool was = m_filling;
  m_filling = true;
  m_name->setText(QString::fromStdString(found->name));
  m_weight->setValue(found->weight);
  m_mode->setCurrentIndex(static_cast<int>(found->mode));
  m_pattern->setValue(static_cast<int>(found->pattern_half));
  m_search->setValue(static_cast<int>(found->search_half));
  m_patternWas = m_pattern->value();
  m_searchWas = m_search->value();
  m_mode->setEnabled(found->has_tracker && m_trackingEnabled);
  m_pattern->setEnabled(found->has_tracker && m_trackingEnabled);
  m_search->setEnabled(found->has_tracker && m_trackingEnabled);
  m_name->setEnabled(found->has_tracker);
  m_filling = was;
  m_details->setText(describe(*found));
}

}  // namespace LibreCam
