#include "app/PushrodDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QTreeWidget>
#include <QVBoxLayout>

namespace suspkin {
namespace {

constexpr PushrodLayout kLayouts[] = { PushrodLayout::Rocker, PushrodLayout::InlineDamper,
                                       PushrodLayout::DamperOnly };

QString layoutLabel(PushrodLayout layout)
{
    switch (layout) {
    case PushrodLayout::Rocker: return PushrodDialog::tr("Pushrod to rocker");
    case PushrodLayout::InlineDamper: return PushrodDialog::tr("Pushrod and damper in line");
    case PushrodLayout::DamperOnly: return PushrodDialog::tr("Damper only");
    }
    return QString();
}

constexpr RockerPlacement kPlacements[] = { RockerPlacement::FollowsSquare,
                                            RockerPlacement::Follows, RockerPlacement::Stays };

QString placementLabel(RockerPlacement placement)
{
    switch (placement) {
    case RockerPlacement::FollowsSquare: return PushrodDialog::tr("Placed by the pushrod, axis square to it");
    case RockerPlacement::Follows: return PushrodDialog::tr("Placed by the pushrod, axis kept");
    case RockerPlacement::Stays: return PushrodDialog::tr("Stays where it is");
    }
    return QString();
}

int placementIndex(RockerPlacement placement)
{
    for (int i = 0; i < int(std::size(kPlacements)); ++i)
        if (kPlacements[i] == placement) return i;
    return 0;
}

int layoutIndex(PushrodLayout layout)
{
    for (int i = 0; i < int(std::size(kLayouts)); ++i)
        if (kLayouts[i] == layout) return i;
    return 0;
}

/// The stored design for @p corner, or a fresh one.
PushrodDesign seedFor(const std::vector<PushrodDesign>& stored, const QString& corner, bool* found)
{
    for (const PushrodDesign& design : stored) {
        if (design.corner != corner) continue;
        *found = true;
        return design;
    }
    *found = false;
    PushrodDesign fresh;
    fresh.corner = corner;
    return fresh;
}

} // namespace

PushrodDialog::PushrodDialog(const std::vector<PushrodDesign>& stored, const LinkageTemplate& templ,
                             const MirrorSpec& mirror, const HardpointTable& current,
                             const HardpointTable& baseline, ChassisSource chassis,
                             const std::vector<RockerDesign>& rockers,
                             QWidget* parent)
    : QDialog(parent),
      m_templ(templ),
      m_mirror(mirror),
      m_current(current),
      m_baseline(baseline),
      m_chassis(std::move(chassis)),
      m_rockers(rockers)
{
    setWindowTitle(tr("Pushrod and Damper"));

    auto* intro = new QLabel(
        tr("How each corner's spring is worked, and where its ends go. The ideal inboard end is "
           "square to the wishbone's pivot axis, in the plane the wishbone swings through; the "
           "height says where in that plane it meets the chassis, and the offsets move it from "
           "there. A rocker is moved to that end, unless it is to stay where it is. The "
           "outboard end goes on the line from the ball joint to the inboard end, or at an "
           "offset of your own from the ball joint."),
        this);
    intro->setWordWrap(true);

    m_preview = new QTreeWidget(this);
    m_preview->setHeaderLabels({ tr("Point"), tr("Change") });
    m_preview->setRootIsDecorated(false);
    m_preview->header()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    m_summary = new QLabel(this);
    m_summary->setWordWrap(true);
    m_notes = new QLabel(this);
    m_notes->setWordWrap(true);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel, this);
    m_place = buttons->addButton(tr("Place"), QDialogButtonBox::AcceptRole);
    connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

    auto* layout = new QVBoxLayout(this);
    layout->addWidget(intro);
    layout->addWidget(buildColumns(stored));
    layout->addWidget(m_summary);
    layout->addWidget(m_preview, 1);
    layout->addWidget(m_notes);
    layout->addWidget(buttons);

    m_replan = new QTimer(this);
    m_replan->setSingleShot(true);
    m_replan->setInterval(120);
    connect(m_replan, &QTimer::timeout, this, &PushrodDialog::replan);
    for (const Column& column : m_columns) enableFields(column);
    replan();
    resize(820, 820);
}

QDoubleSpinBox* PushrodDialog::spin(double value, double min, double max, const QString& tip)
{
    auto* box = new QDoubleSpinBox(this);
    box->setRange(min, max);
    box->setDecimals(1);
    box->setSuffix(tr(" mm"));
    box->setValue(value);
    box->setToolTip(tip);
    connect(box, &QDoubleSpinBox::valueChanged, this, [this] { m_replan->start(); });
    return box;
}

QWidget* PushrodDialog::buildColumns(const std::vector<PushrodDesign>& stored)
{
    auto* grid = new QWidget(this);
    auto* layout = new QGridLayout(grid);
    const QStringList rows = { tr("Layout"),        tr("Ball joint"),
                               tr("Rocker"),
                               tr("Inboard end, height at the chassis"),
                               tr("Clearance to chassis"),
                               tr("Where no chassis is hit, from centreline"),
                               tr("Inboard end, offset from ideal, forward (x)"),
                               tr("Inboard end, offset from ideal, inboard (y)"),
                               tr("Inboard end, offset from ideal, up (z)"),
                               tr("Outboard end"),
                               tr("On the line, inboard of the ball joint"),
                               tr("Offset from the ball joint, forward (x)"),
                               tr("Offset from the ball joint, inboard (y)"),
                               tr("Offset from the ball joint, up (z)"),
                               tr("Damper length, eye to eye") };
    for (int row = 0; row < rows.size(); ++row) layout->addWidget(new QLabel(rows[row], grid), row + 1, 0);

    std::vector<CornerSpec> corners = m_templ.corners;
    if (corners.empty()) corners.push_back(CornerSpec{});
    int col = 1;
    for (const CornerSpec& corner : corners) {
        bool found = false;
        const PushrodDesign seed = seedFor(stored, corner.token, &found);
        Column column;
        column.corner = corner.token;
        column.used = new QCheckBox(corner.label.isEmpty() ? corner.token : corner.label, grid);
        column.used->setChecked(found);
        column.layout = new QComboBox(grid);
        for (const PushrodLayout l : kLayouts) column.layout->addItem(layoutLabel(l));
        column.layout->setCurrentIndex(layoutIndex(seed.layout));
        column.arm = new QComboBox(grid);
        column.arm->addItem(tr("Upper wishbone"));
        column.arm->addItem(tr("Lower wishbone"));
        column.arm->setCurrentIndex(seed.arm == PickupArm::Lower ? 1 : 0);
        column.rocker = new QComboBox(grid);
        for (const RockerPlacement p : kPlacements) column.rocker->addItem(placementLabel(p));
        column.rocker->setCurrentIndex(placementIndex(seed.rocker));
        column.rocker->setToolTip(
            tr("Placed by the pushrod, the rocker is moved as one part, damper included, so that "
               "its pushrod arm ends where the pushrod does. Square, its axis is also turned so "
               "that the pushrod lies in the rocker's plane. Its shape stays what Linkage > "
               "Rocker says."));
        column.height = spin(seed.inboardHeight, -2000.0, 3000.0,
                             tr("The height the chassis is looked for at. Along the car the ideal "
                                "inboard end follows from the wishbone's pivot axis."));
        const QString idealTip = tr("How far the inboard end is from its ideal position, where the "
                                    "pushrod is square to the wishbone's pivot axis. Inboard is "
                                    "positive on either side of the car. Moved along the car or up, "
                                    "it stays the clearance off the chassis.");
        column.inboardShiftX = spin(seed.inboardShift.x, -1000.0, 1000.0, idealTip);
        column.inboardShiftY = spin(seed.inboardShift.y, -1000.0, 1000.0, idealTip);
        column.inboardShiftZ = spin(seed.inboardShift.z, -1000.0, 1000.0, idealTip);
        column.clearance = spin(seed.clearance, 0.0, 500.0,
                                tr("How far the chassis end stands off the chassis surface."));
        column.inboardY = spin(seed.inboardY, 0.0, 2000.0,
                               tr("Used when there is no chassis, or when looking inboard at the "
                                  "height given misses it -- below the floor, say."));
        column.offset = spin(seed.outboardOffset, 0.0, 1000.0,
                             tr("How far inboard of the ball joint, across the car, the outboard "
                                "end goes on its line."));
        column.outboardMode = new QComboBox(grid);
        column.outboardMode->addItem(tr("On the line to the inboard end"));
        column.outboardMode->addItem(tr("Custom offset from the ball joint"));
        column.outboardMode->setCurrentIndex(seed.customOutboard ? 1 : 0);
        column.outboardMode->setToolTip(
            tr("On the line, the pushrod points at the ball joint. A custom offset puts its "
               "outboard end anywhere on the wishbone, measured from the ball joint."));
        const QString shiftTip = tr("Where the outboard end is, measured from the ball joint. "
                                    "Inboard is positive on either side of the car.");
        column.shiftX = spin(seed.outboardShift.x, -1000.0, 1000.0, shiftTip);
        column.shiftY = spin(seed.outboardShift.y, -1000.0, 1000.0, shiftTip);
        column.shiftZ = spin(seed.outboardShift.z, -1000.0, 1000.0, shiftTip);
        column.damperLength = spin(seed.damperLength, 1.0, 2000.0,
                                   tr("The damper's length from eye to eye, laid off from the "
                                      "chassis end along the pushrod's line."));

        layout->addWidget(column.used, 0, col);
        QWidget* fields[] = { column.layout,        column.arm,           column.rocker,
                              column.height,        column.clearance,     column.inboardY,
                              column.inboardShiftX, column.inboardShiftY, column.inboardShiftZ,
                              column.outboardMode,  column.offset,        column.shiftX,
                              column.shiftY,        column.shiftZ,        column.damperLength };
        for (int row = 0; row < int(std::size(fields)); ++row) layout->addWidget(fields[row], row + 1, col);

        const std::size_t index = m_columns.size();
        connect(column.used, &QCheckBox::toggled, this, [this, index] {
            enableFields(m_columns[index]);
            m_replan->start();
        });
        connect(column.layout, &QComboBox::currentIndexChanged, this, [this, index] {
            enableFields(m_columns[index]);
            m_replan->start();
        });
        connect(column.arm, &QComboBox::currentIndexChanged, this, [this] { m_replan->start(); });
        connect(column.rocker, &QComboBox::currentIndexChanged, this, [this, index] {
            enableFields(m_columns[index]);
            m_replan->start();
        });
        connect(column.outboardMode, &QComboBox::currentIndexChanged, this, [this, index] {
            enableFields(m_columns[index]);
            m_replan->start();
        });
        m_columns.push_back(column);
        ++col;
    }
    return grid;
}

void PushrodDialog::enableFields(const Column& column)
{
    const bool used = column.used->isChecked();
    const PushrodLayout layout = kLayouts[column.layout->currentIndex()];
    const bool hasRocker = layout == PushrodLayout::Rocker;
    // A rocker that stays where it is says where the inboard end is.
    const bool placesInboard =
        !hasRocker || kPlacements[column.rocker->currentIndex()] != RockerPlacement::Stays;
    column.layout->setEnabled(used);
    column.arm->setEnabled(used);
    column.rocker->setEnabled(used && hasRocker);
    for (QDoubleSpinBox* inboard : { column.height, column.clearance, column.inboardY,
                                     column.inboardShiftX, column.inboardShiftY, column.inboardShiftZ })
        inboard->setEnabled(used && placesInboard);
    const bool custom = column.outboardMode->currentIndex() == 1;
    column.outboardMode->setEnabled(used);
    column.offset->setEnabled(used && !custom);
    for (QDoubleSpinBox* shift : { column.shiftX, column.shiftY, column.shiftZ })
        shift->setEnabled(used && custom);
    column.damperLength->setEnabled(used && layout == PushrodLayout::InlineDamper);
}

PushrodDesign PushrodDialog::designOf(const Column& column) const
{
    PushrodDesign design;
    design.corner = column.corner;
    design.layout = kLayouts[column.layout->currentIndex()];
    design.arm = column.arm->currentIndex() == 1 ? PickupArm::Lower : PickupArm::Upper;
    design.inboardHeight = column.height->value();
    design.rocker = kPlacements[column.rocker->currentIndex()];
    design.inboardShift = Vec3(column.inboardShiftX->value(), column.inboardShiftY->value(),
                               column.inboardShiftZ->value());
    design.clearance = column.clearance->value();
    design.inboardY = column.inboardY->value();
    design.outboardOffset = column.offset->value();
    design.customOutboard = column.outboardMode->currentIndex() == 1;
    design.outboardShift =
        Vec3(column.shiftX->value(), column.shiftY->value(), column.shiftZ->value());
    design.damperLength = column.damperLength->value();
    return design;
}

std::vector<PushrodDesign> PushrodDialog::designs() const
{
    std::vector<PushrodDesign> out;
    for (const Column& column : m_columns)
        if (column.used->isChecked()) out.push_back(designOf(column));
    return out;
}

void PushrodDialog::replan()
{
    m_plan = planPushrods(designs(), m_templ, m_mirror, m_current, m_baseline,
                          m_chassis ? m_chassis() : nullptr, m_rockers);
    showPlan();
}

void PushrodDialog::showPlan()
{
    m_preview->clear();
    m_place->setEnabled(m_plan.ok());
    if (!m_plan.ok()) {
        m_summary->setText(m_plan.points.error);
        m_notes->clear();
        return;
    }

    // The far side is worked out from the near side, and not listed.
    const auto farSideOf = [this](const QString& name, const QStringList& names) {
        for (const QString& other : names)
            if (mirroredName(other, m_mirror) == name) return true;
        return false;
    };
    int listed = 0;
    for (const DesignChange& change : m_plan.points.changes) {
        if (change.mirrored) continue;
        ++listed;
        QString what;
        switch (change.kind) {
        case DesignChange::Kind::Added: what = tr("new"); break;
        case DesignChange::Kind::Moved: what = tr("moves %1 mm").arg(change.distance, 0, 'f', 2); break;
        case DesignChange::Kind::Unchanged: what = tr("unchanged"); break;
        }
        if (change.handEdited) what += tr(" -- over your own edit");
        new QTreeWidgetItem(m_preview, { change.name, what });
    }
    int removed = 0;
    for (const QString& name : m_plan.removed) {
        if (farSideOf(name, m_plan.removed)) continue;
        ++removed;
        new QTreeWidgetItem(m_preview, { name, tr("taken out: this layout has no use for it") });
    }
    for (const QString& name : m_plan.unassigned)
        if (!farSideOf(name, m_plan.unassigned))
            new QTreeWidgetItem(m_preview, { name, tr("kept, no longer solved") });

    m_summary->setText(tr("%1 point(s) placed, %2 taken out. Each point's settings are written "
                          "too, so the corner is solved the way it is laid out.")
                           .arg(listed)
                           .arg(removed));
    m_notes->setText((m_plan.points.warnings + m_plan.angles).join(QLatin1Char('\n')));
}

} // namespace suspkin
