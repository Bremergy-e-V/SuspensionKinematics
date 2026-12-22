#pragma once

#include "model/HardpointGenerator.h"
#include "model/PushrodDesign.h"
#include "model/RockerDesign.h"

#include <QDialog>

#include <functional>
#include <optional>
#include <vector>

class QCheckBox;
class QDialogButtonBox;
class QDoubleSpinBox;
class QGridLayout;
class QLabel;
class QTimer;
class QTreeWidget;

namespace suspkin {

class RockerSketch;

/// Linkage > Rocker: each corner's rocker and damper as a part of its own --
/// the arms L1, L2 and L3 and their angles, the damper's angle and length --
/// with what placing it would do to the table beside it.
///
/// Like Generate from Design it is one-shot and previewed: nothing moves until
/// Place. A corner ticked here is a rigid part from then on, so dragging any
/// of its points drags the rocker; unticking it makes its points separate
/// points again, where they are.
class RockerDialog : public QDialog {
    Q_OBJECT

public:
    /// One column per corner of @p templ. A corner with a design in
    /// @p designs starts from it, its pivot where the table has the pivot now;
    /// one without starts from the rocker the table already has there, read
    /// back off its points, or from defaults. A corner whose pushrod places
    /// its rocker (@p pushrods) keeps the pushrod's inner end where it is: the
    /// pivot follows from the shape instead of being typed.
    RockerDialog(const std::vector<RockerDesign>& designs,
                 const std::vector<PushrodDesign>& pushrods, const LinkageTemplate& templ,
                 const MirrorSpec& mirror, const HardpointTable& current,
                 const HardpointTable& baseline, QWidget* parent = nullptr);

    /// The rockers ticked, as they stand in the dialog.
    std::vector<RockerDesign> designs() const;
    /// What Place would do. Empty, and not an error, when nothing is ticked.
    const DesignPlan& plan() const { return m_plan; }

public slots:
    void accept() override;

private:
    /// One number of a design, reached through an accessor because the pivot
    /// is a vector and the rest are plain members.
    struct Field {
        const char* heading; ///< starts a group when set
        const char* label;
        std::function<double&(RockerDesign&)> member;
        double minimum;
        double maximum;
        bool degrees;
        const char* tip;
    };
    struct Column {
        RockerDesign seed; ///< what the column opened with: its corner, its flags
        bool startsUsed = false; ///< the project has this rocker as a part already
        /// Where the pushrod ends, when the pushrod decides where the rocker is.
        std::optional<Vec3> pushrodEnd;
        bool axisFromPushrod = false; ///< and which way its axis lies
        QCheckBox* used = nullptr;
        QCheckBox* antiRollArm = nullptr;
        std::vector<QDoubleSpinBox*> spins; ///< one per field, in order
    };

    QWidget* buildDesigns();
    QWidget* buildPreview();
    /// A field of column @p column: editing it plans again and draws that
    /// column's rocker.
    QDoubleSpinBox* number(const Field& field, int column);
    void addHeading(QGridLayout* grid, int* row, const QString& text);
    /// The pushrod's hold on @p column's rocker, out of @p pushrods.
    void holdToPushrod(Column* column, const std::vector<PushrodDesign>& pushrods) const;
    /// Whether field @p index of @p column is worked out rather than typed.
    static bool isHeld(const Column& column, std::size_t index);
    /// The held fields, showing what they come to.
    void showHeldFields();
    /// The column's design as its fields have it now.
    RockerDesign designOf(const Column& column) const;
    void schedulePlan();
    void rebuildPlan();
    void showPlan();
    /// A column's fields are only open while its rocker is ticked.
    void syncEnabled();
    /// Draw the rocker of @p column, the one last touched.
    void showSketchOf(int column);

    const LinkageTemplate& m_templ;
    MirrorSpec m_mirror;
    const HardpointTable& m_current;
    const HardpointTable& m_baseline;

    std::vector<Field> m_fields;
    std::vector<Column> m_columns;

    RockerSketch* m_sketch = nullptr;
    int m_sketchColumn = 0;
    QLabel* m_summary = nullptr;
    QTreeWidget* m_preview = nullptr;
    QLabel* m_notes = nullptr;
    QDialogButtonBox* m_buttons = nullptr;
    QTimer* m_timer = nullptr;
    DesignPlan m_plan;
    bool m_loading = false;
};

} // namespace suspkin
