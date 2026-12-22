#pragma once

#include "geom/Vec3.h"
#include "model/HardpointConfig.h"
#include "model/HardpointGenerator.h"
#include "model/HardpointMirror.h"
#include "model/Linkage.h"
#include "model/RockerDesign.h"

#include <QJsonArray>
#include <QString>
#include <QStringList>

#include <optional>
#include <vector>

namespace suspkin {

class MeshQuery;

/// How a corner's spring is worked.
enum class PushrodLayout {
    Rocker,       ///< pushrod to a rocker, which works the damper (Linkage > Rocker)
    InlineDamper, ///< pushrod bolted to the damper's shaft: a strut, in line
    DamperOnly,   ///< no pushrod: the damper straight off the wishbone
};

QString pushrodLayoutToString(PushrodLayout layout);
PushrodLayout pushrodLayoutFromString(const QString& text,
                                      PushrodLayout fallback = PushrodLayout::Rocker);

/// Which wishbone's outer ball joint the outboard end is laid off from, and so
/// which wishbone carries it.
enum class PickupArm { Upper, Lower };

/// What becomes of the rocker a pushrod runs to.
enum class RockerPlacement {
    Stays,         ///< the pushrod runs to the rocker where it stands
    Follows,       ///< the rocker is moved to the pushrod's inner end
    FollowsSquare, ///< moved there, and its axis turned so the pushrod is in its plane
};

QString rockerPlacementToString(RockerPlacement placement);
RockerPlacement rockerPlacementFromString(const QString& text, RockerPlacement fallback);

/// One corner's pushrod or damper, the way it is laid out on a car:
///
/// - the **inboard** end goes at its ideal position plus an offset. Ideal is
///   square to the wishbone's pivot axis: in the plane the wishbone swings its
///   pickup through, which stands square on the wishbone's own plane, so the
///   pushrod never pulls it fore or aft. In that plane the height says where:
///   the chassis is looked for inboard at it, until it is hit, and stood off by
///   a clearance; where that finds no chassis (or there is none) the end goes
///   at a set distance from the centreline instead. With a rocker, the rocker
///   is moved to that end -- or, when it is to stay, the end is its pushrod
///   arm where it stands;
/// - the **outboard** end on the line from the chosen ball joint to the inboard
///   end, a given distance inboard of the ball joint in y -- or, when it is not
///   to point at the ball joint, anywhere: an offset from the ball joint in x,
///   y (inboard) and z.
///
/// In line, the damper's outer eye is on the same line, a damper's length from
/// the chassis end.
struct PushrodDesign {
    QString corner;
    PushrodLayout layout = PushrodLayout::Rocker;
    PickupArm arm = PickupArm::Upper;
    double inboardHeight = 450.0; ///< z of the chassis end, mm
    double clearance = 0.0;       ///< how far the chassis end stands off the chassis, mm
    /// The inboard end from its ideal position, mm: x forward, y *inboard*, z
    /// up. The chassis is looked for again at the shifted x and z, so an end
    /// moved along the chassis stays its clearance off it.
    Vec3 inboardShift;
    /// Whether the rocker goes where the pushrod ends. Layout::Rocker only.
    RockerPlacement rocker = RockerPlacement::FollowsSquare;
    /// Where the chassis end goes across the car when there is no chassis, or
    /// the look inboard misses it, as a distance from the centreline (the far
    /// side mirrored).
    double inboardY = 150.0;
    double outboardOffset = 40.0; ///< inboard of the ball joint in y, mm
    /// Put the outboard end at outboardShift from the ball joint instead of on
    /// the line to the inboard end.
    bool customOutboard = false;
    /// From the ball joint, mm: x forward, y *inboard*, z up -- inboard rather
    /// than left, so one set of numbers means the same on either side.
    Vec3 outboardShift;
    double damperLength = 200.0;  ///< eye to eye, for a damper in line, mm

    bool operator==(const PushrodDesign& other) const = default;
};

/// Where one design puts its points, on the near side.
struct PushrodPoints {
    bool ok = false;
    QString error;
    Vec3 ballJoint;
    Vec3 outboard; ///< the pushrod's outer end, or the damper's in DamperOnly
    Vec3 inboard;  ///< the chassis end, or the rocker's pushrod arm
    Vec3 damperEye;              ///< InlineDamper: where pushrod and damper meet
    bool inboardOnChassis = false; ///< found on the imported chassis, not set by inboardY
    /// Something the user should know that did not stop the layout: the look
    /// inboard missed the chassis, so the chassis end went at inboardY.
    QString warning;
};

/// The points @p design gives, from @p ballJoint and -- with a rocker that
/// stays where it is -- @p rockerPickup. @p chassis is what the chassis end is
/// looked for on, and @p armAxis the direction of the wishbone's pivot axis,
/// which the ideal pushrod is square to.
PushrodPoints layOutPushrod(const PushrodDesign& design, const Vec3& ballJoint,
                            const std::optional<Vec3>& rockerPickup, const MeshQuery* chassis,
                            const Vec3& armAxis = Vec3(1.0, 0.0, 0.0));

/// How a pushrod stands to its wishbone, in degrees. Square is 90 for both; the
/// second gets there only when the pushrod stands straight up off the wishbone.
struct PushrodAngles {
    double toPivotAxis = 0.0;
    double toArmPlane = 0.0;
};
PushrodAngles pushrodAngles(const Vec3& pushrod, const Vec3& armAxis, const Vec3& acrossArm);

/// What placing @p designs does to the project: the points, both sides; what
/// each of them is (the settings the solve reads); the points a layout without
/// a rocker has no use for; and which template parts become optional because
/// some corner no longer has them.
struct PushrodPlan {
    DesignPlan points;
    HardpointConfigMap config;    ///< entries to write, overwriting what is there
    QStringList removed;          ///< names taken out of the table
    QStringList unassigned;       ///< names left in, but no longer solved
    QStringList optionalParts;    ///< template part ids that must become optional
    std::vector<RockerDesign> rockers; ///< the rockers moved to their pushrods, as they now are
    QStringList angles;           ///< how each pushrod stands to its wishbone, as sentences

    bool ok() const { return points.ok(); }
};

/// The points of each corner's strut in line that are one place and move as
/// one -- the pushrod's inner end and the damper's eye -- by name, one group
/// per corner and side. Dragging one apart from the other would leave the
/// pushrod free to spin about its own line, and the corner unsolved.
std::vector<QStringList> pushrodGroups(const std::vector<PushrodDesign>& designs,
                                       const LinkageTemplate& templ, const MirrorSpec& mirror,
                                       const HardpointTable& table);

/// What placing @p designs does. @p rockers are the project's rocker designs: the
/// shapes of the rockers that are moved to their pushrods.
PushrodPlan planPushrods(const std::vector<PushrodDesign>& designs, const LinkageTemplate& templ,
                         const MirrorSpec& mirror, const HardpointTable& current,
                         const HardpointTable& baseline, const MeshQuery* chassis,
                         const std::vector<RockerDesign>& rockers = {});

QJsonArray pushrodDesignsToJson(const std::vector<PushrodDesign>& designs);
std::vector<PushrodDesign> pushrodDesignsFromJson(const QJsonArray& array);

} // namespace suspkin
