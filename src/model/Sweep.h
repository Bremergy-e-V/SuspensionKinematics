#pragma once

#include "model/Compliance.h"
#include "model/Linkage.h"
#include "model/SuspensionSolver.h"

#include <QByteArray>
#include <QString>
#include <QStringList>

#include <optional>
#include <vector>

namespace suspkin {

/// What is being varied.
///
/// The three between them are what a suspension is signed off on: how it behaves
/// over a bump, how it behaves in a corner, and what the steering does to it.
enum class SweepKind {
    Bump,  ///< both wheels of the axle move together, in millimetres
    Roll,  ///< the body rolls, in degrees, and the two wheels move opposite ways
    Steer, ///< the rack moves, in millimetres, at a fixed ride height
};

QString sweepKindToString(SweepKind kind);
SweepKind sweepKindFromString(const QString& text, SweepKind fallback = SweepKind::Bump);
/// The unit the input is in, for an axis label.
QString sweepInputUnit(SweepKind kind);
/// What the input is called. With the tyres giving way a bump is no longer the
/// wheel's travel -- that is then a result -- but the body's against the road.
QString sweepInputLabel(SweepKind kind, bool tyresDeflect = false);

/// What a corner is made of, when the project says: the template, for which
/// points belong to which corner and which parts give, and the configuration,
/// for what joins what at every point. Without it a corner is solved from the
/// mechanism block's roles alone.
struct LinkageDescription {
    const LinkageTemplate* templ = nullptr;
    const HardpointConfigMap* config = nullptr;

    bool isEmpty() const { return !templ || !config || config->isEmpty(); }
};

/// One axle: the corner as the template names it, and its mirror.
///
/// Roll centre is the reason this exists rather than a bare pair of corners --
/// it is a property of an axle, not of a wheel, and it needs both sides at the
/// same instant.
class AxleSolver {
public:
    /// Bind @p mechanism for @p corner against @p table, both sides, taking the
    /// far side from @p mirror the same way the parts do. A side the table does
    /// not hold is simply absent; that is a workbook with one axle done, not an
    /// error.
    ///
    /// @p steeringDeclared is whether the template says anything anywhere about
    /// which axles are steered (@ref LinkageTemplate::steeringDeclared). When it
    /// does not -- every template written before the role existed -- every axle
    /// is steered, which is the behaviour those projects have always had. When
    /// it does, this corner is steered only if it names a rack point itself.
    ///
    /// @p alignment is the axle's static camber and toe when the project states
    /// them, handed to both sides alike: the far side's axis comes out as the
    /// mirror image of the near side's. Nothing means "read them off the table".
    ///
    /// @p description, when it has a configuration, is what each side is solved
    /// from. A side whose configuration does not describe a corner that moves
    /// as one -- a joint left out, a body nothing holds -- is solved from the
    /// roles instead, and a warning says what is missing.
    ///
    /// @p rates is how stiff the axle's springs, bar and tyres are, when the
    /// project says. Nothing means a sweep of this axle has no forces in it.
    static AxleSolver build(const MechanismTemplate& mechanism, const CornerSpec& corner,
                            const HardpointTable& table, const MirrorSpec& mirror,
                            bool steeringDeclared = false,
                            const std::optional<StaticAlignment>& alignment = std::nullopt,
                            const LinkageDescription& description = {},
                            const std::optional<AxleRates>& rates = std::nullopt);

    bool isEmpty() const { return !m_left && !m_right; }
    bool hasBothSides() const { return m_left.has_value() && m_right.has_value(); }
    /// Whether a rack drives this axle. A steer sweep on an axle that has none
    /// is not a flat curve, it is a question that cannot be asked.
    bool isSteered() const;
    const QString& cornerToken() const { return m_token; }
    const QString& label() const { return m_label; }
    const QStringList& warnings() const { return m_warnings; }

    /// The two corners, by which side of the car they turned out to be on --
    /// which is decided by the coordinates, not by which one the template wrote
    /// out first.
    const std::optional<CornerSolver>& left() const { return m_left; }
    const std::optional<CornerSolver>& right() const { return m_right; }

    /// The axle's spring, bar and tyre rates, when the project states them.
    const std::optional<AxleRates>& rates() const { return m_rates; }
    /// Whether a sweep of this axle can let its tyres give way: there is a
    /// spring rate, a tyre rate, and a damper for the spring to sit on.
    bool canDeflectTyres() const;

    /// Millimetres fore and aft to the axle a turn is centred on -- the wheelbase,
    /// as far as Ackermann is concerned. An axle on its own knows nothing about
    /// the rest of the car, so this is zero until something that can see every
    /// axle says otherwise (@ref assignWheelbases), and zero means no Ackermann.
    double wheelbase() const { return m_wheelbase; }
    void setWheelbase(double wheelbase) { m_wheelbase = wheelbase; }

    /// Where this axle's roll centre is at the design position, as a point in
    /// the car's own coordinates: across the car where the two construction
    /// lines cross, along it where the contact patches are. Nothing when there
    /// is no instant centre to construct one from -- two wishbones parallel in
    /// the front view.
    std::optional<Vec3> designRollCentre() const;

private:
    QString m_token;
    QString m_label;
    std::optional<CornerSolver> m_left;
    std::optional<CornerSolver> m_right;
    QStringList m_warnings;
    double m_wheelbase = 0.0;
    std::optional<AxleRates> m_rates;
};

/// Give each axle the distance to the axle farthest from it, measured between
/// their design contact patches. On a car with two axles that is simply the
/// wheelbase, whichever of them steers; an axle with nothing else in the table
/// to measure to gets zero.
void assignWheelbases(std::vector<AxleSolver>& axles);

/// Percent Ackermann from the two wheels' steer angles, in degrees, both taken
/// positive in the direction of the turn:
///
///     100 * (inner - outer) / (inner - idealOuter)
///
/// where idealOuter is the outer angle that puts both wheels' axles through the
/// same point on the far axle's line: cot(idealOuter) = cot(inner) + track /
/// wheelbase. So 100 is true Ackermann, 0 is parallel steer, a negative number
/// is anti-Ackermann and one above 100 is more than Ackermann asks for.
///
/// False when the inner wheel is barely turned: both differences are then
/// nothing, and their ratio would be the solver's rounding rather than the car.
/// Also false without a positive wheelbase and track to measure against.
bool ackermannPercent(double innerDeg, double outerDeg, double wheelbase, double track,
                      double* percent);

/// The line the body rolls about: through the roll centre of each axle.
///
/// A roll sweep is solved in the car's own coordinates, with the ground tilted
/// underneath it, because that is where the suspension's own numbers live. Seen
/// from the road it is the other way round -- the road stays level and the
/// monocoque turns about this line, taking every wheel with it -- and the roll
/// centres are what make the two pictures agree: turning the body about them
/// is the one motion that leaves the contact patches where they are on the
/// road, to first order, rather than dragging them sideways.
struct RollAxis {
    Vec3 origin;    ///< a point on it: a roll centre, or the ground under the centreline
    Vec3 direction; ///< unit, pointing forward, so positive roll is right-handed about it
    bool valid = false;
};

/// The roll axis of a car with these axles.
///
/// Through the front-most and the rear-most roll centres, and so inclined
/// whenever the two are at different heights, which on most cars they are.
/// With only one axle in the table it runs along x through that axle's roll
/// centre. With not one roll centre it runs along x through the ground under the
/// centreline -- which is the axis a roll sweep tilts the ground about -- and
/// with no axle at all it is invalid.
RollAxis rollAxisThrough(const std::vector<AxleSolver>& axles);

/// Where @p degrees of roll puts the body, as seen from the road: every point
/// of the car -- chassis, suspension and wheels, as a roll sweep solved them --
/// goes to @c map(p). Positive roll is the sweep's own sense, right-handed about
/// the forward-pointing axis, so the left of the car rises and its left wheel
/// is the one in droop. Identity for an invalid axis.
Rigid bodyRollMotion(const RollAxis& axis, double degrees);

/// What to sweep, and how finely.
///
/// One range, in one unit. It is what a sweep is actually run with, and it is
/// derived from @ref SweepSettings rather than edited directly -- see there for
/// why the three kinds cannot share a range.
struct SweepSpec {
    SweepKind kind = SweepKind::Bump;
    /// Millimetres of wheel travel, degrees of body roll, or millimetres of rack,
    /// depending on @ref kind.
    double from = -25.0;
    double to = 25.0;
    int steps = 41;
    /// Held constant through a bump or roll sweep, so bump steer can be looked
    /// at on a wheel that is already turned.
    double rackTravel = 0.0;
    /// Let the tyres give way. A bump or a roll is then the body against the
    /// *road* -- the road rises under both contact patches, or tilts under them
    /// -- and the suspension travels only as far as its springs, its bar and
    /// its tyres share that out. It takes an axle with rates
    /// (@ref AxleSolver::canDeflectTyres); any other is swept rigid as before.
    bool tyreCompliance = false;

    bool operator==(const SweepSpec& other) const;
    bool operator!=(const SweepSpec& other) const { return !(*this == other); }
    /// The input value at step @p index, clamped into range.
    double inputAt(int index) const;
};

/// The most positions a sweep is allowed to solve. Past this a plot is drawing
/// more points than it has pixels, and an increment of nearly zero stops being
/// a finer sweep and starts being a hung window.
constexpr int kMaxSweepSteps = 2001;

/// How far each kind of sweep travels, and how finely -- stated the way a
/// suspension is signed off on rather than as a bare range.
///
/// All three kinds are held at once, and that is the whole point. A single
/// range cannot be shared between them: it is in millimetres of wheel travel
/// for one, degrees of body roll for the next and millimetres of rack for the
/// third, so switching from bump to roll on a shared range asks for twenty-five
/// degrees of roll because the wheel travel happened to be twenty-five
/// millimetres. Keeping each kind's own numbers means every sweep comes back to
/// what it was last given.
///
/// Travel is stated as a distance and a step, not as a start and an end,
/// because that is what is written on a damper and on a test sheet. Bump and
/// rebound are separate because they are not symmetrical on a real car; roll
/// and steer are, so they get one number each.
struct SweepSettings {
    /// Millimetres of wheel travel each way, both written positive: the sweep
    /// runs from -@ref reboundTravel to +@ref bumpTravel.
    double bumpTravel = 25.0;
    double reboundTravel = 25.0;
    double bumpIncrement = 1.0;

    /// Degrees of body roll either side of level, and the step between them.
    double rollAngle = 3.0;
    double rollIncrement = 0.25;

    /// Millimetres of rack either side of centre, and the step between them.
    double steerTravel = 30.0;
    double steerIncrement = 2.0;

    /// Held constant through a bump or roll sweep, so bump steer can be looked
    /// at on a wheel that is already turned.
    double rackTravel = 0.0;

    bool operator==(const SweepSettings& other) const;
    bool operator!=(const SweepSettings& other) const { return !(*this == other); }

    /// The range and step count @p kind runs over. Travels are taken as
    /// magnitudes, so a rebound written as a negative number still means
    /// downward, and an increment that would produce more than
    /// @ref kMaxSweepSteps positions is honoured only as far as that.
    SweepSpec specFor(SweepKind kind) const;

    /// The travel and increment @p kind is stated with, for the readout that
    /// says what the numbers above come to.
    double incrementFor(SweepKind kind) const;
};

/// The car's pitch centre on one side, in the side view: where the line from
/// the front contact patch through the front side-view instant centre crosses
/// the same line at the rear. It is the side-view counterpart of the roll
/// centre, and like a roll centre it takes more than one corner: a front and a
/// rear axle at the same instant.
struct PitchCentre {
    double longitudinal = 0.0; ///< x in the car's own coordinates, mm
    double height = 0.0;       ///< above the ground the two contact patches stand on, mm
    bool valid = false;
};

/// The axle at one point in the sweep.
struct AxleSample {
    double input = 0.0;
    CornerPose left;
    CornerPose right;

    /// Where the two contact-patch-to-instant-centre lines cross, in the front
    /// view. Height is above the ground plane the contact patches sit on, and
    /// lateral is off the car's centreline -- which is not zero once the axle is
    /// rolled, and is the number that gets forgotten.
    double rollCenterHeight = 0.0;
    double rollCenterLateral = 0.0;
    bool rollCenterValid = false;

    /// Millimetres of damper compression per millimetre of wheel travel:
    /// positive for a damper that bump compresses, as a motion ratio is quoted.
    /// Called the installation ratio to keep it apart from its reciprocal, which
    /// is also called the motion ratio by about half the literature.
    double leftInstallationRatio = 0.0;
    double rightInstallationRatio = 0.0;

    /// Degrees of twist between the bar's two arms. Zero in pure bump -- both
    /// arms turn together and the bar goes along for the ride -- and largest in
    /// roll, which is the whole point of fitting one.
    double antiRollTwist = 0.0;
    bool hasAntiRoll = false;

    /// Percent Ackermann (@ref ackermannPercent), read off a steer sweep only.
    /// Each wheel's steer angle is its toe change from rack centre, so static toe
    /// -- a setting, not the geometry -- stays out of it; the track is between
    /// the design contact patches. Not there in bump or roll, straight ahead, or
    /// on an axle that has not been given a wheelbase.
    double ackermann = 0.0;
    bool ackermannValid = false;

    /// What the springs, the bar and the tyres carry here, on an axle whose
    /// rates the project states. Not there in a steer sweep, which moves no
    /// spring.
    AxleLoads loads;

    /// The car's pitch centre, per side, when this axle was solved together
    /// with one ahead of or behind it (@ref assignPitchCentres). Every axle at
    /// that instant carries the same pair.
    PitchCentre leftPitchCentre;
    PitchCentre rightPitchCentre;

    bool valid() const { return left.valid || right.valid; }
};

/// A whole sweep, ready to plot or to write out.
struct SweepResult {
    SweepKind kind = SweepKind::Bump;
    QString axleToken; ///< the corner token of the axle swept, e.g. "F"
    QString axleLabel;
    std::vector<AxleSample> samples;
    QStringList warnings;
    /// The axle has rates, so its samples carry loads and a CSV of it has the
    /// columns for them.
    bool hasLoads = false;
    /// The tyres gave way in this sweep, so its input is the body against the
    /// road rather than against the wheel.
    bool tyresDeflect = false;

    bool isEmpty() const { return samples.empty(); }
    /// The sample nearest @p input, or nothing when there are none.
    const AxleSample* nearest(double input) const;
};

/// A closed stretch of a sweep's input, @p low to @p high.
struct SweepInterval {
    double low = 0.0;
    double high = 0.0;
};

/// How far either way from the design position the mechanism holds together:
/// the unbroken run of samples around input 0 in which every corner that
/// assembled at design still assembles. Past it the sweep has no pose to show,
/// so this is what the travel slider is allowed to reach.
///
/// Nothing when the design position itself did not assemble -- there is then
/// no run to measure, and nothing better to say than the sweep's own range.
std::optional<SweepInterval> assembledInterval(const SweepResult& result);

/// One thing that can be plotted against the sweep's input.
///
/// Named here rather than in the widget that draws them so that what a curve
/// means, what it is called and what unit it is in all live with the numbers
/// themselves -- and so that the list can be tested.
enum class SweepMeasure {
    WheelTravel,
    Camber,
    CamberToGround,
    Toe,
    Caster,
    KingpinInclination,
    ScrubRadius,
    MechanicalTrail,
    HalfTrackChange,
    WheelbaseChange,
    DamperLength,
    DamperTravel,
    InstallationRatio,
    RollCentreHeight,
    RollCentreLateral,
    AntiRollTwist,
    Ackermann,
    TyreDeflection,
    WheelLoad,
    SpringForce,
    AntiRollTorque,
    SideViewCentreLongitudinal,
    SideViewCentreHeight,
    PitchCentreLongitudinal,
    PitchCentreHeight,
};

/// Every measure, in the order they belong in a menu: the wheel first, then the
/// steering axis, then the ground, then the spring, then the axle, then the
/// forces.
const std::vector<SweepMeasure>& sweepMeasures();

QString sweepMeasureLabel(SweepMeasure measure);
QString sweepMeasureUnit(SweepMeasure measure);
/// A stable identifier for the project file, so a saved choice of curve reads
/// back the same in the next release.
QString sweepMeasureKey(SweepMeasure measure);
SweepMeasure sweepMeasureFromKey(const QString& key, SweepMeasure fallback = SweepMeasure::Camber);

/// True for the ones that belong to the whole car rather than to one axle --
/// the pitch centre -- which every axle carries alike, so a plot draws them
/// once.
bool sweepMeasureIsCarWide(SweepMeasure measure);

/// False for the ones that belong to the axle rather than to a wheel -- the roll
/// centre, the bar's twist and Ackermann -- which are drawn as one curve, not two.
bool sweepMeasureIsPerSide(SweepMeasure measure);

/// Which wheels a plot draws, for a measure that has one curve per wheel.
///
/// Both by default, because a car that is not symmetric is worth seeing. On one
/// that is, the two are mirror images of each other -- the left wheel at +10 mm
/// of rack is the right wheel at -10 -- and one of them is all there is to read.
enum class SweepSides { Both, Left, Right };

/// A stable identifier for the project file.
QString sweepSidesToString(SweepSides sides);
SweepSides sweepSidesFromString(const QString& text, SweepSides fallback = SweepSides::Both);

/// The smallest change in @p measure worth a plot's whole height: a tenth of a
/// millimetre, a hundredth of a degree.
///
/// A curve that moves less than this over the whole sweep is drawn flat, in a
/// band this wide, instead of being stretched until the solver's rounding fills
/// the plot. A roll centre that stays on the centreline through a bump is a
/// straight line at zero, not a spike a ten-thousandth of a millimetre tall.
double sweepMeasureResolution(SweepMeasure measure);

/// @p value as a readout shows it: three decimals, and a value that rounds to
/// nothing written as "0.000" rather than as the "-0.000" a centreline roll
/// centre a few nanometres to the right would otherwise print.
QString sweepValueText(double value);

/// @p measure read off @p sample, for one side when it has sides. False when
/// there is no number there: a position that did not assemble, an axle with no
/// bar, a roll centre that could not be constructed.
bool sweepMeasureValue(const AxleSample& sample, SweepMeasure measure, bool leftSide,
                       double* value);

/// How fast @p measure changes with the sweep's input at the sample nearest
/// @p input -- camber gain in deg/mm, say -- for one side when it has sides.
/// A central difference over the samples either side, or a one-sided one at an
/// end of the sweep or next to a position that did not assemble. False when
/// there is not a neighbour with a number to take it against.
bool sweepMeasureSlope(const SweepResult& result, SweepMeasure measure, bool leftSide,
                       double input, double* slope);

/// The unit of @ref sweepMeasureSlope: the measure's per the input's.
QString sweepSlopeUnit(SweepMeasure measure, SweepKind kind);

/// @p slope as a readout shows it: four significant figures, since a camber
/// gain or a change of installation ratio is small, and nothing written as "0".
QString sweepSlopeText(double slope);

/// Whether @p result has a number for @p measure anywhere, on either wheel. An
/// axle with no pushrod and rocker has no damper, so its damper measures are
/// never there -- and a curve box offering them reads as a curve gone flat.
bool sweepMeasureAvailable(const SweepResult& result, SweepMeasure measure);

/// What an axle must have for @p measure to be read at all -- "a pushrod, a
/// rocker and a damper", "an anti-roll bar" -- or nothing for the measures
/// every double wishbone has.
QString sweepMeasureRequirement(SweepMeasure measure);

/// The axle at one position, on its own.
///
/// What the travel slider needs: a whole sweep's worth of numbers for one place,
/// solved from the design position rather than continued from a neighbour. The
/// installation ratio still comes from a difference, taken across a small probe
/// either side.
///
/// @p tyreCompliance is @ref SweepSpec::tyreCompliance, for the one position.
AxleSample sampleAxleAt(const AxleSolver& axle, SweepKind kind, double input, double rackTravel,
                        bool tyreCompliance = false);

/// The pitch centre of one side from that side's front and rear corner, or an
/// invalid one when either did not assemble, has no instant axis, or the two
/// lines never cross.
PitchCentre pitchCentreOf(const CornerPose& front, const CornerPose& rear);

/// Give every one of @p samples -- the car's axles at one instant -- the pitch
/// centre of its front-most and rear-most axle. Fewer than two axles leaves
/// them as they are.
void assignPitchCentres(const std::vector<AxleSample*>& samples);

/// The same over whole sweeps of several axles, step by step: every sweep of
/// @p results that was run over the same inputs as the others. A steer sweep
/// moves one axle only and is left alone.
void assignPitchCentres(std::vector<SweepResult>& results);

/// Run @p spec over @p axle.
///
/// Solved outward from the design position rather than end to end, so every step
/// continues from a pose next door to it. That is what keeps the solve on the
/// same assembly branch all the way to the end of the travel.
SweepResult runSweep(const AxleSolver& axle, const SweepSpec& spec);

/// The sweep as a spreadsheet: one row per step, one column per measure, with a
/// header naming the units. Comma-separated and dot-decimal, because it is read
/// by other tools more often than by a person.
QByteArray sweepToCsv(const SweepResult& result);

/// Several axles' sweeps of the same spec as one spreadsheet, their columns
/// side by side after one input column, each prefixed with its axle's label --
/// "Front camber_left [deg]" -- so front and rear can be compared row by row.
///
/// @p sides leaves out the columns of a wheel that is not wanted; the axle-wide
/// columns are always there. Sweeps with no samples (a steer sweep of an axle
/// with no rack) are left out. One sweep with both sides is exactly
/// @ref sweepToCsv, unprefixed, so a single axle exports the way it always has.
QByteArray sweepsToCsv(const std::vector<SweepResult>& results, SweepSides sides);

} // namespace suspkin
