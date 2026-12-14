#include "model/Simulation.h"

#include <QCoreApplication>

namespace suspkin {
namespace {

QString tr(const char* text) { return QCoreApplication::translate("Simulation", text); }

/// Whether every corner @p axle has came out of the solve in one piece.
bool cornersAssembled(const AxleSolver& axle, const AxleSample& sample)
{
    return (!axle.left() || sample.left.valid) && (!axle.right() || sample.right.valid);
}

/// The turn that takes a wheel model drawn upright and square to the car --
/// its spin axis along y, pointing outboard -- onto @p corner's design spin
/// axis: the static camber and toe, however the corner came by them.
QQuaternion designWheelAttitude(const CornerSolver& corner)
{
    const Vec3 outboard(0.0, corner.side(), 0.0);
    return QQuaternion::rotationTo(outboard.toVector(), corner.designPose().spinAxis.toVector());
}

} // namespace

// ---------------------------------------------------------------------------
// SimulationPose
// ---------------------------------------------------------------------------

HardpointTable SimulationPose::layOver(const HardpointTable& design) const
{
    HardpointTable table = design;
    for (const AxleSample& sample : samples)
        for (const CornerPose* pose : { &sample.left, &sample.right }) {
            if (!pose->valid) continue;
            for (const PosedPoint& posed : pose->points) {
                const int index = table.indexOf(posed.name);
                if (index < 0) continue;
                Hardpoint& point = table.points[static_cast<std::size_t>(index)];
                point.coord[0] = posed.position.x;
                point.coord[1] = posed.position.y;
                point.coord[2] = posed.position.z;
            }
        }

    // Everything, not only what the solve moved: the chassis pickups are on the
    // body too, and the parts are drawn between the two.
    if (bodyMotion) {
        for (Hardpoint& point : table.points) {
            const Vec3 moved =
                bodyMotion->map(Vec3(point.coord[0], point.coord[1], point.coord[2]));
            point.coord[0] = moved.x;
            point.coord[1] = moved.y;
            point.coord[2] = moved.z;
        }
    }
    return table;
}

WheelRotations SimulationPose::wheelRotations() const
{
    WheelRotations rotations;
    for (const AxleSample& sample : samples)
        for (const CornerPose* pose : { &sample.left, &sample.right }) {
            if (!pose->valid || pose->wheelCenterName.isEmpty()) continue;
            rotations.insert(pose->wheelCenterName, pose->uprightMotion.toQuaternion());
        }
    return rotations;
}

std::vector<WheelPlacement> placeWheels(const WheelSpec& spec, const HardpointTable& table,
                                        const WheelRotations& designAttitudes,
                                        const SimulationPose& pose)
{
    std::vector<WheelPlacement> placements = resolveWheels(spec, pose.layOver(table));
    // The models are drawn upright and square to the car, so each is first
    // turned to its corner's static camber and toe.
    orientWheels(placements, designAttitudes);
    // A wheel is bolted to its upright, so it goes where the upright goes and
    // turns the way the upright turns. Without this the models slide about the
    // car on steering lock without ever pointing anywhere.
    orientWheels(placements, pose.wheelRotations());
    // And a rolled body leans all four with it. The upright's turn is measured
    // in the body, so it comes first and the body's after it. Their centres are
    // already where the body put them: they came out of the pose.
    if (pose.bodyMotion) {
        const QQuaternion body = pose.bodyMotion->toQuaternion();
        for (WheelPlacement& placement : placements)
            placement.rotation = body * placement.rotation;
    }
    return placements;
}

// ---------------------------------------------------------------------------
// Simulation
// ---------------------------------------------------------------------------

WheelRotations Simulation::designWheelAttitudes() const
{
    WheelRotations attitudes;
    for (const AxleSolver& axle : m_axles)
        for (const std::optional<CornerSolver>* corner : { &axle.left(), &axle.right() }) {
            if (!*corner) continue;
            attitudes.insert((*corner)->designPose().wheelCenterName,
                             designWheelAttitude(**corner));
        }
    return attitudes;
}

QSet<QString> Simulation::solvedPoints() const
{
    QSet<QString> names;
    for (const AxleSolver& axle : m_axles)
        for (const std::optional<CornerSolver>* corner : { &axle.left(), &axle.right() }) {
            if (!*corner) continue;
            for (const PosedPoint& point : (*corner)->designPose().points) names.insert(point.name);
        }
    return names;
}

Simulation Simulation::build(const LinkageTemplate& templ, const HardpointTable& table,
                             const MirrorSpec& mirror,
                             const QHash<QString, StaticAlignment>& alignment,
                             const QString& steeringNote, const HardpointConfigMap* config,
                             const QHash<QString, AxleRates>& rates)
{
    Simulation simulation;

    // A template written before the solver existed still draws perfectly well;
    // it simply does not say which point plays which role. The reader fills that
    // in from the built-in block so that everything reading a template sees the
    // same roles -- the solve here, and what each hardpoint is for in the
    // configuration table. All that is left to do is say so.
    const MechanismTemplate& mechanism = templ.mechanism;
    if (templ.mechanismAssumed) {
        simulation.m_note =
            tr("This project's template does not say which hardpoint plays which role, "
               "so the built-in mechanism is being used, here and in the hardpoint "
               "table. Linkage > Reset to Built-in Template writes it into the file.");
    }
    if (!steeringNote.isEmpty()) {
        simulation.m_note = simulation.m_note.isEmpty()
                                ? steeringNote
                                : simulation.m_note + QLatin1Char('\n') + steeringNote;
    }

    if (!mechanism.isEmpty() && !table.isEmpty()) {
        std::vector<CornerSpec> corners = templ.corners;
        // A template with no corners spells its point names out in full, which
        // is one axle rather than none.
        if (corners.empty()) corners.push_back(CornerSpec{});
        // Whether the template says anything at all about steering. It is asked
        // once, for the whole file: a template that says nothing leaves every
        // axle steered, which is what every project made before the role existed
        // has always done.
        const bool steeringDeclared = templ.steeringDeclared();
        for (const CornerSpec& corner : corners) {
            // Static camber and toe the project states win over whatever the
            // table's wheel axis or contact patch would have said.
            const auto stated = alignment.constFind(corner.token);
            const auto sprung = rates.constFind(corner.token);
            AxleSolver axle = AxleSolver::build(
                mechanism, corner, table, mirror, steeringDeclared,
                stated == alignment.constEnd() ? std::nullopt
                                               : std::optional<StaticAlignment>(*stated),
                LinkageDescription{ &templ, config },
                sprung == rates.constEnd() ? std::nullopt : std::optional<AxleRates>(*sprung));
            if (axle.isEmpty()) continue;
            simulation.m_axles.push_back(std::move(axle));
        }
        // Ackermann is measured against the far axle, which only the whole list
        // of them knows about.
        assignWheelbases(simulation.m_axles);
    }

    // An axle-less table replaces the note rather than adding to it: whatever
    // was assumed about the mechanism does not matter while there is nothing to
    // solve, and the reason there is nothing is what the user needs.
    if (simulation.m_axles.empty()) {
        simulation.m_note = table.isEmpty()
                                ? tr("Import hardpoints to simulate.")
                                : tr("No axle in this table resolves to a complete mechanism. The "
                                     "solver needs both wishbones, the tie rod and a wheel centre.");
    }
    return simulation;
}

const AxleSolver* Simulation::axleFor(const QString& token) const
{
    if (m_axles.empty()) return nullptr;
    for (const AxleSolver& axle : m_axles)
        if (axle.cornerToken() == token) return &axle;
    return &m_axles.front();
}

std::optional<SimulationPose> Simulation::poseAtWheelTravel(double wheelTravel,
                                                            double rackTravel) const
{
    SimulationPose pose;
    for (const AxleSolver& axle : m_axles) {
        AxleSample sample;
        sample.input = wheelTravel;
        if (axle.left()) sample.left = axle.left()->poseAtWheelTravel(wheelTravel, rackTravel);
        if (axle.right()) sample.right = axle.right()->poseAtWheelTravel(wheelTravel, rackTravel);
        if (!cornersAssembled(axle, sample)) return std::nullopt;
        pose.samples.push_back(std::move(sample));
    }
    return pose;
}

SimulationPose Simulation::poseAt(const QString& token, SweepKind kind, double input,
                                  double rackTravel, bool moveAllAxles,
                                  bool tyreCompliance) const
{
    SimulationPose pose;
    const AxleSolver* selected = axleFor(token);
    if (!selected) return pose;

    pose.samples.push_back(sampleAxleAt(*selected, kind, input, rackTravel, tyreCompliance));
    bool assembled = cornersAssembled(*selected, pose.samples.back());

    // The other axles ride along, so the car heaves and rolls as a car rather
    // than as one axle with the rest of it left behind. Steering is the
    // exception: a rack belongs to one axle, and pushing a rear toe link with
    // it would be inventing a rear-steer this car has not got.
    if (moveAllAxles && kind != SweepKind::Steer) {
        for (const AxleSolver& axle : m_axles) {
            if (&axle == selected) continue;
            pose.samples.push_back(
                sampleAxleAt(axle, kind, input, rackTravel, tyreCompliance));
            assembled = assembled && cornersAssembled(axle, pose.samples.back());
        }
        std::vector<AxleSample*> instant;
        for (AxleSample& sample : pose.samples) instant.push_back(&sample);
        assignPitchCentres(instant);
    }

    // The sweep has the road tilting under a car that stays put, which is right
    // for its numbers and wrong to look at: a car in a corner rolls on a level
    // road. So the whole of it -- monocoque, every point, every wheel -- is
    // drawn turned about the roll axis, which is what keeps the tyres on the
    // road where they were. Only when every axle is following, though: a body
    // cannot roll with an axle left behind, and drawing it would put that
    // axle's wheels through the road. Nor past the angle the mechanism jams
    // at: a corner that did not assemble stays at its design position, and
    // turning that with the body swings wheels and all through the whole
    // angle with no suspension travel to take it up.
    if (kind == SweepKind::Roll && pose.samples.size() == m_axles.size() && assembled)
        pose.bodyMotion = bodyRollMotion(rollAxisThrough(m_axles), input);

    return pose;
}

} // namespace suspkin
