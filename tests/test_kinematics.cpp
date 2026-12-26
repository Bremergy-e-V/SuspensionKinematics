#include "io/LinkageTemplate.h"
#include "model/GeomSolve.h"
#include "model/Mechanism.h"
#include "model/SuspensionSolver.h"
#include "model/Sweep.h"

#include <QTest>

#include <algorithm>
#include <cmath>

using namespace suspkin;

namespace {

Hardpoint make(const char* name, double x, double y, double z)
{
    Hardpoint point;
    point.name = QLatin1String(name);
    point.coord[0] = x;
    point.coord[1] = y;
    point.coord[2] = z;
    return point;
}

/// A front left corner in the frame the tool uses: x forward, y left, z up, in
/// millimetres. Deliberately a plausible car rather than a tidy one -- the upper
/// wishbone is shorter than the lower, the tie rod is behind the wheel centre,
/// and the pushrod picks up on the upper arm, which is the layout the whole
/// exercise is about.
HardpointTable frontLeftCorner()
{
    HardpointTable table;
    table.points = {
        make("F_LCA_IF", 100.0, 200.0, 120.0),
        make("F_LCA_IR", -100.0, 200.0, 120.0),
        make("F_LCA_O", 0.0, 560.0, 110.0),
        make("F_UCA_IF", 80.0, 230.0, 280.0),
        make("F_UCA_IR", -80.0, 230.0, 280.0),
        make("F_UCA_O", 0.0, 540.0, 300.0),
        make("F_TieRod_I", -120.0, 220.0, 150.0),
        make("F_TieRod_O", -120.0, 555.0, 145.0),
        make("F_WheelCenter", 0.0, 600.0, 220.0),
        make("F_ContactPatch", 0.0, 600.0, 0.0),
        // The rocker: a 70 mm arm to the pushrod, near enough perpendicular to
        // it, a 60 mm arm to the damper perpendicular to that, and a 50 mm arm
        // to the anti-roll drop link. Proportioned like a real one, because a
        // rocker whose arm is short next to its pushrod sits at the end of its
        // travel at the design position and will not solve either side of it.
        make("F_PushRod_O", 0.0, 500.0, 295.0),
        make("F_PushRod_I", 0.0, 185.4, 560.4),
        make("F_Rocker_Center", 0.0, 150.0, 500.0),
        make("F_Rocker_AxisPoint", 100.0, 150.0, 500.0),
        make("F_Damper_O", 0.0, 95.0, 524.0),
        make("F_Damper_I", 0.0, 15.0, 341.0),
        // A U-bar across the car: its arm root is on the bar's own axis, and
        // the drop link joins that arm to the rocker.
        make("F_AntiRoll_O", 0.0, 180.0, 540.0),
        make("F_AntiRoll_I", -20.0, 200.0, 470.0),
        make("F_AntiRoll_Center", -100.0, 200.0, 450.0),
    };
    return table;
}

/// The direction a wheel's axle points, outboard on the left, for a given
/// static attitude. Toe-in and negative camber are both what the tool calls
/// positive and negative, so the numbers read as they would on a setup sheet.
Vec3 spinAxisAt(double toeDeg, double camberDeg)
{
    const double toe = toeDeg * M_PI / 180.0;
    const double camber = camberDeg * M_PI / 180.0;
    return Vec3(std::sin(toe) * std::cos(camber), std::cos(toe) * std::cos(camber),
                -std::sin(camber));
}

/// The same corner with a point on the wheel's own axis of rotation: 2 degrees
/// of toe-in and 3 of negative camber, which is an attitude no other hardpoint
/// in the table can state -- toe least of all.
HardpointTable frontLeftCornerWithAxis(double toeDeg = 2.0, double camberDeg = -3.0)
{
    HardpointTable table = frontLeftCorner();
    const Hardpoint* center = table.find(QStringLiteral("F_WheelCenter"));
    const Vec3 axis = spinAxisAt(toeDeg, camberDeg) * 150.0; // the stub axle's end
    table.points.push_back(make("F_WheelAxis", center->coord[0] + axis.x,
                                center->coord[1] + axis.y, center->coord[2] + axis.z));
    return table;
}

/// The roles those names play, written the way a template file writes them.
MechanismTemplate cornerMechanism()
{
    MechanismTemplate mechanism;
    mechanism.lowerFront = QStringLiteral("{corner}_LCA_IF");
    mechanism.lowerRear = QStringLiteral("{corner}_LCA_IR");
    mechanism.lowerOuter = QStringLiteral("{corner}_LCA_O");
    mechanism.upperFront = QStringLiteral("{corner}_UCA_IF");
    mechanism.upperRear = QStringLiteral("{corner}_UCA_IR");
    mechanism.upperOuter = QStringLiteral("{corner}_UCA_O");
    mechanism.tieRodInboard = QStringLiteral("{corner}_TieRod_I");
    mechanism.tieRodOutboard = QStringLiteral("{corner}_TieRod_O");
    // A corner bound on its own has to say whether a rack drives it: an empty
    // role means "no steering", full stop. The compatibility rule -- a template
    // that says nothing anywhere leaves every axle steered -- lives one level
    // up, in AxleSolver::build(), which is the only thing that can see a whole
    // template.
    mechanism.steeringRack = QStringLiteral("{corner}_TieRod_I");
    mechanism.wheelCenter = QStringLiteral("{corner}_WheelCenter");
    mechanism.wheelAxis = QStringLiteral("{corner}_WheelAxis");
    mechanism.contactPatch = QStringLiteral("{corner}_ContactPatch");
    mechanism.pushrodMount = PushrodMount::UpperArm;
    mechanism.pushrodOuter = QStringLiteral("{corner}_PushRod_O");
    mechanism.pushrodInner = QStringLiteral("{corner}_PushRod_I");
    mechanism.rockerPivot = QStringLiteral("{corner}_Rocker_Center");
    mechanism.rockerAxis = QStringLiteral("{corner}_Rocker_AxisPoint");
    mechanism.damperInboard = QStringLiteral("{corner}_Damper_I");
    mechanism.damperOutboard = QStringLiteral("{corner}_Damper_O");
    mechanism.antiRollDropLinkOuter = QStringLiteral("{corner}_AntiRoll_O");
    mechanism.antiRollArmEnd = QStringLiteral("{corner}_AntiRoll_I");
    mechanism.antiRollArmRoot = QStringLiteral("{corner}_AntiRoll_Center");
    return mechanism;
}

/// The same corner, mirrored to the far side with the tool's own rule, which is
/// how a real project gets its other half.
HardpointTable frontAxle()
{
    return mirrorHardpoints(frontLeftCorner(), {}, MirrorSpec{}).table;
}

CornerSpec frontCorner()
{
    CornerSpec corner;
    corner.token = QStringLiteral("F");
    corner.label = QStringLiteral("Front");
    corner.steeringRack = QStringLiteral("{corner}_TieRod_I");
    return corner;
}

/// The same axle with no rack: a rear axle, in other words, whose toe link
/// inboard end is bolted to the chassis and stays there.
CornerSpec unsteeredCorner()
{
    CornerSpec corner = frontCorner();
    corner.steeringRack.clear();
    return corner;
}

/// A real rear axle: token R, and no rack.
CornerSpec rearCorner()
{
    CornerSpec corner;
    corner.token = QStringLiteral("R");
    corner.label = QStringLiteral("Rear");
    return corner;
}

/// @p front with a rear axle added: the same corners moved back by @p wheelbase
/// and renamed. All Ackermann asks of a rear axle is where it is.
HardpointTable withRearAxle(const HardpointTable& front, double wheelbase)
{
    HardpointTable table = front;
    for (const Hardpoint& point : front.points) {
        Hardpoint rear = point;
        rear.name = QStringLiteral("R") + point.name.mid(1);
        if (!rear.mirrorOf.isEmpty()) rear.mirrorOf = QStringLiteral("R") + rear.mirrorOf.mid(1);
        rear.coord[0] -= wheelbase;
        table.points.push_back(rear);
    }
    return table;
}

/// The front axle with its outer tie rod ends moved to @p y, which is what
/// swings the steering arms -- and so what sets the Ackermann.
HardpointTable frontAxleWithOuterTieRodAt(double y)
{
    HardpointTable corner = frontLeftCorner();
    for (Hardpoint& point : corner.points)
        if (point.name == QLatin1String("F_TieRod_O")) point.coord[1] = y;
    return mirrorHardpoints(corner, {}, MirrorSpec{}).table;
}

/// A rear axle for the same car, a wheelbase behind the front one. Its lower
/// wishbone is mounted 20 mm higher on the chassis, which tilts that arm down
/// towards the wheel and lifts the roll centre: a car whose roll axis climbs
/// towards the back, the way most of them do.
HardpointTable rearAxle()
{
    HardpointTable corner = frontLeftCorner();
    for (Hardpoint& point : corner.points) {
        point.name.replace(0, 1, QStringLiteral("R"));
        point.coord[0] -= 1550.0;
        if (point.name.startsWith(QLatin1String("R_LCA_I"))) point.coord[2] += 20.0;
    }
    return mirrorHardpoints(corner, {}, MirrorSpec{}).table;
}

/// The front left corner with a bearing on its anti-roll bar, @p along from the
/// arm root: the second point that says where the bar's axis runs.
HardpointTable frontLeftCornerWithBearing(const Vec3& along)
{
    HardpointTable table = frontLeftCorner();
    const Hardpoint* root = table.find(QStringLiteral("F_AntiRoll_Center"));
    table.points.push_back(make("F_AntiRoll_Bearing", root->coord[0] + along.x,
                                root->coord[1] + along.y, root->coord[2] + along.z));
    return table;
}

MechanismTemplate cornerMechanismWithBearing()
{
    MechanismTemplate mechanism = cornerMechanism();
    mechanism.antiRollBearing = QStringLiteral("{corner}_AntiRoll_Bearing");
    return mechanism;
}

/// The corner with no rocker at all, and its anti-roll bar's drop link picked
/// up at @p pickup on the body @p mount names -- the way a bar is hung straight
/// off the wheel. The bar sits low and across the car, its arm pointing
/// forward, so the drop link runs outboard to the pickup.
MechanismTemplate cornerMechanismWithDropLinkOn(DropLinkMount mount)
{
    MechanismTemplate mechanism = cornerMechanism();
    for (QString* rocker : { &mechanism.pushrodOuter, &mechanism.pushrodInner,
                             &mechanism.rockerPivot, &mechanism.rockerAxis,
                             &mechanism.damperInboard, &mechanism.damperOutboard })
        rocker->clear();
    mechanism.antiRollMount = mount;
    return mechanism;
}

HardpointTable frontLeftCornerWithDropLinkAt(const Vec3& pickup)
{
    HardpointTable table = frontLeftCorner();
    for (Hardpoint& point : table.points) {
        Vec3 at;
        if (point.name == QLatin1String("F_AntiRoll_O")) at = pickup;
        else if (point.name == QLatin1String("F_AntiRoll_I")) at = Vec3(30.0, 300.0, 230.0);
        else if (point.name == QLatin1String("F_AntiRoll_Center")) at = Vec3(-150.0, 300.0, 230.0);
        else continue;
        point.coord[0] = at.x;
        point.coord[1] = at.y;
        point.coord[2] = at.z;
    }
    return table;
}

SweepResult rollSweep(const AxleSolver& axle)
{
    SweepSpec spec;
    spec.kind = SweepKind::Roll;
    spec.from = -2.0;
    spec.to = 2.0;
    spec.steps = 21;
    return runSweep(axle, spec);
}

SweepResult bumpSweep(const AxleSolver& axle)
{
    SweepSpec spec;
    spec.kind = SweepKind::Bump;
    spec.from = -30.0;
    spec.to = 30.0;
    spec.steps = 25;
    return runSweep(axle, spec);
}

CornerSolver bindTo(const HardpointTable& table)
{
    QString error;
    const MechanismTemplate named =
        instantiateMechanism(cornerMechanism(), QStringLiteral("F"), false, MirrorSpec{});
    std::optional<CornerSolver> solver = CornerSolver::bind(named, table, &error);
    if (!solver) qFatal("front corner did not bind: %s", qPrintable(error));
    return *solver;
}

/// @p table without the pushrod, the rocker, the damper and the bar: a plain
/// double wishbone and its tie rod.
HardpointTable withoutRockerGroup(HardpointTable table)
{
    const QStringList group = { QStringLiteral("PushRod"), QStringLiteral("Rocker"),
                                QStringLiteral("Damper"), QStringLiteral("AntiRoll") };
    std::erase_if(table.points, [&](const Hardpoint& point) {
        return std::any_of(group.begin(), group.end(),
                           [&](const QString& part) { return point.name.contains(part); });
    });
    return table;
}

/// @p corner with its upper pivot axis tilted @p tilt mm each way (front up,
/// rear down for a positive tilt) and its ball joints a caster's worth apart:
/// a corner with a side-view instant centre at a finite distance.
HardpointTable withTiltedUpperAxis(HardpointTable corner, const QString& token, double tilt)
{
    for (Hardpoint& point : corner.points) {
        if (point.name == token + QLatin1String("_UCA_IF")) point.coord[2] += tilt;
        if (point.name == token + QLatin1String("_UCA_IR")) point.coord[2] -= tilt;
        if (point.name == token + QLatin1String("_UCA_O")) point.coord[0] -= 20.0;
        if (point.name == token + QLatin1String("_LCA_O")) point.coord[0] += 15.0;
    }
    return corner;
}

/// A sweep of @p measure that reads 0.01 x^2 + 0.05 x at every input x from
/// -5 to 5, one millimetre apart, on the left wheel.
SweepResult quadraticCamberSweep()
{
    SweepResult result;
    result.kind = SweepKind::Bump;
    for (int i = -5; i <= 5; ++i) {
        AxleSample sample;
        sample.input = i;
        sample.left.valid = true;
        sample.left.camber = 0.01 * i * i + 0.05 * i;
        result.samples.push_back(sample);
    }
    return result;
}

/// The corner as every other test here has it: no axle line, so the wheel's
/// attitude is inferred from the patch under it.
CornerSolver bindFront() { return bindTo(frontLeftCorner()); }
/// The same corner, told outright which way its wheel points.
CornerSolver bindFrontWithAxis() { return bindTo(frontLeftCornerWithAxis()); }

} // namespace

class TestKinematics : public QObject {
    Q_OBJECT

private slots:
    // ---- the primitives -------------------------------------------------

    void rotatingAboutAnAxisKeepsTheDistanceToIt();
    void aCircleMeetsASphereTwiceOnceOrNotAtAll();
    void trilaterationFindsBothMirrorImages();
    void aRigidTransformIsRecoveredFromThreePoints();
    void parallelLinesHaveNoIntersection();
    void twoPlanesCrossAlongALine();

    // ---- the mechanism --------------------------------------------------

    void instantiationFillsInTheCornerAndTheMirror();
    void aTableMissingACornerIsAbsentRatherThanBroken();

    // ---- the solve ------------------------------------------------------

    void theDesignPositionIsAFixedPoint();
    void linkLengthsAreHeldThroughTheWholeSweep();
    void wheelTravelIsReachedToTheMicron();
    void aShorterUpperArmGainsNegativeCamberInBump();
    void steeringTheRackTurnsTheWheel();
    void theRockerAndDamperFollowTheWheel();
    void theWheelsKinematicsDoNotDependOnTheRockerGroup();
    void anAxleWithoutARockerSaysWhichMeasuresItHasNot();
    void travelBeyondTheMechanismIsRefusedNotFaked();

    // ---- the wheel's own axis -------------------------------------------

    void theWheelAxisStatesCamberAndToeTogether();
    void theContactPatchIsComputedInTheWheelsOwnPlane();
    void aCornerWithNoContactPatchStillFindsTheGround();
    void theContactPatchWalksRoundTheTyreInsteadOfRidingTheUpright();
    void theUprightsMotionIsWhatTurnsTheWheelModel();
    void staticAnglesAreWhatTheWheelIsBuiltFrom();
    void staticAnglesWinOverTheTablesOwnWheelAxis();

    // ---- which axle has a steering rack ---------------------------------

    void anAxleWithNoRackIgnoresTheSteeringInputEntirely();
    void aTemplateThatSaysNothingLeavesEveryAxleSteered();
    void aRackThatPicksUpSomewhereElseIsRefusedWithAReason();
    void aSteerSweepOfAnUnsteeredAxleComesBackEmptyAndSaysWhy();

    // ---- the axle and the sweeps ----------------------------------------

    void anAxleSortsItsTwoSidesByWhereTheyAre();
    void aBumpSweepMovesBothWheelsTheSameWay();
    void aRollSweepMovesThemOppositeWaysAndTwistsTheBar();
    void theAssembledIntervalStopsWhereTheMechanismJams();
    void theRollCentreIsOnTheCentrelineWhenTheAxleIsSymmetric();
    void theInstantCentreIsWhereTheArmPlanesCross();
    void theSideViewCentreIsWhereTheArmPlanesCrossTheWheelPlane();
    void thePitchCentreIsWhereTheFrontAndRearPitchLinesCross();
    void theSlopeIsTakenAcrossTheNeighbouringSamples();
    void theRollAxisRunsThroughEveryAxlesRollCentre();
    void rollingTheBodyAboutItLeavesTheTyresWhereTheyStand();
    void aRolledBodyLeansItsWheelsWithIt();
    void camberToGroundPartsFromCamberByTheRollAngle();
    void aSteerSweepChangesToeAndNotRideHeight();
    void theCsvHasOneRowPerStepAndSaysNothingAboutWhatDidNotSolve();
    void severalAxlesShareOneCsvSideBySide();
    void theShippedTemplateSolvesTheCornerItDescribes();

    // ---- Ackermann ------------------------------------------------------

    void ackermannIsMeasuredAgainstTheIdealOuterAngle();
    void theWheelbaseIsTakenToTheFarAxle();
    void aSteerSweepReadsAckermannTheSameTurningEitherWay();
    void ackermannIsReadOffTheWheelsThemselves();
    void angledSteeringArmsAddAckermann();

    // ---- what a sweep is asked for --------------------------------------

    void aTravelAndAnIncrementBecomeARangeAndAStepCount();
    void bumpAndReboundAreNotAssumedToBeEqual();
    void eachKindKeepsItsOwnTravelInItsOwnUnit();
    void anIncrementThatWouldNeverEndIsBoundedNotObeyed();

    // ---- springs, bar and tyres ----------------------------------------

    void tyresThatDoNotGiveLeaveARollSweepAsItWas();
    void aBumpIsWheelTravelWithTheTyreOnTop();
    void theTyresLeaveABumpsKinematicsAlone();
    void everyPatchCarriesWhatItsTyreMakes();
    void theBarDoesNothingInBumpAndStiffensRoll();
    void onePositionSettlesWhereTheSweepDoes();
    void ratesPutForcesInARigidSweepAndColumnsInItsCsv();
    void anAxleWithoutRatesIsSweptRigidAndSaysSo();

    // ---- how the numbers are shown --------------------------------------

    void aCurveIsNotStretchedPastWhatItsUnitCanSay();
    void whichSidesAPlotDrawsRoundTrips();

    // ---- the anti-roll bar ----------------------------------------------
    void aBearingAcrossTheCarGivesTheAxisBothArmRootsGive();
    void aBarBentInboardOfItsBearingsStillReadsNoTwistInBump();
    void aDropLinkNeedNotHangOffARocker();
    void aDropLinkOnTheRockerNeedsARocker();
    void aWorkbookWithTheOldAntiRollNamesSolvesUnderTheNewTemplate();
};

void TestKinematics::rotatingAboutAnAxisKeepsTheDistanceToIt()
{
    const Axis axis = axisThrough(Vec3(0, 0, 0), Vec3(0, 0, 5));
    const Vec3 point(10, 0, 3);
    const Vec3 turned = rotateAbout(point, axis, M_PI / 2.0);

    QVERIFY(std::abs(turned.x - 0.0) < 1e-9);
    QVERIFY(std::abs(turned.y - 10.0) < 1e-9);
    QVERIFY(std::abs(turned.z - 3.0) < 1e-9);
    QVERIFY(std::abs(axis.distanceTo(turned) - axis.distanceTo(point)) < 1e-12);

    // A full turn comes back to where it started.
    const Vec3 round = rotateAbout(point, axis, 2.0 * M_PI);
    QVERIFY(distance(round, point) < 1e-9);
}

void TestKinematics::aCircleMeetsASphereTwiceOnceOrNotAtAll()
{
    // The unit circle in the z = 0 plane.
    const Circle circle = circleAbout(Vec3(1, 0, 0), axisThrough(Vec3(), Vec3(0, 0, 1)));
    QCOMPARE(circle.radius, 1.0);

    Vec3 hits[2];
    // A sphere at the origin of radius 1 contains the whole circle: no crossing.
    QCOMPARE(intersectCircleSphere(circle, Vec3(), 1.0, hits), 0);

    // One centred out along x cuts it in two places, symmetric about x.
    QCOMPARE(intersectCircleSphere(circle, Vec3(2, 0, 0), 1.5, hits), 2);
    QVERIFY(std::abs(hits[0].x - hits[1].x) < 1e-9);
    QVERIFY(std::abs(hits[0].y + hits[1].y) < 1e-9);
    for (const Vec3& hit : hits) {
        QVERIFY(std::abs(hit.length() - 1.0) < 1e-9);
        QVERIFY(std::abs(distance(hit, Vec3(2, 0, 0)) - 1.5) < 1e-9);
    }

    // Tangent from outside: exactly one.
    QCOMPARE(intersectCircleSphere(circle, Vec3(3, 0, 0), 2.0, hits), 1);
    QVERIFY(distance(hits[0], Vec3(1, 0, 0)) < 1e-6);

    // Out of reach entirely.
    QCOMPARE(intersectCircleSphere(circle, Vec3(10, 0, 0), 1.0, hits), 0);
}

void TestKinematics::trilaterationFindsBothMirrorImages()
{
    const Vec3 a(0, 0, 0);
    const Vec3 b(4, 0, 0);
    const Vec3 c(0, 3, 0);
    const Vec3 truth(1, 1, 2);

    Vec3 hits[2];
    QCOMPARE(trilaterate(a, distance(a, truth), b, distance(b, truth), c, distance(c, truth), hits),
             2);

    // The two answers are the point and its reflection in the anchors' plane.
    const int match = distance(hits[0], truth) < distance(hits[1], truth) ? 0 : 1;
    QVERIFY(distance(hits[match], truth) < 1e-9);
    QVERIFY(std::abs(hits[1 - match].z + truth.z) < 1e-9);

    // Collinear anchors determine nothing.
    QCOMPARE(trilaterate(a, 1.0, b, 1.0, Vec3(8, 0, 0), 1.0, hits), 0);
}

void TestKinematics::aRigidTransformIsRecoveredFromThreePoints()
{
    const Vec3 from[3] = { Vec3(0, 0, 0), Vec3(10, 0, 0), Vec3(0, 7, 0) };
    const Axis axis = axisThrough(Vec3(1, 2, 3), Vec3(1, 2, 9));
    Vec3 to[3];
    for (int i = 0; i < 3; ++i) to[i] = rotateAbout(from[i], axis, 0.4) + Vec3(5, -2, 8);

    bool ok = false;
    const Rigid rigid = rigidFromTriangle(from, to, &ok);
    QVERIFY(ok);
    for (int i = 0; i < 3; ++i) QVERIFY(distance(rigid.map(from[i]), to[i]) < 1e-9);

    // A fourth point of the same body lands where the body puts it.
    const Vec3 extra(3, 4, 5);
    const Vec3 expected = rotateAbout(extra, axis, 0.4) + Vec3(5, -2, 8);
    QVERIFY(distance(rigid.map(extra), expected) < 1e-9);

    // Collinear input has no orientation to recover.
    const Vec3 flat[3] = { Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(2, 0, 0) };
    rigidFromTriangle(flat, flat, &ok);
    QVERIFY(!ok);
}

void TestKinematics::parallelLinesHaveNoIntersection()
{
    bool ok = true;
    intersectLines2D(Vec3(0, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 5), Vec3(0, 1, 5), 0, &ok);
    QVERIFY(!ok);

    const Vec3 hit =
        intersectLines2D(Vec3(0, 0, 0), Vec3(0, 2, 0), Vec3(0, 0, 1), Vec3(0, 2, 1), 0, &ok);
    QVERIFY(!ok);
    Q_UNUSED(hit);

    // Two arms that do meet, in the front view.
    const Vec3 crossing =
        intersectLines2D(Vec3(0, 0, 0), Vec3(0, 10, 10), Vec3(0, 0, 20), Vec3(0, 10, 10), 0, &ok);
    QVERIFY(ok);
    QVERIFY(std::abs(crossing.y - 10.0) < 1e-9);
    QVERIFY(std::abs(crossing.z - 10.0) < 1e-9);
}

void TestKinematics::twoPlanesCrossAlongALine()
{
    // z = 0 and y = 0 share the x axis, which crosses x = 5 at (5, 0, 0). The
    // normals are not unit length and the points are anywhere on the planes.
    bool ok = false;
    Vec3 hit = planesCrossing(Vec3(0, 0, 2), Vec3(1, 1, 0), Vec3(0, 3, 0), Vec3(7, 0, 4), 0, 5.0,
                              &ok);
    QVERIFY(ok);
    QVERIFY(distance(hit, Vec3(5, 0, 0)) < 1e-12);

    // z = y and y + z = 10 meet along y = z = 5, wherever along x it is asked.
    hit = planesCrossing(Vec3(0, -1, 1), Vec3(), Vec3(0, 1, 1), Vec3(0, 0, 10), 0, -3.0, &ok);
    QVERIFY(ok);
    QVERIFY(distance(hit, Vec3(-3, 5, 5)) < 1e-12);

    // Parallel planes share no line at all.
    planesCrossing(Vec3(0, 0, 1), Vec3(), Vec3(0, 0, 2), Vec3(0, 0, 5), 0, 0.0, &ok);
    QVERIFY(!ok);
    // And the x axis never reaches the plane y = 3.
    planesCrossing(Vec3(0, 0, 1), Vec3(), Vec3(0, 1, 0), Vec3(), 1, 3.0, &ok);
    QVERIFY(!ok);
}

void TestKinematics::instantiationFillsInTheCornerAndTheMirror()
{
    const MechanismTemplate base =
        instantiateMechanism(cornerMechanism(), QStringLiteral("R"), false, MirrorSpec{});
    QCOMPARE(base.lowerOuter, QStringLiteral("R_LCA_O"));
    QCOMPARE(base.pushrodInner, QStringLiteral("R_PushRod_I"));
    QCOMPARE(base.pushrodMount, PushrodMount::UpperArm);

    // The far side goes through the project's own rule, never a hard-coded one.
    const MechanismTemplate mirrored =
        instantiateMechanism(cornerMechanism(), QStringLiteral("R"), true, MirrorSpec{});
    QCOMPARE(mirrored.lowerOuter, QStringLiteral("R_LCA_O_M"));
    QCOMPARE(mirrored.antiRollArmRoot, QStringLiteral("R_AntiRoll_Center_M"));
}

void TestKinematics::aTableMissingACornerIsAbsentRatherThanBroken()
{
    const MechanismTemplate rear =
        instantiateMechanism(cornerMechanism(), QStringLiteral("R"), false, MirrorSpec{});
    const MechanismCoverage coverage = coverMechanism(rear, frontLeftCorner());
    QVERIFY(coverage.absent);
    QVERIFY(!coverage.solvable());
    // Nothing is reported: a workbook holding one axle is not a broken workbook.
    QVERIFY(coverage.missingRequired.isEmpty());
    QVERIFY(coverage.missingOptional.isEmpty());

    QString error;
    QVERIFY(!CornerSolver::bind(rear, frontLeftCorner(), &error).has_value());
    QVERIFY(!error.isEmpty());
}

void TestKinematics::theDesignPositionIsAFixedPoint()
{
    const CornerSolver solver = bindFront();
    const CornerPose& design = solver.designPose();
    QVERIFY(design.valid);
    QVERIFY(solver.isLeft());

    const HardpointTable table = frontLeftCorner();
    for (const PosedPoint& posed : design.points) {
        const Hardpoint* original = table.find(posed.name);
        QVERIFY2(original, qPrintable(posed.name));
        const Vec3 was(original->coord[0], original->coord[1], original->coord[2]);
        QVERIFY2(distance(posed.position, was) < 1e-9, qPrintable(posed.name));
    }

    QVERIFY(std::abs(design.wheelTravel) < 1e-9);
    QVERIFY(std::abs(design.camberChange) < 1e-12);
    QVERIFY(std::abs(design.toeChange) < 1e-12);
    QVERIFY(std::abs(design.damperTravel) < 1e-12);

    // This corner is drawn with the wheel centre straight above the contact
    // patch, so it has no static camber, and the tie rod is where it is, so it
    // has no static toe either.
    QVERIFY(std::abs(design.camber) < 1e-9);
    QVERIFY(std::abs(design.toe) < 1e-9);

    // The steering axis leans its top inboard by six degrees and stands upright
    // in side view, which is what the coordinates say.
    QVERIFY(std::abs(design.caster) < 1e-9);
    QVERIFY(std::abs(design.kingpinInclination - 6.0086) < 0.01);

    QVERIFY(design.hasDamper);
    QVERIFY(design.hasAntiRoll);
    QVERIFY(design.instantCenterValid);
}

void TestKinematics::linkLengthsAreHeldThroughTheWholeSweep()
{
    // The invariant that catches a wrong branch. Every rod in the mechanism has
    // a fixed length by construction; if the solve ever picks the other root of
    // a circle meeting a sphere, one of these lets go.
    const CornerSolver solver = bindFront();
    const HardpointTable table = frontLeftCorner();
    const CornerPose& design = solver.designPose();

    const auto lengthOf = [](const CornerPose& pose, const char* a, const char* b) {
        const Vec3* first = pose.find(QLatin1String(a));
        const Vec3* second = pose.find(QLatin1String(b));
        return first && second ? distance(*first, *second) : -1.0;
    };
    const auto chassisLength = [&table](const CornerPose& pose, const char* fixed,
                                        const char* moving) {
        const Hardpoint* anchor = table.find(QLatin1String(fixed));
        const Vec3* end = pose.find(QLatin1String(moving));
        if (!anchor || !end) return -1.0;
        return distance(Vec3(anchor->coord[0], anchor->coord[1], anchor->coord[2]), *end);
    };

    struct Rod {
        const char* a;
        const char* b;
        double design;
    };
    Rod rods[] = {
        { "F_LCA_O", "F_UCA_O", 0.0 },      { "F_LCA_O", "F_TieRod_O", 0.0 },
        { "F_UCA_O", "F_TieRod_O", 0.0 },   { "F_LCA_O", "F_WheelCenter", 0.0 },
        { "F_TieRod_I", "F_TieRod_O", 0.0 }, { "F_PushRod_O", "F_PushRod_I", 0.0 },
        { "F_AntiRoll_O", "F_AntiRoll_I", 0.0 },
    };
    for (Rod& rod : rods) rod.design = lengthOf(design, rod.a, rod.b);
    for (const Rod& rod : rods) QVERIFY2(rod.design > 0.0, rod.a);

    // Chassis-fixed pivots hold their own links too.
    const double lowerArm = chassisLength(design, "F_LCA_IF", "F_LCA_O");
    const double upperArm = chassisLength(design, "F_UCA_IF", "F_UCA_O");
    const double rockerArm = chassisLength(design, "F_Rocker_Center", "F_PushRod_I");
    const double barArm = chassisLength(design, "F_AntiRoll_Center", "F_AntiRoll_I");

    const CornerPose* previous = &design;
    CornerPose held;
    for (double travel = -40.0; travel <= 40.0001; travel += 1.0) {
        const CornerPose pose = solver.poseAtWheelTravel(travel, 0.0, previous);
        QVERIFY2(pose.valid, qPrintable(QStringLiteral("travel %1: %2")
                                            .arg(travel)
                                            .arg(pose.error)));
        for (const Rod& rod : rods) {
            const double now = lengthOf(pose, rod.a, rod.b);
            QVERIFY2(std::abs(now - rod.design) < 1e-6,
                     qPrintable(QStringLiteral("%1-%2 at %3 mm: %4 vs %5")
                                    .arg(QLatin1String(rod.a), QLatin1String(rod.b))
                                    .arg(travel)
                                    .arg(now)
                                    .arg(rod.design)));
        }
        QVERIFY(std::abs(chassisLength(pose, "F_LCA_IF", "F_LCA_O") - lowerArm) < 1e-6);
        QVERIFY(std::abs(chassisLength(pose, "F_UCA_IF", "F_UCA_O") - upperArm) < 1e-6);
        QVERIFY(std::abs(chassisLength(pose, "F_Rocker_Center", "F_PushRod_I") - rockerArm) < 1e-6);
        QVERIFY(std::abs(chassisLength(pose, "F_AntiRoll_Center", "F_AntiRoll_I") - barArm) < 1e-6);

        held = pose;
        previous = &held;
    }
}

void TestKinematics::wheelTravelIsReachedToTheMicron()
{
    const CornerSolver solver = bindFront();
    for (double travel : { -30.0, -12.5, 0.0, 7.25, 30.0 }) {
        const CornerPose pose = solver.poseAtWheelTravel(travel);
        QVERIFY2(pose.valid, qPrintable(pose.error));
        QVERIFY(std::abs(pose.wheelTravel - travel) < 1e-6);
    }

    // The contact patch is driven the same way, which is what a roll sweep asks
    // for: the ground moves, not the wheel.
    const CornerPose lifted = solver.poseAtContactPatchRise(15.0);
    QVERIFY2(lifted.valid, qPrintable(lifted.error));
    QVERIFY(std::abs(lifted.contactPatchRise - 15.0) < 1e-6);
}

void TestKinematics::aShorterUpperArmGainsNegativeCamberInBump()
{
    const CornerSolver solver = bindFront();
    const CornerPose bump = solver.poseAtWheelTravel(25.0);
    const CornerPose droop = solver.poseAtWheelTravel(-25.0);
    QVERIFY(bump.valid);
    QVERIFY(droop.valid);

    // The upper wishbone is the shorter of the two, so the top of the wheel is
    // pulled in as it rises. That is the whole reason it is drawn shorter.
    QVERIFY(bump.camberChange < -0.2);
    QVERIFY(droop.camberChange > 0.2);

    // The track narrows at the top of the travel and the contact patch scrubs.
    QVERIFY(std::abs(bump.halfTrackChange) > 0.0);

    // Camber runs one way across the whole travel -- most negative at the top,
    // most positive at the bottom -- with no step in it. A wrong branch at any
    // one step would show up here as a reversal.
    double last = -1e9;
    for (double travel = 30.0; travel >= -30.0; travel -= 2.5) {
        const CornerPose pose = solver.poseAtWheelTravel(travel);
        QVERIFY(pose.valid);
        QVERIFY2(pose.camber > last, qPrintable(QStringLiteral("camber %1 at %2 mm follows %3")
                                                    .arg(pose.camber)
                                                    .arg(travel)
                                                    .arg(last)));
        last = pose.camber;
    }
}

void TestKinematics::steeringTheRackTurnsTheWheel()
{
    const CornerSolver solver = bindFront();
    const CornerPose straight = solver.poseAtWheelTravel(0.0, 0.0);
    const CornerPose steered = solver.poseAtWheelTravel(0.0, 10.0);
    QVERIFY(steered.valid);

    // Moving the rack end changes toe and nothing about the ride height.
    QVERIFY(std::abs(steered.toeChange) > 0.5);
    QVERIFY(std::abs(steered.wheelTravel) < 1e-6);
    QVERIFY(std::abs(steered.camberChange - straight.camberChange) < 0.05);

    // The tie rod is still a tie rod.
    const Vec3* inner = steered.find(QStringLiteral("F_TieRod_I"));
    const Vec3* outer = steered.find(QStringLiteral("F_TieRod_O"));
    QVERIFY(inner && outer);
    const Vec3* wasInner = straight.find(QStringLiteral("F_TieRod_I"));
    const Vec3* wasOuter = straight.find(QStringLiteral("F_TieRod_O"));
    QVERIFY(std::abs(distance(*inner, *outer) - distance(*wasInner, *wasOuter)) < 1e-6);
    QVERIFY(std::abs(inner->y - wasInner->y - 10.0) < 1e-9);
}

void TestKinematics::theRockerAndDamperFollowTheWheel()
{
    const CornerSolver solver = bindFront();
    const CornerPose bump = solver.poseAtWheelTravel(25.0);
    const CornerPose droop = solver.poseAtWheelTravel(-25.0);

    QVERIFY(bump.hasDamper);
    // A damper does something: bump and droop are not the same length, and the
    // rocker turned to make that happen.
    QVERIFY(std::abs(bump.damperTravel - droop.damperTravel) > 1.0);
    QVERIFY(std::abs(bump.rockerAngle) > 1e-3);
    QVERIFY(bump.rockerAngle * droop.rockerAngle < 0.0); // opposite ways

    // A pushrod on the upper arm moves with the upper arm, not with the upright.
    QVERIFY(std::abs(bump.upperArmAngle) > 1e-3);

    // Bump closes the damper, which is the whole point of connecting one.
    QVERIFY(bump.damperTravel < 0.0);
    QVERIFY(droop.damperTravel > 0.0);
    // And by a believable amount for a pushrod car: the damper moves less than
    // the wheel does.
    const double ratio = (droop.damperTravel - bump.damperTravel) / 50.0;
    QVERIFY(ratio > 0.05);
    QVERIFY(ratio < 1.5);

    QVERIFY(bump.hasAntiRoll);
    QVERIFY(std::abs(bump.antiRollArmAngle) > 1e-4);
    QVERIFY(bump.antiRollArmAngle * droop.antiRollArmAngle < 0.0);
}

void TestKinematics::theWheelsKinematicsDoNotDependOnTheRockerGroup()
{
    // A corner is one degree of freedom -- the lower wishbone's angle -- held by
    // the two wishbones and the tie rod. The pushrod only drives the rocker off
    // it, so taking the whole rocker group away must not move the wheel at all.
    // At all, to rounding: the rocker is in the same solve as the wheel now, so
    // the last digit of a double is allowed to differ.
    constexpr double kRounding = 1e-9;
    const HardpointTable full = frontLeftCorner();
    const HardpointTable bare = withoutRockerGroup(full);
    QVERIFY(bare.points.size() < full.points.size());
    const CornerSolver with = bindTo(full);
    const CornerSolver without = bindTo(bare);
    QVERIFY(with.hasRocker());
    QVERIFY(!without.hasRocker());
    QVERIFY(!without.hasDamper());
    QVERIFY(!without.hasAntiRoll());

    for (double travel = -30.0; travel <= 30.0; travel += 5.0) {
        for (double rack : { -10.0, 0.0, 10.0 }) {
            const CornerPose a = with.poseAtWheelTravel(travel, rack);
            const CornerPose b = without.poseAtWheelTravel(travel, rack);
            QVERIFY(a.valid);
            QVERIFY(b.valid);
            QVERIFY(!b.hasDamper);
            QVERIFY(std::abs(b.camber - a.camber) < kRounding);
            QVERIFY(std::abs(b.toe - a.toe) < kRounding);
            QVERIFY(std::abs(b.caster - a.caster) < kRounding);
            QVERIFY(std::abs(b.kingpinInclination - a.kingpinInclination) < kRounding);
            QVERIFY(std::abs(b.scrubRadius - a.scrubRadius) < kRounding);
            QVERIFY(std::abs(b.mechanicalTrail - a.mechanicalTrail) < kRounding);
            QVERIFY(std::abs(b.halfTrackChange - a.halfTrackChange) < kRounding);
            QVERIFY(std::abs(b.wheelbaseChange - a.wheelbaseChange) < kRounding);
            QVERIFY(std::abs(b.wheelCenter.x - a.wheelCenter.x) < kRounding);
            QVERIFY(std::abs(b.wheelCenter.y - a.wheelCenter.y) < kRounding);
            QVERIFY(std::abs(b.wheelCenter.z - a.wheelCenter.z) < kRounding);
        }
    }
}

void TestKinematics::anAxleWithoutARockerSaysWhichMeasuresItHasNot()
{
    const HardpointTable bare =
        mirrorHardpoints(withoutRockerGroup(frontLeftCorner()), {}, MirrorSpec{}).table;
    const AxleSolver axle =
        AxleSolver::build(cornerMechanism(), frontCorner(), bare, MirrorSpec{}, true);
    QVERIFY(axle.hasBothSides());
    const QString warnings = axle.warnings().join(QLatin1Char('\n'));
    QVERIFY2(warnings.contains(QStringLiteral("pushrod and rocker")), qPrintable(warnings));
    QVERIFY2(warnings.contains(QStringLiteral("anti-roll bar")), qPrintable(warnings));

    const SweepResult sweep = bumpSweep(axle);
    QVERIFY(!sweep.isEmpty());
    QVERIFY(sweepMeasureAvailable(sweep, SweepMeasure::Camber));
    QVERIFY(sweepMeasureAvailable(sweep, SweepMeasure::Toe));
    QVERIFY(!sweepMeasureAvailable(sweep, SweepMeasure::DamperTravel));
    QVERIFY(!sweepMeasureAvailable(sweep, SweepMeasure::InstallationRatio));
    QVERIFY(!sweepMeasureAvailable(sweep, SweepMeasure::AntiRollTwist));
    QVERIFY(!sweepMeasureRequirement(SweepMeasure::DamperTravel).isEmpty());
    QVERIFY(sweepMeasureRequirement(SweepMeasure::Camber).isEmpty());

    // The full corner has every group, and nothing to say about it.
    const AxleSolver full =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{}, true);
    for (const QString& warning : full.warnings())
        QVERIFY2(!warning.contains(QStringLiteral("not available")), qPrintable(warning));
    QVERIFY(sweepMeasureAvailable(bumpSweep(full), SweepMeasure::DamperTravel));
}

void TestKinematics::travelBeyondTheMechanismIsRefusedNotFaked()
{
    const CornerSolver solver = bindFront();
    // A metre of bump is not a suspension movement. It has to come back as a
    // failure with something to say, never as a pose that quietly stopped short.
    const CornerPose absurd = solver.poseAtWheelTravel(1000.0);
    QVERIFY(!absurd.valid);
    QVERIFY(!absurd.error.isEmpty());
}

void TestKinematics::theWheelAxisStatesCamberAndToeTogether()
{
    const CornerPose& design = bindFrontWithAxis().designPose();
    QVERIFY(std::abs(design.camber - (-3.0)) < 1e-6);
    QVERIFY(std::abs(design.toe - 2.0) < 1e-6);

    // The same table without that point cannot say either thing: a contact patch
    // straight under the wheel centre reads as a wheel standing square, which is
    // what every workbook without an axle line silently claims.
    const CornerPose& assumed = bindFront().designPose();
    QVERIFY(std::abs(assumed.camber) < 1e-6);
    QVERIFY(std::abs(assumed.toe) < 1e-6);
}

void TestKinematics::theContactPatchIsComputedInTheWheelsOwnPlane()
{
    const CornerPose& design = bindFrontWithAxis().designPose();

    // On the road, which is where the workbook's own patch was...
    QVERIFY(std::abs(design.contactPatch.z) < 1e-9);
    // ...square to the axle rather than straight down from the centre...
    const Vec3 arm = design.contactPatch - design.wheelCenter;
    QVERIFY(std::abs(dot(arm, design.spinAxis)) < 1e-9);
    // ...and outboard of the centre, because that is what negative camber does
    // to a contact patch and half the reason for computing it at all.
    QVERIFY(design.contactPatch.y > 600.0);
    QVERIFY(design.contactPatch.y < 615.0);
}

void TestKinematics::aCornerWithNoContactPatchStillFindsTheGround()
{
    HardpointTable table = frontLeftCornerWithAxis();
    const int patch = table.indexOf(QStringLiteral("F_ContactPatch"));
    QVERIFY(patch >= 0);
    table.points.erase(table.points.begin() + patch);

    // Nothing is lost by leaving the patch out of the workbook: the wheel centre,
    // the axle and the ground are between them enough to say where the tyre is.
    const CornerSolver solver = bindTo(table);
    QVERIFY(std::abs(solver.designPose().contactPatch.z) < 1e-9);

    // Including for a roll sweep, which asks a corner for a patch height rather
    // than a wheel height and had nothing real to aim at without one.
    const CornerPose lifted = solver.poseAtContactPatchRise(15.0);
    QVERIFY2(lifted.valid, qPrintable(lifted.error));
    QVERIFY(std::abs(lifted.contactPatchRise - 15.0) < 1e-6);
}

void TestKinematics::theContactPatchWalksRoundTheTyreInsteadOfRidingTheUpright()
{
    const CornerSolver solver = bindFrontWithAxis();
    const CornerPose& design = solver.designPose();
    const double radius = distance(design.wheelCenter, design.contactPatch);

    for (const double travel : { -30.0, -10.0, 10.0, 30.0 }) {
        const CornerPose pose = solver.poseAtWheelTravel(travel);
        QVERIFY2(pose.valid, qPrintable(pose.error));

        // A tyre does not lift off the road when the wheel leans: the patch stays
        // a tyre radius from the centre, in the wheel's own plane, at the bottom
        // of it. Carried rigidly with the upright it would swing out sideways.
        const Vec3 arm = pose.contactPatch - pose.wheelCenter;
        QVERIFY(std::abs(arm.length() - radius) < 1e-9);
        QVERIFY(std::abs(dot(arm, pose.spinAxis)) < 1e-9);
        QVERIFY(arm.z < 0.0);
    }
}

void TestKinematics::theUprightsMotionIsWhatTurnsTheWheelModel()
{
    const CornerSolver solver = bindFrontWithAxis();
    const CornerPose design = solver.designPose();
    const CornerPose steered = solver.poseAtWheelTravel(0.0, 12.0);
    QVERIFY2(steered.valid, qPrintable(steered.error));

    // The published motion is the upright's own: it takes the design geometry
    // onto the solved geometry. That is what a wheel *model* has to be turned
    // by -- a mesh cannot be laid over the table by name the way a point can.
    QVERIFY(distance(steered.uprightMotion.map(design.wheelCenter), steered.wheelCenter) < 1e-9);
    QVERIFY(distance(steered.uprightMotion.map(design.lowerOuter), steered.lowerOuter) < 1e-9);
    QVERIFY(distance(steered.uprightMotion.rotate(design.spinAxis), steered.spinAxis) < 1e-9);

    // And it really has turned: this is the steering the wheel models were not
    // doing. The name is published with it so the model can be found by it.
    QVERIFY(std::abs(steered.toeChange) > 0.5);
    QCOMPARE(steered.wheelCenterName, QStringLiteral("F_WheelCenter"));

    // The axis point itself rides the upright rigidly, so it is still an axle's
    // length from the centre once the wheel has been turned.
    const Vec3* axis = steered.find(QStringLiteral("F_WheelAxis"));
    QVERIFY(axis != nullptr);
    QVERIFY(std::abs(distance(*axis, steered.wheelCenter) - 150.0) < 1e-9);
}

void TestKinematics::staticAnglesAreWhatTheWheelIsBuiltFrom()
{
    // The corner whose only word on the wheel is a contact patch straight under
    // its centre -- an upright wheel -- told outright what Lotus's Set Static
    // Angles would tell it.
    const StaticAlignment stated{ -1.5, 0.25 };
    const AxleSolver axle = AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(),
                                              MirrorSpec{}, true, stated);
    QVERIFY(axle.hasBothSides());

    for (const std::optional<CornerSolver>* side : { &axle.left(), &axle.right() }) {
        const CornerSolver& solver = **side;
        const CornerPose& design = solver.designPose();
        QCOMPARE(solver.wheelAttitude(), WheelAttitude::Stated);
        // Exactly those numbers, on both sides: the far side is the mirror image,
        // which is the same camber and the same toe.
        QVERIFY(std::abs(design.camber - stated.camber) < 1e-12);
        QVERIFY(std::abs(design.toe - stated.toe) < 1e-12);
        QVERIFY(distance(design.spinAxis, spinAxisFor(stated, solver.side())) < 1e-12);

        // The contact patch is computed from them: on the road, square to the
        // axle, and walked outboard by the negative camber -- not where the
        // workbook's patch point was, straight under the centre.
        QVERIFY(std::abs(design.contactPatch.z) < 1e-9);
        QVERIFY(std::abs(dot(design.contactPatch - design.wheelCenter, design.spinAxis)) < 1e-9);
        QVERIFY(solver.side() * (design.contactPatch.y - design.wheelCenter.y) > 5.0);

        // And the curves are measured from there: a bump is still a bump, and
        // camber changes by what the wishbones do to it.
        const CornerPose bump = solver.poseAtWheelTravel(20.0);
        QVERIFY2(bump.valid, qPrintable(bump.error));
        QVERIFY(std::abs(bump.camberChange - (bump.camber - stated.camber)) < 1e-12);
    }

    // The table alone still decides for an axle nobody has stated angles for,
    // and says which point it went by.
    const AxleSolver bare =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{}, true);
    QCOMPARE(bare.left()->wheelAttitude(), WheelAttitude::ContactPatch);
    QVERIFY(std::abs(bare.left()->designPose().camber) < 1e-9);
    QCOMPARE(bindFrontWithAxis().wheelAttitude(), WheelAttitude::WheelAxis);
}

void TestKinematics::staticAnglesWinOverTheTablesOwnWheelAxis()
{
    // A table that says -3 degrees of camber and 2 of toe-in with an axle point,
    // and a project that says something else. The number typed in wins: the
    // point is what nobody has moved since.
    const MechanismTemplate named =
        instantiateMechanism(cornerMechanism(), QStringLiteral("F"), false, MirrorSpec{});
    QString error;
    const std::optional<CornerSolver> solver = CornerSolver::bind(
        named, frontLeftCornerWithAxis(), &error, StaticAlignment{ -0.5, -0.1 });
    QVERIFY2(solver.has_value(), qPrintable(error));
    const CornerPose& design = solver->designPose();
    QVERIFY(std::abs(design.camber - (-0.5)) < 1e-12);
    QVERIFY(std::abs(design.toe - (-0.1)) < 1e-12);

    // The axle point is carried on the axis that is actually being used, as far
    // from the centre as the table has it, so what is drawn is what is measured.
    const CornerPose steered = solver->poseAtWheelTravel(0.0, 8.0);
    QVERIFY2(steered.valid, qPrintable(steered.error));
    for (const CornerPose* pose : { &design, &steered }) {
        const Vec3* axis = pose->find(QStringLiteral("F_WheelAxis"));
        QVERIFY(axis != nullptr);
        const Vec3 reach = *axis - pose->wheelCenter;
        QVERIFY(std::abs(reach.length() - 150.0) < 1e-9);
        QVERIFY(cross(reach, pose->spinAxis).length() < 1e-9);
    }
}

// ---------------------------------------------------------------------------
// Which axle has a steering rack
// ---------------------------------------------------------------------------

void TestKinematics::anAxleWithNoRackIgnoresTheSteeringInputEntirely()
{
    MechanismTemplate mechanism = cornerMechanism();
    mechanism.steeringRack.clear(); // a rear axle: the toe link is chassis-bolted

    QString error;
    const MechanismTemplate named =
        instantiateMechanism(mechanism, QStringLiteral("F"), false, MirrorSpec{});
    std::optional<CornerSolver> solver = CornerSolver::bind(named, frontLeftCorner(), &error);
    QVERIFY2(solver.has_value(), qPrintable(error));
    QVERIFY(!solver->isSteered());

    // Not "steers a little", not "steers and is ignored downstream": the rack is
    // not there, so twelve millimetres of it changes nothing at all. This is the
    // bug it was written for -- a rear tie rod end walking out of the car.
    const CornerPose still = solver->poseAtWheelTravel(0.0, 0.0);
    const CornerPose asked = solver->poseAtWheelTravel(0.0, 12.0);
    QVERIFY2(asked.valid, qPrintable(asked.error));
    QCOMPARE(asked.rackTravel, 0.0);
    QVERIFY(distance(asked.tieRodInboard, still.tieRodInboard) < 1e-12);
    QVERIFY(distance(asked.wheelCenter, still.wheelCenter) < 1e-12);
    QVERIFY(std::abs(asked.toe - still.toe) < 1e-12);

    // And the same corner with the rack named still steers, so this is the role
    // doing the work and not the fixture.
    QVERIFY(bindFront().isSteered());
    QVERIFY(std::abs(bindFront().poseAtWheelTravel(0.0, 12.0).toeChange) > 0.5);
}

void TestKinematics::aTemplateThatSaysNothingLeavesEveryAxleSteered()
{
    // Every project made before the role existed relies on this: no corner names
    // a rack, so the axle keeps the steering it has always had.
    CornerSpec silent = frontCorner();
    silent.steeringRack.clear();
    MechanismTemplate mechanism = cornerMechanism();
    mechanism.steeringRack.clear();

    const AxleSolver assumed =
        AxleSolver::build(mechanism, silent, frontAxle(), MirrorSpec{}, false);
    QVERIFY(assumed.isSteered());
    QVERIFY(assumed.warnings().isEmpty());

    // The same silence, once the template has spoken elsewhere, means no.
    const AxleSolver declared =
        AxleSolver::build(mechanism, silent, frontAxle(), MirrorSpec{}, true);
    QVERIFY(!declared.isSteered());
    QVERIFY(declared.warnings().isEmpty()); // saying nothing is an answer, not a fault
}

void TestKinematics::aRackThatPicksUpSomewhereElseIsRefusedWithAReason()
{
    // A rack acting anywhere but the inboard tie rod end is a steering linkage
    // -- an idler, a drag link -- and there is no such body in this solve.
    CornerSpec corner = frontCorner();
    corner.steeringRack = QStringLiteral("{corner}_TieRod_O");

    const AxleSolver axle =
        AxleSolver::build(cornerMechanism(), corner, frontAxle(), MirrorSpec{}, true);
    QVERIFY(!axle.isSteered());
    QCOMPARE(axle.warnings().size(), 1);
    QVERIFY(axle.warnings().first().contains(QStringLiteral("F_TieRod_O")));
    QVERIFY(axle.warnings().first().contains(QStringLiteral("F_TieRod_I")));
}

void TestKinematics::aSteerSweepOfAnUnsteeredAxleComesBackEmptyAndSaysWhy()
{
    const AxleSolver axle =
        AxleSolver::build(cornerMechanism(), unsteeredCorner(), frontAxle(), MirrorSpec{}, true);
    QVERIFY(!axle.isEmpty());

    SweepSpec spec;
    spec.kind = SweepKind::Steer;
    spec.from = -20.0;
    spec.to = 20.0;
    spec.steps = 9;
    const SweepResult result = runSweep(axle, spec);

    // A line of zeroes would read as "this suspension has no bump steer", which
    // is a claim about the car. Nothing plotted, and a reason, is the truth.
    QVERIFY(result.samples.empty());
    QCOMPARE(result.warnings.size(), 1);
    QVERIFY(result.warnings.first().contains(QStringLiteral("steering")));

    // Bump still sweeps: it is the steering that is missing, not the axle.
    spec.kind = SweepKind::Bump;
    spec.from = -10.0;
    spec.to = 10.0;
    const SweepResult bump = runSweep(axle, spec);
    QCOMPARE(bump.samples.size(), std::size_t(9));
    QVERIFY(bump.warnings.isEmpty());
}

void TestKinematics::anAxleSortsItsTwoSidesByWhereTheyAre()
{
    const AxleSolver axle =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});
    QVERIFY(!axle.isEmpty());
    QVERIFY2(axle.warnings().isEmpty(), qPrintable(axle.warnings().join(QStringLiteral("; "))));
    QVERIFY(axle.hasBothSides());
    QCOMPARE(axle.label(), QStringLiteral("Front"));

    // The template wrote one side out; which side of the car each instance
    // landed on is read off the coordinates.
    QVERIFY(axle.left()->isLeft());
    QVERIFY(!axle.right()->isLeft());
    QVERIFY(axle.left()->designPose().wheelCenter.y > 0.0);
    QVERIFY(axle.right()->designPose().wheelCenter.y < 0.0);

    // An axle the table does not hold at all is empty, and says nothing.
    CornerSpec rear;
    rear.token = QStringLiteral("R");
    rear.label = QStringLiteral("Rear");
    const AxleSolver missing =
        AxleSolver::build(cornerMechanism(), rear, frontAxle(), MirrorSpec{});
    QVERIFY(missing.isEmpty());
    QVERIFY(missing.warnings().isEmpty());
}

void TestKinematics::aBumpSweepMovesBothWheelsTheSameWay()
{
    const AxleSolver axle =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});

    SweepSpec spec;
    spec.kind = SweepKind::Bump;
    spec.from = -30.0;
    spec.to = 30.0;
    spec.steps = 25;

    const SweepResult result = runSweep(axle, spec);
    QCOMPARE(result.samples.size(), std::size_t(25));
    QVERIFY2(result.warnings.isEmpty(), qPrintable(result.warnings.join(QStringLiteral("; "))));

    for (const AxleSample& sample : result.samples) {
        QVERIFY(sample.left.valid);
        QVERIFY(sample.right.valid);
        // Both wheels go the same way, and each gets exactly the travel asked for.
        QVERIFY(std::abs(sample.left.wheelTravel - sample.input) < 1e-6);
        QVERIFY(std::abs(sample.right.wheelTravel - sample.input) < 1e-6);
        // A mirrored axle is symmetric, so the two sides read the same.
        QVERIFY(std::abs(sample.left.camber - sample.right.camber) < 1e-6);
        QVERIFY(std::abs(sample.left.toe - sample.right.toe) < 1e-6);
        QVERIFY(std::abs(sample.left.halfTrackChange - sample.right.halfTrackChange) < 1e-6);
        // Both arms of the bar turn together over a bump, so it does nothing.
        QVERIFY(sample.hasAntiRoll);
        QVERIFY(std::abs(sample.antiRollTwist) < 1e-6);
    }

    // The damper moves less than the wheel does, which is what a rocker is for.
    // And the ratio is compression per bump, so it is positive: a damper that
    // closes a millimetre for each millimetre of wheel travel reads +1, not -1.
    const AxleSample* middle = result.nearest(0.0);
    QVERIFY(middle);
    QVERIFY(middle->leftInstallationRatio > 0.05);
    QVERIFY(middle->leftInstallationRatio < 1.0);
    QVERIFY(std::abs(middle->leftInstallationRatio - middle->rightInstallationRatio) < 1e-6);
}

void TestKinematics::theAssembledIntervalStopsWhereTheMechanismJams()
{
    // Samples out of order, as a sweep from + to - hands them over.
    const auto sample = [](double input, bool left, bool right) {
        AxleSample s;
        s.input = input;
        s.left.valid = left;
        s.right.valid = right;
        return s;
    };
    SweepResult result;
    result.samples = { sample(3.0, true, true),   sample(2.0, true, true),
                       sample(1.0, true, true),   sample(0.0, true, true),
                       sample(-1.0, true, true),  sample(-2.0, true, false),
                       sample(-3.0, true, true),  sample(4.0, false, false) };

    // One side letting go is the end of it, and a sample that happens to
    // assemble again beyond the gap is on the far side of a jam.
    std::optional<SweepInterval> interval = assembledInterval(result);
    QVERIFY(interval.has_value());
    QCOMPARE(interval->low, -1.0);
    QCOMPARE(interval->high, 3.0);

    // An axle with one corner is not held to the corner it has not got.
    for (AxleSample& s : result.samples) s.right.valid = false;
    interval = assembledInterval(result);
    QVERIFY(interval.has_value());
    QCOMPARE(interval->low, -3.0);
    QCOMPARE(interval->high, 3.0);

    // Nothing to measure from when the design position does not assemble.
    result.samples = { sample(0.0, false, false), sample(1.0, true, true) };
    QVERIFY(!assembledInterval(result).has_value());
    QVERIFY(!assembledInterval(SweepResult{}).has_value());
}

void TestKinematics::aRollSweepMovesThemOppositeWaysAndTwistsTheBar()
{
    const AxleSolver axle =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});

    SweepSpec spec;
    spec.kind = SweepKind::Roll;
    spec.from = -2.0;
    spec.to = 2.0;
    spec.steps = 21;

    const SweepResult result = runSweep(axle, spec);
    QVERIFY2(result.warnings.isEmpty(), qPrintable(result.warnings.join(QStringLiteral("; "))));
    QCOMPARE(result.samples.size(), std::size_t(21));

    for (const AxleSample& sample : result.samples) {
        QVERIFY(sample.left.valid);
        QVERIFY(sample.right.valid);
        if (std::abs(sample.input) < 1e-9) continue;
        // One wheel goes up as the other goes down. Not by the same amount:
        // what roll sets equal and opposite is how far each contact patch moves
        // on the tilted ground, and a wishbone does not answer bump and droop
        // symmetrically.
        QVERIFY(sample.left.wheelTravel * sample.right.wheelTravel < 0.0);
        QVERIFY(std::abs(sample.left.contactPatchRise + sample.right.contactPatchRise) < 1e-6);
        // And now the bar is doing something, which is the whole point of it.
        QVERIFY(std::abs(sample.antiRollTwist) > 1e-3);
    }

    // The symmetry that does hold: rolling the other way swaps the two sides.
    for (double angle : { 0.4, 1.2, 2.0 }) {
        const AxleSample* one = result.nearest(angle);
        const AxleSample* other = result.nearest(-angle);
        QVERIFY(one && other);
        QVERIFY(std::abs(one->left.wheelTravel - other->right.wheelTravel) < 1e-6);
        QVERIFY(std::abs(one->left.camber - other->right.camber) < 1e-6);
        QVERIFY(std::abs(one->antiRollTwist + other->antiRollTwist) < 1e-6);
    }

    // Twist grows with roll and reverses with it.
    const AxleSample* left = result.nearest(-2.0);
    const AxleSample* right = result.nearest(2.0);
    QVERIFY(left && right);
    QVERIFY(left->antiRollTwist * right->antiRollTwist < 0.0);
    QVERIFY(std::abs(right->antiRollTwist) > std::abs(result.nearest(0.4)->antiRollTwist));
}

void TestKinematics::theRollCentreIsOnTheCentrelineWhenTheAxleIsSymmetric()
{
    const AxleSolver axle =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});

    SweepSpec spec;
    spec.kind = SweepKind::Bump;
    spec.from = 0.0;
    spec.to = 0.0;
    spec.steps = 2;

    const SweepResult result = runSweep(axle, spec);
    QVERIFY(!result.isEmpty());
    const AxleSample& sample = result.samples.front();
    QVERIFY(sample.rollCenterValid);
    // Both sides are mirror images, so the two construction lines cross on the
    // car's centreline.
    QVERIFY(std::abs(sample.rollCenterLateral) < 1e-6);
    // And it sits above the ground but below the wheel centre, which is where a
    // double wishbone puts it.
    QVERIFY(sample.rollCenterHeight > 0.0);
    QVERIFY(sample.rollCenterHeight < sample.left.wheelCenter.z);
}

void TestKinematics::theInstantCentreIsWhereTheArmPlanesCross()
{
    // The corner the other tests use has level pivot axes and both ball joints
    // in the transverse plane through the wheel centre, which is exactly where
    // crossing the arm planes and reading the arms off the joints agree. Tilt
    // the upper axis the way anti-dive does and move the joints a caster's
    // worth apart, and they no longer do.
    HardpointTable table = frontLeftCorner();
    for (Hardpoint& point : table.points) {
        if (point.name == QLatin1String("F_UCA_IF")) point.coord[2] = 300.0;
        if (point.name == QLatin1String("F_UCA_IR")) point.coord[2] = 260.0;
        if (point.name == QLatin1String("F_UCA_O")) point.coord[0] = -20.0;
        if (point.name == QLatin1String("F_LCA_O")) point.coord[0] = 15.0;
    }
    const CornerSolver solver = bindTo(table);
    const auto at = [&table](const char* name) {
        const Hardpoint* point = table.find(QLatin1String(name));
        return Vec3(point->coord[0], point->coord[1], point->coord[2]);
    };

    for (const double travel : { -20.0, 0.0, 20.0 }) {
        const CornerPose pose = solver.poseAtWheelTravel(travel, 0.0, nullptr);
        QVERIFY2(pose.valid, qPrintable(pose.error));
        QVERIFY(pose.instantCenterValid);
        const Vec3& centre = pose.instantCenter;

        // In the transverse plane through the wheel centre...
        QVERIFY(std::abs(centre.x - pose.wheelCenter.x) < 1e-9);
        // ...and in each arm's plane: the one through its pivot axis and its
        // ball joint where the joint is now.
        const Vec3 lower =
            cross(at("F_LCA_IR") - at("F_LCA_IF"), pose.lowerOuter - at("F_LCA_IF")).normalized();
        const Vec3 upper =
            cross(at("F_UCA_IR") - at("F_UCA_IF"), pose.upperOuter - at("F_UCA_IF")).normalized();
        QVERIFY(std::abs(dot(lower, centre - at("F_LCA_IF"))) < 1e-6);
        QVERIFY(std::abs(dot(upper, centre - at("F_UCA_IF"))) < 1e-6);
    }
}

void TestKinematics::theSideViewCentreIsWhereTheArmPlanesCrossTheWheelPlane()
{
    HardpointTable table = withTiltedUpperAxis(frontLeftCorner(), QStringLiteral("F"), 20.0);
    const CornerSolver solver = bindTo(table);
    const auto at = [&table](const char* name) {
        const Hardpoint* point = table.find(QLatin1String(name));
        return Vec3(point->coord[0], point->coord[1], point->coord[2]);
    };
    for (const double travel : { -20.0, 0.0, 20.0 }) {
        const CornerPose pose = solver.poseAtWheelTravel(travel, 0.0, nullptr);
        QVERIFY2(pose.valid, qPrintable(pose.error));
        QVERIFY(pose.sideViewCenterValid);
        const Vec3& centre = pose.sideViewCenter;
        // In the longitudinal plane through the wheel centre...
        QVERIFY(std::abs(centre.y - pose.wheelCenter.y) < 1e-9);
        // ...and in both arm planes.
        const Vec3 lower =
            cross(at("F_LCA_IR") - at("F_LCA_IF"), pose.lowerOuter - at("F_LCA_IF")).normalized();
        const Vec3 upper =
            cross(at("F_UCA_IR") - at("F_UCA_IF"), pose.upperOuter - at("F_UCA_IF")).normalized();
        QVERIFY(std::abs(dot(lower, centre - at("F_LCA_IF"))) < 1e-6);
        QVERIFY(std::abs(dot(upper, centre - at("F_UCA_IF"))) < 1e-6);
        QVERIFY(std::abs(dot(lower, pose.instantAxis)) < 1e-9);
        QVERIFY(std::abs(dot(upper, pose.instantAxis)) < 1e-9);
    }

    // Pivot axes both along the car: the arms are parallel in the side view
    // and the centre is at infinity, straight along the car.
    const CornerPose level = bindFront().poseAtWheelTravel(0.0, 0.0, nullptr);
    QVERIFY(level.valid);
    QVERIFY(!level.sideViewCenterValid);
    QVERIFY(std::abs(std::abs(level.instantAxis.x) - 1.0) < 1e-9);
}

void TestKinematics::thePitchCentreIsWhereTheFrontAndRearPitchLinesCross()
{
    // Anti-dive at the front, anti-squat at the rear: the upper axes tilt
    // opposite ways, so the two pitch lines cross between the axles.
    const HardpointTable frontTable = mirrorHardpoints(
        withTiltedUpperAxis(frontLeftCorner(), QStringLiteral("F"), 20.0), {}, MirrorSpec{}).table;
    HardpointTable rearLeft = frontLeftCorner();
    for (Hardpoint& point : rearLeft.points) {
        point.name.replace(0, 1, QStringLiteral("R"));
        point.coord[0] -= 1550.0;
    }
    const HardpointTable rearTable = mirrorHardpoints(
        withTiltedUpperAxis(rearLeft, QStringLiteral("R"), -20.0), {}, MirrorSpec{}).table;
    const AxleSolver front =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontTable, MirrorSpec{});
    const AxleSolver rear = AxleSolver::build(cornerMechanism(), rearCorner(), rearTable, MirrorSpec{});
    QVERIFY(front.hasBothSides() && rear.hasBothSides());

    std::vector<SweepResult> sweeps = { bumpSweep(front), bumpSweep(rear) };
    assignPitchCentres(sweeps);
    for (std::size_t i = 0; i < sweeps[0].samples.size(); ++i) {
        const AxleSample& f = sweeps[0].samples[i];
        const AxleSample& r = sweeps[1].samples[i];
        if (!f.valid() || !r.valid()) continue;
        QVERIFY(f.leftPitchCentre.valid && f.rightPitchCentre.valid);
        // Every axle at the instant carries the same pair.
        QCOMPARE(r.leftPitchCentre.height, f.leftPitchCentre.height);
        // On the line from each contact patch through its side-view centre.
        const Vec3 centre(f.leftPitchCentre.longitudinal, 0.0,
                          f.leftPitchCentre.height
                              + 0.5 * (f.left.contactPatch.z + r.left.contactPatch.z));
        for (const CornerPose* pose : { &f.left, &r.left }) {
            QVERIFY(pose->sideViewCenterValid);
            const Vec3 a = pose->sideViewCenter - pose->contactPatch;
            const Vec3 b = centre - pose->contactPatch;
            QVERIFY(std::abs(a.x * b.z - a.z * b.x) < 1e-6 * a.length() * b.length());
        }
        // Between the axles, above the ground.
        QVERIFY(f.leftPitchCentre.longitudinal < 0.0);
        QVERIFY(f.leftPitchCentre.longitudinal > -1550.0);
        // A mirrored car pitches about one centre on either side.
        QVERIFY(std::abs(f.leftPitchCentre.height - f.rightPitchCentre.height) < 1e-6);
    }
    double value = 0.0;
    QVERIFY(sweepMeasureValue(sweeps[0].samples[12], SweepMeasure::PitchCentreHeight, true, &value));
    QVERIFY(sweepMeasureIsCarWide(SweepMeasure::PitchCentreHeight));

    // Level pivot axes front and rear: both pitch lines run along the ground,
    // which is no crossing at all.
    std::vector<SweepResult> level = {
        bumpSweep(AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{})),
        bumpSweep(AxleSolver::build(cornerMechanism(), rearCorner(), rearAxle(), MirrorSpec{})),
    };
    assignPitchCentres(level);
    QVERIFY(!level[0].samples[12].leftPitchCentre.valid);

    // One axle on its own has no pitch centre.
    std::vector<SweepResult> alone = { bumpSweep(front) };
    assignPitchCentres(alone);
    QVERIFY(!alone[0].samples[12].leftPitchCentre.valid);
}

void TestKinematics::theSlopeIsTakenAcrossTheNeighbouringSamples()
{
    const SweepResult result = quadraticCamberSweep();
    double slope = 0.0;
    // A central difference is exact on a parabola: 0.02 x + 0.05.
    QVERIFY(sweepMeasureSlope(result, SweepMeasure::Camber, true, 0.0, &slope));
    QVERIFY(std::abs(slope - 0.05) < 1e-12);
    QVERIFY(sweepMeasureSlope(result, SweepMeasure::Camber, true, 2.2, &slope));
    QVERIFY(std::abs(slope - 0.09) < 1e-12);
    // One-sided at the end of the sweep.
    QVERIFY(sweepMeasureSlope(result, SweepMeasure::Camber, true, 5.0, &slope));
    QVERIFY(std::abs(slope - 0.14) < 1e-12);
    // The right wheel never assembled.
    QVERIFY(!sweepMeasureSlope(result, SweepMeasure::Camber, false, 0.0, &slope));
    QCOMPARE(sweepSlopeUnit(SweepMeasure::Camber, SweepKind::Bump), QStringLiteral("deg/mm"));
    QCOMPARE(sweepSlopeUnit(SweepMeasure::InstallationRatio, SweepKind::Bump),
             QStringLiteral("(mm/mm)/mm"));
    QCOMPARE(sweepSlopeText(-1e-9), QStringLiteral("0"));
}

void TestKinematics::theRollAxisRunsThroughEveryAxlesRollCentre()
{
    const AxleSolver front =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});
    const AxleSolver rear =
        AxleSolver::build(cornerMechanism(), rearCorner(), rearAxle(), MirrorSpec{});
    QVERIFY(front.hasBothSides() && rear.hasBothSides());

    const std::optional<Vec3> frontCentre = front.designRollCentre();
    const std::optional<Vec3> rearCentre = rear.designRollCentre();
    QVERIFY(frontCentre && rearCentre);

    // As a point it is the same roll centre the sweep reports -- that height
    // over the ground the patches stand on, at the axle, on the centreline of
    // a mirrored car.
    SweepSpec design;
    design.from = 0.0;
    design.to = 0.0;
    design.steps = 2;
    const AxleSample atDesign = runSweep(front, design).samples.front();
    QVERIFY(std::abs(frontCentre->z - atDesign.rollCenterHeight) < 1e-9);
    QVERIFY(std::abs(frontCentre->y) < 1e-6);
    QVERIFY(std::abs(frontCentre->x - 0.0) < 1e-9);
    QVERIFY(std::abs(rearCentre->x + 1550.0) < 1e-9);
    // The rear's higher lower wishbone is what lifts its roll centre.
    QVERIFY(rearCentre->z > frontCentre->z + 10.0);

    const RollAxis axis = rollAxisThrough({ front, rear });
    QVERIFY(axis.valid);
    QVERIFY(std::abs(axis.direction.length() - 1.0) < 1e-12);
    // Forward, so positive roll means what it means in the sweep.
    QVERIFY(axis.direction.x > 0.0);
    const Axis line{ axis.origin, axis.direction };
    QVERIFY(line.distanceTo(*frontCentre) < 1e-9);
    QVERIFY(line.distanceTo(*rearCentre) < 1e-9);
    // Climbing towards the back, which is falling towards the front.
    QVERIFY(axis.direction.z < -1e-3);

    // With one axle there is one roll centre, and the axis runs straight along
    // the car through it.
    const RollAxis alone = rollAxisThrough({ front });
    QVERIFY(alone.valid);
    QVERIFY(distance(alone.origin, *frontCentre) < 1e-12);
    QVERIFY(distance(alone.direction, Vec3(1, 0, 0)) < 1e-12);

    QVERIFY(!rollAxisThrough({}).valid);
    // An invalid axis moves nothing.
    const Rigid still = bodyRollMotion(RollAxis{}, 3.0);
    QVERIFY(distance(still.map(Vec3(100, 200, 300)), Vec3(100, 200, 300)) < 1e-12);
}

void TestKinematics::rollingTheBodyAboutItLeavesTheTyresWhereTheyStand()
{
    const std::vector<AxleSolver> axles = {
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{}),
        AxleSolver::build(cornerMechanism(), rearCorner(), rearAxle(), MirrorSpec{}),
    };
    const RollAxis axis = rollAxisThrough(axles);
    QVERIFY(axis.valid);
    // What the car would be doing if it rolled about the ground under its
    // centreline instead: the axis a roll sweep tilts the ground about.
    RollAxis atGround;
    atGround.direction = Vec3(1, 0, 0);
    atGround.valid = true;

    for (const double degrees : { -2.0, -0.5, 0.5, 2.0 }) {
        const Rigid body = bodyRollMotion(axis, degrees);
        const Rigid dragged = bodyRollMotion(atGround, degrees);

        for (const AxleSolver& axle : axles) {
            // The roll centres are on the axis, so they stay put.
            const Vec3 centre = *axle.designRollCentre();
            QVERIFY(distance(body.map(centre), centre) < 1e-9);

            const AxleSample sample = sampleAxleAt(axle, SweepKind::Roll, degrees, 0.0);
            for (const std::optional<CornerSolver>* side : { &axle.left(), &axle.right() }) {
                const CornerPose& pose = side == &axle.left() ? sample.left : sample.right;
                QVERIFY(pose.valid);
                const Vec3& design = (*side)->designPose().contactPatch;
                const Vec3 onRoad = body.map(pose.contactPatch);
                // Still on the road...
                QVERIFY(std::abs(onRoad.z - design.z) < 0.25);
                // ...and not dragged across it. What is left is second order
                // in the roll -- the roll centre moves as the car rolls -- where
                // turning about the ground drags the tyre by the roll centre's
                // height times the angle.
                const double slide = std::abs(onRoad.y - design.y);
                const double dragging = std::abs(dragged.map(pose.contactPatch).y - design.y);
                QVERIFY2(slide < 0.25 && slide < 0.2 * dragging,
                         qPrintable(QStringLiteral("%1 at %2 deg: %3 mm against %4 mm")
                                        .arg(axle.label())
                                        .arg(degrees)
                                        .arg(slide)
                                        .arg(dragging)));
            }
        }
    }
}

void TestKinematics::aRolledBodyLeansItsWheelsWithIt()
{
    const std::vector<AxleSolver> axles = {
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{}),
        AxleSolver::build(cornerMechanism(), rearCorner(), rearAxle(), MirrorSpec{}),
    };
    const RollAxis axis = rollAxisThrough(axles);

    const double degrees = 2.0;
    const Rigid body = bodyRollMotion(axis, degrees);
    const AxleSample sample = sampleAxleAt(axles.front(), SweepKind::Roll, degrees, 0.0);
    const auto camberToRoad = [&body](const CornerPose& pose) {
        return -std::asin(body.rotate(pose.spinAxis).z) * 180.0 / M_PI;
    };

    // Positive roll lifts the left of the car, so the body leans right, the
    // way it does in a left-hand corner. Everything on it leans the same way:
    // the inside wheel's top goes towards the car and the outside wheel's away
    // from it, by the roll less whatever the wishbones win back -- which is
    // the body-relative camber the sweep reports.
    QVERIFY(std::abs(camberToRoad(sample.left) - (sample.left.camber - degrees)) < 0.01);
    QVERIFY(std::abs(camberToRoad(sample.right) - (sample.right.camber + degrees)) < 0.01);
    // And the wishbones do win some back, but nowhere near all of it.
    QVERIFY(sample.left.camber > 0.0);
    QVERIFY(camberToRoad(sample.left) < 0.0);
}

void TestKinematics::camberToGroundPartsFromCamberByTheRollAngle()
{
    const std::vector<AxleSolver> axles = {
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{}),
        AxleSolver::build(cornerMechanism(), rearCorner(), rearAxle(), MirrorSpec{}),
    };
    const AxleSolver& axle = axles.front();

    // Over a bump and a steer the road stays level under the car, so the two
    // are one number.
    for (const SweepKind kind : { SweepKind::Bump, SweepKind::Steer }) {
        SweepSpec spec;
        spec.kind = kind;
        spec.from = -20.0;
        spec.to = 20.0;
        spec.steps = 9;
        for (const AxleSample& sample : runSweep(axle, spec).samples) {
            QVERIFY(sample.left.valid && sample.right.valid);
            QCOMPARE(sample.left.camberToGround, sample.left.camber);
            QCOMPARE(sample.right.camberToGround, sample.right.camber);
        }
    }

    // In a roll the body leans and takes its wheels with it: against the road
    // the inside wheel -- the left, in positive roll -- gains the roll angle of
    // negative camber and the outside one loses it. For a wheel pointing
    // straight ahead that is exact; what the roll steers it by is second order.
    SweepSpec roll;
    roll.kind = SweepKind::Roll;
    roll.from = -3.0;
    roll.to = 3.0;
    roll.steps = 7;
    const SweepResult result = runSweep(axle, roll);
    for (const AxleSample& sample : result.samples) {
        QVERIFY(sample.left.valid && sample.right.valid);
        QVERIFY(std::abs(sample.left.camberToGround - (sample.left.camber - sample.input)) < 1e-4);
        QVERIFY(std::abs(sample.right.camberToGround - (sample.right.camber + sample.input)) < 1e-4);
    }
    QVERIFY(std::abs(result.nearest(3.0)->left.camberToGround - result.nearest(3.0)->left.camber)
            > 2.5);

    // And it is the camber a picture of the car rolled on a level road shows --
    // the body turned about its roll axis, which is nearly but not quite the
    // ground line the sweep tilts.
    const Rigid body = bodyRollMotion(rollAxisThrough(axles), 2.0);
    const AxleSample* two = result.nearest(2.0);
    QVERIFY(two);
    const double onRoad = -std::asin(body.rotate(two->left.spinAxis).z) * 180.0 / M_PI;
    QVERIFY(std::abs(two->left.camberToGround - onRoad) < 0.01);

    // The single-position readout agrees with the curve.
    const AxleSample single = sampleAxleAt(axle, SweepKind::Roll, 2.0, 0.0);
    QVERIFY(std::abs(single.left.camberToGround - two->left.camberToGround) < 1e-6);

    double value = 0.0;
    QVERIFY(sweepMeasureValue(*two, SweepMeasure::CamberToGround, false, &value));
    QCOMPARE(value, two->right.camberToGround);
}

void TestKinematics::aSteerSweepChangesToeAndNotRideHeight()
{
    const AxleSolver axle =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});

    SweepSpec spec;
    spec.kind = SweepKind::Steer;
    spec.from = -15.0;
    spec.to = 15.0;
    spec.steps = 13;

    const SweepResult result = runSweep(axle, spec);
    QVERIFY2(result.warnings.isEmpty(), qPrintable(result.warnings.join(QStringLiteral("; "))));

    for (const AxleSample& sample : result.samples) {
        QVERIFY(sample.left.valid);
        QVERIFY(std::abs(sample.left.wheelTravel) < 1e-6);
        QVERIFY(std::abs(sample.right.wheelTravel) < 1e-6);
    }

    // The rack moves both rods the same way in space, so one wheel toes in as
    // the other toes out -- the steer, before any Ackermann is read off it.
    const AxleSample* locked = result.nearest(15.0);
    QVERIFY(locked);
    QVERIFY(std::abs(locked->left.toeChange) > 0.5);
    QVERIFY(locked->left.toeChange * locked->right.toeChange < 0.0);
}

void TestKinematics::theCsvHasOneRowPerStepAndSaysNothingAboutWhatDidNotSolve()
{
    const AxleSolver axle =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});

    SweepSpec spec;
    spec.kind = SweepKind::Bump;
    spec.from = -10.0;
    spec.to = 10.0;
    spec.steps = 5;

    const QByteArray csv = sweepToCsv(runSweep(axle, spec));
    const QList<QByteArray> lines = csv.split('\n');
    // Header, five rows, and the trailing newline's empty tail.
    QCOMPARE(lines.size(), 7);
    QVERIFY(lines.first().startsWith("Wheel travel [mm]"));
    QVERIFY(lines.first().contains("camber_left [deg]"));
    QVERIFY(lines.first().contains("camber_to_ground_left [deg]"));
    QVERIFY(lines.first().contains("installation_ratio_right [mm/mm]"));

    const int columns = lines.first().count(',') + 1;
    for (int row = 1; row <= 5; ++row) QCOMPARE(lines[row].count(',') + 1, columns);

    // A position that did not solve leaves its fields empty rather than writing
    // a zero somebody would later plot as a real measurement.
    SweepSpec impossible = spec;
    impossible.from = -400.0;
    impossible.to = 400.0;
    impossible.steps = 3;
    const SweepResult refused = runSweep(axle, impossible);
    QVERIFY(!refused.warnings.isEmpty());
    const QList<QByteArray> refusedLines = sweepToCsv(refused).split('\n');
    QVERIFY(refusedLines[1].contains(",,,,"));
}

void TestKinematics::severalAxlesShareOneCsvSideBySide()
{
    const AxleSolver front =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});
    const AxleSolver rear =
        AxleSolver::build(cornerMechanism(), rearCorner(), rearAxle(), MirrorSpec{});

    SweepSpec spec;
    spec.kind = SweepKind::Bump;
    spec.from = -10.0;
    spec.to = 10.0;
    spec.steps = 5;
    const SweepResult frontSweep = runSweep(front, spec);
    const SweepResult rearSweep = runSweep(rear, spec);
    QCOMPARE(frontSweep.axleToken, QStringLiteral("F"));

    // One axle with both wheels is the single-axle export, byte for byte.
    QCOMPARE(sweepsToCsv({ frontSweep }, SweepSides::Both), sweepToCsv(frontSweep));

    // Two are side by side after one input column, each named after its axle.
    const QList<QByteArray> lines =
        sweepsToCsv({ frontSweep, rearSweep }, SweepSides::Both).split('\n');
    QCOMPARE(lines.size(), 7);
    const QByteArray header = lines.first();
    QVERIFY(header.startsWith("Wheel travel [mm],Front travel_left [mm]"));
    QVERIFY(header.contains(",Rear camber_right [deg]"));
    QVERIFY(header.contains(",Front roll_centre_height [mm]"));
    QVERIFY(header.contains(",Rear ackermann [%]"));
    QCOMPARE(header.count("Wheel travel"), 1);
    const int columns = header.count(',') + 1;
    QCOMPARE(columns, 1 + 2 * (2 * 13 + 4));
    for (int row = 1; row <= 5; ++row) QCOMPARE(lines[row].count(',') + 1, columns);

    // A wheel that is not shown has no columns; the axle-wide ones stay.
    const QByteArray leftOnly =
        sweepsToCsv({ frontSweep, rearSweep }, SweepSides::Left).split('\n').first();
    QVERIFY(leftOnly.contains("Rear camber_left [deg]"));
    QVERIFY(!leftOnly.contains("_right"));
    QVERIFY(leftOnly.contains("Rear roll_centre_height [mm]"));

    // A sweep that has nothing in it -- a steer sweep of an unsteered axle --
    // takes no columns, and with nothing at all there is nothing to write.
    SweepResult refused;
    refused.axleToken = QStringLiteral("R");
    QCOMPARE(sweepsToCsv({ frontSweep, refused }, SweepSides::Both), sweepToCsv(frontSweep));
    QVERIFY(sweepsToCsv({ refused }, SweepSides::Both).isEmpty());
}

void TestKinematics::theShippedTemplateSolvesTheCornerItDescribes()
{
    // The one test that ties the JSON the application ships to the solver that
    // reads it. The mechanism block names {corner}_LCA_IF and the rest; this
    // table holds exactly those names for corner F, on both sides.
    const LinkageTemplate templ = builtinLinkageTemplate();
    QVERIFY(templ.canSimulate());
    QVERIFY(!templ.corners.empty());
    QCOMPARE(templ.corners.front().token, QStringLiteral("F"));

    const AxleSolver axle =
        AxleSolver::build(templ.mechanism, templ.corners.front(), frontAxle(), MirrorSpec{});
    QVERIFY2(axle.warnings().isEmpty(), qPrintable(axle.warnings().join(QStringLiteral("; "))));
    QVERIFY(axle.hasBothSides());
    QCOMPARE(axle.label(), QStringLiteral("Front"));

    // The pushrod is on the upper wishbone, which is what this car does and what
    // the template's own note says it does.
    QCOMPARE(templ.mechanism.pushrodMount, PushrodMount::UpperArm);

    SweepSpec spec;
    spec.from = -30.0;
    spec.to = 30.0;
    spec.steps = 31;
    const SweepResult result = runSweep(axle, spec);
    QVERIFY2(result.warnings.isEmpty(), qPrintable(result.warnings.join(QStringLiteral("; "))));

    const AxleSample* bump = result.nearest(30.0);
    const AxleSample* design = result.nearest(0.0);
    const AxleSample* droop = result.nearest(-30.0);
    QVERIFY(bump && design && droop);

    // Numbers a suspension engineer would recognise rather than merely finite
    // ones: this corner gains negative camber into bump, the damper moves less
    // than the wheel, and the roll centre stays low and near the centreline.
    QVERIFY(bump->left.camberChange < -0.3);
    QVERIFY(droop->left.camberChange > 0.3);
    QVERIFY(std::abs(design->left.camber) < 1e-9);
    QVERIFY(design->leftInstallationRatio > 0.1);
    QVERIFY(design->leftInstallationRatio < 1.0);
    QVERIFY(design->rollCenterValid);
    QVERIFY(std::abs(design->rollCenterLateral) < 1e-6);
    QVERIFY(design->rollCenterHeight > 0.0);
    QVERIFY(design->rollCenterHeight < 200.0);

    // And the pushrod really is carried by the upper arm: its outer end keeps
    // its distance to both of that wishbone's chassis pivots, which it could
    // only do by turning with it.
    const HardpointTable table = frontAxle();
    const auto anchor = [&table](const char* name) {
        const Hardpoint* point = table.find(QLatin1String(name));
        return Vec3(point->coord[0], point->coord[1], point->coord[2]);
    };
    const Vec3 frontPivot = anchor("F_UCA_IF");
    const Vec3 rearPivot = anchor("F_UCA_IR");
    const double toFront = distance(anchor("F_PushRod_O"), frontPivot);
    const double toRear = distance(anchor("F_PushRod_O"), rearPivot);
    for (const AxleSample* sample : { bump, design, droop }) {
        const Vec3* outer = sample->left.find(QStringLiteral("F_PushRod_O"));
        QVERIFY(outer);
        QVERIFY(std::abs(distance(*outer, frontPivot) - toFront) < 1e-6);
        QVERIFY(std::abs(distance(*outer, rearPivot) - toRear) < 1e-6);
    }
}

// ---------------------------------------------------------------------------
// Ackermann
// ---------------------------------------------------------------------------

void TestKinematics::ackermannIsMeasuredAgainstTheIdealOuterAngle()
{
    const double wheelbase = 1530.0;
    const double track = 1200.0;
    const double inner = 20.0;
    // The outer angle that puts both wheels' axles through one point on the
    // rear axle's line, worked out the long way round: how far inboard of the
    // inner wheel that point is, then the angle the outer wheel needs to face it.
    const double turnRadius = wheelbase / std::tan(inner * M_PI / 180.0);
    const double ideal = std::atan(wheelbase / (turnRadius + track)) * 180.0 / M_PI;

    double percent = 0.0;
    QVERIFY(ackermannPercent(inner, ideal, wheelbase, track, &percent));
    QVERIFY(std::abs(percent - 100.0) < 1e-9);

    // Parallel steer is none at all, an outer wheel turned further than the
    // inner is anti-Ackermann, one turned less than ideal is more than 100, and
    // half way between parallel and ideal is half.
    QVERIFY(ackermannPercent(inner, inner, wheelbase, track, &percent));
    QVERIFY(std::abs(percent) < 1e-9);
    QVERIFY(ackermannPercent(inner, inner + 1.0, wheelbase, track, &percent));
    QVERIFY(percent < 0.0);
    QVERIFY(ackermannPercent(inner, ideal - 1.0, wheelbase, track, &percent));
    QVERIFY(percent > 100.0);
    QVERIFY(ackermannPercent(inner, 0.5 * (inner + ideal), wheelbase, track, &percent));
    QVERIFY(std::abs(percent - 50.0) < 1e-9);

    // Straight ahead there is nothing to take a ratio of, and without a
    // wheelbase or a track nothing to take it against.
    QVERIFY(!ackermannPercent(0.0, 0.0, wheelbase, track, &percent));
    QVERIFY(!ackermannPercent(0.01, 0.01, wheelbase, track, &percent));
    QVERIFY(!ackermannPercent(inner, ideal, 0.0, track, &percent));
    QVERIFY(!ackermannPercent(inner, ideal, wheelbase, 0.0, &percent));
}

void TestKinematics::theWheelbaseIsTakenToTheFarAxle()
{
    const HardpointTable car = withRearAxle(frontAxle(), 1530.0);
    std::vector<AxleSolver> axles;
    axles.push_back(AxleSolver::build(cornerMechanism(), frontCorner(), car, MirrorSpec{}, true));
    axles.push_back(AxleSolver::build(cornerMechanism(), rearCorner(), car, MirrorSpec{}, true));
    QVERIFY(axles[0].hasBothSides());
    QVERIFY(axles[1].hasBothSides());
    QVERIFY(axles[0].isSteered());
    QVERIFY(!axles[1].isSteered());

    // Nothing is assumed: an axle knows its wheelbase only once told.
    QCOMPARE(axles[0].wheelbase(), 0.0);
    assignWheelbases(axles);
    QVERIFY(std::abs(axles[0].wheelbase() - 1530.0) < 1e-9);
    QVERIFY(std::abs(axles[1].wheelbase() - 1530.0) < 1e-9);

    // An axle with nothing else in the table has nothing to measure to. Its
    // steer sweep still runs; it just does not claim a percentage.
    std::vector<AxleSolver> alone;
    alone.push_back(
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{}, true));
    assignWheelbases(alone);
    QCOMPARE(alone.front().wheelbase(), 0.0);

    SweepSpec spec;
    spec.kind = SweepKind::Steer;
    spec.from = -15.0;
    spec.to = 15.0;
    spec.steps = 7;
    const SweepResult result = runSweep(alone.front(), spec);
    QCOMPARE(result.samples.size(), std::size_t(7));
    for (const AxleSample& sample : result.samples) {
        QVERIFY(sample.left.valid);
        QVERIFY(!sample.ackermannValid);
        double value = 0.0;
        QVERIFY(!sweepMeasureValue(sample, SweepMeasure::Ackermann, true, &value));
    }
}

void TestKinematics::aSteerSweepReadsAckermannTheSameTurningEitherWay()
{
    AxleSolver axle =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{}, true);
    axle.setWheelbase(1530.0);

    SweepSpec spec;
    spec.kind = SweepKind::Steer;
    spec.from = -20.0;
    spec.to = 20.0;
    spec.steps = 21;
    const SweepResult result = runSweep(axle, spec);
    QVERIFY2(result.warnings.isEmpty(), qPrintable(result.warnings.join(QStringLiteral("; "))));

    for (const AxleSample& sample : result.samples) {
        // Straight ahead is the one place there is no Ackermann to speak of.
        if (std::abs(sample.input) < 1e-9) {
            QVERIFY(!sample.ackermannValid);
            continue;
        }
        QVERIFY(sample.ackermannValid);
        QVERIFY(std::isfinite(sample.ackermann));
        double value = 0.0;
        QVERIFY(sweepMeasureValue(sample, SweepMeasure::Ackermann, true, &value));
        QCOMPARE(value, sample.ackermann);
    }

    // The axle is a mirror image, so turning left is turning right: which wheel
    // is inner swaps, and the percentage does not notice.
    for (double rack : { 4.0, 10.0, 20.0 }) {
        const AxleSample* one = result.nearest(rack);
        const AxleSample* other = result.nearest(-rack);
        QVERIFY(one && other);
        QVERIFY(std::abs(one->ackermann - other->ackermann) < 1e-6);
    }

    // The readout is solved on its own rather than continued from a neighbour,
    // and still agrees with the curve.
    const AxleSample single = sampleAxleAt(axle, SweepKind::Steer, 10.0, 0.0);
    QVERIFY(single.ackermannValid);
    QVERIFY(std::abs(single.ackermann - result.nearest(10.0)->ackermann) < 1e-6);

    // The CSV carries it, once, at the end.
    const QList<QByteArray> lines = sweepToCsv(result).split('\n');
    QVERIFY(lines.first().endsWith(",ackermann [%]"));
    QVERIFY(lines[1 + 10].endsWith(",")); // straight ahead: an empty field, not a zero

    // A bump sweep turns no wheel with the rack, so it has no Ackermann to
    // give -- not even with the rack held over to one side.
    spec.kind = SweepKind::Bump;
    spec.from = -10.0;
    spec.to = 10.0;
    spec.steps = 5;
    spec.rackTravel = 10.0;
    for (const AxleSample& sample : runSweep(axle, spec).samples) {
        QVERIFY(sample.left.valid);
        QVERIFY(!sample.ackermannValid);
    }
}

void TestKinematics::ackermannIsReadOffTheWheelsThemselves()
{
    // Worked out again from nothing but where the two wheels' axles point in
    // plan view, so that neither the sign toe is read with on each side nor
    // which wheel counts as inner is taken on trust from the code under test.
    const auto turnedLeft = [](const CornerPose& pose, const CornerPose& design) {
        return (std::atan2(pose.spinAxis.y, pose.spinAxis.x)
                - std::atan2(design.spinAxis.y, design.spinAxis.x))
               * 180.0 / M_PI;
    };

    const double wheelbase = 1530.0;
    const double track = 1200.0; // the fixture's contact patches are at y = +-600
    AxleSolver axle = AxleSolver::build(cornerMechanism(), frontCorner(),
                                        frontAxleWithOuterTieRodAt(520.0), MirrorSpec{}, true);
    axle.setWheelbase(wheelbase);

    for (double rack : { -16.0, -6.0, 6.0, 16.0 }) {
        const AxleSample sample = sampleAxleAt(axle, SweepKind::Steer, rack, 0.0);
        QVERIFY(sample.left.valid && sample.right.valid);
        const double left = turnedLeft(sample.left, axle.left()->designPose());
        const double right = turnedLeft(sample.right, axle.right()->designPose());
        QVERIFY(left * right > 0.0); // both wheels steer the same way

        // The inner wheel is on the side the car turns towards.
        const double inner = std::abs(left > 0.0 ? left : right);
        const double outer = std::abs(left > 0.0 ? right : left);
        const double turnRadius = wheelbase / std::tan(inner * M_PI / 180.0);
        const double ideal = std::atan(wheelbase / (turnRadius + track)) * 180.0 / M_PI;

        QVERIFY(sample.ackermannValid);
        QVERIFY(std::abs(sample.ackermann - 100.0 * (inner - outer) / (inner - ideal)) < 1e-6);
    }
}

void TestKinematics::angledSteeringArmsAddAckermann()
{
    // The fixture's steering arms point straight back, which is parallel steer
    // near enough. Swinging the outer tie rod ends inboard -- towards the
    // trapezoid every steering textbook draws -- is what adds Ackermann, and
    // the further the more.
    const auto ackermannAt = [](const HardpointTable& table) {
        AxleSolver axle =
            AxleSolver::build(cornerMechanism(), frontCorner(), table, MirrorSpec{}, true);
        axle.setWheelbase(1530.0);
        const AxleSample sample = sampleAxleAt(axle, SweepKind::Steer, 10.0, 0.0);
        return sample.ackermannValid ? sample.ackermann : std::nan("");
    };

    const double straight = ackermannAt(frontAxle());
    const double angled = ackermannAt(frontAxleWithOuterTieRodAt(530.0));
    const double more = ackermannAt(frontAxleWithOuterTieRodAt(500.0));
    QVERIFY(std::isfinite(straight) && std::isfinite(angled) && std::isfinite(more));

    QVERIFY(std::abs(straight) < 10.0);
    QVERIFY(angled > straight + 10.0);
    QVERIFY(more > angled + 10.0);

    // And the other way is anti-Ackermann: arms swung outboard turn the outer
    // wheel further than the inner one.
    const double outboard = ackermannAt(frontAxleWithOuterTieRodAt(580.0));
    QVERIFY(outboard < -10.0);
}

void TestKinematics::aTravelAndAnIncrementBecomeARangeAndAStepCount()
{
    SweepSettings settings;
    settings.bumpTravel = 30.0;
    settings.reboundTravel = 20.0;
    settings.bumpIncrement = 1.0;

    const SweepSpec spec = settings.specFor(SweepKind::Bump);
    QCOMPARE(spec.kind, SweepKind::Bump);
    QCOMPARE(spec.from, -20.0);
    QCOMPARE(spec.to, 30.0);
    // Fifty millimetres at one millimetre a step is fifty steps, which is
    // fifty-one positions: both ends are solved.
    QCOMPARE(spec.steps, 51);
    QCOMPARE(spec.inputAt(0), -20.0);
    QCOMPARE(spec.inputAt(spec.steps - 1), 30.0);
    QVERIFY(std::abs(spec.inputAt(20) - 0.0) < 1e-12);
}

void TestKinematics::bumpAndReboundAreNotAssumedToBeEqual()
{
    // A rebound written with the minus sign already in it still means downward.
    SweepSettings settings;
    settings.bumpTravel = 33.0;
    settings.reboundTravel = -17.0;
    settings.bumpIncrement = 1.0;

    const SweepSpec spec = settings.specFor(SweepKind::Bump);
    QCOMPARE(spec.from, -17.0);
    QCOMPARE(spec.to, 33.0);
    QCOMPARE(spec.steps, 51);
}

void TestKinematics::eachKindKeepsItsOwnTravelInItsOwnUnit()
{
    // The whole reason the settings hold all three at once: switching from a
    // bump sweep to a roll sweep used to carry twenty-five millimetres of wheel
    // travel across as twenty-five degrees of body roll, which is not a corner
    // any car takes.
    SweepSettings settings;
    settings.bumpTravel = 25.0;
    settings.reboundTravel = 25.0;
    settings.bumpIncrement = 1.0;
    settings.rollAngle = 1.2;
    settings.rollIncrement = 0.25;
    settings.steerTravel = 35.0;
    settings.steerIncrement = 2.0;

    const SweepSpec bump = settings.specFor(SweepKind::Bump);
    const SweepSpec roll = settings.specFor(SweepKind::Roll);
    const SweepSpec steer = settings.specFor(SweepKind::Steer);

    QCOMPARE(bump.to, 25.0);
    QCOMPARE(roll.to, 1.2);
    QCOMPARE(roll.from, -1.2);
    QCOMPARE(steer.to, 35.0);

    // And each is solved as finely as it was asked to be, not as finely as its
    // neighbour.
    QCOMPARE(bump.steps, 51);
    QCOMPARE(roll.steps, 11);
    QCOMPARE(steer.steps, 36);

    QCOMPARE(sweepInputUnit(SweepKind::Bump), QStringLiteral("mm"));
    QCOMPARE(sweepInputUnit(SweepKind::Roll), QStringLiteral("deg"));
}

void TestKinematics::anIncrementThatWouldNeverEndIsBoundedNotObeyed()
{
    SweepSettings settings;
    settings.rollAngle = 3.0;

    // A field cleared to nothing is a range with no step in it. It comes back
    // as the two ends rather than as an unbounded solve.
    settings.rollIncrement = 0.0;
    QCOMPARE(settings.specFor(SweepKind::Roll).steps, 2);

    // And a step small enough to ask for millions of positions stops at what a
    // plot can hold.
    settings.rollIncrement = 1e-6;
    QCOMPARE(settings.specFor(SweepKind::Roll).steps, kMaxSweepSteps);

    // A travel of nothing is a sweep that stands still, not one that divides by
    // zero.
    settings.rollAngle = 0.0;
    settings.rollIncrement = 0.25;
    const SweepSpec still = settings.specFor(SweepKind::Roll);
    QCOMPARE(still.steps, 2);
    QCOMPARE(still.inputAt(0), 0.0);
    QCOMPARE(still.inputAt(1), 0.0);
}

void TestKinematics::aCurveIsNotStretchedPastWhatItsUnitCanSay()
{
    // A tenth of a millimetre and a hundredth of a degree: a roll centre that
    // wanders a nanometre off the centreline is drawn as the straight line it
    // is, while bump steer of a few hundredths of a degree still fills a plot.
    QCOMPARE(sweepMeasureResolution(SweepMeasure::RollCentreLateral), 0.1);
    QCOMPARE(sweepMeasureResolution(SweepMeasure::Toe), 0.01);
    QCOMPARE(sweepMeasureResolution(SweepMeasure::InstallationRatio), 0.001);
    for (const SweepMeasure measure : sweepMeasures())
        QVERIFY(sweepMeasureResolution(measure) > 0.0);

    // And the readout never says "-0.000".
    QCOMPARE(sweepValueText(-3e-9), QStringLiteral("0.000"));
    QCOMPARE(sweepValueText(-0.0004), QStringLiteral("0.000"));
    QCOMPARE(sweepValueText(-0.0006), QStringLiteral("-0.001"));
    QCOMPARE(sweepValueText(10.0), QStringLiteral("10.000"));
}

void TestKinematics::whichSidesAPlotDrawsRoundTrips()
{
    for (const SweepSides sides : { SweepSides::Both, SweepSides::Left, SweepSides::Right })
        QCOMPARE(sweepSidesFromString(sweepSidesToString(sides)), sides);
    // Something a later release might write reads as the default, not as one
    // wheel quietly disappearing from every plot.
    QCOMPARE(sweepSidesFromString(QStringLiteral("front")), SweepSides::Both);
    QCOMPARE(sweepSidesFromString(QString()), SweepSides::Both);

    // Camber to ground is a curve per wheel, keyed like every other.
    QVERIFY(sweepMeasureIsPerSide(SweepMeasure::CamberToGround));
    QCOMPARE(sweepMeasureFromKey(sweepMeasureKey(SweepMeasure::CamberToGround)),
             SweepMeasure::CamberToGround);
}

void TestKinematics::aBearingAcrossTheCarGivesTheAxisBothArmRootsGive()
{
    // The bearing inboard of the arm root, straight across the car: the axis it
    // gives is the one the two arm roots give, pointing the other way, and the
    // bar has to read exactly the same either way.
    const AxleSolver roots =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});
    const HardpointTable table =
        mirrorHardpoints(frontLeftCornerWithBearing(Vec3(0.0, -100.0, 0.0)), {}, MirrorSpec{})
            .table;
    const AxleSolver bearings =
        AxleSolver::build(cornerMechanismWithBearing(), frontCorner(), table, MirrorSpec{});
    QVERIFY(bearings.left() && bearings.right());
    QVERIFY(bearings.left()->antiRollAxisFromBearing());
    QVERIFY(bearings.right()->antiRollAxisFromBearing());
    QVERIFY(!roots.left()->antiRollAxisFromBearing());

    const SweepResult fromRoots = rollSweep(roots);
    const SweepResult fromBearings = rollSweep(bearings);
    QVERIFY2(fromBearings.warnings.isEmpty(),
             qPrintable(fromBearings.warnings.join(QStringLiteral("; "))));
    QCOMPARE(fromBearings.samples.size(), fromRoots.samples.size());
    for (std::size_t i = 0; i < fromRoots.samples.size(); ++i) {
        QVERIFY(fromBearings.samples[i].hasAntiRoll);
        QVERIFY(std::abs(fromBearings.samples[i].antiRollTwist
                         - fromRoots.samples[i].antiRollTwist)
                < 1e-9);
    }
}

void TestKinematics::aBarBentInboardOfItsBearingsStillReadsNoTwistInBump()
{
    // Each side's axis runs forward, down and inboard from its arm root: a bar
    // whose middle is not on the line between the arms. The two sides' axes are
    // mirror images, not one line, and it is the bearings alone that say so.
    const HardpointTable table =
        mirrorHardpoints(frontLeftCornerWithBearing(Vec3(30.0, -100.0, -20.0)), {}, MirrorSpec{})
            .table;
    const AxleSolver axle =
        AxleSolver::build(cornerMechanismWithBearing(), frontCorner(), table, MirrorSpec{});
    QVERIFY2(axle.warnings().isEmpty(), qPrintable(axle.warnings().join(QStringLiteral("; "))));

    // Both arms turn together over a bump. Measured about opposite directions
    // they would read as twisting against each other; this is the check that
    // the two sides agree which way round their axes point.
    const SweepResult bump = bumpSweep(axle);
    QVERIFY2(bump.warnings.isEmpty(), qPrintable(bump.warnings.join(QStringLiteral("; "))));
    for (const AxleSample& sample : bump.samples) {
        QVERIFY(sample.hasAntiRoll);
        QVERIFY(std::abs(sample.antiRollTwist) < 1e-6);
    }

    // In roll the bar twists, symmetrically, and not by what a straight bar
    // across the car would: the axis the bearings give is the one used.
    const SweepResult roll = rollSweep(axle);
    const SweepResult straight = rollSweep(
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{}));
    QVERIFY2(roll.warnings.isEmpty(), qPrintable(roll.warnings.join(QStringLiteral("; "))));
    const AxleSample* one = roll.nearest(2.0);
    const AxleSample* other = roll.nearest(-2.0);
    QVERIFY(one && other);
    QVERIFY(std::abs(one->antiRollTwist) > 1e-3);
    QVERIFY(std::abs(one->antiRollTwist + other->antiRollTwist) < 1e-6);
    QVERIFY(std::abs(one->antiRollTwist - straight.nearest(2.0)->antiRollTwist) > 1e-3);
}

void TestKinematics::aDropLinkNeedNotHangOffARocker()
{
    // Where the drop link picks up on each body, and what else on that body it
    // has to stay a fixed distance from.
    struct Case {
        DropLinkMount mount;
        Vec3 pickup;
        Vec3 (*carrier)(const CornerPose&);
    };
    const Case cases[] = {
        { DropLinkMount::Upright, Vec3(30.0, 545.0, 200.0),
          [](const CornerPose& pose) { return pose.wheelCenter; } },
        { DropLinkMount::UpperArm, Vec3(30.0, 480.0, 290.0),
          [](const CornerPose& pose) { return pose.upperOuter; } },
        { DropLinkMount::LowerArm, Vec3(30.0, 480.0, 115.0),
          [](const CornerPose& pose) { return pose.lowerOuter; } },
    };

    for (const Case& test : cases) {
        const MechanismTemplate mechanism = cornerMechanismWithDropLinkOn(test.mount);
        QVERIFY(!mechanism.hasRocker());
        QVERIFY(mechanism.hasAntiRoll());

        const HardpointTable table = frontLeftCornerWithDropLinkAt(test.pickup);
        QString error;
        const std::optional<CornerSolver> solver = CornerSolver::bind(
            instantiateMechanism(mechanism, QStringLiteral("F"), false, MirrorSpec{}), table,
            &error);
        QVERIFY2(solver, qPrintable(error));

        const CornerPose& design = solver->designPose();
        const CornerPose bump = solver->poseAtWheelTravel(25.0);
        const CornerPose droop = solver->poseAtWheelTravel(-25.0);
        QVERIFY(bump.valid && droop.valid);
        QVERIFY(bump.hasAntiRoll);
        QVERIFY(!bump.hasDamper);

        // The arm turns one way in bump and the other in droop.
        QVERIFY(std::abs(bump.antiRollArmAngle) > 1e-3);
        QVERIFY(bump.antiRollArmAngle * droop.antiRollArmAngle < 0.0);

        const double link = distance(design.antiRollDropLinkOuter, design.antiRollArmEnd);
        const double reach = distance(design.antiRollDropLinkOuter, test.carrier(design));
        for (const CornerPose* pose : { &bump, &droop }) {
            // The drop link is a link, and its upper end rides the body it is on.
            QVERIFY(std::abs(distance(pose->antiRollDropLinkOuter, pose->antiRollArmEnd) - link)
                    < 1e-6);
            QVERIFY(std::abs(distance(pose->antiRollDropLinkOuter, test.carrier(*pose)) - reach)
                    < 1e-6);
        }
    }

    // And across an axle it is still a bar: nothing in bump, twist in roll.
    const AxleSolver axle = AxleSolver::build(
        cornerMechanismWithDropLinkOn(DropLinkMount::Upright), frontCorner(),
        mirrorHardpoints(frontLeftCornerWithDropLinkAt(Vec3(30.0, 545.0, 200.0)), {},
                         MirrorSpec{})
            .table,
        MirrorSpec{});
    for (const AxleSample& sample : bumpSweep(axle).samples) {
        QVERIFY(sample.hasAntiRoll);
        QVERIFY(std::abs(sample.antiRollTwist) < 1e-6);
    }
    QVERIFY(std::abs(rollSweep(axle).nearest(2.0)->antiRollTwist) > 1e-3);
}

void TestKinematics::aDropLinkOnTheRockerNeedsARocker()
{
    // The same corner with the mount left at the rocker it does not have: there
    // is nothing for the drop link to ride, so there is no bar -- and the rest
    // of the corner still solves.
    const MechanismTemplate mechanism = cornerMechanismWithDropLinkOn(DropLinkMount::Rocker);
    QVERIFY(!mechanism.hasAntiRoll());

    QString error;
    const std::optional<CornerSolver> solver = CornerSolver::bind(
        instantiateMechanism(mechanism, QStringLiteral("F"), false, MirrorSpec{}),
        frontLeftCornerWithDropLinkAt(Vec3(30.0, 545.0, 200.0)), &error);
    QVERIFY2(solver, qPrintable(error));
    QVERIFY(!solver->designPose().hasAntiRoll);
}

void TestKinematics::aWorkbookWithTheOldAntiRollNamesSolvesUnderTheNewTemplate()
{
    // The shipped template names the bar's points {corner}_ARB_*, and this
    // workbook still says F_AntiRoll_*. It is read through the former names, and
    // the bar is the same bar the old names always described.
    const LinkageTemplate templ = builtinLinkageTemplate();
    QVERIFY(templ.mechanism.antiRollArmRoot != cornerMechanism().antiRollArmRoot);

    const AxleSolver shipped =
        AxleSolver::build(templ.mechanism, templ.corners.front(), frontAxle(), MirrorSpec{});
    QVERIFY2(shipped.warnings().isEmpty(),
             qPrintable(shipped.warnings().join(QStringLiteral("; "))));
    QCOMPARE(shipped.left()->mechanism().antiRollArmRoot, QStringLiteral("F_AntiRoll_Center"));
    QCOMPARE(shipped.right()->mechanism().antiRollArmRoot,
             mirroredName(QStringLiteral("F_AntiRoll_Center"), MirrorSpec{}));

    const SweepResult under = rollSweep(shipped);
    const SweepResult asWritten = rollSweep(
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{}));
    QCOMPARE(under.samples.size(), asWritten.samples.size());
    for (std::size_t i = 0; i < under.samples.size(); ++i) {
        QVERIFY(under.samples[i].hasAntiRoll);
        QVERIFY(std::abs(under.samples[i].antiRollTwist - asWritten.samples[i].antiRollTwist)
                < 1e-9);
    }
}

// ---------------------------------------------------------------------------
// Springs, bar and tyres
// ---------------------------------------------------------------------------

namespace {

/// A front axle the way a small single-seater has one: N/mm, Nm/deg, N/mm.
AxleRates sprungRates(double bar = 150.0, double tyre = 120.0)
{
    return AxleRates{ 40.0, bar, tyre };
}

AxleSolver sprungAxle(const AxleRates& rates)
{
    return AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{}, false,
                             std::nullopt, {}, rates);
}

SweepResult compliantSweep(const AxleSolver& axle, SweepKind kind, double reach)
{
    SweepSpec spec;
    spec.kind = kind;
    spec.from = -reach;
    spec.to = reach;
    spec.steps = 21;
    spec.tyreCompliance = true;
    return runSweep(axle, spec);
}

} // namespace

void TestKinematics::tyresThatDoNotGiveLeaveARollSweepAsItWas()
{
    const AxleSolver rigidAxle =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});
    const SweepResult rigid = rollSweep(rigidAxle);
    const SweepResult stiff =
        compliantSweep(sprungAxle(sprungRates(150.0, 1e9)), SweepKind::Roll, 2.0);

    QCOMPARE(stiff.samples.size(), rigid.samples.size());
    for (std::size_t i = 0; i < rigid.samples.size(); ++i) {
        QVERIFY(stiff.samples[i].left.valid);
        QVERIFY(stiff.samples[i].loads.valid);
        QVERIFY(std::abs(stiff.samples[i].left.camber - rigid.samples[i].left.camber) < 1e-5);
        QVERIFY(std::abs(stiff.samples[i].right.wheelTravel - rigid.samples[i].right.wheelTravel)
                < 1e-4);
        QVERIFY(std::abs(stiff.samples[i].rollCenterHeight - rigid.samples[i].rollCenterHeight)
                < 1e-3);
    }
}

void TestKinematics::aBumpIsWheelTravelWithTheTyreOnTop()
{
    const AxleRates rates = sprungRates();
    const SweepResult sweep = compliantSweep(sprungAxle(rates), SweepKind::Bump, 5.0);
    QVERIFY(sweep.warnings.isEmpty());

    const AxleSample& top = sweep.samples.back();
    QVERIFY(top.left.valid && top.loads.valid);
    QCOMPARE(top.input, 5.0);
    // The wheel goes as far as was asked, not what the tyre leaves of it.
    QVERIFY(std::abs(top.left.wheelTravel - top.input) < 1e-6);

    // The tyre is squashed by the wheel's own rate -- the spring's through the
    // installation ratio twice -- against its own.
    const double ratio = top.leftInstallationRatio;
    QVERIFY(ratio > 0.1);
    const double expected = top.input * rates.springRate * ratio * ratio / rates.tyreRate;
    QVERIFY(top.loads.leftTyreDeflection > 0.0);
    QVERIFY(std::abs(top.loads.leftTyreDeflection - expected) < 0.05 * expected);

    // The patch is drawn on the road, which is that much further up.
    const SweepResult rigid = bumpSweep(sprungAxle(rates));
    const AxleSample* same = rigid.nearest(5.0);
    QVERIFY(same && std::abs(same->input - 5.0) < 1e-9);
    QVERIFY(std::abs(top.left.contactPatchRise - same->left.contactPatchRise
                     - top.loads.leftTyreDeflection)
            < 1e-6);
    // A bump loads both wheels alike, and unloads them in rebound.
    QVERIFY(std::abs(top.loads.leftWheelLoad - top.loads.rightWheelLoad) < 1e-3);
    QVERIFY(top.loads.leftSpringForce > 0.0);
    QVERIFY(sweep.samples.front().loads.leftWheelLoad < 0.0);
}

void TestKinematics::theTyresLeaveABumpsKinematicsAlone()
{
    SweepSpec spec;
    spec.kind = SweepKind::Bump;
    spec.from = -17.0;
    spec.to = 33.0;
    spec.steps = 51;
    const AxleSolver axle = sprungAxle(sprungRates());
    const SweepResult rigid = runSweep(axle, spec);
    spec.tyreCompliance = true;
    const SweepResult soft = runSweep(axle, spec);

    QCOMPARE(soft.samples.size(), rigid.samples.size());
    for (std::size_t i = 0; i < rigid.samples.size(); ++i) {
        const AxleSample& a = rigid.samples[i];
        const AxleSample& b = soft.samples[i];
        QVERIFY(a.left.valid && b.left.valid);
        QVERIFY(std::abs(b.left.wheelTravel - a.left.wheelTravel) < 1e-6);
        QVERIFY(std::abs(b.left.camber - a.left.camber) < 1e-6);
        QVERIFY(std::abs(b.left.toe - a.left.toe) < 1e-6);
        QVERIFY(std::abs(b.left.damperTravel - a.left.damperTravel) < 1e-6);
        QVERIFY(std::abs(b.leftInstallationRatio - a.leftInstallationRatio) < 1e-6);
        QVERIFY(std::abs(b.loads.leftWheelLoad - a.loads.leftWheelLoad) < 1e-3);
    }
    // The one position the viewport shows is the same one.
    const AxleSample alone = sampleAxleAt(axle, SweepKind::Bump, 33.0, 0.0, true);
    QVERIFY(std::abs(alone.left.wheelTravel - 33.0) < 1e-6);
}

void TestKinematics::everyPatchCarriesWhatItsTyreMakes()
{
    const AxleRates rates = sprungRates();
    for (const SweepKind kind : { SweepKind::Bump, SweepKind::Roll }) {
        const SweepResult sweep =
            compliantSweep(sprungAxle(rates), kind, kind == SweepKind::Roll ? 2.0 : 20.0);
        for (const AxleSample& sample : sweep.samples) {
            QVERIFY(sample.loads.valid);
            QVERIFY(std::abs(sample.loads.leftWheelLoad
                             - rates.tyreRate * sample.loads.leftTyreDeflection)
                    < 1e-3);
            QVERIFY(std::abs(sample.loads.rightWheelLoad
                             - rates.tyreRate * sample.loads.rightTyreDeflection)
                    < 1e-3);
        }
    }
}

void TestKinematics::theBarDoesNothingInBumpAndStiffensRoll()
{
    const SweepResult bumpWith = compliantSweep(sprungAxle(sprungRates(150.0)), SweepKind::Bump, 20.0);
    const SweepResult bumpWithout = compliantSweep(sprungAxle(sprungRates(0.0)), SweepKind::Bump, 20.0);
    for (std::size_t i = 0; i < bumpWith.samples.size(); ++i) {
        QVERIFY(std::abs(bumpWith.samples[i].loads.antiRollTorque) < 1e-6);
        QVERIFY(std::abs(bumpWith.samples[i].loads.leftTyreDeflection
                         - bumpWithout.samples[i].loads.leftTyreDeflection)
                < 1e-6);
    }

    const AxleSample with =
        compliantSweep(sprungAxle(sprungRates(150.0)), SweepKind::Roll, 2.0).samples.back();
    const AxleSample without =
        compliantSweep(sprungAxle(sprungRates(0.0)), SweepKind::Roll, 2.0).samples.back();
    QVERIFY(with.loads.valid && without.loads.valid);
    // Positive roll drops the road under the left wheel: it unloads, the right
    // one loads, and a bar makes more of both.
    QVERIFY(without.loads.leftWheelLoad < 0.0);
    QVERIFY(without.loads.rightWheelLoad > 0.0);
    QVERIFY(with.loads.rightWheelLoad > without.loads.rightWheelLoad + 1.0);
    QVERIFY(with.loads.rightTyreDeflection > without.loads.rightTyreDeflection);
    QVERIFY(std::abs(with.loads.antiRollTorque) > 1.0);
    // The stiffer the axle, the more of the roll its tyres take, and the less
    // its suspension travels.
    QVERIFY(std::abs(with.right.wheelTravel) < std::abs(without.right.wheelTravel));
    QVERIFY(std::abs(with.antiRollTwist) < std::abs(without.antiRollTwist));
}

void TestKinematics::onePositionSettlesWhereTheSweepDoes()
{
    const AxleSolver axle = sprungAxle(sprungRates());
    const SweepResult sweep = compliantSweep(axle, SweepKind::Roll, 2.0);
    const AxleSample& swept = sweep.samples.back();
    const AxleSample alone = sampleAxleAt(axle, SweepKind::Roll, swept.input, 0.0, true);

    QVERIFY(alone.loads.valid);
    QVERIFY(std::abs(alone.left.camber - swept.left.camber) < 1e-6);
    QVERIFY(std::abs(alone.left.camberToGround - swept.left.camberToGround) < 1e-6);
    QVERIFY(std::abs(alone.loads.rightTyreDeflection - swept.loads.rightTyreDeflection) < 1e-6);
    QVERIFY(std::abs(alone.rollCenterHeight - swept.rollCenterHeight) < 1e-4);
    QVERIFY(std::abs(alone.leftInstallationRatio - swept.leftInstallationRatio) < 1e-2);
}

void TestKinematics::ratesPutForcesInARigidSweepAndColumnsInItsCsv()
{
    const AxleSolver plain =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});
    const SweepResult rigid = bumpSweep(plain);
    const SweepResult sprung = bumpSweep(sprungAxle(sprungRates()));

    // With the tyres rigid the rates move nothing: only the forces are new.
    QVERIFY(!rigid.hasLoads);
    QVERIFY(sprung.hasLoads);
    for (std::size_t i = 0; i < rigid.samples.size(); ++i) {
        QCOMPARE(sprung.samples[i].left.camber, rigid.samples[i].left.camber);
        QCOMPARE(sprung.samples[i].left.wheelTravel, rigid.samples[i].left.wheelTravel);
        QVERIFY(!rigid.samples[i].loads.valid);
        QVERIFY(sprung.samples[i].loads.valid);
        QCOMPARE(sprung.samples[i].loads.leftTyreDeflection, 0.0);
    }
    QVERIFY(sprung.samples.back().loads.leftWheelLoad > 100.0);

    double value = 0.0;
    QVERIFY(!sweepMeasureValue(rigid.samples.back(), SweepMeasure::WheelLoad, true, &value));
    QVERIFY(sweepMeasureValue(sprung.samples.back(), SweepMeasure::WheelLoad, true, &value));
    QCOMPARE(value, sprung.samples.back().loads.leftWheelLoad);
    QCOMPARE(sweepMeasureFromKey(sweepMeasureKey(SweepMeasure::TyreDeflection)),
             SweepMeasure::TyreDeflection);

    const QByteArray plainCsv = sweepToCsv(rigid);
    const QByteArray sprungCsv = sweepToCsv(sprung);
    QVERIFY(!plainCsv.contains("wheel_load"));
    const QList<QByteArray> lines = sprungCsv.split('\n');
    QVERIFY(lines.first().endsWith("spring_force_right [N],anti_roll_torque [Nm]"));
    // Every row as wide as the header, and the old columns exactly as they were.
    QCOMPARE(lines.at(1).count(','), lines.first().count(','));
    QVERIFY(lines.first().startsWith(plainCsv.split('\n').first()));
    QCOMPARE(sweepsToCsv({ sprung }, SweepSides::Both), sprungCsv);
}

void TestKinematics::anAxleWithoutRatesIsSweptRigidAndSaysSo()
{
    const AxleSolver plain =
        AxleSolver::build(cornerMechanism(), frontCorner(), frontAxle(), MirrorSpec{});
    QVERIFY(!plain.canDeflectTyres());
    QVERIFY(sprungAxle(sprungRates()).canDeflectTyres());
    // A spring with no tyre rate is forces without a tyre to give way.
    QVERIFY(!sprungAxle(sprungRates(150.0, 0.0)).canDeflectTyres());

    const SweepResult asked = compliantSweep(plain, SweepKind::Roll, 2.0);
    const SweepResult rigid = rollSweep(plain);
    QCOMPARE(asked.warnings.size(), rigid.warnings.size() + 1);
    QVERIFY(asked.warnings.last().contains(QStringLiteral("rigid")));
    QCOMPARE(sweepToCsv(asked), sweepToCsv(rigid));

    // Steering moves no spring, so there is nothing to give way and nothing
    // to warn about.
    SweepSpec steer;
    steer.kind = SweepKind::Steer;
    steer.from = -10.0;
    steer.to = 10.0;
    steer.steps = 5;
    steer.tyreCompliance = true;
    const SweepResult steered = runSweep(sprungAxle(sprungRates()), steer);
    QVERIFY(!steered.hasLoads);
    QVERIFY(steered.warnings.isEmpty());
}

QTEST_MAIN(TestKinematics)
#include "test_kinematics.moc"
