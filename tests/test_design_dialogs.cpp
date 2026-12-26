#include "app/GenerateDialog.h"
#include "app/PushrodDialog.h"
#include "app/RockerDialog.h"
#include "geom/MeshQuery.h"
#include "io/LinkageTemplate.h"

#include <QDoubleSpinBox>
#include <QLabel>
#include <QTest>

#include <cmath>

using namespace suspkin;

namespace {

Vec3 at(const HardpointTable& table, const char* name)
{
    const Hardpoint* point = table.find(QLatin1String(name));
    return point ? Vec3(point->coord[0], point->coord[1], point->coord[2]) : Vec3(1e9, 1e9, 1e9);
}

PushrodDesign frontPushrod()
{
    PushrodDesign design;
    design.corner = QStringLiteral("F");
    design.inboardHeight = 520.0;
    return design;
}

} // namespace

/// What the design dialogs do with their own widgets, over the plans the core's
/// tests already cover: which fields are worked out rather than typed.
class TestDesignDialogs : public QObject {
    Q_OBJECT

private slots:
    void initTestCase();
    void theDesignsComeBackOutOfThePushrodDialog();
    void onlyTheRockersXIsHeldByItsPushrod();
    void aRockerThatStaysKeepsItsX();
    void theSideViewIsGivenByAntiAndHeight();
    void thePivotDistancesStayOpenWithAChassis();

private:
    LinkageTemplate m_templ;
    MirrorSpec m_mirror;
    HardpointTable m_table;
    RockerDesign m_rocker;
};

void TestDesignDialogs::initTestCase()
{
    m_templ = builtinLinkageTemplate();
    m_table = planDesign(DesignParameters{}, m_templ, m_mirror, {}, {}).table;
    // A flat-lying rocker, some way behind the front wheels.
    m_rocker.corner = QStringLiteral("F");
    m_rocker.pivot = Vec3(-700.0, 140.0, 515.0);
    m_rocker.axisYaw = -14.0;
    m_rocker.axisPitch = -65.0;
    const DesignPlan plan = planRockers({ m_rocker }, m_templ, m_mirror, m_table, m_table);
    QVERIFY2(plan.ok(), qPrintable(plan.error));
    m_table = plan.table;
}

void TestDesignDialogs::theDesignsComeBackOutOfThePushrodDialog()
{
    const PushrodDialog dialog({ frontPushrod() }, m_templ, m_mirror, m_table, m_table, nullptr);
    QVERIFY(dialog.plan().ok());
    QVERIFY(dialog.designs().front() == frontPushrod());
}

void TestDesignDialogs::onlyTheRockersXIsHeldByItsPushrod()
{
    RockerDialog dialog({ m_rocker }, { frontPushrod() }, m_templ, m_mirror, m_table, m_table);
    const auto spins = dialog.findChildren<QDoubleSpinBox*>();
    const int corners = static_cast<int>(m_templ.corners.size());
    const auto front = [&](int field) { return spins[field * corners]; };
    QVERIFY(!front(0)->isEnabled()); // the pivot's x
    for (int field = 1; field <= 5; ++field) QVERIFY(front(field)->isEnabled());

    // Whatever else is changed, y and z are what was typed and the pushrod stays
    // in its wishbone's swing plane.
    front(1)->setValue(120.0);
    front(2)->setValue(480.0);
    front(4)->setValue(-30.0);
    front(5)->setValue(90.0);
    dialog.accept();
    const HardpointTable& after = dialog.plan().table;
    const Vec3 pivot = at(after, "F_Rocker_Center");
    QVERIFY(std::abs(pivot.y - 120.0) < 1e-9);
    QVERIFY(std::abs(pivot.z - 480.0) < 1e-9);
    QCOMPARE(dialog.designs().front().axisPitch, -30.0);
    const Vec3 armAxis = at(after, "F_UCA_IF") - at(after, "F_UCA_IR");
    const Vec3 fromJoint = at(after, "F_PushRod_I") - at(after, "F_UCA_O");
    QVERIFY(std::abs(dot(fromJoint, armAxis.normalized())) < 1e-9);
    QVERIFY(std::abs(front(0)->value() - pivot.x) < 0.051);
}

void TestDesignDialogs::aRockerThatStaysKeepsItsX()
{
    PushrodDesign stays = frontPushrod();
    stays.rocker = RockerPlacement::Stays;
    RockerDialog dialog({ m_rocker }, { stays }, m_templ, m_mirror, m_table, m_table);
    const auto spins = dialog.findChildren<QDoubleSpinBox*>();
    QVERIFY(spins[0]->isEnabled());
    spins[5 * static_cast<int>(m_templ.corners.size())]->setValue(90.0);
    dialog.accept();
    QCOMPARE(at(dialog.plan().table, "F_Rocker_Center"), m_rocker.pivot);
}

void TestDesignDialogs::theSideViewIsGivenByAntiAndHeight()
{
    DesignParameters targets;
    targets.front.antiPercent = targets.rear.antiPercent = 45.0;
    targets.front.pitchCentreHeight = targets.rear.pitchCentreHeight = 135.0;
    GenerateDialog dialog(targets, m_templ, m_mirror, m_table, m_table, false, nullptr);
    QVERIFY(dialog.parameters() == targets);

    bool heightAsked = false;
    for (const QLabel* label : dialog.findChildren<QLabel*>()) {
        heightAsked |= label->text() == QLatin1String("Pitch center height");
        QVERIFY(label->text() != QLatin1String("Side-view swing arm"));
    }
    QVERIFY(heightAsked);
}

void TestDesignDialogs::thePivotDistancesStayOpenWithAChassis()
{
    DesignParameters targets;
    targets.useChassis = true;
    targets.front.upperPivotY = 243.0;
    const MeshQuery nothing;
    GenerateDialog dialog(targets, m_templ, m_mirror, m_table, m_table, true,
                          [&nothing] { return &nothing; });
    bool labelled = false;
    for (const QLabel* label : dialog.findChildren<QLabel*>())
        labelled |= label->text() == QLatin1String("Where no chassis is hit, upper pivots from centerline");
    QVERIFY(labelled);
    bool open = false;
    for (const QDoubleSpinBox* spin : dialog.findChildren<QDoubleSpinBox*>())
        open |= spin->value() == 243.0 && spin->isEnabled();
    QVERIFY(open);
}

QTEST_MAIN(TestDesignDialogs)
#include "test_design_dialogs.moc"
