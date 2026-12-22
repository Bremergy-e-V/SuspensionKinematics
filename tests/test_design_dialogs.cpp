#include "app/GenerateDialog.h"
#include "app/PushrodDialog.h"
#include "app/RockerDialog.h"
#include "io/LinkageTemplate.h"

#include <QComboBox>
#include <QDoubleSpinBox>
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

/// The combo box of @p dialog that offers @p entry.
QComboBox* comboOffering(const QDialog& dialog, const QString& entry)
{
    for (QComboBox* box : dialog.findChildren<QComboBox*>())
        if (box->findText(entry) >= 0) return box;
    return nullptr;
}

} // namespace

/// What the design dialogs do with their own widgets, over the plans the core's
/// tests already cover: which fields are worked out rather than typed.
class TestDesignDialogs : public QObject {
    Q_OBJECT

private slots:
    void initTestCase();
    void thePushrodDialogMovesTheRockersItIsGiven();
    void aRockerPlacedByItsPushrodKeepsThePushrodsEnd();
    void aRockerOfItsOwnKeepsItsPivot();
    void switchingToThePitchCentreMovesNothing();

private:
    LinkageTemplate m_templ;
    MirrorSpec m_mirror;
    HardpointTable m_table;
    PushrodPlan m_placed;
};

void TestDesignDialogs::initTestCase()
{
    m_templ = builtinLinkageTemplate();
    m_table = planDesign(DesignParameters{}, m_templ, m_mirror, {}, {}).table;
    m_placed = planPushrods({ frontPushrod() }, m_templ, m_mirror, m_table, m_table, nullptr);
    QVERIFY2(m_placed.ok(), qPrintable(m_placed.points.error));
}

void TestDesignDialogs::thePushrodDialogMovesTheRockersItIsGiven()
{
    RockerDesign rocker;
    rocker.corner = QStringLiteral("F");
    rocker.pushrodArm = 83.0;
    const PushrodDialog dialog({ frontPushrod() }, m_templ, m_mirror, m_table, m_table, nullptr,
                               { rocker });
    QVERIFY(dialog.plan().ok());
    QCOMPARE(dialog.plan().rockers.size(), std::size_t(1));
    QCOMPARE(dialog.plan().rockers.front().pushrodArm, 83.0);
    QVERIFY(dialog.designs().front() == frontPushrod());
}

void TestDesignDialogs::aRockerPlacedByItsPushrodKeepsThePushrodsEnd()
{
    const HardpointTable& table = m_placed.points.table;
    RockerDialog dialog(m_placed.rockers, { frontPushrod() }, m_templ, m_mirror, table, table);
    const Vec3 end = at(table, "F_PushRod_I");
    QVERIFY(distance(at(dialog.plan().table, "F_PushRod_I"), end) < 1e-9);

    // A longer arm moves the pivot away from the pushrod, not the pushrod.
    const auto spins = dialog.findChildren<QDoubleSpinBox*>();
    const int corners = static_cast<int>(m_templ.corners.size());
    QVERIFY(!spins[0]->isEnabled());           // the pivot's x
    QVERIFY(!spins[3 * corners]->isEnabled()); // the axis's yaw
    QDoubleSpinBox* arm = spins[5 * corners];
    QVERIFY(arm->isEnabled());
    QCOMPARE(arm->value(), 70.0);
    arm->setValue(90.0);
    dialog.accept();
    const HardpointTable& after = dialog.plan().table;
    QVERIFY(distance(at(after, "F_PushRod_I"), end) < 1e-9);
    QVERIFY(std::abs(distance(at(after, "F_Rocker_Center"), end) - 90.0) < 1e-9);
    QVERIFY(std::abs(spins[2 * corners]->value() - at(after, "F_Rocker_Center").z) < 0.051);
}

void TestDesignDialogs::aRockerOfItsOwnKeepsItsPivot()
{
    const HardpointTable& table = m_placed.points.table;
    PushrodDesign stays = frontPushrod();
    stays.rocker = RockerPlacement::Stays;
    RockerDialog dialog(m_placed.rockers, { stays }, m_templ, m_mirror, table, table);
    const auto spins = dialog.findChildren<QDoubleSpinBox*>();
    QVERIFY(spins[0]->isEnabled());
    spins[5 * static_cast<int>(m_templ.corners.size())]->setValue(90.0);
    dialog.accept();
    // To the tenth of a millimetre its field holds.
    QVERIFY(distance(at(dialog.plan().table, "F_Rocker_Center"), at(table, "F_Rocker_Center")) < 0.1);
}

void TestDesignDialogs::switchingToThePitchCentreMovesNothing()
{
    GenerateDialog dialog(DesignParameters{}, m_templ, m_mirror, m_table, m_table, false, nullptr);
    QComboBox* sideView = comboOffering(dialog, QStringLiteral("Pitch centre"));
    QVERIFY(sideView);
    sideView->setCurrentIndex(sideView->findText(QStringLiteral("Pitch centre")));
    dialog.accept();
    QVERIFY(dialog.parameters().usePitchCentre);
    QVERIFY2(dialog.plan().ok(), qPrintable(dialog.plan().error));
    for (const DesignChange& change : dialog.plan().changes)
        QVERIFY2(change.distance < 0.05, qPrintable(change.name));
    QCOMPARE(dialog.parameters().front.antiPercent, 15.0);
    QCOMPARE(dialog.parameters().rear.antiPercent, 25.0);
}

QTEST_MAIN(TestDesignDialogs)
#include "test_design_dialogs.moc"
