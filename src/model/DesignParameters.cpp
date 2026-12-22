#include "model/DesignParameters.h"

#include <QCoreApplication>

#include <cmath>

namespace suspkin {
namespace {

QString tr(const char* text) { return QCoreApplication::translate("DesignParameters", text); }

struct PivotName {
    DesignPivot pivot;
    const char* text;
};

constexpr PivotName kPivotNames[] = {
    { DesignPivot::LowerFront, "lowerFront" },
    { DesignPivot::LowerRear, "lowerRear" },
    { DesignPivot::UpperFront, "upperFront" },
    { DesignPivot::UpperRear, "upperRear" },
};

/// One number per key, named the way the struct names it, so a manifest can be
/// read against the header without a table in between.
struct AxleField {
    const char* key;
    double AxleDesign::*member;
};

constexpr AxleField kAxleFields[] = {
    { "track", &AxleDesign::track },
    { "camber", &AxleDesign::camber },
    { "toe", &AxleDesign::toe },
    { "caster", &AxleDesign::caster },
    { "kingpinInclination", &AxleDesign::kingpinInclination },
    { "scrubRadius", &AxleDesign::scrubRadius },
    { "mechanicalTrail", &AxleDesign::mechanicalTrail },
    { "rollCentreHeight", &AxleDesign::rollCentreHeight },
    { "frontViewSwingArm", &AxleDesign::frontViewSwingArm },
    { "antiPercent", &AxleDesign::antiPercent },
    { "pitchCentreHeight", &AxleDesign::pitchCentreHeight },
    { "upperJointHeight", &AxleDesign::upperJointHeight },
    { "lowerJointDrop", &AxleDesign::lowerJointDrop },
    { "upperPivotY", &AxleDesign::upperPivotY },
    { "lowerPivotY", &AxleDesign::lowerPivotY },
    { "upperForwardAngle", &AxleDesign::upperForwardAngle },
    { "upperRearwardAngle", &AxleDesign::upperRearwardAngle },
    { "lowerForwardAngle", &AxleDesign::lowerForwardAngle },
    { "lowerRearwardAngle", &AxleDesign::lowerRearwardAngle },
    { "steeringArm", &AxleDesign::steeringArm },
    { "ackermann", &AxleDesign::ackermann },
    { "tieRodInboardOffsetX", &AxleDesign::tieRodInboardOffsetX },
};

/// The switches, the same way.
struct AxleFlag {
    const char* key;
    bool AxleDesign::*member;
};

constexpr AxleFlag kAxleFlags[] = {
    { "generate", &AxleDesign::generate },
    { "steered", &AxleDesign::steered },
};

struct CarField {
    const char* key;
    double DesignParameters::*member;
};

constexpr CarField kCarFields[] = {
    { "wheelbase", &DesignParameters::wheelbase },
    { "cogX", &DesignParameters::cogX },
    { "cogHeight", &DesignParameters::cogHeight },
    { "frontWeight", &DesignParameters::frontWeight },
    { "frontBrakeBias", &DesignParameters::frontBrakeBias },
    { "loadedRadius", &DesignParameters::loadedRadius },
    { "rimRadius", &DesignParameters::rimRadius },
    { "chassisClearance", &DesignParameters::chassisClearance },
};

QJsonObject axleToJson(const AxleDesign& axle)
{
    QJsonObject object;
    object.insert(QStringLiteral("corner"), axle.corner);
    for (const AxleFlag& flag : kAxleFlags)
        object.insert(QLatin1String(flag.key), axle.*flag.member);
    for (const AxleField& field : kAxleFields) object.insert(QLatin1String(field.key), axle.*field.member);
    object.insert(QStringLiteral("advisedPivot"), designPivotToString(axle.advisedPivot));
    return object;
}

AxleDesign axleFromJson(const QJsonObject& object, const AxleDesign& defaults)
{
    AxleDesign axle = defaults;
    axle.corner = object.value(QStringLiteral("corner")).toString(defaults.corner);
    for (const AxleFlag& flag : kAxleFlags)
        axle.*flag.member = object.value(QLatin1String(flag.key)).toBool(defaults.*flag.member);
    for (const AxleField& field : kAxleFields)
        axle.*field.member = object.value(QLatin1String(field.key)).toDouble(defaults.*field.member);
    axle.advisedPivot = designPivotFromString(object.value(QStringLiteral("advisedPivot")).toString(),
                                              defaults.advisedPivot);
    return axle;
}

/// Targets from before the side view was given by a height gave its swing arm a
/// length. The height that length reached is the same centre, so generating
/// again moves nothing. A level arm reached none, and keeps the default.
void readSwingArmAsHeight(const QJsonObject& axle, AxlePosition position, DesignParameters* parameters)
{
    const QJsonValue arm = axle.value(QStringLiteral("sideViewSwingArm"));
    if (!arm.isDouble() || axle.contains(QStringLiteral("pitchCentreHeight"))) return;
    const std::optional<double> climb = climbFromAnti(*parameters, position);
    if (!climb || *climb == 0.0) return;
    parameters->axle(position).pitchCentreHeight = arm.toDouble() * std::sin(std::atan(*climb));
}

} // namespace

AxleDesign DesignParameters::frontDefaults()
{
    // The member initialisers are the front axle of the 2025 car.
    AxleDesign front;
    front.corner = QStringLiteral("F");
    return front;
}

AxleDesign DesignParameters::rearDefaults()
{
    // The rear axle of the same car, from the same parameter set. It has no
    // rack: a toe link, bolted to the chassis.
    AxleDesign rear;
    rear.corner = QStringLiteral("R");
    rear.steered = false;
    rear.caster = 0.0;
    rear.kingpinInclination = 0.0;
    rear.scrubRadius = 100.0;
    rear.mechanicalTrail = 0.0;
    rear.frontViewSwingArm = 2500.0;
    rear.antiPercent = 25.0;
    rear.pitchCentreHeight = 162.0;
    rear.upperForwardAngle = 40.0;
    rear.upperRearwardAngle = 30.0;
    rear.lowerForwardAngle = 30.0;
    rear.lowerRearwardAngle = 35.0;
    rear.steeringArm = 90.0;
    rear.ackermann = 0.0;
    return rear;
}

double brakeShare(const DesignParameters& parameters, AxlePosition position)
{
    const double front = parameters.frontBrakeBias / 100.0;
    return position == AxlePosition::Front ? front : 1.0 - front;
}

std::optional<double> climbFromAnti(const DesignParameters& p, AxlePosition position)
{
    const double share = brakeShare(p, position);
    if (!(share > 1e-9 && p.wheelbase > 0.0)) return std::nullopt;
    return p.axle(position).antiPercent / 100.0 * p.cogHeight / (p.wheelbase * share);
}

std::optional<DesignPitchCentre> pitchCentreFromAntis(const DesignParameters& p)
{
    const std::optional<double> front = climbFromAnti(p, AxlePosition::Front);
    const std::optional<double> rear = climbFromAnti(p, AxlePosition::Rear);
    if (!front || !rear || std::abs(*front + *rear) < 1e-9) return std::nullopt;
    // The two lines cross where both have climbed to one height.
    const double behind = p.wheelbase * *rear / (*front + *rear);
    return DesignPitchCentre{ behind, *front * behind };
}

QJsonObject designParametersToJson(const DesignParameters& parameters)
{
    QJsonObject object;
    for (const CarField& field : kCarFields)
        object.insert(QLatin1String(field.key), parameters.*field.member);
    object.insert(QStringLiteral("useChassis"), parameters.useChassis);
    object.insert(QStringLiteral("side"), parameters.side == DesignSide::Left
                                              ? QStringLiteral("left")
                                              : QStringLiteral("right"));
    object.insert(QStringLiteral("front"), axleToJson(parameters.front));
    object.insert(QStringLiteral("rear"), axleToJson(parameters.rear));
    return object;
}

DesignParameters designParametersFromJson(const QJsonObject& object)
{
    DesignParameters parameters;
    for (const CarField& field : kCarFields) {
        parameters.*field.member =
            object.value(QLatin1String(field.key)).toDouble(parameters.*field.member);
    }
    parameters.useChassis = object.value(QStringLiteral("useChassis")).toBool(parameters.useChassis);
    parameters.side = object.value(QStringLiteral("side")).toString() == QLatin1String("right")
                          ? DesignSide::Right
                          : DesignSide::Left;
    parameters.front = axleFromJson(object.value(QStringLiteral("front")).toObject(),
                                    DesignParameters::frontDefaults());
    parameters.rear = axleFromJson(object.value(QStringLiteral("rear")).toObject(),
                                   DesignParameters::rearDefaults());
    readSwingArmAsHeight(object.value(QStringLiteral("front")).toObject(), AxlePosition::Front,
                         &parameters);
    readSwingArmAsHeight(object.value(QStringLiteral("rear")).toObject(), AxlePosition::Rear,
                         &parameters);
    return parameters;
}

QString axlePositionLabel(AxlePosition position)
{
    return position == AxlePosition::Front ? tr("Front") : tr("Rear");
}

QString designPivotToString(DesignPivot pivot)
{
    for (const PivotName& entry : kPivotNames)
        if (entry.pivot == pivot) return QLatin1String(entry.text);
    return QStringLiteral("lowerFront");
}

DesignPivot designPivotFromString(const QString& text, DesignPivot fallback)
{
    for (const PivotName& entry : kPivotNames)
        if (text == QLatin1String(entry.text)) return entry.pivot;
    return fallback;
}

} // namespace suspkin
