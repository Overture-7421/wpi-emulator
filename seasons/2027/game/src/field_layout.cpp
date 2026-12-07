#include "wpiemu/plugins/game_2027/field_layout.h"

#include <cmath>
#include <string>
#include <utility>

#include "wpiemu/plugins/game_2027/field_dimensions.h"
#include "wpiemu/sdk/physics/materials.h"

namespace wpiemu::plugins::game_2027 {
namespace {

using sdk::Alliance;
using sdk::BodyDesc;
using sdk::BodyType;
using sdk::BoxShape;
using sdk::FieldVisual;
using sdk::Pose3;
using sdk::Quat;
using sdk::ShapeDesc;
using sdk::Vec3;
namespace d = dim;

constexpr std::uint64_t kSensorTagBase = 27000;

FieldVisual makeBoxVisual(std::string name, Vec3 center, Vec3 size, std::string color, float opacity = 1.f,
                          Quat rot = Quat::identity()) {
    FieldVisual v;
    v.name = std::move(name);
    v.kind = FieldVisual::Kind::Box;
    v.pose = Pose3{center, rot};
    v.sizeM = size;
    v.color = std::move(color);
    v.opacity = opacity;
    return v;
}

void addStaticBox(sdk::IPhysicsWorld& world, std::vector<sdk::BodyId>& bodies, Vec3 center, Vec3 size,
                  Quat rot = Quat::identity(), sdk::Material mat = sdk::materials::kFieldStructure) {
    BodyDesc bd;
    bd.type = BodyType::Static;
    bd.pose = Pose3{center, rot};
    sdk::BodyId body = world.createBody(bd);
    if (!body.valid()) return;
    ShapeDesc sd;
    sd.geometry = BoxShape{size * 0.5f};
    sd.material = mat;
    sd.category = sdk::layer::Field;
    sd.mask = sdk::layer::All;
    world.addShape(body, sd);
    bodies.push_back(body);
}

void addSensorBox(sdk::IPhysicsWorld& world, std::vector<sdk::BodyId>& bodies, const SensorVolumeSpec& s) {
    BodyDesc bd;
    bd.type = BodyType::Static;
    bd.pose = Pose3{s.center, Quat::identity()};
    sdk::BodyId body = world.createBody(bd);
    if (!body.valid()) return;
    ShapeDesc sd;
    sd.geometry = BoxShape{s.halfExtents};
    sd.category = sdk::layer::Sensor;
    sd.mask = sdk::layer::Fuel | sdk::layer::Projectile;
    sd.sensor = true;
    sd.sensorEvents = true;
    sd.userTag = s.tag;
    world.addShape(body, sd);
    bodies.push_back(body);
}

}  // namespace

FieldLayout buildFieldLayout() {
    FieldLayout l;
    l.description.name = "STORMY SEAS (2027)";
    l.description.lengthM = d::kFieldLengthM;
    l.description.widthM = d::kFieldWidthM;

    auto& vis = l.description.visuals;

    // Carpet
    vis.push_back(makeBoxVisual("carpet", {d::kHalfLengthM, d::kHalfWidthM, -0.015f},
                                {d::kFieldLengthM, d::kFieldWidthM, 0.03f}, "#3c4450"));

    // Starting lines & corridor markings (thin carpet tape visuals)
    vis.push_back(makeBoxVisual("blue_start_line", {d::kBlueStartLineXM, d::kHalfWidthM, 0.002f},
                                {0.09f, d::kFieldWidthM, 0.004f}, "#2563eb"));
    vis.push_back(makeBoxVisual("red_start_line", {d::kRedStartLineXM, d::kHalfWidthM, 0.002f},
                                {0.09f, d::kFieldWidthM, 0.004f}, "#dc2626"));
    vis.push_back(makeBoxVisual("red_corridor_tape", {d::kHalfLengthM, 1.085f, 0.002f},
                                {d::kEnclosureMaxXM - d::kEnclosureMinXM, d::kEnclosureMinYM, 0.003f}, "#dc2626", 0.25f));
    vis.push_back(makeBoxVisual("blue_corridor_tape", {d::kHalfLengthM, d::kFieldWidthM - 1.085f, 0.002f},
                                {d::kEnclosureMaxXM - d::kEnclosureMinXM, d::kEnclosureMinYM, 0.003f}, "#2563eb", 0.25f));

    // Side guardrails (clear polycarbonate + aluminum rails)
    for (int side = 0; side < 2; ++side) {
        const float y = side == 0 ? -d::kGuardrailThicknessM * 0.5f : d::kFieldWidthM + d::kGuardrailThicknessM * 0.5f;
        const std::string tag = side == 0 ? "south_guardrail" : "north_guardrail";
        vis.push_back(makeBoxVisual(tag + "_poly", {d::kHalfLengthM, y, 0.254f},
                                    {d::kFieldLengthM, 0.025f, 0.406f}, "#cbd5e1", 0.35f));
        vis.push_back(makeBoxVisual(tag + "_top", {d::kHalfLengthM, y, 0.482f},
                                    {d::kFieldLengthM, d::kGuardrailThicknessM, 0.051f}, "#94a3b8"));
    }

    // Alliance walls, driver stations, targets, hoods, return chutes
    std::uint64_t nextTag = kSensorTagBase;
    for (int aIdx = 0; aIdx < 2; ++aIdx) {
        const Alliance alliance = (aIdx == 0) ? Alliance::Blue : Alliance::Red;
        const bool isBlue = (alliance == Alliance::Blue);
        const std::string pfx = isBlue ? "blue_" : "red_";
        const std::string color = isBlue ? "#1d4ed8" : "#dc2626";
        const float wallX = isBlue ? -d::kWallThicknessM * 0.5f : d::kFieldLengthM + d::kWallThicknessM * 0.5f;
        const float inward = isBlue ? 1.f : -1.f;

        // Lower solid kickplate + clear DS window + header
        vis.push_back(makeBoxVisual(pfx + "wall_lower", {wallX, d::kHalfWidthM, 0.42f},
                                    {d::kWallThicknessM, d::kFieldWidthM, 0.84f}, color));
        vis.push_back(makeBoxVisual(pfx + "wall_window", {wallX, d::kHalfWidthM, 1.41f},
                                    {0.05f, 5.486f, 0.99f}, "#e2e8f0", 0.30f));
        vis.push_back(makeBoxVisual(pfx + "wall_header", {wallX, d::kHalfWidthM, 1.943f},
                                    {d::kWallThicknessM, d::kFieldWidthM, 0.076f}, color));
        // Corner target walls
        for (int c = 0; c < 2; ++c) {
            const float cy = c == 0 ? 0.628f : d::kFieldWidthM - 0.628f;
            vis.push_back(makeBoxVisual(pfx + "corner_wall_" + std::to_string(c), {wallX, cy, 1.41f},
                                        {d::kWallThicknessM, 1.257f, 1.14f}, "#475569"));
        }

        // Low targets (2 corners) + Return chutes
        const float lowYs[2] = {d::kLowTargetY1M, d::kLowTargetY2M};
        for (int c = 0; c < 2; ++c) {
            const float targetX = (isBlue ? 0.f : d::kFieldLengthM) + inward * 0.06f;
            vis.push_back(makeBoxVisual(pfx + "low_target_" + std::to_string(c),
                                        {targetX, lowYs[c], d::kLowTargetCenterZM},
                                        {0.12f, d::kLowTargetWidthM, d::kLowTargetMaxZM - d::kLowTargetMinZM},
                                        "#facc15", 0.55f));
            vis.push_back(makeBoxVisual(pfx + "return_chute_" + std::to_string(c),
                                        {(isBlue ? 0.f : d::kFieldLengthM) + inward * d::kReturnChuteDepthM * 0.5f,
                                         lowYs[c], d::kReturnChuteHeightM * 0.5f},
                                        {d::kReturnChuteDepthM, d::kReturnChuteWidthM, d::kReturnChuteHeightM},
                                        "#64748b", 0.65f));
            l.sensors.push_back({pfx + "low_target_sensor_" + std::to_string(c),
                                 alliance,
                                 0,
                                 c,
                                 {targetX + inward * 0.10f, lowYs[c], d::kLowTargetCenterZM},
                                 {0.25f, d::kLowTargetWidthM * 0.5f, 0.28f},
                                 nextTag++});
            l.returnChutes.push_back({alliance,
                                      c,
                                      {(isBlue ? 0.f : d::kFieldLengthM) + inward * (d::kReturnChuteDepthM + 0.18f),
                                       lowYs[c], d::kBoulderRadiusM + 0.02f},
                                      {inward * 1.4f, 0.f, 0.f}});
        }

        // Overhead High Targets (2 hoods)
        const float highYs[2] = {d::kHighTargetY1M, d::kHighTargetY2M};
        for (int c = 0; c < 2; ++c) {
            const float targetX = (isBlue ? 0.f : d::kFieldLengthM) + inward * 0.08f;
            vis.push_back(makeBoxVisual(pfx + "high_target_hood_" + std::to_string(c),
                                        {(isBlue ? -0.18f : d::kFieldLengthM + 0.18f), highYs[c], 2.31f},
                                        {0.56f, 1.22f, 0.66f}, color));
            vis.push_back(makeBoxVisual(pfx + "high_target_" + std::to_string(c),
                                        {targetX, highYs[c], d::kHighTargetCenterZM},
                                        {0.16f, d::kHighTargetWidthM, d::kHighTargetMaxZM - d::kHighTargetMinZM},
                                        "#f59e0b", 0.55f));
            l.sensors.push_back({pfx + "high_target_sensor_" + std::to_string(c),
                                 alliance,
                                 1,
                                 c,
                                 {targetX + inward * 0.12f, highYs[c], d::kHighTargetCenterZM},
                                 {0.30f, d::kHighTargetWidthM * 0.5f, 0.30f},
                                 nextTag++});
        }

        // External Vault (Blue outside Y=0 on Blue half; Red outside Y=8 on Red half)
        const float vaultX = isBlue ? d::kBlueVaultCenterXM : (d::kFieldLengthM - d::kBlueVaultCenterXM);
        const float vaultY = isBlue ? d::kBlueVaultCenterYM : (d::kFieldWidthM - d::kBlueVaultCenterYM);
        vis.push_back(makeBoxVisual(pfx + "vault_bin", {vaultX, vaultY, d::kVaultHeightM * 0.25f},
                                    {d::kVaultLengthM, d::kVaultDepthM, d::kVaultHeightM * 0.5f}, color, 0.75f));
        l.sensors.push_back({pfx + "vault_sensor",
                             alliance,
                             2,
                             0,
                             {vaultX, vaultY, 0.65f},
                             {d::kVaultLengthM * 0.5f, d::kVaultDepthM * 0.5f, 0.65f},
                             nextTag++});

        // Crow's Nest tower (in opposing corridor)
        const float nestY = isBlue ? d::kBlueCrowsNestCenterYM : d::kRedCrowsNestCenterYM;
        vis.push_back(makeBoxVisual(pfx + "crows_nest_base", {d::kHalfLengthM, nestY, 0.61f},
                                    {d::kCrowsNestLengthXM, d::kCrowsNestWidthYM, 1.22f}, color));
        vis.push_back(makeBoxVisual(pfx + "crows_nest_guard", {d::kHalfLengthM, nestY, 1.675f},
                                    {d::kCrowsNestLengthXM, d::kCrowsNestWidthYM, 0.91f}, "#e2e8f0", 0.30f));

        // 3 Driver Station POV spots (left-to-right facing field)
        const float dsYs[3] = {5.828f, 4.000f, 2.172f};  // Blue DS1..DS3 left-to-right facing +X
        for (int s = 1; s <= 3; ++s) {
            const float eyeX = isBlue ? -sdk::kDriverEyeSetbackM : (d::kFieldLengthM + sdk::kDriverEyeSetbackM);
            const float eyeY = isBlue ? dsYs[s - 1] : (d::kFieldWidthM - dsYs[s - 1]);
            l.description.driverStations.push_back({alliance, s, {eyeX, eyeY, sdk::kDriverEyeHeightM}});
        }
    }

    // External sensor-triggered Boulder containers
    const float contX[2] = {d::kContainer0CenterXM, d::kContainer1CenterXM};
    const float contY[2] = {-d::kContainerDepthM * 0.5f - 0.05f, d::kFieldWidthM + d::kContainerDepthM * 0.5f + 0.05f};
    const float padInward[2] = {1.f, -1.f};
    for (int i = 0; i < 2; ++i) {
        vis.push_back(makeBoxVisual("boulder_container_" + std::to_string(i),
                                    {contX[i], contY[i], d::kContainerHeightM * 0.5f},
                                    {d::kContainerLengthM, d::kContainerDepthM, d::kContainerHeightM}, "#1e293b"));
        const float edgeY = (i == 0) ? 0.f : d::kFieldWidthM;
        const float padCenterY = edgeY + padInward[i] * d::kContainerPadDepthM * 0.5f;
        vis.push_back(makeBoxVisual("boulder_container_pad_" + std::to_string(i),
                                    {contX[i], padCenterY, 0.003f},
                                    {d::kContainerLengthM, d::kContainerPadDepthM, 0.006f}, "#f59e0b", 0.65f));
        ContainerPadSpec pad;
        pad.index = i;
        pad.padMin = {contX[i] - d::kContainerLengthM * 0.5f,
                      std::min(edgeY, edgeY + padInward[i] * d::kContainerPadDepthM), 0.f};
        pad.padMax = {contX[i] + d::kContainerLengthM * 0.5f,
                      std::max(edgeY, edgeY + padInward[i] * d::kContainerPadDepthM), 1.f};
        pad.spawnPos = {contX[i], padCenterY, d::kBoulderRadiusM + 0.02f};
        pad.spawnVel = {0.f, padInward[i] * 1.2f, 0.f};
        l.containers.push_back(pad);
    }

    // Plank Enclosure border bars (visuals; colliders built as drivable chamfered bars)
    const float encLenX = d::kEnclosureMaxXM - d::kEnclosureMinXM;
    const float encLenY = d::kEnclosureMaxYM - d::kEnclosureMinYM;
    vis.push_back(makeBoxVisual("enclosure_south", {d::kHalfLengthM, d::kEnclosureMinYM + d::kEnclosureBarWidthM * 0.5f, d::kEnclosureBarHeightM * 0.5f},
                                {encLenX, d::kEnclosureBarWidthM, d::kEnclosureBarHeightM}, "#64748b"));
    vis.push_back(makeBoxVisual("enclosure_north", {d::kHalfLengthM, d::kEnclosureMaxYM - d::kEnclosureBarWidthM * 0.5f, d::kEnclosureBarHeightM * 0.5f},
                                {encLenX, d::kEnclosureBarWidthM, d::kEnclosureBarHeightM}, "#64748b"));
    vis.push_back(makeBoxVisual("enclosure_west", {d::kEnclosureMinXM + d::kEnclosureBarWidthM * 0.5f, d::kHalfWidthM, d::kEnclosureBarHeightM * 0.5f},
                                {d::kEnclosureBarWidthM, encLenY, d::kEnclosureBarHeightM}, "#64748b"));
    vis.push_back(makeBoxVisual("enclosure_east", {d::kEnclosureMaxXM - d::kEnclosureBarWidthM * 0.5f, d::kHalfWidthM, d::kEnclosureBarHeightM * 0.5f},
                                {d::kEnclosureBarWidthM, encLenY, d::kEnclosureBarHeightM}, "#64748b"));

    // Plank Fulcrum (static central support; the tilting Plank deck itself is rendered as an oriented entity!)
    vis.push_back(makeBoxVisual("plank_fulcrum", {d::kHalfLengthM, d::kHalfWidthM, d::kFulcrumHeightM * 0.5f},
                                {d::kFulcrumLengthXM, d::kFulcrumWidthYM, d::kFulcrumHeightM}, "#475569"));

    return l;
}

Game2027Field::Game2027Field(sdk::IPhysicsWorld& world, FieldLayout layout)
    : world_(world), layout_(std::move(layout)) {}

Game2027Field::~Game2027Field() {
    for (sdk::BodyId b : bodies_) {
        if (b.valid()) world_.destroyBody(b);
    }
    bodies_.clear();
}

sdk::Result<std::unique_ptr<Game2027Field>> Game2027Field::create(sdk::IPhysicsWorld& world, FieldLayout layout) {
    auto field = std::unique_ptr<Game2027Field>(new Game2027Field(world, std::move(layout)));

    // Carpet floor (thick slab with top at Z = 0)
    addStaticBox(world, field->bodies_, {d::kHalfLengthM, d::kHalfWidthM, -0.10f},
                 {d::kFieldLengthM + 4.f, d::kFieldWidthM + 4.f, 0.20f}, Quat::identity(), sdk::materials::kCarpet);

    // Alliance walls (solid for robots & pieces)
    addStaticBox(world, field->bodies_, {-d::kWallThicknessM * 0.5f, d::kHalfWidthM, d::kAllianceWallHeightM * 0.5f},
                 {d::kWallThicknessM, d::kFieldWidthM + 0.2f, d::kAllianceWallHeightM});
    addStaticBox(world, field->bodies_,
                 {d::kFieldLengthM + d::kWallThicknessM * 0.5f, d::kHalfWidthM, d::kAllianceWallHeightM * 0.5f},
                 {d::kWallThicknessM, d::kFieldWidthM + 0.2f, d::kAllianceWallHeightM});

    // Side guardrails (solid 20 in height so robots stay inside, pieces can be launched over into external Vaults)
    addStaticBox(world, field->bodies_, {d::kHalfLengthM, -d::kGuardrailThicknessM * 0.5f, d::kGuardrailHeightM * 0.5f},
                 {d::kFieldLengthM, d::kGuardrailThicknessM, d::kGuardrailHeightM});
    addStaticBox(world, field->bodies_,
                 {d::kHalfLengthM, d::kFieldWidthM + d::kGuardrailThicknessM * 0.5f, d::kGuardrailHeightM * 0.5f},
                 {d::kFieldLengthM, d::kGuardrailThicknessM, d::kGuardrailHeightM});

    // Crow's Nest towers (solid obstacles in opposing corridors)
    addStaticBox(world, field->bodies_, {d::kHalfLengthM, d::kBlueCrowsNestCenterYM, d::kCrowsNestHeightM * 0.5f},
                 {d::kCrowsNestLengthXM, d::kCrowsNestWidthYM, d::kCrowsNestHeightM});
    addStaticBox(world, field->bodies_, {d::kHalfLengthM, d::kRedCrowsNestCenterYM, d::kCrowsNestHeightM * 0.5f},
                 {d::kCrowsNestLengthXM, d::kCrowsNestWidthYM, d::kCrowsNestHeightM});

    // Plank Fulcrum collider (solid under the center of THE PLANK)
    addStaticBox(world, field->bodies_, {d::kHalfLengthM, d::kHalfWidthM, d::kFulcrumHeightM * 0.5f},
                 {d::kFulcrumLengthXM, d::kFulcrumWidthYM, d::kFulcrumHeightM});

    // Plank Enclosure border bars: low chamfered drivable ramps on all 4 sides (robots cross freely).
    const float rampAngle = std::atan2(d::kEnclosureBarHeightM, d::kEnclosureRampRunM);
    const float rampLen = std::hypot(d::kEnclosureBarHeightM, d::kEnclosureRampRunM);
    const float encLenX = d::kEnclosureMaxXM - d::kEnclosureMinXM;
    const float encLenY = d::kEnclosureMaxYM - d::kEnclosureMinYM;
    // South & North bars (along X, sloped along Y)
    for (float barY : {d::kEnclosureMinYM + d::kEnclosureBarWidthM * 0.5f,
                       d::kEnclosureMaxYM - d::kEnclosureBarWidthM * 0.5f}) {
        addStaticBox(world, field->bodies_, {d::kHalfLengthM, barY, d::kEnclosureBarHeightM * 0.5f},
                     {encLenX, d::kEnclosureBarWidthM, d::kEnclosureBarHeightM});
        addStaticBox(world, field->bodies_,
                     {d::kHalfLengthM, barY - d::kEnclosureRampRunM * 0.5f, d::kEnclosureBarHeightM * 0.35f},
                     {encLenX, rampLen, 0.04f}, Quat::fromAxisAngle({1.f, 0.f, 0.f}, rampAngle));
        addStaticBox(world, field->bodies_,
                     {d::kHalfLengthM, barY + d::kEnclosureRampRunM * 0.5f, d::kEnclosureBarHeightM * 0.35f},
                     {encLenX, rampLen, 0.04f}, Quat::fromAxisAngle({1.f, 0.f, 0.f}, -rampAngle));
    }
    // West & East bars (along Y, sloped along X)
    for (float barX : {d::kEnclosureMinXM + d::kEnclosureBarWidthM * 0.5f,
                       d::kEnclosureMaxXM - d::kEnclosureBarWidthM * 0.5f}) {
        addStaticBox(world, field->bodies_, {barX, d::kHalfWidthM, d::kEnclosureBarHeightM * 0.5f},
                     {d::kEnclosureBarWidthM, encLenY, d::kEnclosureBarHeightM});
        addStaticBox(world, field->bodies_,
                     {barX - d::kEnclosureRampRunM * 0.5f, d::kHalfWidthM, d::kEnclosureBarHeightM * 0.35f},
                     {rampLen, encLenY, 0.04f}, Quat::fromAxisAngle({0.f, 1.f, 0.f}, -rampAngle));
        addStaticBox(world, field->bodies_,
                     {barX + d::kEnclosureRampRunM * 0.5f, d::kHalfWidthM, d::kEnclosureBarHeightM * 0.35f},
                     {rampLen, encLenY, 0.04f}, Quat::fromAxisAngle({0.f, 1.f, 0.f}, rampAngle));
    }

    // Target & Vault scoring sensor volumes
    for (const SensorVolumeSpec& s : field->layout_.sensors) {
        addSensorBox(world, field->bodies_, s);
    }

    return field;
}

}  // namespace wpiemu::plugins::game_2027
