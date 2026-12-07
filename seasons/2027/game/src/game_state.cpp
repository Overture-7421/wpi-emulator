#include "wpiemu/plugins/game_2027/game_state.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <utility>

#include "wpiemu/plugins/game_2027/field_dimensions.h"
#include "wpiemu/plugins/game_2027/game_sounds.h"
#include "wpiemu/plugins/game_2027/game_ui.h"
#include "wpiemu/plugins/game_2027/game_values.h"
#include "wpiemu/plugins/game_2027/plugin_info.h"
#include "wpiemu/sdk/game/sound_cue.h"
#include "wpiemu/sdk/game/zone_activation.h"
#include "wpiemu/sdk/mechanisms/mechanism.h"
#include "wpiemu/sdk/physics/materials.h"

namespace wpiemu::plugins::game_2027 {
namespace {

using sdk::Alliance;
using sdk::BodyDesc;
using sdk::BodyType;
using sdk::BoxShape;
using sdk::EntityGroupSample;
using sdk::Pose3;
using sdk::Quat;
using sdk::ReplicatedEntity;
using sdk::ReplicatedEntityGroupDesc;
using sdk::RobotId;
using sdk::RobotView;
using sdk::ShapeDesc;
using sdk::SphereShape;
using sdk::Vec3;
namespace d = dim;

constexpr std::uint64_t kPieceTagBase = 100'000;

Pose3 plankPoseAt(double angleRad) {
    // Pivot sits at (kHalfLengthM, kHalfWidthM, kPlankPivotZM); deck center is +kPlankThicknessM/2 above pivot.
    const Quat q = Quat::fromAxisAngle({0.f, 1.f, 0.f}, static_cast<float>(angleRad));
    const Vec3 pivot{d::kHalfLengthM, d::kHalfWidthM, d::kPlankPivotZM};
    const Vec3 offset = q.rotate({0.f, 0.f, d::kPlankThicknessM * 0.5f});
    return Pose3{pivot + offset, q};
}

bool pointInOrientedBox(const Vec3& worldPt, const Pose3& boxPose, const Vec3& halfExtents) {
    const Vec3 local = boxPose.inverse().transformPoint(worldPt);
    return std::abs(local.x) <= halfExtents.x && std::abs(local.y) <= halfExtents.y &&
           std::abs(local.z) <= halfExtents.z;
}

Pose3 resolveZoneWorldPose(const Pose3& chassisPose, const sdk::ZoneConfig& z, sdk::IMechanismDirectory* mechs) {
    Pose3 attachLocal = Pose3{};
    if (mechs != nullptr && !z.attachment.onChassis()) {
        if (const auto lp = mechs->linkPoseInChassis(z.attachment.parentMechanismId, z.attachment.parentLink))
            attachLocal = *lp;
    }
    return chassisPose * attachLocal * z.local;
}

int totalHeld(const RobotGameState& rs) {
    return rs.heldBoulders + static_cast<int>(rs.heldGoldOrigins.size()) +
           (rs.holdingBlueDiamond ? 1 : 0) + (rs.holdingRedDiamond ? 1 : 0);
}

int heldDoubloons(const RobotGameState& rs) {
    return static_cast<int>(rs.heldGoldOrigins.size()) +
           (rs.holdingBlueDiamond ? 1 : 0) + (rs.holdingRedDiamond ? 1 : 0);
}

int flagCount(const AllianceScoring& s) {
    return (s.flag1Raised ? 1 : 0) + (s.flag2Raised ? 1 : 0) + (s.flag3Raised ? 1 : 0);
}

int boulderBonus(const AllianceScoring& s) {
    int bonus = 0;
    if (s.flag1Raised && s.flag1ActiveRemainingS > 0.0) ++bonus;
    if (s.flag2Raised) ++bonus;
    if (s.flag3Raised) ++bonus;
    return bonus;
}

}  // namespace

Game2027State::Game2027State(sdk::SimContext& ctx, GameConfig config, FieldLayout layout)
    : world_(ctx.physics()), config_(std::move(config)), layout_(std::move(layout)) {}

Game2027State::~Game2027State() { clearDynamicBodies(); }

std::string_view Game2027State::pluginId() const { return game_2027::pluginId(); }

void Game2027State::clearDynamicBodies() {
    for (const LivePiece& p : pieces_) {
        if (p.body.valid()) world_.destroyBody(p.body);
    }
    pieces_.clear();
    if (plankBody_.valid()) {
        world_.destroyBody(plankBody_);
        plankBody_ = {};
        plankShape_ = {};
    }
}

void Game2027State::createPlankDeck() {
    if (plankBody_.valid()) world_.destroyBody(plankBody_);
    BodyDesc bd;
    bd.type = BodyType::Kinematic;
    bd.pose = plankPoseAt(plankAngleRad_);
    bd.allowSleep = false;
    plankBody_ = world_.createBody(bd);
    if (!plankBody_.valid()) return;

    // Main deck collider on layer::Field so chassis wheel rays & pads drive over it smoothly.
    ShapeDesc mainDeck;
    mainDeck.geometry = BoxShape{{d::kPlankLengthXM * 0.5f, d::kPlankWidthYM * 0.5f, d::kPlankThicknessM * 0.5f}};
    mainDeck.material = sdk::materials::kCarpet;
    mainDeck.category = sdk::layer::Field;
    mainDeck.mask = sdk::layer::All;
    plankShape_ = world_.addShape(plankBody_, mainDeck);

    // Exact 7.6-degree transition apron at both X ends: inner edge flush with deck top (z_world = +0.047 m at 21.1 deg),
    // outer edge flush with carpet (z_world = 0.000 m) so FRC bumpers climb cleanly onto the deck.
    for (float sign : {-1.f, 1.f}) {
        ShapeDesc apron;
        apron.geometry = BoxShape{{0.19f, d::kPlankWidthYM * 0.49f, 0.015f}};
        apron.local = Pose3{{sign * 2.005f, 0.f, 0.081f}, Quat::fromAxisAngle({0.f, 1.f, 0.f}, sign * -0.235f)};
        apron.material = sdk::materials::kCarpet;
        apron.category = sdk::layer::Field;
        apron.mask = sdk::layer::All;
        world_.addShape(plankBody_, apron);
    }
}

std::uint32_t Game2027State::spawnPiece(PieceKind kind, Alliance origin, const Vec3& pos, const Vec3& vel,
                                        const Quat& rot, bool isStatic, bool allowSleep) {
    const std::uint32_t id = nextEntityId_++;
    BodyDesc bd;
    bd.type = isStatic ? BodyType::Static : BodyType::Dynamic;
    bd.pose = Pose3{pos, rot};
    bd.linearVelocity = vel;
    bd.allowSleep = allowSleep;
    bd.bullet = (kind == PieceKind::Boulder);
    sdk::BodyId body = world_.createBody(bd);
    if (!body.valid()) return 0;

    ShapeDesc sd;
    sd.category = sdk::layer::Fuel;
    sd.mask = sdk::layer::All;
    sd.sensorEvents = true;
    sd.userTag = kPieceTagBase + id;

    float massKg = d::kBoulderMassKg;
    if (kind == PieceKind::Boulder) {
        sd.geometry = SphereShape{d::kBoulderRadiusM};
        sd.material = {0.70f, 0.55f, 0.04f};
        sd.density = 39.0f;
        massKg = d::kBoulderMassKg;
    } else if (kind == PieceKind::GoldDoubloon) {
        sd.geometry = BoxShape{{d::kGoldDoubloonHalfM, d::kGoldDoubloonHalfM, d::kGoldDoubloonHalfM}};
        sd.material = {0.90f, 0.10f, 0.0f};
        sd.density = 10.8f;
        massKg = d::kGoldDoubloonMassKg;
    } else {
        sd.geometry = BoxShape{{d::kDiamondDoubloonHalfM, d::kDiamondDoubloonHalfM, d::kDiamondDoubloonHalfM}};
        sd.material = {0.85f, 0.12f, 0.0f};
        sd.density = 44.0f;
        massKg = d::kDiamondDoubloonMassKg;
    }

    sdk::ShapeId shape = world_.addShape(body, sd);
    if (!isStatic) {
        sdk::MassProperties mp;
        mp.massKg = massKg;
        const float r = (kind == PieceKind::Boulder)
                            ? d::kBoulderRadiusM
                            : (kind == PieceKind::GoldDoubloon ? d::kGoldDoubloonHalfM : d::kDiamondDoubloonHalfM);
        const float inertia = std::max(0.002f, 0.4f * massKg * r * r);
        mp.inertiaDiagLocal = {inertia, inertia, inertia};
        world_.setMassProperties(body, mp);
    }

    LivePiece lp;
    lp.id = id;
    lp.kind = kind;
    lp.originAlliance = origin;
    lp.body = body;
    lp.shape = shape;
    pieces_.push_back(lp);
    return id;
}

void Game2027State::removePieceByIndex(std::size_t idx) {
    if (idx >= pieces_.size()) return;
    if (pieces_[idx].body.valid()) world_.destroyBody(pieces_[idx].body);
    pieces_.erase(pieces_.begin() + static_cast<std::ptrdiff_t>(idx));
}

void Game2027State::spawnInitialPieces() {
    // 44 Boulders sitting cleanly on top of all 4 Plank Enclosure railings (zero overlap > 0.2794 m):
    // 16 on South rail, 16 on North rail, and 6 on West + 6 on East wings (leaving the 1.8 m Plank boarding gates clear).
    const float boulderZ = d::kEnclosureBarHeightM + d::kBoulderRadiusM + 0.001f;
    const float westX = d::kEnclosureMinXM + d::kEnclosureBarWidthM * 0.5f;
    const float eastX = d::kEnclosureMaxXM - d::kEnclosureBarWidthM * 0.5f;
    const float southY = d::kEnclosureMinYM + d::kEnclosureBarWidthM * 0.5f;
    const float northY = d::kEnclosureMaxYM - d::kEnclosureBarWidthM * 0.5f;
    for (int i = 0; i < 16; ++i) {
        const float bx = 5.98f + static_cast<float>(i) * 0.305f;  // 5.98 .. 10.555 m (0.305 m > 0.2794 m)
        const Alliance side = bx < d::kHalfLengthM ? Alliance::Blue : Alliance::Red;
        spawnPiece(PieceKind::Boulder, side, {bx, southY, boulderZ}, {}, Quat::identity(), false, true);
        spawnPiece(PieceKind::Boulder, side, {bx, northY, boulderZ}, {}, Quat::identity(), false, true);
    }
    const float safeWingYs[6] = {2.35f, 2.67f, 2.99f, 5.01f, 5.33f, 5.65f};
    for (float by : safeWingYs) {
        spawnPiece(PieceKind::Boulder, Alliance::Blue, {westX, by, boulderZ}, {}, Quat::identity(), false, true);
        spawnPiece(PieceKind::Boulder, Alliance::Red, {eastX, by, boulderZ}, {}, Quat::identity(), false, true);
    }

    // 64 Gold Doubloons (32 per side: 2 clusters x 4 cols x 2 rows x 2-high stacks)
    const float spacing = d::kGoldDoubloonSizeM + 0.03f;
    for (int side = 0; side < 2; ++side) {
        const Alliance origin = (side == 0) ? Alliance::Blue : Alliance::Red;
        const float baseX = (side == 0) ? 0.55f : (d::kFieldLengthM - 0.55f - 3.f * spacing);
        for (float clusterY : {1.50f, 6.08f}) {
            for (int col = 0; col < 4; ++col) {
                for (int row = 0; row < 2; ++row) {
                    for (int layer = 0; layer < 2; ++layer) {
                        const float gx = baseX + static_cast<float>(col) * spacing;
                        const float gy = clusterY + static_cast<float>(row) * spacing;
                        const float gz = d::kGoldDoubloonHalfM + static_cast<float>(layer) * (d::kGoldDoubloonSizeM + 0.002f);
                        spawnPiece(PieceKind::GoldDoubloon, origin, {gx, gy, gz}, {}, Quat::identity(), false, true);
                    }
                }
            }
        }
    }

    // 2 Diamond Doubloons (1 Blue, 1 Red), static/locked until THE PLANK is balanced
    spawnPiece(PieceKind::DiamondBlue, Alliance::Blue, {d::kHalfLengthM, d::kBlueDiamondYM, d::kDiamondDoubloonHalfM},
               {}, Quat::identity(), true, true);
    spawnPiece(PieceKind::DiamondRed, Alliance::Red, {d::kHalfLengthM, d::kRedDiamondYM, d::kDiamondDoubloonHalfM},
               {}, Quat::identity(), true, true);
}

void Game2027State::applyPreload(RobotGameState& rs, const sdk::RobotConfig* robotCfg) {
    rs.heldBoulders = 0;
    rs.heldGoldOrigins.clear();
    rs.holdingBlueDiamond = false;
    rs.holdingRedDiamond = false;
    std::string piece = config_.preloadPiece;
    int count = config_.preloadCount;
    if (robotCfg != nullptr) {
        if (const sdk::PluginSection* sec = robotCfg->findPlugin(pluginId())) {
            const GameConfig rcfg = parseConfig(sec->data);
            piece = rcfg.preloadPiece;
            count = rcfg.preloadCount;
        } else {
            bool hasDoubloon = false;
            bool hasBoulder = false;
            for (const sdk::ZoneConfig& z : robotCfg->zones) {
                if (z.kind == zone_kind::kLauncher) {
                    const auto lp = parseLauncherProps(z.properties);
                    if (lp.pieceType == "doubloon") hasDoubloon = true;
                    if (lp.pieceType == "boulder") hasBoulder = true;
                }
            }
            if (hasDoubloon && !hasBoulder) piece = "gold";
            else if (hasBoulder && !hasDoubloon) piece = "boulder";
        }
    }
    const int n = std::clamp(count, 0, 3);
    if (piece == "boulder") {
        rs.heldBoulders = n;
    } else if (piece == "gold") {
        const Alliance opp = sdk::otherAlliance(rs.alliance);
        rs.heldGoldOrigins.assign(static_cast<std::size_t>(n), opp);
    }
}

std::vector<RobotView> Game2027State::activeRobots(sdk::SimContext& ctx) const {
    if (ctx.robots() != nullptr) {
        const auto span = ctx.robots()->robots();
        return std::vector<RobotView>(span.begin(), span.end());
    }
    RobotView single;
    single.id = RobotId{1};
    single.station = ctx.driverStation().station;
    single.chassisBody = ctx.chassisBody();
    single.config = &ctx.config();
    single.mechanisms = ctx.mechanisms();
    single.driverStation = &ctx.driverStation();
    single.connected = true;
    single.isLocal = true;
    return {single};
}

void Game2027State::reset(sdk::SimContext& ctx) {
    clearDynamicBodies();
    pendingReturns_.clear();
    clock_.reset();
    nextEntityId_ = 10;

    plankAngleRad_ = 0.0;
    plankOmegaRadPerS_ = 0.0;
    plankBalanceTimerS_ = 0.0;
    plankBalancedLatched_ = false;
    plankInvalidatedRed_ = false;
    plankInvalidatedBlue_ = false;
    diamondsUnlocked_ = false;

    blue_ = AllianceScoring{};
    red_ = AllianceScoring{};
    matchFinalized_ = false;
    milestones_ = VerificationMilestones{};

    hpReserve_ = {config_.hpReserveBoulders, config_.hpReserveBoulders};
    hpTimerS_ = {config_.hpFirstTossS, config_.hpFirstTossS};
    containerStock_ = {config_.containerBoulders, config_.containerBoulders};
    containerHoldS_ = {0.0, 0.0};
    containerCooldownS_ = {0.0, 0.0};

    createPlankDeck();
    if (!replicaMode_) spawnInitialPieces();

    robots_.clear();
    for (const RobotView& r : activeRobots(ctx)) {
        RobotGameState rs;
        rs.id = r.id;
        rs.alliance = r.alliance();
        applyPreload(rs, r.config);
        robots_[r.id.value] = std::move(rs);
    }
}

void Game2027State::onRobotAdded(sdk::SimContext&, const RobotView& robot) {
    auto it = robots_.find(robot.id.value);
    if (it != robots_.end()) {
        it->second.alliance = robot.alliance();
        return;
    }
    RobotGameState rs;
    rs.id = robot.id;
    rs.alliance = robot.alliance();
    applyPreload(rs, robot.config);
    robots_[robot.id.value] = std::move(rs);
}

void Game2027State::onRobotRemoved(sdk::SimContext&, RobotId robot) { robots_.erase(robot.value); }

void Game2027State::assessFoul(sdk::SimContext& ctx, Alliance offending, bool major, const char* rule,
                               const char* detail) {
    if (!config_.assessObjectiveFouls) return;
    AllianceScoring& offender = scoringMut(offending);
    AllianceScoring& beneficiary = scoringMut(sdk::otherAlliance(offending));
    const int pts = major ? 15 : 5;
    offender.foulsCommitted += 1;
    beneficiary.foulPointsReceived += pts;
    beneficiary.totalScore += pts;
    ctx.requestSound(sound::kFoul);
    ctx.logger().log(sdk::LogLevel::Warn, "game_2027",
                     std::string(rule) + (major ? " MAJOR FOUL (+15): " : " MINOR FOUL (+5): ") + detail);
}

void Game2027State::unlockDiamonds(sdk::SimContext& ctx) {
    if (diamondsUnlocked_) return;
    diamondsUnlocked_ = true;
    milestones_.diamondUnlocked = true;
    ctx.requestSound(sound::kDiamondUnlocked);

    // Recreate any existing static Diamond bodies as Dynamic so robots can pick them up.
    std::vector<LivePiece> toRespawn;
    for (std::size_t i = pieces_.size(); i-- > 0;) {
        if (pieces_[i].kind == PieceKind::DiamondBlue || pieces_[i].kind == PieceKind::DiamondRed) {
            toRespawn.push_back(pieces_[i]);
            const Pose3 p = world_.pose(pieces_[i].body);
            world_.destroyBody(pieces_[i].body);
            pieces_.erase(pieces_.begin() + static_cast<std::ptrdiff_t>(i));
            spawnPiece(toRespawn.back().kind, toRespawn.back().originAlliance, p.position, {}, p.rotation, false, true);
        }
    }
}

void Game2027State::stepZonesAndRobots(sdk::SimContext& ctx, double dtSeconds, const std::vector<RobotView>& robots) {
    double pressTorqueNm = 0.0;
    const MatchPhase phase = clock_.status().phase;

    for (const RobotView& r : robots) {
        if (!r.chassisBody.valid() || r.config == nullptr) continue;
        auto& rs = robots_[r.id.value];
        rs.id = r.id;
        rs.alliance = r.alliance();
        rs.pickupCooldownS = std::max(0.0, rs.pickupCooldownS - dtSeconds);
        rs.launchCooldownS = std::max(0.0, rs.launchCooldownS - dtSeconds);
        rs.zoneStates.clear();

        const Pose3 chassisPose = r.hasOwnerKinematics ? r.ownerPose : world_.pose(r.chassisBody);
        const Vec3 chassisVel = r.hasOwnerKinematics ? r.ownerLinearVelocity : world_.linearVelocity(r.chassisBody);

        // LEAVE bonus (+4 pts in AUTO when full footprint clears starting line toward field center)
        if (!replicaMode_ && phase == MatchPhase::Auto && !rs.leftStartingLine) {
            const auto fp = sdk::chassisFootprintXY(r.config->chassis);
            const sdk::RobotStartPose sp{chassisPose.position.x, chassisPose.position.y, chassisPose.rotation.yaw()};
            const auto corners = sdk::robotFootprintCorners(sp, fp);
            bool cleared = true;
            for (const Vec3& c : corners) {
                if (rs.alliance == Alliance::Blue && c.x <= d::kBlueStartLineXM) cleared = false;
                if (rs.alliance == Alliance::Red && c.x >= d::kRedStartLineXM) cleared = false;
            }
            if (cleared) {
                rs.leftStartingLine = true;
                milestones_.leftLine = true;
                auto& sc = scoringMut(rs.alliance);
                sc.autoScore += 4;
                sc.totalScore += 4;
            }
        }

        // Referee note only for G401 (blocking inside opposing corridor > 5 s)
        const bool inOppCorridor =
            chassisPose.position.x >= d::kEnclosureMinXM && chassisPose.position.x <= d::kEnclosureMaxXM &&
            ((rs.alliance == Alliance::Blue && chassisPose.position.y < d::kEnclosureMinYM) ||
             (rs.alliance == Alliance::Red && chassisPose.position.y > d::kEnclosureMaxYM));
        if (inOppCorridor && clock_.status().running) {
            rs.g401TimerS += dtSeconds;
            if (rs.g401TimerS > 5.0 && !rs.g401Logged) {
                rs.g401Logged = true;
                ctx.logger().log(sdk::LogLevel::Info, "game_2027",
                                 "Referee note (G401): robot remained in opposing corridor > 5 s");
            }
        } else {
            rs.g401TimerS = 0.0;
            rs.g401Logged = false;
        }

        for (const sdk::ZoneConfig& z : r.config->zones) {
            const bool active = sdk::evaluateActivation(z.activation, r.mechanisms);
            rs.zoneStates.push_back({z.id, active});
            if (!active) continue;

            const Pose3 zPose = resolveZoneWorldPose(chassisPose, z, r.mechanisms);

            if (z.kind == zone_kind::kPlankPress) {
                const bool plankFree = !config_.lockPlankUntilEndgame || phase == MatchPhase::EndGame || phase == MatchPhase::Test;
                if (plankFree) {
                    const float dx = zPose.position.x - d::kHalfLengthM;
                    const float dy = zPose.position.y - d::kHalfWidthM;
                    if (std::abs(dx) >= 0.6f && std::abs(dx) <= d::kPlankLengthXM * 0.5f + 0.45f &&
                        std::abs(dy) <= d::kPlankWidthYM * 0.5f + 0.35f) {
                        const PlankPressZoneProps pp = parsePlankPressProps(z.properties);
                        // Positive pitch tilts +X end down, negative pitch tilts -X end down.
                        pressTorqueNm += static_cast<double>(dx) * pp.pressForceN;
                        milestones_.plankPressed = true;
                    }
                }
                continue;
            }

            if (replicaMode_) continue;

            if (z.kind == zone_kind::kPickup && rs.pickupCooldownS <= 0.0) {
                const PickupZoneProps pp = parsePickupProps(z.properties);
                const int cap = std::min(3, pp.maxCapacity);
                if (totalHeld(rs) >= cap) continue;

                const Vec3 halfExt = z.sizeM * 0.5f;
                std::size_t bestIdx = pieces_.size();
                float bestDistSq = 1e9f;

                for (std::size_t i = 0; i < pieces_.size(); ++i) {
                    const LivePiece& lp = pieces_[i];
                    if (lp.ghostRemainingS > 0.0 && lp.shooterRobot == r.id) continue;
                    const bool isBoulder = (lp.kind == PieceKind::Boulder);
                    const bool isDiamond = (lp.kind == PieceKind::DiamondBlue || lp.kind == PieceKind::DiamondRed);
                    if (pp.pieceType == "boulder" && !isBoulder) continue;
                    if (pp.pieceType == "doubloon" && isBoulder) continue;

                    const Vec3 pos = world_.pose(lp.body).position;
                    if (!pointInOrientedBox(pos, zPose, halfExt)) continue;

                    // G410: locked Diamond or opposing Diamond -> MAJOR foul, do not collect!
                    if (isDiamond) {
                        const Alliance diamondOwner = (lp.kind == PieceKind::DiamondBlue) ? Alliance::Blue : Alliance::Red;
                        if (!diamondsUnlocked_ || diamondOwner != rs.alliance) {
                            assessFoul(ctx, rs.alliance, true, "G410",
                                       !diamondsUnlocked_ ? "contacted locked Diamond Doubloon"
                                                          : "attempted to collect opposing Diamond Doubloon");
                            rs.pickupCooldownS = 1.0;
                            bestIdx = pieces_.size();
                            break;
                        }
                    }

                    // G403: never mix Boulders and Doubloons
                    if ((isBoulder && heldDoubloons(rs) > 0) || (!isBoulder && rs.heldBoulders > 0)) continue;

                    const Vec3 dvec = pos - zPose.position;
                    const float dsq = sdk::dot(dvec, dvec);
                    if (dsq < bestDistSq) {
                        bestDistSq = dsq;
                        bestIdx = i;
                    }
                }

                if (bestIdx < pieces_.size()) {
                    const LivePiece picked = pieces_[bestIdx];
                    removePieceByIndex(bestIdx);
                    if (picked.kind == PieceKind::Boulder) {
                        rs.heldBoulders += 1;
                    } else if (picked.kind == PieceKind::GoldDoubloon) {
                        rs.heldGoldOrigins.push_back(picked.originAlliance);
                    } else if (picked.kind == PieceKind::DiamondBlue) {
                        rs.holdingBlueDiamond = true;
                    } else if (picked.kind == PieceKind::DiamondRed) {
                        rs.holdingRedDiamond = true;
                    }
                    rs.pickupCooldownS = pp.intakeRateHz > 0.0 ? (1.0 / pp.intakeRateHz) : 0.15;
                }
            } else if (z.kind == zone_kind::kLauncher && rs.launchCooldownS <= 0.0) {
                const LauncherZoneProps lp = parseLauncherProps(z.properties);
                const bool fireBoulder = (lp.pieceType == "boulder");
                if (fireBoulder && rs.heldBoulders <= 0) continue;
                if (!fireBoulder && heldDoubloons(rs) <= 0) continue;

                // Determine exit speed
                double speedMps = lp.fixedExitSpeedMps;
                if (speedMps <= 0.0 && r.mechanisms != nullptr && !lp.flywheelMechanism.empty()) {
                    if (const auto* m = r.mechanisms->find(lp.flywheelMechanism)) {
                        for (const auto& v : m->state().values) {
                            if (v.name == "velocity" || v.name == "angularVelocity") {
                                speedMps = std::abs(v.value) * lp.wheelRadiusM * lp.efficiency;
                                break;
                            }
                        }
                    }
                }
                if (speedMps < lp.minExitSpeedMps) continue;

                double pitchRad = lp.pitchRad;
                if (r.mechanisms != nullptr && !lp.hoodMechanism.empty()) {
                    if (const auto* m = r.mechanisms->find(lp.hoodMechanism)) {
                        for (const auto& v : m->state().values) {
                            if (v.name == "position" || v.name == "angle") {
                                pitchRad = v.value;
                                break;
                            }
                        }
                    }
                }

                const Vec3 fwd = zPose.rotation.rotate({1.f, 0.f, 0.f});
                const Vec3 up = zPose.rotation.rotate({0.f, 0.f, 1.f});
                const Vec3 launchDir = sdk::normalized(fwd * static_cast<float>(std::cos(pitchRad)) +
                                                       up * static_cast<float>(std::sin(pitchRad)));
                const Vec3 launchVel = chassisVel + launchDir * static_cast<float>(speedMps);

                PieceKind spawnKind = PieceKind::Boulder;
                Alliance spawnOrigin = rs.alliance;
                if (fireBoulder) {
                    rs.heldBoulders -= 1;
                    spawnKind = PieceKind::Boulder;
                } else if (rs.holdingBlueDiamond) {
                    rs.holdingBlueDiamond = false;
                    spawnKind = PieceKind::DiamondBlue;
                    spawnOrigin = Alliance::Blue;
                } else if (rs.holdingRedDiamond) {
                    rs.holdingRedDiamond = false;
                    spawnKind = PieceKind::DiamondRed;
                    spawnOrigin = Alliance::Red;
                } else {
                    spawnOrigin = rs.heldGoldOrigins.back();
                    rs.heldGoldOrigins.pop_back();
                    spawnKind = PieceKind::GoldDoubloon;
                }

                const std::uint32_t id =
                    spawnPiece(spawnKind, spawnOrigin, zPose.position, launchVel, zPose.rotation, false, false);
                if (id != 0 && !pieces_.empty()) {
                    pieces_.back().ghostRemainingS = lp.shotGhostS;
                    pieces_.back().shooterRobot = r.id;
                    char buf[192];
                    std::snprintf(buf, sizeof(buf),
                                  "SHOT alliance=%s pos=(%.2f,%.2f) yawDeg=%.1f vel=(%.2f,%.2f,%.2f)",
                                  rs.alliance == Alliance::Red ? "RED" : "BLUE", chassisPose.position.x,
                                  chassisPose.position.y, chassisPose.rotation.yaw() * 180.0 / sdk::kPi, launchVel.x,
                                  launchVel.y, launchVel.z);
                    ctx.logger().log(sdk::LogLevel::Info, "game_2027", buf);
                }
                rs.launchCooldownS = lp.fireRateHz > 0.0 ? (1.0 / lp.fireRateHz) : 0.25;
            }
        }
    }

    if (!replicaMode_) {
        stepPlank(ctx, dtSeconds, robots, pressTorqueNm);
    }
}

void Game2027State::stepPlank(sdk::SimContext& ctx, double dtSeconds, const std::vector<RobotView>& robots,
                              double pressTorqueNm) {
    const MatchPhase phase = clock_.status().phase;
    const bool unlocked = !config_.lockPlankUntilEndgame || phase == MatchPhase::EndGame || phase == MatchPhase::Test;

    if (!unlocked) {
        plankAngleRad_ = 0.0;
        plankOmegaRadPerS_ = 0.0;
        plankBalanceTimerS_ = 0.0;
        if (plankBody_.valid()) world_.setPose(plankBody_, plankPoseAt(0.0));
        return;
    }

    double torqueNm = pressTorqueNm;
    int redAboard = 0;
    int blueAboard = 0;

    for (const RobotView& r : robots) {
        if (!r.chassisBody.valid() || r.config == nullptr) continue;
        const Vec3 p = r.hasOwnerKinematics ? r.ownerPose.position : world_.pose(r.chassisBody).position;
        const float dx = p.x - d::kHalfLengthM;
        const float dy = p.y - d::kHalfWidthM;
        const bool overDeck = std::abs(dx) <= d::kPlankLengthXM * 0.5f + 0.15f &&
                              std::abs(dy) <= d::kPlankWidthYM * 0.5f + 0.15f && p.z >= 0.22f;
        if (!overDeck) continue;

        if (r.alliance() == Alliance::Red) ++redAboard;
        else ++blueAboard;

        const double massKg = std::max(10.0, static_cast<double>(r.config->chassis.massKg));
        // Positive pitch (+Y rotation) lowers +X end and raises -X end, so gravity at +X gives +torque.
        torqueNm += massKg * static_cast<double>(sdk::kDefaultGravityMps2) * static_cast<double>(dx);

        // G409.B: boarding while holding a scoring element -> MAJOR foul + invalidate Plank points
        auto it = robots_.find(r.id.value);
        if (it != robots_.end() && totalHeld(it->second) > 0 && !it->second.plankBoardedFoulLatched) {
            it->second.plankBoardedFoulLatched = true;
            if (r.alliance() == Alliance::Red) plankInvalidatedRed_ = true;
            else plankInvalidatedBlue_ = true;
            assessFoul(ctx, r.alliance(), true, "G409", "boarded THE PLANK while controlling a scoring element");
        }
    }

    // Moment of inertia of deck: stays down when pressed to the floor (real seesaw resting on its end),
    // and gently self-centers only when both opposing robots are aboard for Coopertition balance.
    const double deckI = std::max(10.0, config_.plankMassKg * d::kPlankLengthXM * d::kPlankLengthXM / 12.0);
    const double restoring = (redAboard == 1 && blueAboard == 1) ? (-220.0 * std::sin(plankAngleRad_)) : 0.0;
    const double damping = -config_.plankDampingNms * plankOmegaRadPerS_;
    const double alpha = (torqueNm + restoring + damping) / deckI;
    plankOmegaRadPerS_ += alpha * dtSeconds;
    plankAngleRad_ += plankOmegaRadPerS_ * dtSeconds;

    if (plankAngleRad_ > static_cast<double>(d::kPlankMaxTiltRad)) {
        plankAngleRad_ = static_cast<double>(d::kPlankMaxTiltRad);
        if (plankOmegaRadPerS_ > 0.0) plankOmegaRadPerS_ = 0.0;
    } else if (plankAngleRad_ < -static_cast<double>(d::kPlankMaxTiltRad)) {
        plankAngleRad_ = -static_cast<double>(d::kPlankMaxTiltRad);
        if (plankOmegaRadPerS_ < 0.0) plankOmegaRadPerS_ = 0.0;
    }

    if (plankBody_.valid()) world_.setPose(plankBody_, plankPoseAt(plankAngleRad_));

    // Balance check: exactly 1 Red + 1 Blue aboard, within +-tolerance for >= holdS
    const double angleDeg = std::abs(plankAngleRad_) * 180.0 / sdk::kPi;
    if (!plankBalancedLatched_ && redAboard == 1 && blueAboard == 1 && angleDeg <= config_.plankBalanceToleranceDeg) {
        plankBalanceTimerS_ += dtSeconds;
        if (plankBalanceTimerS_ >= config_.plankBalanceHoldS) {
            plankBalancedLatched_ = true;
            milestones_.plankBalanced = true;
            if (!plankInvalidatedRed_) {
                red_.endgameScore += 15;
                red_.totalScore += 15;
            }
            if (!plankInvalidatedBlue_) {
                blue_.endgameScore += 15;
                blue_.totalScore += 15;
            }
            ctx.requestSound(sound::kPlankBalanced);
            unlockDiamonds(ctx);
        }
    } else if (!plankBalancedLatched_) {
        plankBalanceTimerS_ = 0.0;
    }
}

void Game2027State::stepSensorsAndScoring(sdk::SimContext& ctx, double dtSeconds) {
    for (LivePiece& p : pieces_) {
        if (p.ghostRemainingS > 0.0) p.ghostRemainingS = std::max(0.0, p.ghostRemainingS - dtSeconds);
    }

    const MatchPhase phase = clock_.status().phase;
    const bool isAuto = (phase == MatchPhase::Auto || phase == MatchPhase::AutoEnded);
    const bool isEndgame = (phase == MatchPhase::EndGame);
    const bool scoringOpen = clock_.status().running || phase == MatchPhase::AutoEnded;

    std::vector<std::size_t> toRemove;
    for (std::size_t i = 0; i < pieces_.size(); ++i) {
        LivePiece& lp = pieces_[i];
        const Vec3 pos = world_.pose(lp.body).position;

        // Out of arena bounds cleanup
        if (pos.z < -1.0f || pos.x < -3.0f || pos.x > d::kFieldLengthM + 3.0f || pos.y < -3.0f ||
            pos.y > d::kFieldWidthM + 3.0f) {
            toRemove.push_back(i);
            continue;
        }

        if (!scoringOpen) continue;

        for (const SensorVolumeSpec& sv : layout_.sensors) {
            if (std::abs(pos.x - sv.center.x) > sv.halfExtents.x || std::abs(pos.y - sv.center.y) > sv.halfExtents.y ||
                std::abs(pos.z - sv.center.z) > sv.halfExtents.z) {
                continue;
            }

            if ((sv.kind == 0 || sv.kind == 1) && lp.kind == PieceKind::Boulder) {
                // Boulder scored in Low (0) or High (1) Target -> credits wall's alliance (G404)
                AllianceScoring& sc = scoringMut(sv.alliance);
                const int basePts = (sv.kind == 1) ? (isAuto ? 9 : 6) : (isAuto ? 6 : 3);
                const int pts = basePts + boulderBonus(sc);
                if (isAuto) sc.autoScore += pts;
                else if (isEndgame) sc.endgameScore += pts;
                else sc.teleopScore += pts;
                sc.totalScore += pts;
                if (sv.kind == 1) {
                    sc.bouldersHigh += 1;
                    milestones_.scoredHigh = true;
                } else {
                    sc.bouldersLow += 1;
                    milestones_.scoredLow = true;
                }
                if (config_.recycleScoredBoulders) {
                    pendingReturns_.push_back({sv.alliance, sv.sideIndex, config_.boulderReturnDelayS});
                }
                toRemove.push_back(i);
                break;
            }

            if (sv.kind == 2 && lp.kind != PieceKind::Boulder) {
                // Doubloon entered a Vault
                AllianceScoring& sc = scoringMut(sv.alliance);
                if (lp.kind == PieceKind::GoldDoubloon) {
                    if (lp.originAlliance == sv.alliance) {
                        // G405: home-side Gold in own Vault scores 0 + MINOR foul once per piece
                        if (!lp.penalizedHomeVault) {
                            lp.penalizedHomeVault = true;
                            assessFoul(ctx, sv.alliance, false, "G405", "placed home-side Gold Doubloon in own Vault");
                        }
                    } else {
                        const int pts = isAuto ? 6 : 4;
                        if (isAuto) sc.autoScore += pts;
                        else if (isEndgame) sc.endgameScore += pts;
                        else sc.teleopScore += pts;
                        sc.totalScore += pts;
                        sc.vaultedGold += 1;
                        milestones_.vaultedGold = true;
                        if (!sc.flag1Raised && sc.flag1PendingS < 0.0 && sc.vaultedGold >= config_.flag1Threshold)
                            sc.flag1PendingS = 1.0;
                        if (!sc.flag2Raised && sc.flag2PendingS < 0.0 && sc.vaultedGold >= config_.flag2Threshold)
                            sc.flag2PendingS = 1.0;
                        if (!sc.flag3Raised && sc.flag3PendingS < 0.0 && sc.vaultedGold >= config_.flag3Threshold)
                            sc.flag3PendingS = 1.0;
                    }
                    toRemove.push_back(i);
                    break;
                } else {
                    // Diamond Doubloon
                    const Alliance owner = (lp.kind == PieceKind::DiamondBlue) ? Alliance::Blue : Alliance::Red;
                    if (diamondsUnlocked_ && owner == sv.alliance) {
                        sc.endgameScore += 8;
                        sc.totalScore += 8;
                        sc.vaultedDiamond += 1;
                        milestones_.diamondVaulted = true;
                    } else if (owner != sv.alliance) {
                        assessFoul(ctx, sv.alliance, true, "G410", "vaulted opposing Diamond Doubloon");
                    }
                    toRemove.push_back(i);
                    break;
                }
            }
        }
    }

    for (auto it = toRemove.rbegin(); it != toRemove.rend(); ++it) {
        removePieceByIndex(*it);
    }
}

void Game2027State::stepFlags(sdk::SimContext& ctx, double dtSeconds, AllianceScoring& sc) {
    if (sc.flag1ActiveRemainingS > 0.0) sc.flag1ActiveRemainingS = std::max(0.0, sc.flag1ActiveRemainingS - dtSeconds);
    if (sc.flag1PendingS >= 0.0) {
        sc.flag1PendingS -= dtSeconds;
        if (sc.flag1PendingS <= 0.0) {
            sc.flag1PendingS = -1.0;
            sc.flag1Raised = true;
            sc.flag1ActiveRemainingS = config_.flag1DurationS;
            milestones_.flag1 = true;
            ctx.requestSound(sound::kFlagRaised);
        }
    }
    if (sc.flag2PendingS >= 0.0) {
        sc.flag2PendingS -= dtSeconds;
        if (sc.flag2PendingS <= 0.0) {
            sc.flag2PendingS = -1.0;
            sc.flag2Raised = true;
            milestones_.flag2 = true;
            ctx.requestSound(sound::kFlagRaised);
        }
    }
    if (sc.flag3PendingS >= 0.0) {
        sc.flag3PendingS -= dtSeconds;
        if (sc.flag3PendingS <= 0.0) {
            sc.flag3PendingS = -1.0;
            sc.flag3Raised = true;
            milestones_.flag3 = true;
            ctx.requestSound(sound::kFlagRaised);
        }
    }
}

void Game2027State::stepReturns(double dtSeconds) {
    while (!pendingReturns_.empty()) {
        pendingReturns_.front().remainingS -= dtSeconds;
        if (pendingReturns_.front().remainingS > 0.0) break;
        const PendingReturn pr = pendingReturns_.front();
        pendingReturns_.pop_front();
        for (const ReturnChuteExit& rc : layout_.returnChutes) {
            if (rc.alliance == pr.alliance && rc.sideIndex == pr.sideIndex) {
                spawnPiece(PieceKind::Boulder, pr.alliance, rc.position, rc.velocity, Quat::identity(), false, false);
                break;
            }
        }
    }
}

void Game2027State::stepHumanPlayers(double dtSeconds) {
    if (!config_.humanPlayersEnabled) return;
    const MatchPhase phase = clock_.status().phase;
    // G407: toss during AUTO and TELEOP only; stop immediately at ENDGAME start
    if (phase != MatchPhase::Auto && phase != MatchPhase::Teleop) return;

    for (int a = 0; a < 2; ++a) {
        if (hpReserve_[a] <= 0) continue;
        hpTimerS_[a] -= dtSeconds;
        if (hpTimerS_[a] <= 0.0) {
            hpReserve_[a] -= 1;
            hpTimerS_[a] = config_.hpTossIntervalS;
            const bool isBlue = (a == 0);
            const float nestY = isBlue ? d::kBlueCrowsNestCenterYM : d::kRedCrowsNestCenterYM;
            const float vx = isBlue ? -2.2f : 2.2f;
            const float vy = isBlue ? -0.6f : 0.6f;
            spawnPiece(PieceKind::Boulder, isBlue ? Alliance::Blue : Alliance::Red,
                       {d::kHalfLengthM, nestY, d::kCrowsNestHeightM + 0.1f}, {vx, vy, 1.2f}, Quat::identity(), false,
                       false);
            milestones_.hpTossed = true;
        }
    }
}

void Game2027State::stepContainers(double dtSeconds, const std::vector<RobotView>& robots) {
    if (!config_.containersEnabled) return;
    for (const ContainerPadSpec& pad : layout_.containers) {
        const int i = pad.index;
        if (i < 0 || i >= 2) continue;
        if (containerCooldownS_[i] > 0.0) containerCooldownS_[i] = std::max(0.0, containerCooldownS_[i] - dtSeconds);
        if (containerStock_[i] <= 0) continue;

        bool overlapped = false;
        for (const RobotView& r : robots) {
            if (!r.chassisBody.valid()) continue;
            const Vec3 p = r.hasOwnerKinematics ? r.ownerPose.position : world_.pose(r.chassisBody).position;
            if (p.x >= pad.padMin.x - 0.35f && p.x <= pad.padMax.x + 0.35f && p.y >= pad.padMin.y - 0.35f &&
                p.y <= pad.padMax.y + 0.35f) {
                overlapped = true;
                break;
            }
        }
        if (overlapped && containerCooldownS_[i] <= 0.0) {
            containerHoldS_[i] += dtSeconds;
            if (containerHoldS_[i] >= config_.containerTriggerHoldS) {
                containerHoldS_[i] = 0.0;
                containerCooldownS_[i] = config_.containerCooldownS;
                containerStock_[i] -= 1;
                spawnPiece(PieceKind::Boulder, Alliance::Blue, pad.spawnPos, pad.spawnVel, Quat::identity(), false,
                           false);
                milestones_.containerReleased = true;
            }
        } else if (!overlapped) {
            containerHoldS_[i] = 0.0;
        }
    }
}

void Game2027State::finalizeMatch(sdk::SimContext& ctx) {
    if (matchFinalized_) return;
    matchFinalized_ = true;

    blue_.rankingPoints = (blue_.flag2Raised ? 1 : 0) + (blue_.flag3Raised ? 1 : 0);
    red_.rankingPoints = (red_.flag2Raised ? 1 : 0) + (red_.flag3Raised ? 1 : 0);
    if (blue_.totalScore > red_.totalScore) blue_.rankingPoints += 2;
    else if (red_.totalScore > blue_.totalScore) red_.rankingPoints += 2;
    else {
        blue_.rankingPoints += 1;
        red_.rankingPoints += 1;
    }

    ctx.requestSound(sdk::sound_cue::kMatchResult);

    std::ostringstream oss;
    oss << "STORMY SEAS FINAL REPORT | BLUE " << blue_.totalScore << " pts (" << blue_.rankingPoints << " RP, flags "
        << flagCount(blue_) << ", gold " << blue_.vaultedGold << ", high/low " << blue_.bouldersHigh << "/"
        << blue_.bouldersLow << ", fouls " << blue_.foulsCommitted << ") vs RED " << red_.totalScore << " pts ("
        << red_.rankingPoints << " RP, flags " << flagCount(red_) << ", gold " << red_.vaultedGold << ", high/low "
        << red_.bouldersHigh << "/" << red_.bouldersLow << ", fouls " << red_.foulsCommitted << ") | Plank: "
        << (plankBalancedLatched_ ? "BALANCED" : "UNBALANCED")
        << " | Diamonds: " << (diamondsUnlocked_ ? "UNLOCKED" : "LOCKED")
        << " | Milestones: " << checklistSummary();
    ctx.logger().log(sdk::LogLevel::Info, "game_2027", oss.str());
}

void Game2027State::step(sdk::SimContext& ctx, double dtSeconds) {
    const MatchStatus prev = clock_.status();
    const MatchStatus now = clock_.update(ctx.driverStation(), dtSeconds);

    if (now.phase == MatchPhase::EndGame && prev.phase != MatchPhase::EndGame) {
        milestones_.endgameEntered = true;
        ctx.requestSound(sdk::sound_cue::kEndGame);
    }

    const auto robots = activeRobots(ctx);
    stepZonesAndRobots(ctx, dtSeconds, robots);

    if (!replicaMode_) {
        stepSensorsAndScoring(ctx, dtSeconds);
        stepFlags(ctx, dtSeconds, blue_);
        stepFlags(ctx, dtSeconds, red_);
        stepReturns(dtSeconds);
        stepHumanPlayers(dtSeconds);
        stepContainers(dtSeconds, robots);

        if (now.phase == MatchPhase::PostMatch && prev.phase != MatchPhase::PostMatch) {
            finalizeMatch(ctx);
        }
    }
}

std::string Game2027State::checklistSummary() const {
    auto b = [](bool v) { return v ? "Y" : "."; };
    std::ostringstream oss;
    oss << "LV:" << b(milestones_.leftLine) << " HI:" << b(milestones_.scoredHigh)
        << " LO:" << b(milestones_.scoredLow) << " AU:" << b(milestones_.vaultedGold)
        << " F1-3:" << b(milestones_.flag1) << b(milestones_.flag2) << b(milestones_.flag3)
        << " HP:" << b(milestones_.hpTossed) << " CT:" << b(milestones_.containerReleased)
        << " EG:" << b(milestones_.endgameEntered) << " PL:" << b(milestones_.plankPressed)
        << b(milestones_.plankBalanced) << " DM:" << b(milestones_.diamondUnlocked) << b(milestones_.diamondVaulted);
    return oss.str();
}

void Game2027State::publish(sdk::SnapshotBuilder& out) const {
    EntityGroupSample boulders;
    boulders.group = "boulders";
    boulders.shape = "sphere";
    boulders.radiusM = d::kBoulderRadiusM;
    boulders.color = "#1e293b";

    EntityGroupSample gold;
    gold.group = "gold_doubloons";
    gold.shape = "box";
    gold.halfExtentsM = {d::kGoldDoubloonHalfM, d::kGoldDoubloonHalfM, d::kGoldDoubloonHalfM};
    gold.color = "#f59e0b";

    EntityGroupSample diamondBlue;
    diamondBlue.group = "diamond_blue";
    diamondBlue.shape = "box";
    diamondBlue.halfExtentsM = {d::kDiamondDoubloonHalfM, d::kDiamondDoubloonHalfM, d::kDiamondDoubloonHalfM};
    diamondBlue.color = "#38bdf8";

    EntityGroupSample diamondRed;
    diamondRed.group = "diamond_red";
    diamondRed.shape = "box";
    diamondRed.halfExtentsM = {d::kDiamondDoubloonHalfM, d::kDiamondDoubloonHalfM, d::kDiamondDoubloonHalfM};
    diamondRed.color = "#f43f5e";

    for (const LivePiece& lp : pieces_) {
        const Pose3 p = world_.pose(lp.body);
        if (lp.kind == PieceKind::Boulder) {
            boulders.positions.push_back(p.position);
            boulders.entityIds.push_back(lp.id);
        } else if (lp.kind == PieceKind::GoldDoubloon) {
            gold.positions.push_back(p.position);
            gold.entityIds.push_back(lp.id);
            gold.orientations.push_back(p.rotation);
        } else if (lp.kind == PieceKind::DiamondBlue) {
            diamondBlue.positions.push_back(p.position);
            diamondBlue.entityIds.push_back(lp.id);
            diamondBlue.orientations.push_back(p.rotation);
        } else if (lp.kind == PieceKind::DiamondRed) {
            diamondRed.positions.push_back(p.position);
            diamondRed.entityIds.push_back(lp.id);
            diamondRed.orientations.push_back(p.rotation);
        }
    }

    EntityGroupSample plank;
    plank.group = "plank_deck";
    plank.shape = "box";
    plank.halfExtentsM = {d::kPlankLengthXM * 0.5f, d::kPlankWidthYM * 0.5f, d::kPlankThicknessM * 0.5f};
    plank.color = plankBalancedLatched_ ? "#22c55e" : "#9a6330";
    const Pose3 pp = plankBody_.valid() ? world_.pose(plankBody_) : plankPoseAt(plankAngleRad_);
    plank.positions.push_back(pp.position);
    plank.entityIds.push_back(kPlankEntityId);
    plank.orientations.push_back(pp.rotation);

    out.addEntityGroup(std::move(boulders));
    out.addEntityGroup(std::move(gold));
    out.addEntityGroup(std::move(diamondBlue));
    out.addEntityGroup(std::move(diamondRed));
    out.addEntityGroup(std::move(plank));

    // Publish primary robot's zone states & held counts
    const RobotGameState* primary = robots_.empty() ? nullptr : &robots_.begin()->second;
    if (primary != nullptr) {
        for (const auto& zs : primary->zoneStates) out.addZone(zs);
        out.setHud(std::string(hud::kHeldBoulders), sdk::Value(primary->heldBoulders));
        out.setHud(std::string(hud::kHeldDoubloons), sdk::Value(heldDoubloons(*primary)));
    }

    out.setHud(std::string(hud::kPhase), sdk::Value(std::string(phaseName(clock_.status().phase))));
    out.setHud(std::string(hud::kTimeRemaining), sdk::Value(clock_.status().periodRemainingS));
    out.setHud(std::string(hud::kBlueScore), sdk::Value(blue_.totalScore));
    out.setHud(std::string(hud::kRedScore), sdk::Value(red_.totalScore));
    out.setHud(std::string(hud::kBlueRp), sdk::Value(blue_.rankingPoints));
    out.setHud(std::string(hud::kRedRp), sdk::Value(red_.rankingPoints));
    out.setHud(std::string(hud::kBlueFlags), sdk::Value("Flags " + std::to_string(flagCount(blue_)) + "/3"));
    out.setHud(std::string(hud::kRedFlags), sdk::Value("Flags " + std::to_string(flagCount(red_)) + "/3"));
    out.setHud(std::string(hud::kBlueVaulted), sdk::Value(blue_.vaultedGold));
    out.setHud(std::string(hud::kRedVaulted), sdk::Value(red_.vaultedGold));

    const double angleDeg = plankAngleRad_ * 180.0 / sdk::kPi;
    out.setHud(std::string(hud::kPlankAngleDeg), sdk::Value(angleDeg));
    const std::string plankText =
        plankBalancedLatched_
            ? "BALANCED (+15/bot)"
            : (std::to_string(static_cast<int>(std::round(angleDeg))) + " deg" +
               (plankBalanceTimerS_ > 0.05 ? " (holding...)" : ""));
    out.setHud(std::string(hud::kPlankStatus), sdk::Value(plankText));
    out.setHud(std::string(hud::kDiamondsStatus), sdk::Value(diamondsUnlocked_ ? "UNLOCKED" : "LOCKED"));
    out.setHud(std::string(hud::kFoulsBlue), sdk::Value(blue_.foulsCommitted));
    out.setHud(std::string(hud::kFoulsRed), sdk::Value(red_.foulsCommitted));
    out.setHud(std::string(hud::kChecklist), sdk::Value(checklistSummary()));
}

std::optional<double> Game2027State::gameValue(std::string_view id) const {
    const RobotId primaryId = robots_.empty() ? RobotId{1} : robots_.begin()->second.id;
    return gameValueForRobot(primaryId, id);
}

std::optional<double> Game2027State::gameValueForRobot(RobotId robot, std::string_view id) const {
    auto it = robots_.find(robot.value);
    if (id == gv::kBoulderCount) return it != robots_.end() ? static_cast<double>(it->second.heldBoulders) : 0.0;
    if (id == gv::kDoubloonCount) return it != robots_.end() ? static_cast<double>(heldDoubloons(it->second)) : 0.0;
    if (id == gv::kPieceCount) return it != robots_.end() ? static_cast<double>(totalHeld(it->second)) : 0.0;
    if (id == gv::kBlueScore) return static_cast<double>(blue_.totalScore);
    if (id == gv::kRedScore) return static_cast<double>(red_.totalScore);
    if (id == gv::kBlueFlags) return static_cast<double>(flagCount(blue_));
    if (id == gv::kRedFlags) return static_cast<double>(flagCount(red_));
    if (id == gv::kPlankAngleDeg) return plankAngleRad_ * 180.0 / sdk::kPi;
    if (id == gv::kPlankBalanced) return plankBalancedLatched_ ? 1.0 : 0.0;
    if (id == gv::kDiamondsUnlocked) return diamondsUnlocked_ ? 1.0 : 0.0;
    return std::nullopt;
}

std::vector<ReplicatedEntityGroupDesc> Game2027State::replicatedEntityGroups() const {
    return {
        {0, "boulders", "sphere", d::kBoulderRadiusM, {}, "#1e293b", d::kBoulderRadiusM, false},
        {1, "gold_doubloons", "box", 0.f, {d::kGoldDoubloonHalfM, d::kGoldDoubloonHalfM, d::kGoldDoubloonHalfM},
         "#f59e0b", d::kGoldDoubloonHalfM, true},
        {2, "diamond_blue", "box", 0.f, {d::kDiamondDoubloonHalfM, d::kDiamondDoubloonHalfM, d::kDiamondDoubloonHalfM},
         "#38bdf8", d::kDiamondDoubloonHalfM, true},
        {3, "diamond_red", "box", 0.f, {d::kDiamondDoubloonHalfM, d::kDiamondDoubloonHalfM, d::kDiamondDoubloonHalfM},
         "#f43f5e", d::kDiamondDoubloonHalfM, true},
        {4, "plank_deck", "box", 0.f, {d::kPlankLengthXM * 0.5f, d::kPlankWidthYM * 0.5f, d::kPlankThicknessM * 0.5f},
         "#9a6330", d::kPlankPivotZM, true},
    };
}

void Game2027State::exportEntities(std::vector<ReplicatedEntity>& out) const {
    out.clear();
    out.reserve(pieces_.size() + 1);
    for (const LivePiece& lp : pieces_) {
        const Pose3 p = world_.pose(lp.body);
        const Vec3 v = world_.linearVelocity(lp.body);
        const bool sleeping = sdk::dot(v, v) < 1e-4f;
        out.push_back({lp.id, static_cast<std::uint8_t>(lp.kind), p.position, v, sleeping, p.rotation});
    }
    const Pose3 pp = plankBody_.valid() ? world_.pose(plankBody_) : plankPoseAt(plankAngleRad_);
    out.push_back({kPlankEntityId, static_cast<std::uint8_t>(PieceKind::PlankDeck), pp.position, {}, false, pp.rotation});
}

void Game2027State::applyEntities(sdk::SimContext&, std::span<const ReplicatedEntity> entities, bool replaceAll) {
    if (replaceAll) {
        for (const LivePiece& lp : pieces_) {
            if (lp.body.valid()) world_.destroyBody(lp.body);
        }
        pieces_.clear();
    }
    for (const ReplicatedEntity& e : entities) {
        if (e.id == kPlankEntityId || e.group == static_cast<std::uint8_t>(PieceKind::PlankDeck)) {
            plankAngleRad_ = static_cast<double>(e.orientation.toEuler().pitchRad);
            if (plankBody_.valid()) world_.setPose(plankBody_, {e.position, e.orientation});
            continue;
        }
        auto it = std::find_if(pieces_.begin(), pieces_.end(), [&](const LivePiece& lp) { return lp.id == e.id; });
        if (it != pieces_.end()) {
            world_.setPose(it->body, {e.position, e.orientation});
            world_.setLinearVelocity(it->body, e.velocity);
        } else {
            const auto kind = static_cast<PieceKind>(std::min<std::uint8_t>(e.group, 3));
            const Alliance origin = (kind == PieceKind::DiamondRed) ? Alliance::Red : Alliance::Blue;
            const std::uint32_t spawned = spawnPiece(kind, origin, e.position, e.velocity, e.orientation, false, true);
            if (spawned != 0 && !pieces_.empty()) pieces_.back().id = e.id;
        }
    }
}

void Game2027State::despawnEntities(sdk::SimContext&, std::span<const std::uint32_t> ids) {
    for (std::uint32_t id : ids) {
        for (std::size_t i = pieces_.size(); i-- > 0;) {
            if (pieces_[i].id == id) {
                removePieceByIndex(i);
                break;
            }
        }
    }
}

std::uint16_t Game2027State::robotHeldPieceCount(RobotId robot) const {
    auto it = robots_.find(robot.value);
    return it != robots_.end() ? static_cast<std::uint16_t>(totalHeld(it->second)) : 0u;
}

void Game2027State::setRobotHeldPieceCount(RobotId robot, std::uint16_t authoritativeCount) {
    auto& rs = robots_[robot.value];
    rs.id = robot;
    rs.heldBoulders = static_cast<int>(authoritativeCount);
    rs.heldGoldOrigins.clear();
    rs.holdingBlueDiamond = false;
    rs.holdingRedDiamond = false;
}

bool Game2027State::isRobotLocalHudKey(std::string_view key) const {
    return key == hud::kHeldBoulders || key == hud::kHeldDoubloons;
}

}  // namespace wpiemu::plugins::game_2027
