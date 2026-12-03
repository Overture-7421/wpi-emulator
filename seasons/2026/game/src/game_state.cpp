#include "wpiemu/plugins/game_2026/game_state.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include "wpiemu/plugins/game_2026/field_dimensions.h"
#include "wpiemu/plugins/game_2026/fuel_layout.h"
#include "wpiemu/plugins/game_2026/game_sounds.h"
#include "wpiemu/plugins/game_2026/game_values.h"
#include "wpiemu/plugins/game_2026/plugin_info.h"
#include "wpiemu/sdk/game/zone_activation.h"
#include "wpiemu/sdk/ipc/driver_station.h"
#include "wpiemu/sdk/mechanisms/mechanism.h"

namespace wpiemu::plugins::game_2026 {

namespace {

constexpr float kBoundsMarginM = 2.0f;  // fuel further than this outside the field is lost

sdk::Vec3 perturbDirection(const sdk::Vec3& dir, double yawJitter, double pitchJitter) {
    sdk::Vec3 right = sdk::cross(dir, sdk::Vec3{0.f, 0.f, 1.f});
    if (sdk::length(right) < 1e-4f) right = sdk::Vec3{0.f, 1.f, 0.f};
    right = sdk::normalized(right);
    const sdk::Vec3 up = sdk::cross(right, dir);
    return sdk::normalized(dir + right * static_cast<float>(std::tan(yawJitter)) + up * static_cast<float>(std::tan(pitchJitter)));
}

// Seconds the hub stays active from now: the rest of the current phase plus every directly following phase in which
// it is still active (a hub that scores in AUTO also does through TRANSITION).
double activeRemainingS(Alliance a, const MatchStatus& st, Alliance firstInactive, bool enforceShifts) {
    if (!enforceShifts || st.phase == MatchPhase::Auto) return st.periodRemainingS;
    static constexpr MatchPhase kOrder[] = {MatchPhase::Transition, MatchPhase::Shift1, MatchPhase::Shift2,
                                            MatchPhase::Shift3,     MatchPhase::Shift4, MatchPhase::EndGame};
    static constexpr double kLen[] = {kTransitionDurationS, kShiftDurationS, kShiftDurationS,
                                      kShiftDurationS,      kShiftDurationS, kEndGameDurationS};
    double total = st.phaseRemainingS;
    bool seen = false;
    for (std::size_t i = 0; i < 6; ++i) {
        if (!seen) { seen = kOrder[i] == st.phase; continue; }
        if (!hubActiveInPhase(a, kOrder[i], firstInactive)) break;
        total += kLen[i];
    }
    return total;
}

std::string hubStatusText(bool active, double remainingS) {
    if (!active) return "Inactive";
    const int s = std::max(0, static_cast<int>(std::ceil(remainingS)));
    char buf[32];
    std::snprintf(buf, sizeof buf, "Active %d:%02d", s / 60, s % 60);
    return buf;
}

}  // namespace

Game2026State::Game2026State(sdk::SimContext& ctx, GameConfig config, FieldLayout layout)
    : config_(std::move(config)), layout_(std::move(layout)),
      pool_(ctx.physics(), config_.fuel, config_.maxFuelOnField),
      hub_(config_.enforceHubShifts, config_.firstInactive) {
    buildZones(ctx);
}

std::string_view Game2026State::pluginId() const { return game_2026::pluginId(); }

void Game2026State::buildZones(sdk::SimContext& ctx) {
    zones_.clear();
    intakes_.clear();
    shooters_.clear();
    for (const sdk::ZoneConfig& zone : ctx.config().zones) {
        if (zone.kind == kPickupKind) {
            auto pickup = std::make_unique<PickupZoneRuntime>(zone);
            intakes_.push_back(pickup.get());
            zones_.push_back(std::move(pickup));
        } else if (zone.kind == kShooterKind) {
            auto shooter = std::make_unique<ShooterZoneRuntime>(zone);
            shooters_.push_back(shooter.get());
            zones_.push_back(std::move(shooter));
        }
    }
}

void Game2026State::buildRobotZones(RobotFuelState& rf, const sdk::RobotConfig& cfg) {
    rf.zones.clear();
    rf.intakes.clear();
    rf.shooters.clear();
    for (const sdk::ZoneConfig& zone : cfg.zones) {
        if (zone.kind == kPickupKind) {
            auto pickup = std::make_unique<PickupZoneRuntime>(zone);
            rf.intakes.push_back(pickup.get());
            rf.zones.push_back(std::move(pickup));
        } else if (zone.kind == kShooterKind) {
            auto shooter = std::make_unique<ShooterZoneRuntime>(zone);
            rf.shooters.push_back(shooter.get());
            rf.zones.push_back(std::move(shooter));
        }
    }
}

Game2026State::RobotFuelState* Game2026State::findRobotFuel(sdk::RobotId id) {
    for (RobotFuelState& rf : robotStates_)
        if (rf.id == id) return &rf;
    return nullptr;
}

const Game2026State::RobotFuelState* Game2026State::findRobotFuel(sdk::RobotId id) const {
    for (const RobotFuelState& rf : robotStates_)
        if (rf.id == id) return &rf;
    return nullptr;
}

void Game2026State::onRobotAdded(sdk::SimContext& ctx, const sdk::RobotView& robot) {
    if (!robot.id.valid()) return;
    if (findRobotFuel(robot.id) != nullptr) return;
    RobotFuelState rf;
    rf.id = robot.id;
    GameConfig rcfg = config_;
    if (robot.config != nullptr) {
        if (const sdk::PluginSection* sec = robot.config->findPlugin(game_2026::pluginId()))
            rcfg = parseConfig(sec->data);
        buildRobotZones(rf, *robot.config);
    }
    rf.capacity = rcfg.capacity;
    rf.preload = rcfg.preloadFuel;
    rf.meter = std::min(rf.preload, rf.capacity);
    robotStates_.push_back(std::move(rf));
    syncPrimaryMeters(ctx);
}

void Game2026State::onRobotRemoved(sdk::SimContext& ctx, sdk::RobotId robot) {
    std::erase_if(robotStates_, [&](const RobotFuelState& rf) { return rf.id == robot; });
    syncPrimaryMeters(ctx);
}

void Game2026State::syncPrimaryMeters(sdk::SimContext& ctx) {
    if (ctx.robots() == nullptr) return;
    const sdk::RobotView* primary = ctx.robots()->primary();
    if (!primary) {
        primaryRobotId_ = sdk::RobotId{};
        return;
    }
    primaryRobotId_ = primary->id;
    ownAlliance_ = primary->alliance();
    if (const RobotFuelState* rf = findRobotFuel(primary->id)) {
        meter_ = rf->meter;
        shots_ = rf->shots;
    }
}

void Game2026State::setRobotHeldPieceCount(sdk::RobotId robot, std::uint16_t authoritativeCount) {
    if (RobotFuelState* rf = findRobotFuel(robot)) {
        rf->meter = std::clamp(static_cast<int>(authoritativeCount), 0, std::max(0, rf->capacity));
        if (robot == primaryRobotId_) meter_ = rf->meter;
    }
}

std::vector<sdk::ReplicatedEntityGroupDesc> Game2026State::replicatedEntityGroups() const {
    sdk::ReplicatedEntityGroupDesc g;
    g.group = 0;
    g.name = "fuel";
    g.shape = "sphere";
    g.radiusM = dim::kFuelRadiusM;
    g.halfExtentsM = {dim::kFuelRadiusM, dim::kFuelRadiusM, dim::kFuelRadiusM};
    g.color = "#ffd000";
    g.floorMinZM = dim::kFuelRadiusM;
    return {std::move(g)};
}

int Game2026State::fuelInRobot(sdk::RobotId robot) const {
    if (const RobotFuelState* rf = findRobotFuel(robot)) return rf->meter;
    return meter_;
}

int Game2026State::shotsFired(sdk::RobotId robot) const {
    if (const RobotFuelState* rf = findRobotFuel(robot)) return rf->shots;
    return shots_;
}

void Game2026State::stepZones(sdk::SimContext& ctx, double dt) {
    sdk::IMechanismDirectory* dir = ctx.mechanisms();
    std::vector<std::string> missing;
    for (const std::unique_ptr<FuelZoneRuntime>& zone : zones_) {
        const sdk::ZoneConfig& cfg = zone->config();
        sdk::Pose3 attachment;  // the chassis frame unless attached to a mechanism link that can be resolved
        if (!cfg.attachment.onChassis() && dir != nullptr)
            if (const auto p = dir->linkPoseInChassis(cfg.attachment.parentMechanismId, cfg.attachment.parentLink))
                attachment = *p;
        missing.clear();
        const bool held = sdk::evaluateActivation(cfg.activation, dir, &missing);
        for (const std::string& mechanism : missing) zone->warnMissing(ctx, mechanism);
        zone->update(ctx, attachment * cfg.local, held, dt);
    }
}

void Game2026State::reset(sdk::SimContext& ctx) {
    buildZones(ctx);
    robotStates_.clear();
    if (ctx.robots() != nullptr) {
        for (const sdk::RobotView& r : ctx.robots()->robots()) onRobotAdded(ctx, r);
    }
    pool_.clear();
    fuelHistory_.clear();
    pending_.clear();
    hits_.clear();
    clock_.reset();
    status_ = MatchStatus{};
    hub_.reset();
    matchTimed_ = false;
    matchResult_ = false;
    resultCuePending_ = false;
    meter_ = std::min(config_.preloadFuel, config_.capacity);
    shots_ = 0;
    lost_ = 0;
    for (OutpostState& o : outposts_) o = OutpostState{config_.outpostChuteFuel, 0.0};

    // On a client replica, fuel lifecycle is host-authoritative: start empty so the host's entity
    // chunks populate the exact live set without duplicating or staging mismatched counts.
    if (!replicaMode_) {
        for (const sdk::Vec3& p : initialFuelPositions(config_, layout_)) pool_.spawn(p, {});
    }
    syncPrimaryMeters(ctx);
    refreshPositions();
}

sdk::Pose3 Game2026State::chassisPose(sdk::SimContext& ctx) const {
    return ctx.chassisBody().valid() ? ctx.physics().pose(ctx.chassisBody()) : sdk::Pose3{};
}

void Game2026State::step(sdk::SimContext& ctx, double dt) {
    const sdk::proto::DsState& ds = ctx.driverStation();
    ownAlliance_ = sdk::proto::allianceOf(ds.station);
    // A DS match time (Practice) means a timed match: phases, shifts and scores apply. Without one the robot is in
    // free play: when enabled it behaves like test mode (both hubs scoring, no phases) and the match HUD is hidden.
    const bool timed = ds.matchTimeS >= 0.0;
    MatchStatus previous = status_;
    const bool resultBefore = matchResult_;
    if (timed && !matchTimed_) {
        clock_.reset();
        hub_.reset();
        previous = MatchStatus{};   // a new match starts from nothing: no boundary can be crossed on its first tick
    }
    // When the timed match stops (it ended or was aborted) its final score stays on the HUD until a reset, the next
    // timed match, or free play is enabled.
    if (timed) matchResult_ = false;
    else if (matchTimed_) matchResult_ = true;
    else if (matchResult_ && ds.enabled && !ds.eStop) matchResult_ = false;
    matchTimed_ = timed;
    if (timed || ds.mode == sdk::proto::RobotMode::Test || !ds.enabled || ds.eStop) {
        status_ = clock_.update(ds, dt);
    } else {
        sdk::proto::DsState freePlay = ds;
        freePlay.mode = sdk::proto::RobotMode::Test;
        status_ = clock_.update(freePlay, dt);
    }
    hub_.update(status_, ds, dt, ctx.rng(), replicaMode_);
    requestSoundCues(ctx, previous, matchResult_ && !resultBefore, ds.eStop);
    pool_.updateGhosts(ctx.clock().simTimeUs());

    if (replicaMode_) {
        // Client replica: evaluate visual zone activations locally at 0 ms latency while leaving all
        // fuel spawning, intake absorption, hub scoring, recycling, and human players to the host!
        if (ctx.robots() != nullptr) {
            for (const sdk::RobotView& view : ctx.robots()->robots()) {
                RobotFuelState* rf = findRobotFuel(view.id);
                if (!rf) {
                    onRobotAdded(ctx, view);
                    rf = findRobotFuel(view.id);
                }
                if (rf) stepRobotZones(ctx, *rf, view, dt);
            }
            syncPrimaryMeters(ctx);
        } else {
            stepZones(ctx, dt);
        }
        refreshPositions();
        return;
    }

    handleSensorEvents(ctx);
    despawnOutOfPlay(ctx);
    recordFuelHistory();
    if (ctx.robots() != nullptr) {
        const auto views = ctx.robots()->robots();
        // Determine authoritative host clock reference (highest actionNetTimeUs across robots).
        sdk::SimTimeUs hostNowNetTimeUs = 0;
        for (const sdk::RobotView& view : views) {
            if (view.actionNetTimeUs > hostNowNetTimeUs) hostNowNetTimeUs = view.actionNetTimeUs;
        }
        // Step zones & shooters for every robot first; then arbitrate intakes in earliest-timestamp
        // order so contested pickups are fair across host and remote clients regardless of RTT.
        std::vector<const sdk::RobotView*> ordered;
        ordered.reserve(views.size());
        for (const sdk::RobotView& view : views) {
            RobotFuelState* rf = findRobotFuel(view.id);
            if (!rf) {
                onRobotAdded(ctx, view);
                rf = findRobotFuel(view.id);
            }
            if (!rf) continue;
            stepRobotZones(ctx, *rf, view, dt);
            stepRobotShooters(ctx, *rf, view, hostNowNetTimeUs);
            ordered.push_back(&view);
        }
        std::sort(ordered.begin(), ordered.end(), [](const sdk::RobotView* a, const sdk::RobotView* b) {
            if (a->actionNetTimeUs != b->actionNetTimeUs) return a->actionNetTimeUs < b->actionNetTimeUs;
            return a->id.value < b->id.value;
        });
        for (const sdk::RobotView* vp : ordered) {
            if (RobotFuelState* rf = findRobotFuel(vp->id)) {
                stepRobotIntakes(ctx, *rf, *vp, hostNowNetTimeUs, dt);
            }
        }
        syncPrimaryMeters(ctx);
    } else {
        stepZones(ctx, dt);
        stepShooters(ctx);
        stepIntakes(ctx);
    }
    stepRecycling(ctx, dt);
    stepHumanPlayers(ctx, dt);
    refreshPositions();
}

void Game2026State::requestSoundCues(sdk::SimContext& ctx, const MatchStatus& previous, bool resultEdge, bool eStop) {
    // Only a boundary crossed inside one TELEOP run sounds: the first TELEOP tick belongs to the DS ("3 Bells"), and a
    // pause or re-enable inside a phase changes nothing.
    if (previous.teleopStarted && status_.running && status_.phase != previous.phase) {
        if (isShift(status_.phase)) ctx.requestSound(sound::kShiftChange);
        else if (status_.phase == MatchPhase::EndGame) ctx.requestSound(sdk::sound_cue::kEndGame);
    }

    // The result is posted once fuel is no longer assessed (manual 6.5). An E-Stopped match gets the foghorn instead.
    if (resultEdge && !eStop) resultCuePending_ = true;
    if (!matchResult_) resultCuePending_ = false;
    if (resultCuePending_ && !hub_.scoringOpen(Alliance::Red) && !hub_.scoringOpen(Alliance::Blue)) {
        resultCuePending_ = false;
        ctx.requestSound(sdk::sound_cue::kMatchResult);
    }
}

void Game2026State::handleSensorEvents(sdk::SimContext& ctx) {
    // Copy first: despawning below must not happen while iterating the world's event span.
    hits_.clear();
    for (const sdk::SensorEvent& e : ctx.physics().sensorEvents()) {
        if (!e.begin || tagKind(e.visitorTag) != EntityKind::Fuel) continue;
        const EntityKind kind = tagKind(e.sensorTag);
        if (kind != EntityKind::HubSensor && kind != EntityKind::CorralSensor) continue;
        hits_.push_back({kind, tagAlliance(e.sensorTag), tagId(e.visitorTag)});
    }
    for (const SensorHit& hit : hits_) {
        if (!pool_.alive(hit.fuel)) continue;  // already consumed by an earlier event of this step
        pool_.despawn(hit.fuel);
        if (hit.kind == EntityKind::HubSensor) {
            hub_.recordFuel(hit.alliance, status_);
            if (config_.recycleScoredFuel) pending_.push_back({hit.alliance, config_.hubProcessingDelayS});
        } else {
            ++outposts_[index(hit.alliance)].stock;
        }
    }
}

void Game2026State::despawnOutOfPlay(sdk::SimContext&) {
    const float xMin = -kBoundsMarginM, xMax = dim::kFieldLengthM + kBoundsMarginM;
    const float yMin = -kBoundsMarginM, yMax = dim::kFieldWidthM + kBoundsMarginM;
    scratchIds_.clear();
    pool_.forEach([&](std::uint32_t id, const sdk::Vec3& p) {
        if (p.x < xMin || p.x > xMax || p.y < yMin || p.y > yMax || p.z < -kBoundsMarginM || !std::isfinite(p.x + p.y + p.z))
            scratchIds_.push_back(id);
    });
    for (const std::uint32_t id : scratchIds_) {
        pool_.despawn(id);
        ++lost_;
    }
}

void Game2026State::stepShooters(sdk::SimContext& ctx) {
    if (shooters_.empty()) return;
    const sdk::Pose3 chassis = chassisPose(ctx);
    const sdk::SimTimeUs now = ctx.clock().simTimeUs();
    const sdk::SimTimeUs ghostUntil = config_.shotGhostS > 0.f ? now + sdk::secondsToUs(config_.shotGhostS) : 0;
    const float spacing = 2.f * dim::kFuelRadiusM + 0.01f;

    for (IFuelShooterPort* shooter : shooters_) {
        if (meter_ <= 0) break;
        if (!shooter->feeding()) continue;
        const int shots = std::min(shooter->shotBudget(), meter_);
        if (shots <= 0) continue;
        const ShotSolution sol = shooter->solution();
        const sdk::Vec3 muzzle = chassis.transformPoint(sol.muzzleInChassis);
        const sdk::Vec3 baseDir = chassis.transformVector(sol.directionInChassis);
        const sdk::Vec3 lateral = chassis.transformVector(sol.lateralInChassis);
        const int lanes = std::max(1, sol.parallelBalls);

        int fired = 0;
        for (int k = 0; k < shots; ++k) {
            // volleys of `lanes` balls leave side by side; successive rows are one diameter apart along the barrel
            const int row = k / lanes;
            const int lane = k % lanes;
            const int rowSize = std::min(lanes, shots - row * lanes);
            const float offset = (static_cast<float>(lane) - 0.5f * static_cast<float>(rowSize - 1)) * spacing;
            const sdk::Vec3 spawnPos = muzzle - baseDir * (spacing * static_cast<float>(row)) + lateral * offset;

            sdk::Vec3 robotVelocity;
            if (sol.inheritRobotVelocity && ctx.chassisBody().valid())
                robotVelocity = ctx.physics().pointVelocity(ctx.chassisBody(), spawnPos);

            sdk::Vec3 dir = baseDir;
            if (sol.aimJitterRad > 0.0) {
                const double yawJitter = ctx.rng().uniform(-sol.aimJitterRad, sol.aimJitterRad);
                const double pitchJitter = ctx.rng().uniform(-sol.aimJitterRad, sol.aimJitterRad);
                dir = perturbDirection(dir, yawJitter, pitchJitter);
            }
            double speed = sol.exitSpeedMps;
            if (sol.speedJitter > 0.0) speed *= 1.0 + ctx.rng().uniform(-sol.speedJitter, sol.speedJitter);

            FuelPool::SpawnOptions options;
            options.velocity = dir * static_cast<float>(speed) + robotVelocity;
            options.fast = true;
            options.ghostUntilUs = ghostUntil;
            if (pool_.spawn(spawnPos, options) == 0) break;
            ++fired;
        }
        meter_ -= fired;
        shots_ += fired;
        shooter->consumeShots(fired);
    }
}

void Game2026State::stepIntakes(sdk::SimContext& ctx) {
    if (intakes_.empty()) return;
    const sdk::Pose3 chassis = chassisPose(ctx);
    struct Candidate {
        float distSq;
        std::uint32_t id;
    };
    std::vector<Candidate> candidates;

    for (IFuelIntakePort* intake : intakes_) {
        const int room = config_.capacity - meter_;
        if (room <= 0) break;
        if (!intake->pickupActive()) continue;
        const int budget = std::min(intake->pickupBudget(), room);
        if (budget <= 0) continue;

        const sdk::Box3 zone = intake->zoneInChassis();
        const sdk::Pose3 inv = (chassis * zone.pose).inverse();
        const sdk::Vec3 half = zone.sizeM * 0.5f;
        candidates.clear();
        pool_.forEach([&](std::uint32_t id, const sdk::Vec3& p) {
            const sdk::Vec3 local = inv.transformPoint(p);
            if (std::fabs(local.x) <= half.x && std::fabs(local.y) <= half.y && std::fabs(local.z) <= half.z)
                candidates.push_back({sdk::dot(local, local), id});
        });
        if (candidates.empty()) continue;
        std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
            return a.distSq != b.distSq ? a.distSq < b.distSq : a.id < b.id;
        });
        const int taken = std::min(budget, static_cast<int>(candidates.size()));
        for (int i = 0; i < taken; ++i) pool_.despawn(candidates[static_cast<std::size_t>(i)].id);
        meter_ += taken;
        intake->consumePickups(taken);
    }
}

void Game2026State::stepRecycling(sdk::SimContext& ctx, double dt) {
    if (pending_.empty()) return;
    std::size_t keep = 0;
    bool spawnFailed = false;
    for (std::size_t i = 0; i < pending_.size(); ++i) {
        PendingRelease r = pending_[i];
        r.timeLeftS -= dt;
        if (r.timeLeftS > 0.0 || spawnFailed) {
            pending_[keep++] = r;
            continue;
        }
        const HubSpec& hub = layout_.hub(r.hub);
        const HubExit& exit = hub.exits[ctx.rng().nextU64() % hub.exits.size()];
        FuelPool::SpawnOptions options;
        options.velocity = exit.direction * exit.speedMps;
        if (pool_.spawn(exit.position, options) == 0) {
            r.timeLeftS = 0.0;
            pending_[keep++] = r;
            spawnFailed = true;  // At most one refused spawn per tick, even with a large backlog.
        }
    }
    pending_.resize(keep);
}

void Game2026State::stepHumanPlayers(sdk::SimContext& ctx, double dt) {
    if (config_.humanPlayer != HumanPlayerMode::Timed || !status_.running) return;
    for (const Alliance a : kAlliances) {
        OutpostState& o = outposts_[index(a)];
        if (o.stock <= 0) continue;
        o.timerS += dt;
        if (o.timerS < config_.humanPlayerPeriodS) continue;
        o.timerS = 0.0;
        const OutpostSpec& spec = layout_.outpost(a);
        const float offset = static_cast<float>(ctx.rng().uniform(-spec.chuteHalfWidthM, spec.chuteHalfWidthM));
        FuelPool::SpawnOptions options;
        options.velocity = spec.chuteVelocity;
        if (pool_.spawn(spec.chuteExit + spec.inwardY * offset, options) != 0) --o.stock;
    }
}

void Game2026State::stepRobotZones(sdk::SimContext& ctx, RobotFuelState& rf, const sdk::RobotView& view, double dt) {
    sdk::IMechanismDirectory* dir = view.mechanisms;
    sdk::SimContext robotCtx(sdk::SimContextServices{
        ctx.physics(), ctx.clock(), ctx.devices(), ctx.logger(),
        view.config != nullptr ? *view.config : ctx.config(), ctx.rng(),
        view.driverStation != nullptr ? *view.driverStation : ctx.driverStation(),
        view.chassisBody, dir, nullptr, &ctx.sounds(), ctx.robots()});
    std::vector<std::string> missing;
    for (const std::unique_ptr<FuelZoneRuntime>& zone : rf.zones) {
        const sdk::ZoneConfig& cfg = zone->config();
        sdk::Pose3 attachment;
        if (!cfg.attachment.onChassis() && dir != nullptr)
            if (const auto p = dir->linkPoseInChassis(cfg.attachment.parentMechanismId, cfg.attachment.parentLink))
                attachment = *p;
        missing.clear();
        const bool held = sdk::evaluateActivation(cfg.activation, dir, &missing);
        for (const std::string& mechanism : missing) zone->warnMissing(robotCtx, mechanism);
        zone->update(robotCtx, attachment * cfg.local, held, dt);
    }
}

void Game2026State::recordFuelHistory() {
    FuelHistoryFrame frame;
    frame.entries.reserve(pool_.count());
    pool_.forEach([&](std::uint32_t id, const sdk::Vec3& p) { frame.entries.emplace_back(id, p); });
    fuelHistory_.push_back(std::move(frame));
    constexpr std::size_t kMaxHistoryFrames = 32;  // ~160 ms at 200 Hz
    while (fuelHistory_.size() > kMaxHistoryFrames) fuelHistory_.pop_front();
}

void Game2026State::stepRobotShooters(sdk::SimContext& ctx, RobotFuelState& rf, const sdk::RobotView& view,
                                      sdk::SimTimeUs hostNowNetTimeUs) {
    if (rf.shooters.empty() || !view.chassisBody.valid()) return;
    // Use validated owner-reported firing pose/velocity for remote robots so shoot-on-the-move
    // accuracy on remote clients matches local/host runs exactly.
    const sdk::Pose3 chassis = view.hasOwnerKinematics ? view.ownerPose : ctx.physics().pose(view.chassisBody);
    const sdk::SimTimeUs now = ctx.clock().simTimeUs();
    const sdk::SimTimeUs ghostUntil = config_.shotGhostS > 0.f ? now + sdk::secondsToUs(config_.shotGhostS) : 0;
    const float spacing = 2.f * dim::kFuelRadiusM + 0.01f;
    const float leadS =
        (view.hasOwnerKinematics && hostNowNetTimeUs > view.actionNetTimeUs)
            ? static_cast<float>(std::clamp<sdk::SimTimeUs>(hostNowNetTimeUs - view.actionNetTimeUs, 0, 80'000)) *
                  1e-6f
            : 0.f;

    for (IFuelShooterPort* shooter : rf.shooters) {
        if (rf.meter <= 0) break;
        if (!shooter->feeding()) continue;
        const int shots = std::min(shooter->shotBudget(), rf.meter);
        if (shots <= 0) continue;
        const ShotSolution sol = shooter->solution();
        const sdk::Vec3 muzzle = chassis.transformPoint(sol.muzzleInChassis);
        const sdk::Vec3 baseDir = chassis.transformVector(sol.directionInChassis);
        const sdk::Vec3 lateral = chassis.transformVector(sol.lateralInChassis);
        const int lanes = std::max(1, sol.parallelBalls);

        int fired = 0;
        for (int k = 0; k < shots; ++k) {
            const int row = k / lanes;
            const int lane = k % lanes;
            const int rowSize = std::min(lanes, shots - row * lanes);
            const float offset = (static_cast<float>(lane) - 0.5f * static_cast<float>(rowSize - 1)) * spacing;
            sdk::Vec3 spawnPos = muzzle - baseDir * (spacing * static_cast<float>(row)) + lateral * offset;

            sdk::Vec3 robotVelocity;
            if (sol.inheritRobotVelocity) {
                robotVelocity = view.hasOwnerKinematics ? view.ownerLinearVelocity
                                                        : ctx.physics().pointVelocity(view.chassisBody, spawnPos);
            }

            sdk::Vec3 dir = baseDir;
            if (sol.aimJitterRad > 0.0) {
                const double yawJitter = ctx.rng().uniform(-sol.aimJitterRad, sol.aimJitterRad);
                const double pitchJitter = ctx.rng().uniform(-sol.aimJitterRad, sol.aimJitterRad);
                dir = perturbDirection(dir, yawJitter, pitchJitter);
            }
            double speed = sol.exitSpeedMps;
            if (sol.speedJitter > 0.0) speed *= 1.0 + ctx.rng().uniform(-sol.speedJitter, sol.speedJitter);

            sdk::Vec3 exitVel = dir * static_cast<float>(speed) + robotVelocity;
            if (leadS > 0.f) {
                // Forward-step client-stamped shot along its ballistic arc by one-way latency.
                constexpr float kG = static_cast<float>(sdk::kDefaultGravityMps2);
                spawnPos = spawnPos + exitVel * leadS;
                spawnPos.z = std::max(dim::kFuelRadiusM, spawnPos.z - 0.5f * kG * leadS * leadS);
                exitVel.z -= kG * leadS;
            }

            FuelPool::SpawnOptions options;
            options.velocity = exitVel;
            options.fast = true;
            options.ghostUntilUs = ghostUntil;
            if (pool_.spawn(spawnPos, options) == 0) break;
            ++fired;
        }
        rf.meter -= fired;
        rf.shots += fired;
        shooter->consumeShots(fired);
    }
}

void Game2026State::stepRobotIntakes(sdk::SimContext& ctx, RobotFuelState& rf, const sdk::RobotView& view,
                                     sdk::SimTimeUs hostNowNetTimeUs, double dt) {
    if (rf.intakes.empty() || !view.chassisBody.valid()) return;
    const sdk::Pose3 chassis = view.hasOwnerKinematics ? view.ownerPose : ctx.physics().pose(view.chassisBody);

    // For remote clients, check historical fuel positions at their synchronized actionNetTimeUs
    // (clamped to <= 120 ms lag) so moving pickups are fair even at 100-150 ms RTT.
    const FuelHistoryFrame* historyFrame = nullptr;
    if (view.hasOwnerKinematics && hostNowNetTimeUs > view.actionNetTimeUs && !fuelHistory_.empty() && dt > 0.0) {
        const sdk::SimTimeUs lagUs = std::clamp<sdk::SimTimeUs>(hostNowNetTimeUs - view.actionNetTimeUs, 0, 120'000);
        const std::size_t lagTicks =
            static_cast<std::size_t>(std::llround(static_cast<double>(lagUs) / (dt * 1e6)));
        const std::size_t back = std::min(lagTicks, fuelHistory_.size() - 1);
        historyFrame = &fuelHistory_[fuelHistory_.size() - 1 - back];
    }

    struct Candidate {
        float distSq;
        std::uint32_t id;
    };
    std::vector<Candidate> candidates;

    for (IFuelIntakePort* intake : rf.intakes) {
        const int room = rf.capacity - rf.meter;
        if (room <= 0) break;
        if (!intake->pickupActive()) continue;
        const int budget = std::min(intake->pickupBudget(), room);
        if (budget <= 0) continue;

        const sdk::Box3 zone = intake->zoneInChassis();
        const sdk::Pose3 inv = (chassis * zone.pose).inverse();
        const sdk::Vec3 half = zone.sizeM * 0.5f;
        candidates.clear();
        if (historyFrame != nullptr) {
            for (const auto& [id, p] : historyFrame->entries) {
                if (!pool_.alive(id)) continue;
                const sdk::Vec3 local = inv.transformPoint(p);
                if (std::fabs(local.x) <= half.x && std::fabs(local.y) <= half.y && std::fabs(local.z) <= half.z)
                    candidates.push_back({sdk::dot(local, local), id});
            }
        } else {
            pool_.forEach([&](std::uint32_t id, const sdk::Vec3& p) {
                const sdk::Vec3 local = inv.transformPoint(p);
                if (std::fabs(local.x) <= half.x && std::fabs(local.y) <= half.y && std::fabs(local.z) <= half.z)
                    candidates.push_back({sdk::dot(local, local), id});
            });
        }
        if (candidates.empty()) continue;
        std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
            return a.distSq != b.distSq ? a.distSq < b.distSq : a.id < b.id;
        });
        const int taken = std::min(budget, static_cast<int>(candidates.size()));
        for (int i = 0; i < taken; ++i) pool_.despawn(candidates[static_cast<std::size_t>(i)].id);
        rf.meter += taken;
        intake->consumePickups(taken);
    }
}

void Game2026State::refreshPositions() {
    fuelPositions_.clear();
    fuelIds_.clear();
    pool_.forEach([&](std::uint32_t id, const sdk::Vec3& p) {
        fuelIds_.push_back(id);
        fuelPositions_.push_back(p);
    });
}

void Game2026State::exportEntities(std::vector<sdk::ReplicatedEntity>& out) const {
    pool_.forEachState([&](std::uint32_t id, const sdk::Vec3& p, const sdk::Vec3& v) {
        sdk::ReplicatedEntity e;
        e.id = id;
        e.group = 0;
        e.position = p;
        e.velocity = v;
        e.sleeping = sdk::dot(v, v) < 1e-4f;
        out.push_back(e);
    });
}

void Game2026State::applyEntities(sdk::SimContext&, std::span<const sdk::ReplicatedEntity> entities, bool replaceAll) {
    for (const sdk::ReplicatedEntity& e : entities) {
        if (e.group != 0 || e.id == 0) continue;
        if (!pool_.alive(e.id)) {
            FuelPool::SpawnOptions opt;
            opt.velocity = e.velocity;
            (void)pool_.spawnWithId(e.id, e.position, opt);
        } else {
            pool_.setState(e.id, e.position, e.velocity, /*resetSpin=*/e.sleeping);
        }
    }
    if (replaceAll) {
        scratchIds_.clear();
        pool_.forEach([&](std::uint32_t id, const sdk::Vec3&) {
            const bool found = std::any_of(entities.begin(), entities.end(),
                                           [id](const sdk::ReplicatedEntity& e) { return e.group == 0 && e.id == id; });
            if (!found) scratchIds_.push_back(id);
        });
        for (const std::uint32_t id : scratchIds_) pool_.despawn(id);
    }
    refreshPositions();
}

void Game2026State::despawnEntities(sdk::SimContext&, std::span<const std::uint32_t> ids) {
    bool any = false;
    for (std::uint32_t id : ids) {
        if (pool_.alive(id)) {
            pool_.despawn(id);
            any = true;
        }
    }
    if (any) refreshPositions();
}

std::optional<double> Game2026State::gameValueForRobot(sdk::RobotId robot, std::string_view id) const {
    if (const RobotFuelState* rf = findRobotFuel(robot)) {
        if (id == game_value::kFuelCount) return static_cast<double>(rf->meter);
        if (id == game_value::kFuelCapacity) return static_cast<double>(rf->capacity);
        if (id == game_value::kFuelFraction)
            return rf->capacity > 0 ? static_cast<double>(rf->meter) / rf->capacity : 0.0;
        return std::nullopt;
    }
    return gameValue(id);
}

std::optional<std::string> Game2026State::gameSpecificMessage() const {
    if (!hub_.firstInactiveKnown()) return std::nullopt;
    return std::string(hub_.firstInactive() == Alliance::Red ? "R" : "B");
}

std::optional<double> Game2026State::gameValue(std::string_view id) const {
    if (id == game_value::kFuelCount) return static_cast<double>(meter_);
    if (id == game_value::kFuelCapacity) return static_cast<double>(config_.capacity);
    if (id == game_value::kFuelFraction)
        return config_.capacity > 0 ? static_cast<double>(meter_) / config_.capacity : 0.0;
    return std::nullopt;
}

void Game2026State::publish(sdk::SnapshotBuilder& out) const {
    if (!replicaMode_) {
        sdk::EntityGroupSample fuel;
        fuel.group = "fuel";
        fuel.shape = "sphere";
        fuel.radiusM = dim::kFuelRadiusM;
        fuel.color = "#ffd000";
        fuel.positions = fuelPositions_;
        fuel.entityIds = fuelIds_;
        out.addEntityGroup(std::move(fuel));
    }

    const RobotFuelState* primary = primaryRobotId_.valid() ? findRobotFuel(primaryRobotId_) : nullptr;
    if (primary != nullptr) {
        for (const std::unique_ptr<FuelZoneRuntime>& zone : primary->zones) out.addZone({zone->id(), zone->active()});
        out.setHud(hud::kFuelCount, primary->meter);
        out.setHud(hud::kFuelCapacity, primary->capacity);
        out.setHud(hud::kShots, primary->shots);
    } else {
        for (const std::unique_ptr<FuelZoneRuntime>& zone : zones_) out.addZone({zone->id(), zone->active()});
        out.setHud(hud::kFuelCount, meter_);
        out.setHud(hud::kFuelCapacity, config_.capacity);
        out.setHud(hud::kShots, shots_);
    }
    out.setHud(hud::kFuelOnField, static_cast<int>(fuelPositions_.size()));
    if (matchTimed_ || matchResult_) {
        out.setHud(hud::kScoreRed, hub_.score(Alliance::Red).points());
        out.setHud(hud::kScoreBlue, hub_.score(Alliance::Blue).points());
    }
    if (matchResult_) out.setHud(hud::kMatchPhase, std::string("FINAL"));
    if (matchTimed_) {
        out.setHud(hud::kHubRedActive, hub_.active(Alliance::Red));
        out.setHud(hud::kHubBlueActive, hub_.active(Alliance::Blue));
        out.setHud(hud::kHubOwnActive, hub_.active(ownAlliance_));
        const Alliance fi = hub_.firstInactive();
        out.setHud(hud::kHubRedStatus, hubStatusText(hub_.active(Alliance::Red),
                                                     activeRemainingS(Alliance::Red, status_, fi, config_.enforceHubShifts)));
        out.setHud(hud::kHubBlueStatus, hubStatusText(hub_.active(Alliance::Blue),
                                                      activeRemainingS(Alliance::Blue, status_, fi, config_.enforceHubShifts)));
        out.setHud(hud::kFirstInactive,
                   hub_.firstInactiveKnown() ? std::string(sdk::allianceKey(hub_.firstInactive())) : std::string("unknown"));
        out.setHud(hud::kMatchPhase, std::string(phaseName(status_.phase)));
        out.setHud(hud::kMatchTime, status_.periodRemainingS);
        out.setHud(hud::kPhaseTime, status_.phaseRemainingS);
    }
    out.setHud(hud::kOutpostRed, outposts_[index(Alliance::Red)].stock);
    out.setHud(hud::kOutpostBlue, outposts_[index(Alliance::Blue)].stock);
}

}  // namespace wpiemu::plugins::game_2026
