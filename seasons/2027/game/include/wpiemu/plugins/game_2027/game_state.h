#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "wpiemu/plugins/game_2027/config.h"
#include "wpiemu/plugins/game_2027/field_layout.h"
#include "wpiemu/plugins/game_2027/match_clock.h"
#include "wpiemu/plugins/game_2027/zones.h"
#include "wpiemu/sdk/core/ids.h"
#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/core/sim_context.h"
#include "wpiemu/sdk/game/alliance.h"
#include "wpiemu/sdk/game/game_state.h"
#include "wpiemu/sdk/telemetry/snapshot.h"

namespace wpiemu::plugins::game_2027 {

enum class PieceKind : std::uint8_t {
    Boulder = 0,
    GoldDoubloon = 1,
    DiamondBlue = 2,
    DiamondRed = 3,
    PlankDeck = 4,
};

struct LivePiece {
    std::uint32_t id = 0;
    PieceKind kind = PieceKind::Boulder;
    sdk::Alliance originAlliance = sdk::Alliance::Blue;  // for Gold/Diamond
    sdk::BodyId body;
    sdk::ShapeId shape;
    double ghostRemainingS = 0.0;
    sdk::RobotId shooterRobot;
    bool penalizedHomeVault = false;
};

struct PendingReturn {
    sdk::Alliance alliance = sdk::Alliance::Blue;
    int sideIndex = 0;
    double remainingS = 0.0;
};

struct AllianceScoring {
    int totalScore = 0;
    int autoScore = 0;
    int teleopScore = 0;
    int endgameScore = 0;
    int foulPointsReceived = 0;
    int foulsCommitted = 0;
    int vaultedGold = 0;
    int vaultedDiamond = 0;
    int bouldersHigh = 0;
    int bouldersLow = 0;
    bool flag1Raised = false;
    bool flag2Raised = false;
    bool flag3Raised = false;
    double flag1PendingS = -1.0;
    double flag2PendingS = -1.0;
    double flag3PendingS = -1.0;
    double flag1ActiveRemainingS = 0.0;
    int rankingPoints = 0;
};

struct RobotGameState {
    sdk::RobotId id;
    sdk::Alliance alliance = sdk::Alliance::Blue;
    int heldBoulders = 0;
    std::vector<sdk::Alliance> heldGoldOrigins;
    bool holdingBlueDiamond = false;
    bool holdingRedDiamond = false;
    bool leftStartingLine = false;
    double pickupCooldownS = 0.0;
    double launchCooldownS = 0.0;
    bool plankBoardedFoulLatched = false;
    double g401TimerS = 0.0;
    bool g401Logged = false;
    std::vector<sdk::ZoneState> zoneStates;
};

struct VerificationMilestones {
    bool leftLine = false;
    bool scoredHigh = false;
    bool scoredLow = false;
    bool vaultedGold = false;
    bool flag1 = false;
    bool flag2 = false;
    bool flag3 = false;
    bool hpTossed = false;
    bool containerReleased = false;
    bool endgameEntered = false;
    bool plankPressed = false;
    bool plankBalanced = false;
    bool diamondUnlocked = false;
    bool diamondVaulted = false;
};

class Game2027State final : public sdk::IGameState {
public:
    Game2027State(sdk::SimContext& ctx, GameConfig config, FieldLayout layout);
    ~Game2027State() override;

    std::string_view pluginId() const override;
    void reset(sdk::SimContext& ctx) override;
    void step(sdk::SimContext& ctx, double dtSeconds) override;
    void publish(sdk::SnapshotBuilder& out) const override;

    std::optional<double> gameValue(std::string_view id) const override;
    std::optional<double> gameValueForRobot(sdk::RobotId robot, std::string_view id) const override;
    void onRobotAdded(sdk::SimContext& ctx, const sdk::RobotView& robot) override;
    void onRobotRemoved(sdk::SimContext& ctx, sdk::RobotId robot) override;

    std::vector<sdk::ReplicatedEntityGroupDesc> replicatedEntityGroups() const override;
    void exportEntities(std::vector<sdk::ReplicatedEntity>& out) const override;
    void setReplicaMode(bool replica) override { replicaMode_ = replica; }
    void applyEntities(sdk::SimContext& ctx, std::span<const sdk::ReplicatedEntity> entities,
                       bool replaceAll) override;
    void despawnEntities(sdk::SimContext& ctx, std::span<const std::uint32_t> ids) override;
    std::pair<int, int> allianceScores() const override { return {red_.totalScore, blue_.totalScore}; }
    std::uint16_t robotHeldPieceCount(sdk::RobotId robot) const override;
    void setRobotHeldPieceCount(sdk::RobotId robot, std::uint16_t authoritativeCount) override;
    bool isRobotLocalHudKey(std::string_view key) const override;

    // Inspection helpers for unit tests
    const AllianceScoring& scoring(sdk::Alliance a) const { return a == sdk::Alliance::Blue ? blue_ : red_; }
    const VerificationMilestones& milestones() const { return milestones_; }
    double plankAngleRad() const { return plankAngleRad_; }
    bool plankBalanced() const { return plankBalancedLatched_; }
    bool diamondsUnlocked() const { return diamondsUnlocked_; }
    const MatchStatus& matchStatus() const { return clock_.status(); }

private:
    AllianceScoring& scoringMut(sdk::Alliance a) { return a == sdk::Alliance::Blue ? blue_ : red_; }
    void clearDynamicBodies();
    void createPlankDeck();
    void spawnInitialPieces();
    std::uint32_t spawnPiece(PieceKind kind, sdk::Alliance origin, const sdk::Vec3& pos, const sdk::Vec3& vel,
                             const sdk::Quat& rot, bool isStatic, bool allowSleep = true);
    void removePieceByIndex(std::size_t idx);
    void applyPreload(RobotGameState& rs, const sdk::RobotConfig* robotCfg = nullptr);
    void stepZonesAndRobots(sdk::SimContext& ctx, double dtSeconds, const std::vector<sdk::RobotView>& robots);
    void stepSensorsAndScoring(sdk::SimContext& ctx, double dtSeconds);
    void stepFlags(sdk::SimContext& ctx, double dtSeconds, AllianceScoring& sc);
    void stepReturns(double dtSeconds);
    void stepHumanPlayers(double dtSeconds);
    void stepContainers(double dtSeconds, const std::vector<sdk::RobotView>& robots);
    void stepPlank(sdk::SimContext& ctx, double dtSeconds, const std::vector<sdk::RobotView>& robots,
                   double pressTorqueNm);
    void unlockDiamonds(sdk::SimContext& ctx);
    void assessFoul(sdk::SimContext& ctx, sdk::Alliance offending, bool major, const char* rule, const char* detail);
    void finalizeMatch(sdk::SimContext& ctx);
    std::string checklistSummary() const;
    std::vector<sdk::RobotView> activeRobots(sdk::SimContext& ctx) const;

    sdk::IPhysicsWorld& world_;
    GameConfig config_;
    FieldLayout layout_;
    MatchClock clock_;

    bool replicaMode_ = false;
    std::uint32_t nextEntityId_ = 10;
    static constexpr std::uint32_t kPlankEntityId = 1;

    sdk::BodyId plankBody_;
    sdk::ShapeId plankShape_;
    double plankAngleRad_ = 0.0;
    double plankOmegaRadPerS_ = 0.0;
    double plankBalanceTimerS_ = 0.0;
    bool plankBalancedLatched_ = false;
    bool plankInvalidatedRed_ = false;
    bool plankInvalidatedBlue_ = false;
    bool diamondsUnlocked_ = false;

    std::vector<LivePiece> pieces_;
    std::deque<PendingReturn> pendingReturns_;
    std::map<std::uint32_t, RobotGameState> robots_;

    AllianceScoring blue_;
    AllianceScoring red_;
    bool matchFinalized_ = false;

    // Human players (0 = Blue, 1 = Red)
    std::array<int, 2> hpReserve_{6, 6};
    std::array<double, 2> hpTimerS_{0.0, 0.0};

    // Boulder containers (0 = Red-side low-Y, 1 = Blue-side high-Y)
    std::array<int, 2> containerStock_{6, 6};
    std::array<double, 2> containerHoldS_{0.0, 0.0};
    std::array<double, 2> containerCooldownS_{0.0, 0.0};

    VerificationMilestones milestones_;
};

}  // namespace wpiemu::plugins::game_2027
