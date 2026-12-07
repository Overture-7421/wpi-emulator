#include <doctest/doctest.h>

#include "common/robot_basics.h"
#include "common/robot_launch_config.h"
#include "host/client_snapshot_compositor.h"
#include "match_ui/match_view_projection.h"
#include "test_support.h"
#include "wpiemu/core/config/config_validator.h"
#include "wpiemu/sdk/game/game_state.h"
#ifdef WPIEMU_APP_HAS_RUNVIEW
#include "runview/sfx_catalog.h"
#endif

using namespace wpiemu::app;
using namespace wpiemu::app::testing;
namespace sdk = wpiemu::sdk;

TEST_CASE("services register the built-in content") {
    TestEnvironment env;
    AppServices& s = *env.services;
    CHECK(s.startupProblems().isEmpty());
    CHECK(s.plugins().size() >= 1);
    CHECK(s.plugins().findByYear(2026) != nullptr);
    CHECK(s.drivetrains().contains(sdk::drivetrain_kind::kSwerve));
    CHECK(s.drivetrains().contains(sdk::drivetrain_kind::kTank));
    CHECK(s.drivetrains().contains(sdk::drivetrain_kind::kMecanum));
    CHECK(s.mechanisms().size() >= 1);
    CHECK(!s.demo());
}

#ifdef WPIEMU_APP_HAS_RUNVIEW
TEST_CASE("every built-in game plugin ships the sounds it declares") {
    TestEnvironment env;
    const auto& plugins = env.services->plugins().list();
    REQUIRE_FALSE(plugins.empty());
    for (const sdk::IGameModule* module : plugins) {
        CAPTURE(module->metadata().id);
        wpiemu::app::runview::SfxCatalog catalog;
        const QStringList problems = catalog.set(QString::fromStdString(module->metadata().id), module->contributeSoundCues());
        CHECK(problems.join(QLatin1Char('\n')).toStdString().empty());
        for (const sdk::SoundCueInfo& cue : module->contributeSoundCues())
            CHECK(catalog.resolve(QString::fromStdString(cue.id)).has_value());
    }
    // REBUILT's alliance-shift sound is the plugin's own file, not one of the app's.
    const sdk::IGameModule* rebuilt = env.services->plugins().findByYear(2026);
    REQUIRE(rebuilt != nullptr);
    wpiemu::app::runview::SfxCatalog catalog;
    (void)catalog.set(QStringLiteral("game_2026"), rebuilt->contributeSoundCues());
    CHECK(catalog.resolve(QStringLiteral("game_2026.shift_change")).value().toString() ==
          QLatin1String("qrc:/wpiemu/plugins/game_2026/sfx/shift_change.wav"));
}
#endif

TEST_CASE("a robot built by the wizard passes core validation apart from device mappings") {
    TestEnvironment env;
    AppServices& s = *env.services;
    for (const char* kind : {sdk::drivetrain_kind::kSwerve, sdk::drivetrain_kind::kTank, sdk::drivetrain_kind::kMecanum}) {
        CAPTURE(kind);
        ProjectInspection in;
        in.path = QStringLiteral("/p");
        in.wpilibYear = 2026;
        in.language = QStringLiteral("java");
        const sdk::RobotConfig config = defaultRobotConfig(s, in, kind);
        // the game plugin's mechanisms must be registered before validating against them
        if (auto* module = s.plugins().findByYear(2026)) CHECK(s.pluginRegistrar().ensureRegistered(*module).ok());
        const auto issues = s.validator().validate(config, s.mechanisms(), s.drivetrains(), s.plugins());
        for (const auto& i : issues) {
            CAPTURE(i.code);
            CAPTURE(i.message);
            if (i.severity == sdk::Severity::Error) CHECK(i.code == wpiemu::core::config::issue_code::kSlotRequiredUnmapped);
        }
    }
}

TEST_CASE("build context follows the inspected project and the settings") {
    TestEnvironment env;
    AppServices& s = *env.services;
    AppSettingsData data = s.settings().data();
    data.physicsRateHz = 500;
    s.settings().update(data);
    ProjectInspection in;
    in.path = QStringLiteral("/p");
    in.wpilibYear = 2026;
    in.language = QStringLiteral("cpp");
    in.gradleRioVersion = QStringLiteral("2026.1.1");
    const RobotBuildContext ctx = s.buildContext(in);
    CHECK(ctx.stepUs == 2000);
    CHECK(ctx.language == QStringLiteral("cpp"));
    CHECK(ctx.gameModule != nullptr);
    in.wpilibYear = 2040;
    CHECK(s.buildContext(in).gameModule == nullptr);
}

TEST_CASE("match_ui: projectMultiplayerView builds DS, lobby options, and unified roster labels") {
    match_ui::MatchViewProjectionInput in;
    in.isHost = true;
    in.canEditLobby = true;
    in.phase = sdk::MatchPhase::Lobby;
    in.localStation = sdk::proto::AllianceStation::Blue2;
    in.allPlayersReady = true;
    in.redScore = 14;
    in.blueScore = 22;
    in.shareCode = QStringLiteral("ABCDE");
    in.statusText = QStringLiteral("Players: 2/6");
    in.setupNotice = QStringLiteral("Start pose adjusted");
    in.legalPresets = {{"blue_center", "Blue Center", sdk::Alliance::Blue, {3.5f, 4.0f, 0.f}}};
    in.robotConfigPositions = {{"midfield", "Midfield", sdk::Alliance::Blue, {8.2f, 4.0f, 0.f}}};
    in.validatePose = [](sdk::Alliance, const sdk::RobotStartPose& p) {
        return p.xM < 5.0f ? sdk::okStatus() : sdk::makeError(sdk::ErrorCode::InvalidArgument, "Past starting line");
    };
    in.roster = {
        {1, sdk::RobotId{1}, "HostBot", sdk::net::ClientRole::EmulatorPlayer, sdk::proto::AllianceStation::Blue2, true, true, 0.0},
        {2, sdk::RobotId{2}, "Guest", sdk::net::ClientRole::SimplifiedPlayer, sdk::proto::AllianceStation::Red1, false, true, 18.0},
        {3, sdk::RobotId{}, "Watcher", sdk::net::ClientRole::Spectator, sdk::proto::AllianceStation::Red1, false, true, 24.0},
    };

    const auto view = match_ui::projectMultiplayerView(in);
    CHECK(view.driverStation.phase == sdk::MatchPhase::Lobby);
    CHECK(view.driverStation.stationText == QStringLiteral("Blue 2"));
    CHECK(view.lobbySetup.visible);
    CHECK(view.lobbySetup.editable);
    REQUIRE(view.lobbySetup.options.size() == 2);
    CHECK(view.lobbySetup.options[0].legal);
    CHECK_FALSE(view.lobbySetup.options[1].legal);
    CHECK(view.lobbySetup.options[1].reason == QStringLiteral("Past starting line"));
    CHECK(view.matchPanel.scoreText == QStringLiteral("Red 14 - 22 Blue"));
    CHECK(view.matchPanel.statusText == QStringLiteral("Players: 2/6 • Start pose adjusted"));
    REQUIRE(view.matchPanel.roster.size() == 3);
    CHECK(view.matchPanel.roster[0].role == QStringLiteral("Emulator"));
    CHECK(view.matchPanel.roster[1].role == QStringLiteral("Client"));
    CHECK(view.matchPanel.roster[1].station == QStringLiteral("Red 1"));
    CHECK(view.matchPanel.roster[2].station == QStringLiteral("Spec"));

    in.isSpectator = true;
    const auto specView = match_ui::projectMultiplayerView(in);
    CHECK_FALSE(specView.lobbySetup.visible);
    CHECK(specView.driverStation.stationText == QStringLiteral("Spectator"));
}

TEST_CASE("launch config: prepareProjectLaunchPlan surfaces blocked JDK diagnostics") {
    ProjectInspection in;
    in.path = QStringLiteral("/fake/project");
    in.wpilibYear = 2026;
    in.language = QStringLiteral("java");

    {
        TestEnvironment unhealthy(/*healthyMachine=*/false);
        const ProjectLaunchPlan plan = prepareProjectLaunchPlan(*unhealthy.services, in.path, in);
        CHECK(plan.blocked());
        CHECK(plan.blockedProblem == QStringLiteral("no_usable_java"));
        CHECK(plan.registries.plugins == &unhealthy.services->plugins());
        CHECK(plan.options.physicsWorkers >= 1);
    }
    {
        TestEnvironment healthy(/*healthyMachine=*/true);
        const ProjectLaunchPlan plan = prepareProjectLaunchPlan(*healthy.services, in.path, in);
        CHECK_FALSE(plan.blocked());
        CHECK(plan.options.javaHome == std::filesystem::path("/jdk"));
    }
}

TEST_CASE("client snapshot compositor: blends remote proxies near contact, filters local HUD, and projects spectator") {
    struct LocalHudGameState final : sdk::IGameState {
        std::string_view pluginId() const override { return "test"; }
        void reset(sdk::SimContext&) override {}
        void step(sdk::SimContext&, double) override {}
        void publish(sdk::SnapshotBuilder&) const override {}
        bool isRobotLocalHudKey(std::string_view key) const override { return key == "local.fuel"; }
    };

    // Build a replica snapshot with own robot (id 1) at x=0 and three remote proxies at x=0.5 (inside blend),
    // x=1.10 (midpoint), and x=2.0 (outside blend).
    sdk::SnapshotBuilder baseBuilder;
    auto addProxy = [&](std::uint32_t id, float x) {
        sdk::RobotSnapshot rs;
        rs.id = sdk::RobotId{id};
        rs.chassis.pose.position = {x, 0.f, 0.2f};
        baseBuilder.addRobot(std::move(rs));
    };
    addProxy(1, 0.0f);
    addProxy(2, 0.50f);  // dist 0.50 < 0.85 -> alpha = 0 (keep replica contact pose)
    addProxy(3, 1.10f);  // dist 1.10 == midpoint of [0.85, 1.35] -> alpha = 0.5
    addProxy(4, 2.00f);  // dist 2.00 > 1.35 -> alpha = 1 (use Hermite pose)
    baseBuilder.setHud("local.fuel", 5);
    baseBuilder.setHud("field.score", 1);
    auto baseSnap = baseBuilder.build();

    sdk::net::WorldCoreSnapshotMsg sampled;
    sampled.snapshotSeq = 7;
    sampled.matchSimTimeUs = 50'000;
    auto addWire = [&](std::uint32_t id, float x) {
        sdk::net::RobotStateWire rw;
        rw.robotId = sdk::RobotId{id};
        rw.pose.position = {x, 0.f, 0.2f};
        sampled.robots.push_back(std::move(rw));
    };
    addWire(1, 9.0f);   // own robot must never be pulled by sampled core
    addWire(2, 1.50f);
    addWire(3, 2.10f);
    addWire(4, 3.00f);

    std::vector<sdk::ReplicatedEntityGroupDesc> groups = {
        {0u, "blocks", "box", 0.1f, {0.1f, 0.1f, 0.1f}, "#ffffff", 0.1f, true},
    };
    std::vector<sdk::ReplicatedEntity> ents = {
        {10u, 0u, {4.f, 2.f, 0.1f}, {}, false, sdk::Quat::fromYaw(0.5f)},
    };
    std::vector<sdk::net::HudEntryWire> hostHud = {
        sdk::net::HudEntryWire::number("local.fuel", 99.0),
        sdk::net::HudEntryWire::number("field.score", 42.0),
    };

    LocalHudGameState gs;
    host::ClientSnapshotComposeInput in;
    in.connected = true;
    in.assignedRobotId = sdk::RobotId{1};
    in.replicaSnapshot = baseSnap.get();
    in.ownReplicaPose = {{0.f, 0.f, 0.2f}, sdk::Quat::identity()};
    in.replicaGameState = &gs;
    in.sampledCore = &sampled;
    in.sampledEntities = ents;
    in.entityGroups = groups;
    in.hostHud = hostHud;

    auto playerSnap = host::composeClientSnapshot(in);
    REQUIRE(playerSnap != nullptr);
    REQUIRE(playerSnap->robots().size() == 4);
    CHECK(playerSnap->robots()[0].chassis.pose.position.x == doctest::Approx(0.0f));
    CHECK(playerSnap->robots()[1].chassis.pose.position.x == doctest::Approx(0.50f));
    CHECK(playerSnap->robots()[2].chassis.pose.position.x == doctest::Approx(1.60f));
    CHECK(playerSnap->robots()[3].chassis.pose.position.x == doctest::Approx(3.00f));
    REQUIRE(playerSnap->hudValue("local.fuel") != nullptr);
    CHECK(playerSnap->hudValue("local.fuel")->asInt() == 5);
    REQUIRE(playerSnap->hudValue("field.score") != nullptr);
    CHECK(playerSnap->hudValue("field.score")->asDouble() == doctest::Approx(42.0));
    REQUIRE(playerSnap->entityGroups().size() == 1);
    CHECK(playerSnap->entityGroups()[0].orientations.size() == 1);

    // Spectator mode (replicaSnapshot == nullptr) projects sampled robots + host HUD without local filtering.
    in.replicaSnapshot = nullptr;
    in.replicaGameState = nullptr;
    auto specSnap = host::composeClientSnapshot(in);
    REQUIRE(specSnap != nullptr);
    CHECK(specSnap->robots().size() == 4);
    CHECK(specSnap->hudValue("local.fuel")->asDouble() == doctest::Approx(99.0));
    in.sampledCore = nullptr;
    CHECK(host::composeClientSnapshot(in) == nullptr);
}
