#include <doctest/doctest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>

#include "host/match_runner_disturbances.h"
#include "host/match_runner_driver.h"
#include "host/match_runner_scenario.h"
#include "host/match_runner_telemetry.h"
#include "wpiemu/core/config/json_codec.h"

using namespace wpiemu;
using namespace wpiemu::app::host;

namespace {

int countColumns(std::string_view line) {
    if (line.empty()) return 0;
    int cols = 1;
    for (char c : line) {
        if (c == ',') ++cols;
    }
    return cols;
}

}  // namespace

TEST_CASE("match_runner scenario: parses script driver, disturbances, durationS, and tailDisabledS") {
    core::config::JsonValueCodec json;
    auto parsed = json.parse(R"({
        "projectDir": "/proj",
        "outputDir": "/out",
        "mode": "script",
        "durationS": 12.0,
        "tailDisabledS": 3.5,
        "driver": {
            "type": "script",
            "segments": [
                { "startS": 0.5, "endS": 2.0, "ly": -1.0, "btnA": true, "view": true, "phaseLabel": "DASH" },
                { "startS": 2.0, "endS": 4.0, "rx": 0.5, "rb": true, "phaseLabel": "SPIN" }
            ]
        },
        "disturbances": [
            { "startS": 1.0, "durationS": 0.4, "forceN": [0, 400, 0], "torqueNm": [0, 0, 80], "robotRelative": true }
        ]
    })");
    REQUIRE(parsed.ok());

    MatchScenario sc;
    std::string err;
    REQUIRE(parseMatchScenario(parsed.value(), sc, err));
    CHECK(sc.driverType == DriverType::Script);
    CHECK(sc.durationS == doctest::Approx(12.0));
    CHECK(sc.tailDisabledS == doctest::Approx(3.5));
    REQUIRE(sc.driverScript.size() == 2);
    CHECK(sc.driverScript[0].btnA);
    CHECK(sc.driverScript[0].view);
    CHECK_FALSE(sc.driverScript[0].menu);
    CHECK(sc.driverScript[1].rb);
    REQUIRE(sc.disturbances.size() == 1);
    CHECK(sc.disturbances[0].forceN.y == doctest::Approx(400.f));
    CHECK(sc.disturbances[0].torqueNm.z == doctest::Approx(80.f));
    CHECK(sc.disturbances[0].robotRelative);
}

TEST_CASE("match_runner driver: ScriptedDriver evaluates segments and maps buttons") {
    ScriptedDriver drv({
        DriverScriptSegment{0.5, 2.0, 0.25, -0.75, 0.5, 0.4, 0.8, true, true, true, false, true, false,
                            "PUSH", true, true},
    });

    const DriverInput before = drv.step(0.2);
    CHECK(before.phaseLabel == "SCRIPT_IDLE");
    CHECK(before.ly == doctest::Approx(0.0));

    const DriverInput during = drv.step(1.0);
    CHECK(during.phaseLabel == "PUSH");
    CHECK(during.ly == doctest::Approx(-0.75));
    CHECK(during.btnA);
    CHECK(during.rb);

    const sdk::proto::JoystickState js = toXboxJoystick(during);
    CHECK(js.present);
    CHECK(js.axes[0] == doctest::Approx(0.25f));
    CHECK(js.axes[1] == doctest::Approx(-0.75f));
    CHECK((js.buttons & (1u << 0)) != 0);  // A
    CHECK((js.buttons & (1u << 2)) != 0);  // X
    CHECK((js.buttons & (1u << 4)) != 0);  // LB
    CHECK((js.buttons & (1u << 5)) != 0);  // RB
    CHECK((js.buttons & (1u << 6)) != 0);  // View
    CHECK((js.buttons & (1u << 7)) != 0);  // Menu
    CHECK((js.buttons & (1u << 1)) == 0);  // B
}

TEST_CASE("match_runner disturbances: sums active world and robot-relative wrenches") {
    const std::vector<ChassisDisturbance> list{
        ChassisDisturbance{1.0, 0.5, {100.f, 0.f, 0.f}, {0.f, 0.f, 10.f}, false},
        ChassisDisturbance{1.2, 0.5, {0.f, 50.f, 0.f}, {0.f, 0.f, 5.f}, true},
    };
    const sdk::Quat yaw90 = sdk::Quat::fromYaw(1.57079632679f);

    const ChassisWrench before = evaluateDisturbances(list, 0.9, yaw90);
    CHECK(before.forceWorldN.x == doctest::Approx(0.f));

    // At t=1.3 both are active: world (100,0,0) + rotated robot-relative (0,50,0) -> (-50,0,0) = (50,0,0)
    const ChassisWrench both = evaluateDisturbances(list, 1.3, yaw90);
    CHECK(both.forceWorldN.x == doctest::Approx(50.f).epsilon(1e-3));
    CHECK(both.forceWorldN.y == doctest::Approx(0.f).epsilon(1e-3));
    CHECK(both.torqueWorldNm.z == doctest::Approx(15.f).epsilon(1e-3));

    const ChassisWrench after = evaluateDisturbances(list, 1.8, yaw90);
    CHECK(after.forceWorldN.x == doctest::Approx(0.f));
}

TEST_CASE("match_runner telemetry: TruthWriter columns, HudWriter csv/json, and RunMetricsAccumulator") {
    const std::filesystem::path dir = std::filesystem::temp_directory_path() / "wpiemu_match_runner_unit_test";
    std::filesystem::create_directories(dir);

    sdk::SimSnapshotData data;
    data.chassis.pose.position = {1.0f, 2.0f, 0.0f};
    data.chassis.pose.rotation = sdk::Quat::fromEuler(0.1f, -0.2f, 0.5f);
    data.chassis.angularVelocity = {0.3f, -0.4f, 0.5f};
    data.batteryVoltageV = 11.5;
    data.batteryCurrentA = 40.0;
    data.drivetrainCurrentA = 30.0;
    data.pdhTotalCurrentA = 42.0;
    data.breakerHeat = 0.25;
    data.breakerTripped = false;
    data.wheels.resize(4);
    data.wheels[0].driveCoast = true;
    data.wheels[1].driveCoast = true;
    data.wheels[0].steerAngleRad = 0.75;
    data.hud.push_back({"game_2027.score.blue", sdk::Value(18.0)});
    data.hud.push_back({"game_2027.score.red", sdk::Value(9.0)});
    data.hud.push_back({"game_2027.phase", sdk::Value(std::string("TELEOP"))});
    sdk::SimSnapshot snap(data);

    const auto truthPath = dir / "truth.csv";
    {
        TruthWriter tw(truthPath);
        REQUIRE(tw.isOpen());
        tw.writeRow(1.0, 0.5, "SCRIPT", true, snap, DriverInput{});
    }
    std::ifstream tf(truthPath);
    std::string headerLine, rowLine;
    REQUIRE(std::getline(tf, headerLine));
    REQUIRE(std::getline(tf, rowLine));
    CHECK(countColumns(headerLine) == countColumns(rowLine));
    CHECK(headerLine.find("pitch_rad") != std::string::npos);
    CHECK(headerLine.find("breaker_heat") != std::string::npos);
    CHECK(headerLine.find("wheels_coasting") != std::string::npos);
    CHECK(headerLine.find("fl_steer_rad") != std::string::npos);

    HudWriter hw;
    hw.sample(1.0, 0.5, snap);
    const auto hudCsvPath = dir / "hud.csv";
    const auto hudJsonPath = dir / "hud.json";
    core::config::JsonValueCodec json;
    REQUIRE(hw.writeCsv(hudCsvPath));
    REQUIRE(HudWriter::writeFinalJson(hudJsonPath, &snap, json));

    std::ifstream hc(hudCsvPath);
    std::string hudHeader, hudRow;
    REQUIRE(std::getline(hc, hudHeader));
    REQUIRE(std::getline(hc, hudRow));
    CHECK(hudHeader == "sim_t_abs,sim_t,game_2027.score.blue,game_2027.score.red");

    RunMetricsAccumulator acc;
    acc.resetPose(&snap);
    acc.observe(1.0, snap);
    MatchScenario sc;
    sc.alliance = "blue";
    const sdk::Value meta = acc.buildMeta(sc, 2027, "game_2027", 10.0, 2.0, 4.0, &snap);
    CHECK(meta.find("scoreOwn")->asDouble() == doctest::Approx(18.0));
    CHECK(meta.find("scoreOpponent")->asDouble() == doctest::Approx(9.0));
    CHECK(meta.find("peakBreakerHeat")->asDouble() == doctest::Approx(0.25));
    CHECK(meta.find("hud")->find("game_2027.phase")->asString() == "TELEOP");

    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
}
