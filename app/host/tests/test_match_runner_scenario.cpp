#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include "host/match_runner_scenario.h"
#include "wpiemu/core/config/json_codec.h"

using namespace wpiemu;
using namespace wpiemu::app::host;

TEST_CASE("match_runner scenario: defaults preserve uncapped lockstep") {
    core::config::JsonValueCodec json;
    auto parsed = json.parse(R"({"projectDir":"/proj","outputDir":"/out"})");
    REQUIRE(parsed.ok());

    MatchScenario sc;
    std::string err;
    REQUIRE(parseMatchScenario(parsed.value(), sc, err));
    CHECK(sc.timeScale == doctest::Approx(0.0));
    CHECK_FALSE(sc.realtimeClock);
    CHECK(sc.mode == "practice");
    CHECK(sc.alliance == "blue");
    CHECK(sc.seed == 1);
}

TEST_CASE("match_runner scenario: parses timeScale, realtimeClock, overrides, and extraEnv") {
    core::config::JsonValueCodec json;
    auto parsed = json.parse(R"({
        "projectDir": "/proj",
        "outputDir": "/out",
        "mode": "benchmark",
        "alliance": "red",
        "seed": 3,
        "timeScale": 1.0,
        "realtimeClock": true,
        "startPose": { "xM": 2.5, "yM": 4.0, "headingRad": 1.57 },
        "worldOverrides": {
            "tireMu": 0.7,
            "massKg": 75.0,
            "batteryResistanceOhm": 0.03,
            "cameraPosNoiseM": 0.12,
            "cameraYawNoiseDeg": 3.0
        },
        "extraEnv": { "FOO": "bar" }
    })");
    REQUIRE(parsed.ok());

    MatchScenario sc;
    std::string err;
    REQUIRE(parseMatchScenario(parsed.value(), sc, err));
    CHECK(sc.timeScale == doctest::Approx(1.0));
    CHECK(sc.realtimeClock);
    CHECK(sc.hasStartPose);
    CHECK(sc.startPose.xM == doctest::Approx(2.5f));
    CHECK(sc.startPose.yM == doctest::Approx(4.0f));
    CHECK(sc.tireMu == doctest::Approx(0.7));
    CHECK(sc.extraEnv.at("FOO") == "bar");

    sdk::RobotConfig cfg;
    sdk::WheelSpec wheel;
    wheel.tire.mu = 1.1f;
    cfg.drivetrain.spec.wheels.push_back(wheel);
    cfg.cameras.push_back(sdk::CameraConfig{});
    applyScenarioWorldOverrides(cfg, sc);
    CHECK(cfg.gamePluginId == "__open_carpet__");
    CHECK(cfg.chassis.massKg == doctest::Approx(75.0f));
    CHECK(cfg.drivetrain.spec.wheels[0].tire.mu == doctest::Approx(0.7f));
    CHECK(cfg.battery.internalResistanceOhm == doctest::Approx(0.03));
    CHECK(cfg.cameras[0].positionNoiseM == doctest::Approx(0.12f));
    CHECK(cfg.cameras[0].yawNoiseDeg == doctest::Approx(3.0f));
}

TEST_CASE("match_runner scenario: rejects invalid timeScale and realtimeClock types") {
    core::config::JsonValueCodec json;
    MatchScenario sc;
    std::string err;

    auto neg = json.parse(R"({"projectDir":"/p","outputDir":"/o","timeScale":-0.5})");
    REQUIRE(neg.ok());
    CHECK_FALSE(parseMatchScenario(neg.value(), sc, err));

    auto badTs = json.parse(R"({"projectDir":"/p","outputDir":"/o","timeScale":"fast"})");
    REQUIRE(badTs.ok());
    CHECK_FALSE(parseMatchScenario(badTs.value(), sc, err));

    auto badRc = json.parse(R"({"projectDir":"/p","outputDir":"/o","realtimeClock":"yes"})");
    REQUIRE(badRc.ok());
    CHECK_FALSE(parseMatchScenario(badRc.value(), sc, err));
}
