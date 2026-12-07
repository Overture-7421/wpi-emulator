#pragma once

#include "wpiemu/sdk/core/sim_context.h"
#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/game/null_objects.h"
#include "wpiemu/sdk/game/robot_directory.h"
#include "wpiemu/sdk/game/sound_cue_queue.h"
#include "wpiemu/sdk/ipc/driver_station.h"
#include "wpiemu/sdk/testing/fake_clock_logger.h"
#include "wpiemu/sdk/testing/fake_device_hub.h"
#include "wpiemu/sdk/testing/fake_mechanism_physics_coupling.h"
#include "wpiemu/sdk/testing/fake_physics_world.h"

namespace wpiemu::sdk::testing {

class FakeSimEnvironment {
public:
    FakeSimEnvironment()
        : physics(config.sim.physics),
          clock(config.sim.stepUs),
          rng(config.sim.seed),
          ctx(SimContextServices{physics, clock, hub, logger, config, rng, driverStation, BodyId{}, nullptr, &coupling,
                                 &sounds, nullptr}),
          robotDir_(*this) {
        ctx.bindRobots(&robotDir_);
    }

    void advance() {
        const BodyId chassis = ctx.chassisBody();
        if (chassis.valid()) {
            coupling.flushTo(physics, chassis);
        } else {
            (void)coupling.consumePendingWrenches();
        }
        physics.step(static_cast<float>(clock.fixedStepSeconds()));
        coupling.endStep();
        clock.advance();
    }

    RobotConfig config;
    FakePhysicsWorld physics;
    FakeClock clock;
    FakeDeviceHub hub;
    CapturingLogger logger;
    Rng rng;
    proto::DsState driverStation;
    FakeMechanismPhysicsCoupling coupling;
    SoundCueQueue sounds;   // what the game state requested; take() it in tests
    SimContext ctx;

private:
    class LiveSingleRobotDirectory final : public IRobotDirectory {
    public:
        explicit LiveSingleRobotDirectory(FakeSimEnvironment& env) : env_(env) {}

        std::span<const RobotView> robots() const override {
            view_.id = RobotId{1};
            view_.displayName = env_.config.name;
            view_.station = env_.driverStation.station;
            view_.chassisBody = env_.ctx.chassisBody();
            view_.config = &env_.config;
            view_.mechanisms = env_.ctx.mechanisms();
            view_.driverStation = &env_.driverStation;
            view_.connected = true;
            view_.isLocal = true;
            return std::span<const RobotView>(&view_, 1);
        }

    private:
        FakeSimEnvironment& env_;
        mutable RobotView view_;
    };

    LiveSingleRobotDirectory robotDir_;
};

}  // namespace wpiemu::sdk::testing
