#pragma once

#include <memory>
#include <vector>

#include "wpiemu/sdk/core/ids.h"
#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/core/result.h"
#include "wpiemu/sdk/game/alliance.h"
#include "wpiemu/sdk/game/field.h"
#include "wpiemu/sdk/physics/physics_world.h"

namespace wpiemu::plugins::game_2027 {

struct SensorVolumeSpec {
    std::string name;
    sdk::Alliance alliance = sdk::Alliance::Blue;
    int kind = 0;  // 0 = low target, 1 = high target, 2 = vault
    int sideIndex = 0;  // 0 = low-Y corner, 1 = high-Y corner (for return chute pairing)
    sdk::Vec3 center;
    sdk::Vec3 halfExtents;
    std::uint64_t tag = 0;
};

struct ReturnChuteExit {
    sdk::Alliance alliance = sdk::Alliance::Blue;
    int sideIndex = 0;
    sdk::Vec3 position;
    sdk::Vec3 velocity;
};

struct ContainerPadSpec {
    int index = 0;
    sdk::Vec3 padMin;
    sdk::Vec3 padMax;
    sdk::Vec3 spawnPos;
    sdk::Vec3 spawnVel;
};

struct FieldLayout {
    sdk::FieldDescription description;
    std::vector<SensorVolumeSpec> sensors;
    std::vector<ReturnChuteExit> returnChutes;
    std::vector<ContainerPadSpec> containers;
};

FieldLayout buildFieldLayout();

class Game2027Field final : public sdk::IField {
public:
    static sdk::Result<std::unique_ptr<Game2027Field>> create(sdk::IPhysicsWorld& world, FieldLayout layout);
    ~Game2027Field() override;

    const sdk::FieldDescription& description() const override { return layout_.description; }
    const FieldLayout& layout() const { return layout_; }

private:
    Game2027Field(sdk::IPhysicsWorld& world, FieldLayout layout);

    sdk::IPhysicsWorld& world_;
    FieldLayout layout_;
    std::vector<sdk::BodyId> bodies_;
};

}  // namespace wpiemu::plugins::game_2027
