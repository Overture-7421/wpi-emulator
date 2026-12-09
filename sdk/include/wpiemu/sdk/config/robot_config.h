#pragma once

// The persisted robot model (robot.json) as plain data. SDK defines the shape; core implements
// (de)serialisation (IRobotConfigCodec) and validation (IConfigValidator); the editor edits it.
// Stored in SI units.

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "wpiemu/sdk/config/camera.h"
#include "wpiemu/sdk/config/mechanism_attachment.h"
#include "wpiemu/sdk/config/sensor.h"
#include "wpiemu/sdk/config/start_position.h"
#include "wpiemu/sdk/config/zone.h"
#include "wpiemu/sdk/core/geometry.h"
#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/core/value.h"
#include "wpiemu/sdk/devices/slot.h"
#include "wpiemu/sdk/mechanisms/motion_link.h"
#include "wpiemu/sdk/physics/chassis_spec.h"
#include "wpiemu/sdk/physics/physics_types.h"
#include "wpiemu/sdk/physics/terrain_patch.h"

namespace wpiemu::sdk {

namespace detail {
// The entry of `items` whose `id` is `id`, or nullptr; const-ness follows the container.
template <class Items>
auto* findById(Items& items, std::string_view id) {
    for (auto& item : items)
        if (item.id == id) return &item;
    return static_cast<decltype(&*items.begin())>(nullptr);
}

// Removes the first entry of `items` whose `id` is `id`; returns true when an entry was removed.
template <class Items>
bool eraseById(Items& items, std::string_view id) {
    const auto it = std::find_if(items.begin(), items.end(), [&](const auto& item) { return item.id == id; });
    if (it == items.end()) return false;
    items.erase(it);
    return true;
}
}  // namespace detail

// Reserved owner names that no mechanism, zone, camera or sensor id may take.
inline bool isReservedEntityId(std::string_view id) {
    return id == kChassisParent || id == slot_owner::kDrivetrain || id == slot_owner::kRobot;
}

// Version of the CORE schema (chassis/drivetrain/mechanisms/mappings). The SDK stays at version 1 until
// release (docs/CONTRIBUTING.md): files with any other version are rejected, there is no migration.
inline constexpr int kRobotConfigSchemaVersion = 1;

struct ProjectInfo {
    std::string language;       // "java" | "cpp"
    int wpilibYear = 0;         // GradleRIO year, selects the game plugin
    std::string gradleRioVersion;
};

struct BatteryConfig {
    double nominalVoltageV = kNominalBatteryVoltageV;
    double internalResistanceOhm = 0.015;
    double brownoutVoltageV = 6.8;
    bool mainBreakerEnabled = false;
    double mainBreakerRatingA = 120.0;
};

struct SimSettings {
    std::int64_t stepUs = kDefaultStepUs;   // 200 Hz
    std::uint64_t seed = 1;
    PhysicsConfig physics;
    std::vector<TerrainPatch> terrainPatches;
};

struct DrivetrainConfig {
    DrivetrainSpec spec;
    std::vector<SlotMapping> mappings;   // owner == slot_owner::kDrivetrain
};

// A mechanism instance placed on the robot.
struct MechanismConfig {
    std::string id;          // unique instance id (also the SlotAddress owner), e.g. "intake"
    std::string type;        // MechanismFactory key, e.g. "roller", "elevator", "game_2026.shooter"
    std::string label;
    Pose3 mount;             // relative to the parent LINK frame (the chassis frame for the chassis)
    std::vector<PrimitiveSpec> geometry;   // box/cylinder primitives (visual and optional collision)
    Value properties = Value::makeObject();   // validated against the template's PropertySchema
    std::vector<SlotMapping> mappings;
    MechanismAttachment attachment;   // defaults to the chassis root

    void attachTo(std::string parentMechanismId, std::string parentLink = kRootLink) {
        attachment.parentMechanismId = parentMechanismId.empty() ? std::string(kChassisParent) : std::move(parentMechanismId);
        attachment.parentLink = std::move(parentLink);
    }
};

// One plugin's namespaced, versioned section.
struct PluginSection {
    int schemaVersion = 1;
    Value data = Value::makeObject();
};

struct RobotConfig {
    int schemaVersion = kRobotConfigSchemaVersion;
    std::string name = "Robot";
    ProjectInfo project;
    std::string gamePluginId;    // empty = auto-select by project.wpilibYear

    ChassisSpec chassis;
    DrivetrainConfig drivetrain;
    std::vector<MechanismConfig> mechanisms;
    std::vector<SlotMapping> robotMappings;   // owner == slot_owner::kRobot (e.g. "imu")

    BatteryConfig battery;
    SimSettings sim;
    // Field-frame chassis origin on start/reset. Absent: the host chooses a default inside the
    // field.
    std::optional<RobotStartPose> startPose;
    // Named poses the run view can reset the robot to (docs/reference/runtime.md).
    std::vector<StartPosition> startPositions;

    // key = plugin id (e.g. "game_2026"). Opaque to core.
    std::map<std::string, PluginSection, std::less<>> plugins;

    std::vector<MotionLink> motionLinks;

    // Game-owned zones (pickup volumes, muzzles, ...) attached to the chassis or a mechanism link (config/zone.h).
    std::vector<ZoneConfig> zones;

    // Simulated vision cameras (Limelight / PhotonVision) attached to the chassis or a mechanism link (config/camera.h).
    std::vector<CameraConfig> cameras;

    // Game-fed sensors (config/sensor.h): a game value in, a device reading out.
    std::vector<SensorConfig> sensors;

    // Lookups by id; the non-const overloads let editors mutate the entry in place.
    const SensorConfig* findSensor(std::string_view id) const { return detail::findById(sensors, id); }
    SensorConfig* findSensor(std::string_view id) { return detail::findById(sensors, id); }
    const StartPosition* findStartPosition(std::string_view id) const { return detail::findById(startPositions, id); }
    StartPosition* findStartPosition(std::string_view id) { return detail::findById(startPositions, id); }
    const CameraConfig* findCamera(std::string_view id) const { return detail::findById(cameras, id); }
    CameraConfig* findCamera(std::string_view id) { return detail::findById(cameras, id); }
    const MechanismConfig* findMechanism(std::string_view id) const { return detail::findById(mechanisms, id); }
    MechanismConfig* findMechanism(std::string_view id) { return detail::findById(mechanisms, id); }
    const ZoneConfig* findZone(std::string_view id) const { return detail::findById(zones, id); }
    ZoneConfig* findZone(std::string_view id) { return detail::findById(zones, id); }
    bool hasEntityId(std::string_view id) const {
        return findMechanism(id) != nullptr || findZone(id) != nullptr || findCamera(id) != nullptr ||
               findSensor(id) != nullptr;
    }
    const PluginSection* findPlugin(std::string_view id) const {
        const auto it = plugins.find(id);
        return it == plugins.end() ? nullptr : &it->second;
    }
    PluginSection& pluginSection(std::string_view id) {
        auto it = plugins.find(id);
        if (it == plugins.end()) it = plugins.emplace(std::string(id), PluginSection{}).first;
        return it->second;
    }

    // Every slot mapping in the model, in a stable order (robot, drivetrain, mechanisms).
    std::vector<SlotMapping> allMappings() const {
        std::vector<SlotMapping> out = robotMappings;
        out.insert(out.end(), drivetrain.mappings.begin(), drivetrain.mappings.end());
        for (const auto& m : mechanisms) out.insert(out.end(), m.mappings.begin(), m.mappings.end());
                for (const auto& s : sensors) out.insert(out.end(), s.mappings.begin(), s.mappings.end());
                return out;
    }
};

}  // namespace wpiemu::sdk
