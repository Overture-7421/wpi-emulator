#pragma once

// View-model the UI consumes. The UI NEVER touches core internals, the physics world or the hub
// from its own thread: the sim thread builds an immutable ISimSnapshot (SnapshotBuilder) at the
// end of a tick (or every N ticks) and publishes it; the UI thread picks up the latest one.
//
// Ownership: snapshots are shared_ptr<const ISimSnapshot>, immutable after build(), safe to read
// from any thread, and stay valid as long as the pointer is held.

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/core/ids.h"
#include "wpiemu/sdk/core/interface.h"
#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/core/value.h"
#include "wpiemu/sdk/devices/discovered_device.h"
#include "wpiemu/sdk/ipc/driver_station.h"
#include "wpiemu/sdk/mechanisms/mechanism_state.h"
#include "wpiemu/sdk/physics/physics_types.h"

namespace wpiemu::sdk {

struct BodySample {
    std::string name;           // "chassis", plugin bodies ...
    Pose3 pose;
    Vec3 linearVelocity;
    Vec3 angularVelocity;
};

struct WheelSample {
    std::string name;
    Vec3 contactPoint;
    double steerAngleRad = 0.0;
    double spinAngleRad = 0.0;   // for wheel rotation rendering
    float normalLoadN = 0.f;
    float slipRatio = 0.f;
    float slipAngleTan = 0.f;
    bool airborne = false;
    bool driveCoast = false;
    double driveMotorCurrentA = 0.0;
    double steerMotorCurrentA = 0.0;
    Vec3 force;
};

// A homogeneous set of simple entities drawn with instancing (fuel balls, ...).
struct EntityGroupSample {
    std::string group;             // "fuel"
    std::string shape = "sphere";  // "sphere" | "box"
    float radiusM = 0.1f;          // sphere
    Vec3 halfExtentsM;             // box
    std::string color = "#ffd000";
    std::vector<Vec3> positions;
    std::vector<std::uint32_t> entityIds;  // optional parallel stable ids (same length as positions when populated)
    std::vector<Quat> orientations;        // optional parallel unit quaternions (empty = identity for all instances)
};

struct HudValue {
    std::string key;   // matches HudWidgetDescriptor::valueKey
    Value value;
};

// Runtime state of one robot zone (RobotConfig::zones): whether its activation currently holds.
struct ZoneState {
    std::string id;       // ZoneConfig::id
    bool active = false;
};

// Runtime state of one simulated camera (RobotConfig::cameras).
struct CameraState {
    std::string id;                 // CameraConfig::id
    Pose3 worldPose;                // camera frame in the field frame (+X forward) at the last capture
    bool tagsVisible = false;       // the last captured frame saw at least one tag
    std::vector<int> visibleTagIds; // tag ids in the last captured frame
};

// Runtime state of one robot sensor (RobotConfig::sensors).
struct SensorState {
    std::string id;                      // SensorConfig::id
    std::optional<double> sourceValue;   // the game value it read this tick; nullopt = source unavailable
    double reading = 0.0;                // what the robot sees: metres (Distance) or 1/0 digital level (BeamBreak)
};

// One robot in a multi-robot match snapshot.
struct RobotSnapshot {
    RobotId id;
    std::string displayName;
    proto::AllianceStation station = proto::AllianceStation::Red1;
    bool isLocal = false;
    bool connected = true;
    bool enabled = false;
    BodySample chassis;
    std::vector<WheelSample> wheels;
    std::vector<MechanismState> mechanisms;
    std::vector<ZoneState> zones;
    std::shared_ptr<const RobotConfig> config;  // optional immutable config for rendering this robot's 3D rig
};

// Match-level metadata for multiplayer HUD / status overlays.
struct MatchSnapshotInfo {
    bool active = false;
    std::string phase;            // "Lobby", "Countdown", "Auto", "Gap", "Teleop", "Ended"
    double phaseRemainingS = 0.0;
    int redScore = 0;
    int blueScore = 0;
};

class ISimSnapshot {
    WPIEMU_INTERFACE(ISimSnapshot)
public:
    virtual std::uint64_t tick() const = 0;
    virtual SimTimeUs simTimeUs() const = 0;
    virtual bool paused() const = 0;
    virtual bool robotConnected() const = 0;

    virtual const BodySample& chassis() const = 0;
    virtual std::span<const BodySample> bodies() const = 0;
    virtual std::span<const WheelSample> wheels() const = 0;
    virtual std::span<const EntityGroupSample> entityGroups() const = 0;
    virtual std::span<const MechanismState> mechanisms() const = 0;
    virtual std::span<const HudValue> hud() const = 0;
    // Activation state of the robot's zones (empty when the game defines none).
    virtual std::span<const ZoneState> zones() const { return {}; }
    // State of the robot's simulated cameras (empty when none are configured).
    virtual std::span<const CameraState> cameras() const { return {}; }
    // State of the robot's sensors (empty when none are configured).
    virtual std::span<const SensorState> sensors() const { return {}; }
    virtual std::span<const DiscoveredDevice> devices() const = 0;
    virtual std::span<const HubWarning> warnings() const = 0;

    virtual double batteryVoltageV() const = 0;
    virtual double batteryCurrentA() const { return 0.0; }
    virtual double drivetrainCurrentA() const { return 0.0; }
    virtual double mechanismCurrentA() const { return 0.0; }
    virtual double pdhTotalCurrentA() const { return 0.0; }
    virtual double breakerHeat() const { return 0.0; }
    virtual bool breakerTripped() const { return false; }
    virtual bool brownedOut() const { return false; }
    virtual std::uint64_t brownoutCount() const { return 0; }
    virtual const proto::DsState& driverStation() const = 0;
    virtual const PhysicsStats& physicsStats() const = 0;
    // Multi-robot seam: all robots in a match snapshot (empty in legacy single-robot snapshots).
    virtual std::span<const RobotSnapshot> robots() const { return {}; }
    virtual const MatchSnapshotInfo& matchInfo() const {
        static const MatchSnapshotInfo kEmpty{};
        return kEmpty;
    }

    // Convenience (non-virtual): HUD lookup by key, nullptr if absent.
    const Value* hudValue(std::string_view key) const {
        for (const auto& h : hud())
            if (h.key == key) return &h.value;
        return nullptr;
    }
};

// Mutable plain-data form; also directly usable as a test fixture.
struct SimSnapshotData {
    std::uint64_t tick = 0;
    SimTimeUs simTimeUs = 0;
    bool paused = false;
    bool robotConnected = false;
    BodySample chassis;
    std::vector<BodySample> bodies;
    std::vector<WheelSample> wheels;
    std::vector<EntityGroupSample> entityGroups;
    std::vector<MechanismState> mechanisms;
    std::vector<HudValue> hud;
    std::vector<ZoneState> zones;
    std::vector<CameraState> cameras;
    std::vector<SensorState> sensors;
    std::vector<DiscoveredDevice> devices;
    std::vector<HubWarning> warnings;
    double batteryVoltageV = 12.6;
    double batteryCurrentA = 0.0;
    double drivetrainCurrentA = 0.0;
    double mechanismCurrentA = 0.0;
    double pdhTotalCurrentA = 0.0;
    double breakerHeat = 0.0;
    bool breakerTripped = false;
    bool brownedOut = false;
    std::uint64_t brownoutCount = 0;
    proto::DsState driverStation;
    PhysicsStats physicsStats;
    std::vector<RobotSnapshot> robots;
    MatchSnapshotInfo matchInfo;
};

class SimSnapshot final : public ISimSnapshot {
public:
    explicit SimSnapshot(SimSnapshotData data) : d_(std::move(data)) {}

    std::uint64_t tick() const override { return d_.tick; }
    SimTimeUs simTimeUs() const override { return d_.simTimeUs; }
    bool paused() const override { return d_.paused; }
    bool robotConnected() const override { return d_.robotConnected; }
    const BodySample& chassis() const override { return d_.chassis; }
    std::span<const BodySample> bodies() const override { return d_.bodies; }
    std::span<const WheelSample> wheels() const override { return d_.wheels; }
    std::span<const EntityGroupSample> entityGroups() const override { return d_.entityGroups; }
    std::span<const MechanismState> mechanisms() const override { return d_.mechanisms; }
    std::span<const HudValue> hud() const override { return d_.hud; }
    std::span<const ZoneState> zones() const override { return d_.zones; }
    std::span<const CameraState> cameras() const override { return d_.cameras; }
    std::span<const SensorState> sensors() const override { return d_.sensors; }
    std::span<const DiscoveredDevice> devices() const override { return d_.devices; }
    std::span<const HubWarning> warnings() const override { return d_.warnings; }
    double batteryVoltageV() const override { return d_.batteryVoltageV; }
    double batteryCurrentA() const override { return d_.batteryCurrentA; }
    double drivetrainCurrentA() const override { return d_.drivetrainCurrentA; }
    double mechanismCurrentA() const override { return d_.mechanismCurrentA; }
    double pdhTotalCurrentA() const override { return d_.pdhTotalCurrentA; }
    double breakerHeat() const override { return d_.breakerHeat; }
    bool breakerTripped() const override { return d_.breakerTripped; }
    bool brownedOut() const override { return d_.brownedOut; }
    std::uint64_t brownoutCount() const override { return d_.brownoutCount; }
    const proto::DsState& driverStation() const override { return d_.driverStation; }
    const PhysicsStats& physicsStats() const override { return d_.physicsStats; }
    std::span<const RobotSnapshot> robots() const override { return d_.robots; }
    const MatchSnapshotInfo& matchInfo() const override { return d_.matchInfo; }

private:
    SimSnapshotData d_;
};

// Handed to IMechanism / IGameState so they contribute to the snapshot without knowing its layout.
class SnapshotBuilder {
public:
    SimSnapshotData& data() { return data_; }

    void addBody(BodySample b) { data_.bodies.push_back(std::move(b)); }
    void addMechanism(MechanismState m) { data_.mechanisms.push_back(std::move(m)); }
    void addZone(ZoneState z) { data_.zones.push_back(std::move(z)); }
    void addCamera(CameraState c) { data_.cameras.push_back(std::move(c)); }
    void addSensor(SensorState s) { data_.sensors.push_back(std::move(s)); }
    void addRobot(RobotSnapshot r) { data_.robots.push_back(std::move(r)); }
    void setMatchInfo(MatchSnapshotInfo info) { data_.matchInfo = std::move(info); }
    EntityGroupSample& addEntityGroup(EntityGroupSample g) {
        data_.entityGroups.push_back(std::move(g));
        return data_.entityGroups.back();
    }
    // Keys are plugin-namespaced by convention ("game_2026.fuel.count").
    void setHud(std::string key, Value value) {
        for (auto& h : data_.hud)
            if (h.key == key) { h.value = std::move(value); return; }
        data_.hud.push_back({std::move(key), std::move(value)});
    }

    std::shared_ptr<const ISimSnapshot> build() { return std::make_shared<const SimSnapshot>(std::move(data_)); }

private:
    SimSnapshotData data_;
};

// Latest-value handoff from the sim thread to the UI thread.
class ISnapshotSink {
    WPIEMU_INTERFACE(ISnapshotSink)
public:
    virtual void publish(std::shared_ptr<const ISimSnapshot> snapshot) = 0;  // sim thread
};

class ISnapshotSource {
    WPIEMU_INTERFACE(ISnapshotSource)
public:
    virtual std::shared_ptr<const ISimSnapshot> latest() const = 0;          // any thread; may be null before the first tick
};

// Thread-safe single-slot mailbox implementing both ends.
class LatestSnapshotSlot final : public ISnapshotSink, public ISnapshotSource {
public:
    void publish(std::shared_ptr<const ISimSnapshot> snapshot) override {
        std::lock_guard lock(mutex_);
        snapshot_ = std::move(snapshot);
    }
    std::shared_ptr<const ISimSnapshot> latest() const override {
        std::lock_guard lock(mutex_);
        return snapshot_;
    }

private:
    mutable std::mutex mutex_;
    std::shared_ptr<const ISimSnapshot> snapshot_;
};

}  // namespace wpiemu::sdk
