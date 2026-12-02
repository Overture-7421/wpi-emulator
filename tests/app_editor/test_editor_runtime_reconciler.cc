#include <doctest/doctest.h>

#include "fake_editor_backend.h"
#include "model/editor_runtime_reconciler.h"

using namespace wpiemu::app::editor;
namespace sdk = wpiemu::sdk;

namespace {

sdk::DiscoveredDevice talon(int canId, sdk::DeviceId runtimeId, const std::string& bus = "rio") {
    auto d = FakeEditorBackend::makeDevice("phoenix6", "talonfx", canId, sdk::kBusUnknown,
                                           sdk::Capability::MotorOutput | sdk::Capability::PositionSensor);
    d.id = runtimeId;
    d.observedBus = bus;
    d.live = true;
    d.mapped = true;
    return d;
}

}  // namespace

TEST_CASE("reconciler: physical identity wins over numeric runtime DeviceId and CAN bus") {
    EditorRuntimeReconciler r;
    auto a = talon(10, sdk::DeviceId{1}, "rio");
    auto b = talon(11, sdk::DeviceId{2}, "canivore");

    const auto d1 = r.observeSnapshot(1, std::vector{a, b}, {});
    CHECK(d1.devicesChanged);
    CHECK(d1.newlyDiscovered.size() == 2);
    REQUIRE(r.devices().size() == 2);

    // Same physical Talon 10 re-announced with a different runtime DeviceId and observed bus updates in place.
    auto aMoved = talon(10, sdk::DeviceId{99}, "canivore");
    // New physical Talon 12 reusing old runtime DeviceId{1} appends as a distinct physical device.
    auto c = talon(12, sdk::DeviceId{1}, "rio");
    const auto d2 = r.observeSnapshot(1, std::vector{aMoved, c}, {});
    CHECK(d2.devicesChanged);
    REQUIRE(d2.newlyDiscovered.size() == 1);
    CHECK(d2.newlyDiscovered[0].descriptor.id == 12);
    REQUIRE(r.devices().size() == 3);

    // Omitted Talon 11 stays in the list as absent (live=false, mapped=false).
    CHECK(r.devices()[0].descriptor.id == 10);
    CHECK(r.devices()[0].live);
    CHECK(r.devices()[0].observedBus == "canivore");
    CHECK(r.devices()[1].descriptor.id == 11);
    CHECK_FALSE(r.devices()[1].live);
    CHECK_FALSE(r.devices()[1].mapped);
    CHECK(r.devices()[2].descriptor.id == 12);
    CHECK(r.devices()[2].live);

    // Identical snapshot produces no spurious change or discovery.
    const auto d3 = r.observeSnapshot(1, std::vector{aMoved, c}, {});
    CHECK_FALSE(d3.devicesChanged);
    CHECK(d3.newlyDiscovered.empty());
    CHECK_FALSE(d3.issuesChanged.has_value());
}

TEST_CASE("reconciler: hub warnings translate to device paths and deduplicate in order") {
    EditorRuntimeReconciler r;
    const std::vector<sdk::HubWarning> warnings = {
        {sdk::Severity::Warning, sdk::DeviceId{7}, "unmapped_loopback", "TalonFX 10 is unmapped"},
        {sdk::Severity::Error, sdk::DeviceId{}, "slot_missing_device", "Slot intake.motor has no device"},
    };
    const auto d1 = r.observeSnapshot(1, {}, warnings);
    REQUIRE(d1.issuesChanged.has_value());
    REQUIRE(d1.issuesChanged->size() == 2);
    CHECK((*d1.issuesChanged)[0].path == "devices[7]");
    CHECK((*d1.issuesChanged)[0].code == "unmapped_loopback");
    CHECK((*d1.issuesChanged)[0].severity == sdk::Severity::Warning);
    CHECK((*d1.issuesChanged)[1].path.empty());
    CHECK((*d1.issuesChanged)[1].code == "slot_missing_device");
    CHECK((*d1.issuesChanged)[1].severity == sdk::Severity::Error);

    // Repeating identical ordered warnings does not re-emit issuesChanged.
    CHECK_FALSE(r.observeSnapshot(1, {}, warnings).issuesChanged.has_value());

    // Reordering or editing a warning emits the new list.
    const std::vector<sdk::HubWarning> reordered = {warnings[1], warnings[0]};
    const auto d2 = r.observeSnapshot(1, {}, reordered);
    REQUIRE(d2.issuesChanged.has_value());
    CHECK((*d2.issuesChanged)[0].code == "slot_missing_device");
}

TEST_CASE("reconciler: run generation reset clears liveness and warnings while project reset clears devices") {
    EditorRuntimeReconciler r;
    const auto dev = talon(5, sdk::DeviceId{3});
    const std::vector<sdk::HubWarning> warn = {
        {sdk::Severity::Warning, sdk::DeviceId{3}, "unmapped_loopback", "unmapped"},
    };
    r.observeSnapshot(1, std::vector{dev}, warn);
    REQUIRE(r.devices().size() == 1);
    REQUIRE(r.issues().size() == 1);

    // Same generation is a no-op.
    const auto sameGen = r.observeRunGeneration(1);
    CHECK_FALSE(sameGen.devicesChanged);
    CHECK_FALSE(sameGen.issuesChanged.has_value());

    // Advancing runGeneration clears live/mapped and issues, keeping known physical devices.
    const auto newGen = r.observeRunGeneration(2);
    CHECK(newGen.devicesChanged);
    REQUIRE(newGen.issuesChanged.has_value());
    CHECK(newGen.issuesChanged->empty());
    REQUIRE(r.devices().size() == 1);
    CHECK_FALSE(r.devices()[0].live);
    CHECK_FALSE(r.devices()[0].mapped);

    // Project switch clears everything.
    const auto projReset = r.resetProject();
    CHECK(projReset.devicesChanged);
    CHECK(r.devices().empty());
    CHECK(r.runGeneration() == 0);
}
