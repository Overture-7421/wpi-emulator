#pragma once

// Pure, Qt-free reconciliation of raw runtime observations (run generation, discovered-device inventory,
// and hub warnings) into the editor's device list and runtime validation issues.
//
// Identity is PhysicalDeviceId (family, type, id, channel — omitting bus), never the numeric runtime
// DeviceId or a declared CAN bus string (docs/reference/bridges.md).

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "wpiemu/sdk/config/plugin_config.h"
#include "wpiemu/sdk/devices/discovered_device.h"

namespace wpiemu::app::editor {

struct ReconciliationDelta {
    bool devicesChanged = false;
    std::vector<sdk::DiscoveredDevice> newlyDiscovered;
    // Set only when the ordered issue list changed since the previous observation/reset.
    std::optional<std::vector<sdk::Issue>> issuesChanged;
};

class EditorRuntimeReconciler {
public:
    // Reconciles a complete inventory snapshot for `runGeneration` (advancing generation first if needed).
    ReconciliationDelta observeSnapshot(std::uint64_t runGeneration,
                                        std::span<const sdk::DiscoveredDevice> snapshotDevices,
                                        std::span<const sdk::HubWarning> warnings,
                                        bool notifyNewDevices = true);

    // Advances to `runGeneration`: when the generation changes, marks known devices non-live / unmapped
    // and clears runtime issues while retaining known physical devices across runs of the same project.
    ReconciliationDelta observeRunGeneration(std::uint64_t runGeneration);

    // Clears all known devices, issues and run generation on a project switch.
    ReconciliationDelta resetProject();

    const std::vector<sdk::DiscoveredDevice>& devices() const { return devices_; }
    const std::vector<sdk::Issue>& issues() const { return lastIssues_; }
    std::uint64_t runGeneration() const { return lastRunGeneration_; }

private:
    static bool sameDevice(const sdk::DiscoveredDevice& a, const sdk::DiscoveredDevice& b);
    static bool sameIssue(const sdk::Issue& a, const sdk::Issue& b);
    static sdk::Issue issueFromWarning(const sdk::HubWarning& warning);

    std::uint64_t lastRunGeneration_ = 0;
    std::vector<sdk::DiscoveredDevice> devices_;
    std::vector<sdk::Issue> lastIssues_;
};

}  // namespace wpiemu::app::editor
