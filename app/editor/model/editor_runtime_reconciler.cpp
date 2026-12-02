#include "model/editor_runtime_reconciler.h"

#include <algorithm>
#include <string>

namespace wpiemu::app::editor {

bool EditorRuntimeReconciler::sameDevice(const sdk::DiscoveredDevice& a, const sdk::DiscoveredDevice& b) {
    return a.id == b.id && a.live == b.live && a.mapped == b.mapped && a.aliasState == b.aliasState &&
           a.observedBus == b.observedBus && a.aliases == b.aliases && a.descriptor == b.descriptor;
}

bool EditorRuntimeReconciler::sameIssue(const sdk::Issue& a, const sdk::Issue& b) {
    return a.code == b.code && a.path == b.path && a.message == b.message && a.severity == b.severity;
}

sdk::Issue EditorRuntimeReconciler::issueFromWarning(const sdk::HubWarning& w) {
    sdk::Issue issue;
    issue.severity = w.severity;
    issue.path = w.device.valid() ? "devices[" + std::to_string(w.device.value) + "]" : std::string();
    issue.message = w.message;
    issue.code = w.code;
    return issue;
}

ReconciliationDelta EditorRuntimeReconciler::observeRunGeneration(std::uint64_t runGeneration) {
    ReconciliationDelta delta;
    if (runGeneration == lastRunGeneration_) return delta;
    lastRunGeneration_ = runGeneration;

    bool anyMarkedAbsent = false;
    for (auto& d : devices_) {
        if (d.live || d.mapped) {
            d.live = false;
            d.mapped = false;
            anyMarkedAbsent = true;
        }
    }
    delta.devicesChanged = anyMarkedAbsent;
    if (!lastIssues_.empty()) {
        lastIssues_.clear();
        delta.issuesChanged = std::vector<sdk::Issue>{};
    }
    return delta;
}

ReconciliationDelta EditorRuntimeReconciler::observeSnapshot(std::uint64_t runGeneration,
                                                             std::span<const sdk::DiscoveredDevice> snapshotDevices,
                                                             std::span<const sdk::HubWarning> warnings,
                                                             bool notifyNewDevices) {
    ReconciliationDelta genDelta = observeRunGeneration(runGeneration);

    auto reconciled = devices_;
    for (auto& d : reconciled) {
        d.live = false;
        d.mapped = false;
    }

    std::vector<sdk::DiscoveredDevice> newDevices;
    for (const sdk::DiscoveredDevice& d : snapshotDevices) {
        const auto it = std::find_if(reconciled.begin(), reconciled.end(), [&d](const auto& known) {
            return known.descriptor.physicalId() == d.descriptor.physicalId();
        });
        if (it == reconciled.end()) {
            reconciled.push_back(d);
            if (notifyNewDevices) newDevices.push_back(d);
        } else {
            *it = d;
        }
    }

    ReconciliationDelta delta;
    delta.devicesChanged = genDelta.devicesChanged || devices_.size() != reconciled.size() ||
                           !std::equal(devices_.begin(), devices_.end(), reconciled.begin(), sameDevice);
    if (delta.devicesChanged) devices_ = std::move(reconciled);
    delta.newlyDiscovered = std::move(newDevices);

    std::vector<sdk::Issue> issues;
    issues.reserve(warnings.size());
    for (const sdk::HubWarning& w : warnings) issues.push_back(issueFromWarning(w));

    const bool issuesDiffer = issues.size() != lastIssues_.size() ||
                              !std::equal(issues.begin(), issues.end(), lastIssues_.begin(), sameIssue);
    if (issuesDiffer) {
        lastIssues_ = issues;
        delta.issuesChanged = std::move(issues);
    } else if (genDelta.issuesChanged.has_value()) {
        delta.issuesChanged = std::move(genDelta.issuesChanged);
    }
    return delta;
}

ReconciliationDelta EditorRuntimeReconciler::resetProject() {
    ReconciliationDelta delta;
    delta.devicesChanged = !devices_.empty();
    const bool hadIssues = !lastIssues_.empty();
    lastRunGeneration_ = 0;
    devices_.clear();
    lastIssues_.clear();
    if (hadIssues) delta.issuesChanged = std::vector<sdk::Issue>{};
    return delta;
}

}  // namespace wpiemu::app::editor
