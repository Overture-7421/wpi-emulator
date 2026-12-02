#include "shell/editor_backend_adapter.h"

#include <algorithm>

namespace wpiemu::app {

namespace {

sdk::Severity severityFor(sdk::LogLevel level) {
    switch (level) {
        case sdk::LogLevel::Warn: return sdk::Severity::Warning;
        case sdk::LogLevel::Error: return sdk::Severity::Error;
        case sdk::LogLevel::Trace:
        case sdk::LogLevel::Debug:
        case sdk::LogLevel::Info: break;
    }
    return sdk::Severity::Info;
}

}  // namespace

EditorBackendAdapter::EditorBackendAdapter(AppServices& services, QObject* parent)
    : editor::IEditorBackend(parent), services_(services) {
    connect(&services_.session(), &ProjectSession::configChanged, this, &EditorBackendAdapter::onSessionChanged);
    connect(&services_.session(), &ProjectSession::projectChanged, this, &EditorBackendAdapter::onSessionChanged);
    connect(&services_.runtime(), &IRuntimeHost::snapshotPublished, this, &EditorBackendAdapter::onSnapshot);
    connect(&services_.runtime(), &IRuntimeHost::statusChanged, this, &EditorBackendAdapter::onStatus);
    connect(&services_.runtime(), &IRuntimeHost::logLine, this, &EditorBackendAdapter::onLog);
    lastProject_ = services_.session().path();
    lastRunGeneration_ = services_.runtime().status().runGeneration;
}

sdk::RobotConfig EditorBackendAdapter::config() const {
    if (pending_) return *pending_;
    if (const auto stored = services_.session().config()) return *stored;
    return {};
}

std::vector<sdk::DiscoveredDevice> EditorBackendAdapter::initialDevices() const {
    const auto snapshot = services_.runtime().latestSnapshot();
    if (!snapshot) return {};
    return std::vector<sdk::DiscoveredDevice>(snapshot->devices().begin(), snapshot->devices().end());
}

std::uint64_t EditorBackendAdapter::initialRunGeneration() const {
    return services_.runtime().status().runGeneration;
}

editor::EditorCatalog EditorBackendAdapter::catalog() const {
    editor::EditorCatalog out;
    services_.mechanisms().forEach([&out](const std::string&, const sdk::MechanismTemplateInfo& info) { out.mechanismTemplates.push_back(info); });
    services_.drivetrains().forEach([&out](const std::string& kind, const sdk::DrivetrainInfo& info) { out.drivetrains.push_back({kind, info}); });
    if (const sdk::IGameModule* module = services_.session().gameModule()) {
        out.pluginId = module->metadata().id;
        out.pluginDisplayName = module->metadata().displayName;
        out.pluginSchema = module->contributeConfigSchema();
        out.pluginPanels = module->contributeEditorPanels();
        out.zoneKinds = module->contributeZoneKinds();
        out.gameValues = module->contributeGameValues();
        out.fieldFrame = module->fieldFrame();
    }
    return out;
}

std::vector<sdk::Issue> EditorBackendAdapter::validate(const sdk::RobotConfig& config) const {
    return services_.validator().validate(config, services_.mechanisms(), services_.drivetrains(), services_.plugins());
}

bool EditorBackendAdapter::detecting() const {
    const HostStatus s = services_.runtime().status();
    return s.process == sdk::ProcessState::Starting || (s.process == sdk::ProcessState::Running && !s.programStarted);
}

void EditorBackendAdapter::submitConfig(const sdk::RobotConfig& config) {
    pending_ = config;
    pendingProject_ = services_.session().path();
    services_.bindRuntime(std::make_shared<const sdk::RobotConfig>(config));
}

sdk::Status EditorBackendAdapter::saveConfig() {
    ProjectSession& session = services_.session();
    if (!pending_) return sdk::okStatus();
    if (!session.hasProject() || session.path() != pendingProject_)
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "The edited project is no longer open.");
    committing_ = true;
    const SaveOutcome outcome = session.commit(*pending_, session.prefs());
    committing_ = false;
    if (!outcome.ok()) {
        emit logMessage(sdk::Severity::Error, tr("Could not save the robot configuration: %1").arg(outcome.error));
        return sdk::makeError(sdk::ErrorCode::IoError, outcome.error.toStdString());
    }
    pending_.reset();   // what is stored is now what the editor shows
    emit logMessage(sdk::Severity::Info, tr("Saved robot configuration to %1").arg(outcome.path));
    return sdk::okStatus();
}

void EditorBackendAdapter::startDetection() { services_.runtime().restart(); }

void EditorBackendAdapter::stopDetection() { services_.runtime().stop(); }

void EditorBackendAdapter::onSessionChanged() {
    if (committing_) return;
    const QString project = services_.session().path();
    if (project != lastProject_) {
        lastProject_ = project;
        lastRunGeneration_ = services_.runtime().status().runGeneration;
        emit projectSwitched();
    }
    pending_.reset();
    emit catalogChanged();
    emit configReplaced();
}

void EditorBackendAdapter::onSnapshot() {
    const auto snapshot = services_.runtime().latestSnapshot();
    if (!snapshot) return;
    const auto generation = services_.runtime().status().runGeneration;
    lastRunGeneration_ = generation;
    std::vector<sdk::DiscoveredDevice> devices(snapshot->devices().begin(), snapshot->devices().end());
    std::vector<sdk::HubWarning> warnings(snapshot->warnings().begin(), snapshot->warnings().end());
    emit runtimeObserved(generation, std::move(devices), std::move(warnings));
    emit snapshotChanged(snapshot);
}

void EditorBackendAdapter::onStatus() {
    const auto generation = services_.runtime().status().runGeneration;
    if (generation != lastRunGeneration_) {
        lastRunGeneration_ = generation;
        emit runGenerationChanged(generation);
    }
    const bool now = detecting();
    if (now == lastDetecting_) return;
    lastDetecting_ = now;
    emit detectionStateChanged(now);
}

void EditorBackendAdapter::onLog(const HostLogLine& line) {
    const QString text = line.source.isEmpty() ? line.text : QStringLiteral("[%1] %2").arg(line.source, line.text);
    emit logMessage(severityFor(line.level), text);
}

}  // namespace wpiemu::app
