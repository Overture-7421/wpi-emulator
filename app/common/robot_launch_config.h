#pragma once

// Shared robot-project launch preparation in app/common used by both solo RealRuntimeHost and
// multiplayer MultiplayerPanelModel so registries, JDK resolution + blocked diagnostics, HALSim
// extension search (including build-tree fallback), and physics workers are assembled once.

#include <QString>

#include <filesystem>

#include "common/app_services.h"
#include "common/real_runtime_host.h"
#include "host/robot_session.h"

namespace wpiemu::app {

struct ProjectLaunchPlan {
    host::Registries registries;
    host::Options options;
    QString blockedReason;
    QString blockedProblem;

    bool blocked() const { return !blockedReason.isEmpty(); }
};

std::filesystem::path locateInstalledHalsimExtension(int wpilibYear, const std::filesystem::path& appDir = {});
void applyInstalledExtensionSearch(host::Options& options, const std::filesystem::path& appDir = {});

RealRuntimeOptions::ToolchainOverrides resolveToolchainOverrides(const AppSettingsData& settings,
                                                                 const ToolchainChecker& toolchain,
                                                                 const ToolchainInput& input);

host::Registries makeHostRegistries(AppServices& services);

ProjectLaunchPlan prepareProjectLaunchPlan(AppServices& services, const QString& projectPath,
                                           const ProjectInspection& inspection,
                                           const std::filesystem::path& appDir = {});

}  // namespace wpiemu::app
