#include "common/robot_launch_config.h"

#include <QCoreApplication>
#include <QStringList>

#include <thread>

#include "wpiemu/core/launcher/extension_locator.h"
#include "wpiemu/core/physics/box3d_world.h"
#include "wpiemu/sdk/core/environment.h"

#ifndef WPIEMU_BUILD_EXTENSION_PATH
#define WPIEMU_BUILD_EXTENSION_PATH ""
#endif
#ifndef WPIEMU_BUILD_EXTENSION_YEAR
#define WPIEMU_BUILD_EXTENSION_YEAR 0
#endif

namespace wpiemu::app {
namespace {

std::filesystem::path resolveAppDir(const std::filesystem::path& appDir) {
    if (!appDir.empty()) return appDir;
    return QCoreApplication::instance()
               ? std::filesystem::path(QCoreApplication::applicationDirPath().toStdU16String())
               : std::filesystem::path();
}

std::filesystem::path toFsPath(const QString& text) {
    return text.isEmpty() ? std::filesystem::path() : std::filesystem::path(text.toStdU16String());
}

}  // namespace

std::filesystem::path locateInstalledHalsimExtension(int wpilibYear, const std::filesystem::path& appDir) {
    const std::filesystem::path effectiveAppDir = resolveAppDir(appDir);
    const std::filesystem::path buildTree = wpilibYear == WPIEMU_BUILD_EXTENSION_YEAR
                                                ? std::filesystem::path(WPIEMU_BUILD_EXTENSION_PATH)
                                                : std::filesystem::path();
    // The packaged-layout contract of docs/releasing.md (WPIEMU_EXTENSION, WPIEMU_EXTENSION_DIR, install layouts, build tree).
    return core::launcher::locateHalsimExtension(effectiveAppDir, &sdk::readEnvironment, wpilibYear, buildTree);
}

void applyInstalledExtensionSearch(host::Options& options, const std::filesystem::path& appDir) {
    options.extensionSearch.applicationDir = resolveAppDir(appDir);
    options.extensionSearch.buildTreeLibrary = std::filesystem::path(WPIEMU_BUILD_EXTENSION_PATH);
    options.extensionSearch.buildTreeSeason = WPIEMU_BUILD_EXTENSION_YEAR;
}

RealRuntimeOptions::ToolchainOverrides resolveToolchainOverrides(const AppSettingsData& settings,
                                                                 const ToolchainChecker& toolchain,
                                                                 const ToolchainInput& input) {
    RealRuntimeOptions::ToolchainOverrides overrides;
    overrides.wpilibHome = toFsPath(settings.wpilibHome);
    const JdkResolution jdk = toolchain.resolveJdk(input);
    if (jdk.found) {
        overrides.javaHome = toFsPath(jdk.home);
    } else {
        QStringList reasons;
        for (const JdkSkip& skip : jdk.skipped) reasons << skip.reason;
        overrides.blocked = QCoreApplication::translate("AppServices", "No Java that can run this project was found.");
        if (!reasons.isEmpty()) overrides.blocked += QLatin1Char('\n') + reasons.join(QLatin1Char('\n'));
        overrides.problem = jdk.explicitFailed ? QStringLiteral("java_setting_unusable") : QStringLiteral("no_usable_java");
    }
    return overrides;
}

host::Registries makeHostRegistries(AppServices& services) {
    host::Registries reg;
    reg.plugins = &services.plugins();
    reg.seasons = &services.seasons();
    reg.mechanisms = &services.mechanisms();
    reg.drivetrains = &services.drivetrains();
    reg.tireModels = &services.tireModels();
    reg.registrar = &services.pluginRegistrar();
    reg.pipeline = &services.pipeline();
    reg.json = &services.jsonCodec();
    return reg;
}

ProjectLaunchPlan prepareProjectLaunchPlan(AppServices& services, const QString& projectPath,
                                           const ProjectInspection& inspection, const std::filesystem::path& appDir) {
    ProjectLaunchPlan plan;
    plan.registries = makeHostRegistries(services);
    plan.options.projectDir = toFsPath(projectPath);
    plan.options.scratchDir = services.appDataRoot() / "scratch";
    applyInstalledExtensionSearch(plan.options, appDir);
    plan.options.physicsWorkers = core::physics::resolveWorkerCount(
        services.settings().data().physicsThreads, std::thread::hardware_concurrency());

    const RealRuntimeOptions::ToolchainOverrides tc =
        resolveToolchainOverrides(services.settings().data(), services.toolchain(), services.toolchainInput(inspection));
    plan.options.wpilibHome = tc.wpilibHome;
    plan.options.javaHome = tc.javaHome;
    plan.blockedReason = tc.blocked;
    plan.blockedProblem = tc.problem;
    return plan;
}

}  // namespace wpiemu::app
