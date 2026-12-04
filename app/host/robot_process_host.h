#pragma once

// Shared Qt-free robot-process launch, IPC acceptor, and log-capture host used by both solo
// RobotSession and multiplayer MultiplayerRobotBridge.

#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "host/robot_session.h"
#include "wpiemu/core/launcher/robot_launcher.h"
#include "wpiemu/core/runtime/robot_link.h"
#include "wpiemu/sdk/core/logger.h"
#include "wpiemu/sdk/core/result.h"
#include "wpiemu/sdk/season/season_registry.h"
#include "wpiemu/sdk/telemetry/session_status.h"

namespace wpiemu::app::host {

// Applies advanced environment overrides (WPIEMU_EXTENSION, WPIEMU_LAUNCH_MODE, WPIEMU_GRADLE_OFFLINE,
// WPIEMU_PRESTART_POLLING) to launch Options so callers do not repeat environment parsing.
void applyEnvironmentLaunchOptions(Options& options);

struct PreparedProjectLaunch {
    int expectedWpilibYear = 0;
    std::string expectedWpilibVersion;
    std::string photonVersion;
    const sdk::SeasonProfile* season = nullptr;
    std::filesystem::path resolvedExtension;
    std::string language;
    std::filesystem::path javaHome;
};

class RobotProcessHost {
public:
    RobotProcessHost();
    ~RobotProcessHost();

    RobotProcessHost(const RobotProcessHost&) = delete;
    RobotProcessHost& operator=(const RobotProcessHost&) = delete;

    // Validates project folder + Gradle wrapper, inspects WPILib/PhotonLib versions, selects the
    // matching SeasonProfile, locates the HALSim extension, detects language, and resolves JDK home.
    static sdk::Result<PreparedProjectLaunch> prepareProject(const Registries& reg, const sdk::RobotConfig& config,
                                                             const Options& options, sdk::ILogger& logger);

    // Opens a fresh local IPC server and starts accepting robot connections into inbox().
    sdk::Status startAcceptor();

    // Launches the unmodified WPILib robot project with the HALSim extension pointing at endpoint().
    sdk::Status launchProcess(const Registries& reg, const Options& options, const PreparedProjectLaunch& prepared);

    void stopProcess(std::chrono::milliseconds grace);
    void stopAcceptorAndInbox();

    sdk::ILogger& logger();
    core::runtime::MessageInbox& inbox() { return inbox_; }
    const std::string& endpoint() const { return endpoint_; }
    core::launcher::RobotLauncher* launcher() { return launcher_.get(); }
    const core::launcher::RobotLauncher* launcher() const { return launcher_.get(); }
    std::chrono::steady_clock::time_point startedAt() const { return startedAt_; }

    std::vector<sdk::SessionLogEntry> takeLogs(std::size_t maxEntries = 2000);
    std::string outputTail() const;

private:
    class LogQueue;
    class OutputSink;
    class QueueLogger;

    std::unique_ptr<LogQueue> logs_;
    std::unique_ptr<QueueLogger> logger_;
    std::unique_ptr<OutputSink> sink_;

    core::runtime::MessageInbox inbox_;
    std::unique_ptr<core::runtime::RobotLinkAcceptor> acceptor_;
    std::unique_ptr<core::launcher::RobotLauncher> launcher_;
    std::string endpoint_;
    std::chrono::steady_clock::time_point startedAt_{};
};

}  // namespace wpiemu::app::host
