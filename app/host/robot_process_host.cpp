#include "host/robot_process_host.h"

#include <algorithm>
#include <deque>
#include <mutex>

#include "wpiemu/core/launcher/extension_locator.h"
#include "wpiemu/core/launcher/jdk_policy.h"
#include "wpiemu/core/launcher/output_level.h"
#include "wpiemu/core/launcher/project_inspector.h"
#include "wpiemu/ipc/binary_codec.h"
#include "wpiemu/ipc/endpoint.h"
#include "wpiemu/ipc/local_ipc.h"
#include "wpiemu/sdk/core/environment.h"
#include "wpiemu/sdk/core/strings.h"

namespace wpiemu::app::host {

using namespace wpiemu::sdk;
namespace fs = std::filesystem;
namespace launcher = core::launcher;
namespace runtime = core::runtime;

namespace {

constexpr bool kWindows = fs::path::preferred_separator == '\\';
constexpr std::size_t kMaxQueuedLogs = 50000;
constexpr std::size_t kTailLines = 40;

std::int64_t wallMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

std::string detectLanguage(const fs::path& dir, const std::string& configured) {
    if (configured == "java" || configured == "cpp") return configured;
    std::error_code ec;
    if (fs::exists(dir / "src" / "main" / "cpp", ec) && !fs::exists(dir / "src" / "main" / "java", ec)) return "cpp";
    return "java";
}

// The JDK Gradle runs with: the first of launcher::kJdkSources that is present. Empty means `java` on PATH.
fs::path pickJdkHome(const Options& options, int wpilibYear, std::string_view installFolder) {
    std::optional<launcher::WpilibInstall> install;
    if (!options.wpilibHome.empty()) install = launcher::wpilibInstallAt(options.wpilibHome, wpilibYear);
    else if (wpilibYear > 0) install = launcher::findWpilibInstall(wpilibYear, {}, installFolder);
    const std::optional<std::string> javaHomeEnv = sdk::readEnvironment("JAVA_HOME");
    for (const launcher::JdkSource source : launcher::kJdkSources) {
        switch (source) {
            case launcher::JdkSource::Setting:
                if (!options.javaHome.empty()) return options.javaHome;
                break;
            case launcher::JdkSource::WpilibInstall:
                if (install && !install->jdkHome.empty()) return install->jdkHome;
                break;
            case launcher::JdkSource::JavaHome:
                if (javaHomeEnv && !javaHomeEnv->empty()) {
                    std::error_code ec;
                    const fs::path candidate(*javaHomeEnv);
                    if (fs::is_regular_file(candidate / "bin" / (kWindows ? "java.exe" : "java"), ec) ||
                        fs::is_regular_file(candidate / "bin" / (kWindows ? "java" : "java.exe"), ec))
                        return candidate;
                }
                break;
            case launcher::JdkSource::Path:
            case launcher::JdkSource::WpilibOtherSeason:
            case launcher::JdkSource::Managed:
                break;
        }
    }
    return {};
}

}  // namespace

void applyEnvironmentLaunchOptions(Options& options) {
    const std::string extEnv = sdk::readEnvironment("WPIEMU_EXTENSION").value_or(std::string());
    if (!options.extensionLibrary.empty() || !extEnv.empty()) options.allowWpilibYearMismatch = true;
    if (sdk::readEnvironment("WPIEMU_LAUNCH_MODE").value_or(std::string()) == "direct")
        options.launchMode = launcher::LaunchMode::ExternalDirect;
    if (sdk::parseBool(sdk::readEnvironment("WPIEMU_GRADLE_OFFLINE").value_or(std::string())).value_or(false))
        options.gradleOffline = true;
    if (sdk::parseBool(sdk::readEnvironment("WPIEMU_PRESTART_POLLING").value_or(std::string())).value_or(false))
        options.preStartPolling = true;
}

class RobotProcessHost::LogQueue {
public:
    void add(SessionLogEntry entry) {
        std::lock_guard lock(mutex_);
        if (entry.stream != LogStream::Emulator) {
            tail_.push_back(entry.text);
            if (tail_.size() > kTailLines) tail_.pop_front();
        }
        queue_.push_back(std::move(entry));
        if (queue_.size() > kMaxQueuedLogs) {
            queue_.pop_front();
            ++dropped_;
        }
    }

    std::vector<SessionLogEntry> take(std::size_t max) {
        std::lock_guard lock(mutex_);
        std::vector<SessionLogEntry> out;
        const std::size_t n = std::min(max, queue_.size());
        out.reserve(n + 1);
        if (dropped_ > 0) {
            SessionLogEntry note;
            note.timestampMs = wallMs();
            note.level = LogLevel::Warn;
            note.stream = LogStream::Emulator;
            note.source = "log";
            note.text = std::to_string(dropped_) +
                        " console line(s) were dropped (the robot logs faster than the UI reads)";
            out.push_back(std::move(note));
            dropped_ = 0;
        }
        for (std::size_t i = 0; i < n; ++i) {
            out.push_back(std::move(queue_.front()));
            queue_.pop_front();
        }
        return out;
    }

    std::string tail() const {
        std::lock_guard lock(mutex_);
        std::string out;
        for (const std::string& l : tail_) out += "\n  " + l;
        return out;
    }

private:
    mutable std::mutex mutex_;
    std::deque<SessionLogEntry> queue_;
    std::deque<std::string> tail_;
    std::size_t dropped_ = 0;
};

class RobotProcessHost::OutputSink final : public launcher::ILogSink {
public:
    explicit OutputSink(LogQueue& queue) : queue_(queue) {}
    void line(launcher::OutputStream stream, std::string_view text) override {
        SessionLogEntry e;
        e.timestampMs = wallMs();
        e.stream = stream == launcher::OutputStream::Stderr ? LogStream::Stderr : LogStream::Stdout;
        e.level = launcher::classifyOutputLine(stream, text);
        e.source = stream == launcher::OutputStream::Stderr ? "robot.stderr" : "robot";
        e.text = std::string(text);
        queue_.add(std::move(e));
    }

private:
    LogQueue& queue_;
};

class RobotProcessHost::QueueLogger final : public ILogger {
public:
    explicit QueueLogger(LogQueue& queue) : queue_(queue) {}
    void log(LogLevel level, std::string_view category, std::string_view message) override {
        if (level == LogLevel::Trace) return;
        SessionLogEntry e;
        e.timestampMs = wallMs();
        e.level = level;
        e.stream = LogStream::Emulator;
        e.source = std::string(category);
        e.text = std::string(message);
        queue_.add(std::move(e));
    }

private:
    LogQueue& queue_;
};

RobotProcessHost::RobotProcessHost()
    : logs_(std::make_unique<LogQueue>()),
      logger_(std::make_unique<QueueLogger>(*logs_)),
      sink_(std::make_unique<OutputSink>(*logs_)) {}

RobotProcessHost::~RobotProcessHost() {
    stopProcess(std::chrono::milliseconds(500));
    stopAcceptorAndInbox();
}

ILogger& RobotProcessHost::logger() { return *logger_; }

std::vector<SessionLogEntry> RobotProcessHost::takeLogs(std::size_t maxEntries) { return logs_->take(maxEntries); }

std::string RobotProcessHost::outputTail() const { return logs_->tail(); }

Result<PreparedProjectLaunch> RobotProcessHost::prepareProject(const Registries& reg, const RobotConfig& config,
                                                               const Options& options, ILogger& log) {
    if (reg.json == nullptr) return makeError(ErrorCode::InvalidArgument, "incomplete registries for robot launch");

    std::error_code ec;
    if (options.projectDir.empty() || !fs::is_directory(options.projectDir, ec))
        return makeError(ErrorCode::NotFound, "The robot project folder does not exist: " + options.projectDir.string());
    const fs::path wrapper = launcher::gradleWrapperPath(options.projectDir, kWindows);
    if (!fs::exists(wrapper, ec))
        return makeError(ErrorCode::NotFound,
                         "This project has no Gradle wrapper (" + wrapper.filename().string() +
                             "), so the emulator cannot launch it. Use a standard WPILib project (it contains gradlew and gradlew.bat).");

    const auto projectReport = launcher::ProjectInspector(*reg.json).inspect(options.projectDir);
    PreparedProjectLaunch prep;
    prep.expectedWpilibYear = projectReport ? projectReport.value().wpilibYear : 0;
    if (projectReport) {
        prep.expectedWpilibVersion = projectReport.value().gradleRioVersion;
        prep.photonVersion = projectReport.value().photonLibVersion();
    }

    prep.season = reg.seasons != nullptr ? reg.seasons->find(prep.expectedWpilibYear) : nullptr;
    if (prep.season == nullptr && reg.seasons != nullptr) {
        prep.season = reg.seasons->defaultSeason();
        if (prep.expectedWpilibYear > 0 && prep.season != nullptr)
            log.warn("session", "WPILib " + std::to_string(prep.expectedWpilibYear) +
                                    " has no season pack; launching like the default season " +
                                    std::to_string(prep.season->year));
        else if (prep.expectedWpilibYear == 0 && prep.season != nullptr)
            log.warn("session", "The WPILib year could not be determined from the project; trying the default season " +
                                    std::to_string(prep.season->year));
    }

    fs::path resolvedExtension = options.extensionLibrary;
    if (!resolvedExtension.empty()) {
        if (!fs::exists(resolvedExtension, ec))
            return makeError(ErrorCode::NotFound,
                             "The HALSim extension (" + resolvedExtension.string() +
                                 ") was not found. Reinstall the emulator, build the halsim_wpiemu target, or set WPIEMU_EXTENSION.");
    } else {
        const int extensionYear =
            prep.season != nullptr ? prep.season->year
                                   : (prep.expectedWpilibYear > 0 ? prep.expectedWpilibYear : config.project.wpilibYear);
        const fs::path buildTree = (extensionYear > 0 && extensionYear == options.extensionSearch.buildTreeSeason)
                                       ? options.extensionSearch.buildTreeLibrary
                                       : fs::path();
        resolvedExtension = launcher::locateHalsimExtension(options.extensionSearch.applicationDir, &sdk::readEnvironment,
                                                            extensionYear, buildTree);
        if (resolvedExtension.empty())
            return makeError(ErrorCode::NotFound,
                             "No HALSim extension for WPILib " + std::to_string(extensionYear) +
                                 " is installed. Reinstall the emulator or set WPIEMU_EXTENSION.");
    }
    prep.resolvedExtension = std::move(resolvedExtension);
    prep.language = detectLanguage(options.projectDir, config.project.language);
    const int jdkYear = prep.expectedWpilibYear > 0 ? prep.expectedWpilibYear : config.project.wpilibYear;
    prep.javaHome = pickJdkHome(options, jdkYear,
                                prep.season != nullptr ? std::string_view(prep.season->installFolder) : std::string_view());
    return prep;
}

Status RobotProcessHost::startAcceptor() {
    const ipc::ConnectionEndpoint ep = ipc::ConnectionEndpoint::generate();
    auto server = ipc::makeLocalServer(ep);
    if (!server) return makeError(server.error().code, "cannot open the IPC endpoint: " + server.error().message);
    acceptor_ = std::make_unique<runtime::RobotLinkAcceptor>(
        std::move(server).value(), std::make_shared<ipc::BinaryMessageCodec>(), inbox_, logger_.get());
    if (Status s = acceptor_->start(); !s)
        return makeError(s.error().code, "cannot listen for the robot: " + s.error().message);
    endpoint_ = acceptor_->endpoint();
    return okStatus();
}

Status RobotProcessHost::launchProcess(const Registries& reg, const Options& options,
                                       const PreparedProjectLaunch& prepared) {
    std::error_code ec;
    launcher::LaunchRequest req;
    req.projectDir = options.projectDir;
    req.language = prepared.language;
    req.wpilibYear = prepared.expectedWpilibYear;
    if (prepared.season != nullptr) req.launchProfile = prepared.season->launchProfile;
    req.mode = options.launchMode;
    req.release = options.release;
    req.extensionLibrary = prepared.resolvedExtension;
    req.ipcEndpoint = endpoint_;
    req.scratchDir = options.scratchDir.empty() ? fs::temp_directory_path() / "wpiemu" : options.scratchDir;
    req.javaHome = prepared.javaHome;
    req.gradleOffline = options.gradleOffline;
    req.realtimeClock = options.realtimeClock;
    req.extraGradleArgs = options.extraGradleArgs;
    req.extraEnv[sdk::env_names::kLiveDiscovery] = options.preStartPolling ? "1" : "0";
    for (const auto& [k, v] : options.extraEnv) req.extraEnv[k] = v;
    fs::create_directories(req.scratchDir, ec);

    launcher_ = std::make_unique<launcher::RobotLauncher>(launcher::systemProcessFactory(), *reg.json, *logger_);
    startedAt_ = std::chrono::steady_clock::now();
    if (Status s = launcher_->launch(req, *sink_); !s)
        return makeError(s.error().code, "The robot could not be launched: " + s.error().message);
    return okStatus();
}

void RobotProcessHost::stopProcess(std::chrono::milliseconds grace) {
    if (launcher_) {
        launcher_->stop(grace);
        launcher_.reset();
    }
}

void RobotProcessHost::stopAcceptorAndInbox() {
    if (acceptor_) {
        acceptor_->stop();
        acceptor_.reset();
    }
    inbox_.close();
}

}  // namespace wpiemu::app::host
