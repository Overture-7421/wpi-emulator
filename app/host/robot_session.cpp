#include "host/robot_session.h"

#include <algorithm>
#include <sstream>

#include "host/robot_process_host.h"
#include "wpiemu/core/config/config_validator.h"
#include "wpiemu/core/launcher/launch_diagnosis.h"
#include "wpiemu/core/physics/box3d_world.h"
#include "wpiemu/core/runtime/physics_wiring.h"
#include "wpiemu/sdk/game/default_field.h"

namespace wpiemu::app::host {

using namespace wpiemu::sdk;
namespace launcher = core::launcher;
namespace runtime = core::runtime;

namespace {

std::string describeIssues(const std::vector<Issue>& issues, std::size_t limit) {
    std::ostringstream out;
    std::size_t shown = 0, errors = 0;
    for (const Issue& i : issues)
        if (i.severity == Severity::Error) ++errors;
    for (const Issue& i : issues) {
        if (i.severity != Severity::Error) continue;
        if (shown++ >= limit) break;
        out << "\n  - " << (i.path.empty() ? "" : i.path + ": ") << i.message;
    }
    if (errors > shown) out << "\n  - ... and " << (errors - shown) << " more";
    return out.str();
}

}  // namespace

// ---- field -----------------------------------------------------------------------------------------------------------------------

std::shared_ptr<const FieldDescription> describeField(IGameModule* module) {
    if (module == nullptr) return std::make_shared<const FieldDescription>(defaultFieldDescription());
    auto world = core::physics::createBox3dWorld(PhysicsConfig{});
    if (!world) return nullptr;
    auto field = module->createField(*world);
    if (!field) return nullptr;
    auto description = std::make_shared<const FieldDescription>(field.value()->description());
    return description;   // `field` is destroyed before `world`
}

StartPlacement startPlacementFor(const FieldDescription* field,
                                 const std::optional<RobotStartPose>& configured) {
    if (configured) return {configured->xM, configured->yM, configured->headingRad};
    if (field == nullptr || field->lengthM <= 0.f || field->widthM <= 0.f) return {};
    return {std::min(2.0f, field->lengthM * 0.15f), field->widthM * 0.5f};
}

// ---- construction -----------------------------------------------------------------------------------------------------------------

RobotSession::RobotSession() : process_(std::make_unique<RobotProcessHost>()) {}

const std::string& RobotSession::endpoint() const { return process_->endpoint(); }

namespace {

Result<std::unique_ptr<runtime::SimulationSession>> buildSession(const Registries& reg, RobotConfig config, ILogger& logger, ISoundCueSink& sounds,
                                                                  const FieldDescription* field) {
    runtime::SessionParts parts;
    parts.world = core::physics::createBox3dWorld(config.sim.physics);
    if (!parts.world) return makeError(ErrorCode::Internal, "the physics world could not be created (invalid physics settings)");
    parts.fallbackField = createDefaultField;   // core-only mode: a generic FRC field instead of an empty world
    const StartPlacement start = startPlacementFor(field, config.startPose);
    core::physics::ChassisPlacement placement;
    placement.xM = start.xM;
    placement.yM = start.yM;
    placement.yawRad = start.headingRad;
    parts.config = std::move(config);
    parts.mechanisms = reg.mechanisms;
    parts.drivetrains = reg.drivetrains;
    parts.tireModels = reg.tireModels;
    parts.plugins = reg.plugins;
    parts.logger = &logger;
    parts.sounds = &sounds;
    parts.chassisBuilder = runtime::physicsChassisBuilder(placement);
    parts.coupling = std::make_unique<runtime::PhysicsCouplingDriver>();
    return runtime::SessionBuilder::build(std::move(parts));
}

}  // namespace

Result<std::unique_ptr<RobotSession>> RobotSession::start(const Registries& reg, RobotConfig config, Options options) {
    if (reg.plugins == nullptr || reg.mechanisms == nullptr || reg.drivetrains == nullptr || reg.tireModels == nullptr || reg.registrar == nullptr ||
        reg.pipeline == nullptr || reg.json == nullptr)
        return makeError(ErrorCode::InvalidArgument, "incomplete registries");

    std::unique_ptr<RobotSession> self(new RobotSession());
    ILogger& log = self->process_->logger();
    self->options_ = options;
    self->status_.mode = options.mode;

    // ---- project, toolchain and extension: cheap checks first, with actionable messages ----
    auto prepRes = RobotProcessHost::prepareProject(reg, config, options, log);
    if (!prepRes) return prepRes.error();
    PreparedProjectLaunch prep = std::move(prepRes).value();
    self->options_.extensionLibrary = prep.resolvedExtension;

    // ---- config: defaults, validation ----
    if (prep.expectedWpilibYear > 0) config.project.wpilibYear = prep.expectedWpilibYear;
    auto loaded = reg.pipeline->process(std::move(config));
    if (!loaded) return makeError(loaded.error().code, "The robot configuration cannot be used: " + loaded.error().message);
    self->issues_ = loaded.value().issues;
    RobotConfig cfg = std::move(loaded.value().config);
    self->wpilibYear_ = cfg.project.wpilibYear > 0 ? cfg.project.wpilibYear : (prep.season != nullptr ? prep.season->year : 0);
    cfg.sim.physics.workerCount = std::max(1, options.physicsWorkers);   // the machine's choice, not a model property
    log.info("session", "physics worker threads: " + std::to_string(cfg.sim.physics.workerCount));
    if (!loaded.value().valid()) {
        if (options.mode == SessionMode::Run)
            return makeError(ErrorCode::InvalidState, "The robot configuration has errors that must be fixed before the robot can run:" +
                                                          describeIssues(self->issues_, 5));
        log.warn("config", "the robot configuration has errors; discovery runs anyway:" + describeIssues(self->issues_, 5));
    }

    // ---- game plugin by season ----
    IGameModule* module = core::config::selectPlugin(cfg, *reg.plugins);
    if (module != nullptr) {
        if (Status s = reg.registrar->ensureRegistered(*module); !s) return makeError(s.error().code, "game plugin: " + s.error().message);
        log.info("session", "game plugin: " + module->metadata().displayName + " (" + module->metadata().id + ")");
    } else {
        log.info("session", cfg.project.wpilibYear > 0
                                ? "no game plugin for season " + std::to_string(cfg.project.wpilibYear) + ": core features only (chassis, drivetrain, mechanisms)"
                                : "no game plugin selected: core features only");
    }
    self->module_ = module;

    // ---- simulation session ----
    const std::shared_ptr<const FieldDescription> field = describeField(module);
    auto built = buildSession(reg, cfg, log, self->cues_, field.get());
    if (!built && options.mode == SessionMode::Armed) {
        // An armed session only needs the device hub until the simulation starts: fall back to the bare chassis when the full model cannot be built.
        log.warn("session", "the robot model could not be built (" + built.error().message + "); discovering with an empty model");
        RobotConfig bare = cfg;
        bare.mechanisms.clear();
        bare.drivetrain.spec.wheels.clear();
        bare.drivetrain.mappings.clear();
        bare.chassis = sdk::ChassisSpec{};
        built = buildSession(reg, std::move(bare), log, self->cues_, field.get());
    }
    if (!built) return makeError(built.error().code, "The simulation could not be built: " + built.error().message);
    self->session_ = std::move(built).value();
    self->session_->setStartPlacement(options.startPose);
    self->session_->setDriverStation(options.driverStation);

    // ---- IPC server + sim thread ----
    if (Status s = self->process_->startAcceptor(); !s) return s.error();

    runtime::RunnerOptions ro;
    ro.timeScale = options.timeScale;
    ro.startPaused = options.startPaused;
    ro.discoveryOnly = options.mode == SessionMode::Armed;
    ro.awaitProgramStart = true;
    ro.preferredWatchdogMs = options.watchdogMs;
    ro.expectedWpilibYear = prep.expectedWpilibYear;
    ro.allowWpilibYearMismatch = options.allowWpilibYearMismatch;
    ro.expectedWpilibVersion = prep.expectedWpilibVersion;
    ro.photonVersion = prep.photonVersion;
    self->runner_ = std::make_unique<runtime::SessionRunner>(*self->session_, self->process_->inbox(), self->slot_, log, ro);
    self->runner_->setDriverStation(options.driverStation);
    self->runner_->start();

    // ---- robot launch ----
    if (prep.expectedWpilibYear <= 0) prep.expectedWpilibYear = cfg.project.wpilibYear;
    if (Status s = self->process_->launchProcess(reg, options, prep); !s) return s.error();
    log.info("session", std::string(options.mode == SessionMode::Armed ? "launching the robot (armed)" : "starting the robot") +
                            " (" + prep.language + ")");
    self->status_.process = ProcessState::Starting;
    self->status_.link = LinkState::Connecting;
    self->status_.detail = "Building and starting the robot project...";
    return self;
}

// ---- state --------------------------------------------------------------------------------------------------------------------

std::string RobotSession::outputTail() const { return process_->outputTail(); }

std::vector<sdk::SessionLogEntry> RobotSession::takeLogs(std::size_t maxEntries) { return process_->takeLogs(maxEntries); }
std::vector<sdk::SoundCue> RobotSession::takeSoundCues(std::size_t maxCues) { return cues_.take(maxCues); }

void RobotSession::fail(ProcessState process, LinkState link, std::string detail) {
    status_.process = process;
    status_.link = link;
    status_.detail = std::move(detail);
    if (const launcher::LaunchProblem problem = launcher::diagnoseLaunchOutput(status_.detail); problem.any()) {
        status_.problem = launcher::launchProblemId(problem.code);
        status_.problemFields = {{"found", problem.found}, {"expected", problem.expected}, {"jvmPath", problem.jvmPath},
                                 {"runtimePath", problem.runtimePath}, {"line", problem.detail}};
    }
    failed_ = true;
    process_->logger().error("session", status_.detail);
    beginTeardown(false);
}

SessionStatus RobotSession::status() {
    std::lock_guard lock(statusMutex_);
    SessionStatus& s = status_;
    s.mode = options_.mode;
    if (failed_) return s;

    const runtime::RunnerState rs = runner_->state();
    const bool linked = rs == runtime::RunnerState::Running || rs == runtime::RunnerState::Paused || rs == runtime::RunnerState::RobotStalled;
    s.programStarted = linked && runner_->programStarted();
    s.simulating = linked && !runner_->armed();
    if (linked) seenConnection_ = true;

    if (stopRequested_) {
        s.process = teardownDone_ ? ProcessState::Exited : ProcessState::Stopping;
        s.link = LinkState::Disconnected;
        s.programStarted = false;
        s.simulating = false;
        s.exitCode = 0;
        s.detail = teardownDone_ ? "Stopped" : "Stopping the robot...";
        return s;
    }

    if (const std::string refusal = runner_->refusal(); !refusal.empty()) {
        const bool protocolMismatch = refusal.find("protocol version") != std::string::npos;
        fail(ProcessState::FailedToStart, LinkState::ProtocolMismatch,
             protocolMismatch
                 ? "The HALSim extension speaks an incompatible protocol (" + refusal + "). Rebuild or reinstall the emulator so the app and halsim_wpiemu match."
                 : "The HALSim extension was refused (" + refusal +
                       "). Install the extension built for this project or explicitly override WPIEMU_EXTENSION.");
        if (refusal.starts_with("WPILib year ")) s.problem = "season_mismatch";
        return s;
    }

    const launcher::LaunchStatus launch = process_->launcher()->status();
    const bool processEnded = launch.phase == launcher::LaunchPhase::Failed || launch.phase == launcher::LaunchPhase::Exited ||
                              launch.phase == launcher::LaunchPhase::Stopped;
    if (processEnded) {
        const int code = launch.exit ? launch.exit->exitCode : -1;
        s.exitCode = code;
        s.link = LinkState::Disconnected;
        s.programStarted = false;
        s.simulating = false;
        if (seenConnection_) {
            if (launch.phase == launcher::LaunchPhase::Failed) {
                fail(ProcessState::Crashed, LinkState::Disconnected,
                     "The robot process crashed or failed (" + launch.detail + ")." + outputTail());
                s.exitCode = code;
            } else {
                s.process = ProcessState::Exited;
                s.detail = "The robot program ended";
                failed_ = true;   // terminal
                beginTeardown(false);
            }
        } else {
            fail(ProcessState::FailedToStart, LinkState::Disconnected,
                 "The robot project ended before the HALSim extension connected (" + launch.detail + ")." + outputTail());
            s.exitCode = code;
        }
        return s;
    }

    if (linked) {
        s.process = ProcessState::Running;
        s.link = rs == runtime::RunnerState::RobotStalled ? LinkState::Stalled : LinkState::Connected;
        s.detail = rs == runtime::RunnerState::RobotStalled ? "The robot stopped answering (stalled)"
                                                            : (s.programStarted ? "Connected" : "Connected, the robot program is starting...");
        return s;
    }

    if (seenConnection_) {
        s.process = ProcessState::Running;
        s.link = LinkState::Disconnected;
        s.detail = "The robot disconnected from the emulator";
        return s;
    }

    const auto waited = std::chrono::steady_clock::now() - process_->startedAt();
    if (waited > options_.handshakeTimeout) {
        fail(ProcessState::FailedToStart, LinkState::HandshakeTimeout,
             "The robot project is running but the HALSim extension did not connect within " +
                 std::to_string(std::chrono::duration_cast<std::chrono::seconds>(options_.handshakeTimeout).count()) +
                 " s. Check the console for errors (extension not loaded, antivirus, or a blocked named pipe)." + outputTail());
        return s;
    }
    s.process = ProcessState::Starting;
    s.link = LinkState::Connecting;
    s.detail = launch.phase == launcher::LaunchPhase::Building ? "Building the robot project..." : "Building and starting the robot project...";
    return s;
}

// ---- stop / teardown ------------------------------------------------------------------------------------------------------------

void RobotSession::requestStop() {
    if (stopRequested_.exchange(true)) return;
    beginTeardown(true);
}

void RobotSession::beginTeardown(bool protocolStop) {
    if (teardownStarted_.exchange(true)) return;
    if (protocolStop && runner_) {
        proto::SimControl stop;
        stop.command = proto::SimCommand::Stop;
        runner_->control(stop);
    }
    teardownThread_ = std::thread([this] { teardown(); });
}

void RobotSession::teardown() {
    // 1. Give the robot a moment to leave by itself after the protocol Stop (the extension resumes HAL time and says goodbye).
    const auto deadline = std::chrono::steady_clock::now() + options_.stopGrace;
    while (runner_ && std::chrono::steady_clock::now() < deadline && runner_->state() != runtime::RunnerState::Stopped)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    // 2. The robot keeps running in real time after the extension left: end the whole process tree.
    process_->stopProcess(std::chrono::milliseconds(200));
    // Stop accepting and join IPC producers before disposing of their consumer / pending owners.
    process_->stopAcceptorAndInbox();
    if (runner_) runner_->stop();
    teardownDone_ = true;
}

void RobotSession::waitUntilFinished() {
    if (teardownThread_.joinable()) teardownThread_.join();
}

RobotSession::~RobotSession() {
    stopRequested_ = true;
    beginTeardown(runner_ != nullptr);
    waitUntilFinished();
    runner_.reset();
    process_.reset();
}

}  // namespace wpiemu::app::host
