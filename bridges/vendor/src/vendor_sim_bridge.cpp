#include "wpiemu/bridges/vendor/vendor_sim_bridge.h"

#include <algorithm>
#include <cmath>

#include "wpiemu/bridges/vendor/ctre_rules.h"
#include "wpiemu/sdk/devices/signals.h"

namespace wpiemu::bridges::vendor {

namespace {
constexpr const char* kCategory = "bridge.vendor";
constexpr int kNativeRetryPolls = 50;
constexpr std::size_t kMaxPendingObservations = 256;
}  // namespace

// Forwards to the real host and records what this bridge announced (needed for config read-back, bus
// observations and the time-sync advice).
class VendorSimDeviceBridge::RecordingHost final : public sdk::IBridgeHost {
public:
    RecordingHost(VendorSimDeviceBridge& owner, sdk::IBridgeHost& real) : owner_(&owner), real_(&real) {}

    sdk::DeviceId announce(const sdk::DeviceDescriptor& descriptor, std::vector<sdk::SignalSpec> signalSpecs) override {
        std::optional<std::uint32_t> position, velocity, motorFamily, neutralCoast, motorVoltage, dutyCycle;
        bool hasRotorValues = false;
        for (std::size_t i = 0; i < signalSpecs.size(); ++i) {
            if (signalSpecs[i].name == sdk::signal::kPosition)
                position = static_cast<std::uint32_t>(i);
            if (signalSpecs[i].name == sdk::signal::kVelocity)
                velocity = static_cast<std::uint32_t>(i);
            if (signalSpecs[i].name == sdk::signal::kMotorFamily)
                motorFamily = static_cast<std::uint32_t>(i);
            if (signalSpecs[i].name == sdk::signal::kNeutralCoast)
                neutralCoast = static_cast<std::uint32_t>(i);
            if (signalSpecs[i].name == sdk::signal::kMotorVoltage)
                motorVoltage = static_cast<std::uint32_t>(i);
            if (signalSpecs[i].name == sdk::signal::kDutyCycle)
                dutyCycle = static_cast<std::uint32_t>(i);
            if (signalSpecs[i].name == ctre::vsignal::kRotorPositionReported) hasRotorValues = true;
        }
        if (descriptor.family == ctre::kFamilyPhoenix6 && descriptor.type == ctre::kTypeTalonFx && hasRotorValues) {
            if (!motorFamily) {
                // The plant says which motor it simulates; applyMotorTypes tells the firmware sim (TalonFX only: a
                // TalonFXS takes its motor from its configuration, not from the simulation). It appears once the
                // motor's own values are there, so a half-built device grows in one step.
                sdk::SignalSpec spec;
                spec.name = sdk::signal::kMotorFamily;
                spec.direction = sdk::SignalDirection::Input;
                spec.type = sdk::SignalType::Double;
                motorFamily = static_cast<std::uint32_t>(signalSpecs.size());
                signalSpecs.push_back(std::move(spec));
            }
            if (!neutralCoast) {
                // Synthetic output driven by CTRE config read-back (spn::kNeutralMode: 0 = Coast, 1 = Brake).
                sdk::SignalSpec spec;
                spec.name = sdk::signal::kNeutralCoast;
                spec.direction = sdk::SignalDirection::Output;
                spec.type = sdk::SignalType::Bool;
                neutralCoast = static_cast<std::uint32_t>(signalSpecs.size());
                signalSpecs.push_back(std::move(spec));
            }
        }
        const sdk::DeviceId id = real_->announce(descriptor, std::move(signalSpecs));
        if (id.valid()) {
            auto& announced = owner_->announced_[id];
            announced.descriptor = descriptor;
            announced.positionSignal = position;
            announced.velocitySignal = velocity;
            announced.motorFamilySignal = motorFamily;
            announced.neutralCoastSignal = neutralCoast;
            announced.motorVoltageSignal = motorVoltage;
            announced.dutyCycleSignal = dutyCycle;
            if (descriptor.type == ctre::kTypeCanCoder && !owner_->options_.nativeProvider &&
                !announced.configDone) {
                announced.configDone = true;
                real_->logger().warn(
                    kCategory,
                    descriptor.key().toString() +
                        ": config read-back disabled; encoder inputs remain uncalibrated");
            }
        }
        return id;
    }
    void retire(sdk::DeviceId id) override {
        owner_->announced_.erase(id);
        owner_->configs_.erase(id);
        owner_->disabled_.erase(id);
        real_->retire(id);
    }
    sdk::ILogger& logger() override { return real_->logger(); }
    bool enableOptionalHooks() const override { return real_->enableOptionalHooks(); }
    void observeBus(sdk::DeviceId id, std::string_view busLabel) override { real_->observeBus(id, busLabel); }

private:
    VendorSimDeviceBridge* owner_;
    sdk::IBridgeHost* real_;
};

VendorSimDeviceBridge::VendorSimDeviceBridge(std::string name, std::vector<sdk::SimDeviceRule> rules,
                                             std::shared_ptr<sdk::ISimDeviceBackend> backend,
                                             VendorSimBridgeOptions options)
    : backend_(backend ? std::move(backend) : std::make_shared<NullSimDeviceBackend>()),
      options_(std::move(options)),
      incremental_(*backend_),
      guarded_(incremental_, options_.guard),
      inner_(std::move(name), std::move(rules), guarded_) {}

VendorSimDeviceBridge::~VendorSimDeviceBridge() { stop(); }

sdk::Status VendorSimDeviceBridge::start(sdk::IBridgeHost& host) {
    host_ = &host;
    recording_ = std::make_unique<RecordingHost>(*this, host);
    guarded_.setLogger(&host.logger());
    if (!options_.backendAvailable)
        host.logger().warn(kCategory, std::string(inner_.name()) +
                                          ": no HAL SimDevice backend available (WPILib binding not compiled in); "
                                          "no vendor devices will be discovered");
    sdk::Status st = inner_.start(*recording_);
    if (!st) {
        stop();
        return st;
    }
    if (options_.hooks && host.enableOptionalHooks()) {
        sdk::Status hooked = options_.hooks->install(*this);
        if (hooked) {
            hooksInstalled_ = true;
        } else {
            host.logger().warn(kCategory, "optional CTRE hook provider '" + std::string(options_.hooks->name()) +
                                              "' failed to install: " + hooked.error().message);
        }
    }
    return sdk::okStatus();
}

void VendorSimDeviceBridge::poll() {
    // May run while the robot constructor is still creating devices (live discovery): HAL SimDevice enumeration
    // only. Nothing here may enter CTRE's native sim (see readPendingConfigs).
    if (host_ == nullptr) return;
    inner_.poll();
    drainObservations();
}

void VendorSimDeviceBridge::collectOutputs(std::vector<sdk::SignalSample>& out) {
    const std::size_t startIdx = out.size();
    inner_.collectOutputs(out);
    for (std::size_t i = startIdx; i < out.size(); ++i) {
        const auto it = announced_.find(out[i].device);
        if (it == announced_.end()) continue;
        Announced& a = it->second;
        std::optional<bool> nowNeutral;
        if (a.motorVoltageSignal && out[i].signal == *a.motorVoltageSignal) {
            nowNeutral = std::abs(out[i].value) < 1e-3;
        } else if (!a.motorVoltageSignal && a.dutyCycleSignal && out[i].signal == *a.dutyCycleSignal) {
            nowNeutral = std::abs(out[i].value) < 1e-3;
        }
        if (nowNeutral) {
            if (!*nowNeutral) {
                a.isNeutral = false;
                a.everDriven = true;
                a.neutralTicks = 0;
                a.neutralRefreshStage = 0;
            } else if (!a.isNeutral) {
                a.isNeutral = true;
                a.neutralTicks = 0;
                a.neutralRefreshStage = 0;
            }
        }
    }
    // All three enter CTRE's native sim; collectOutputs is only called while the robot is quiescent.
    applyMotorTypes();
    if (!readOneConfig(&out)) {
        refreshOneNeutralMode(out);
    }
}

// The firmware sim models a Kraken X60 for every TalonFX unless told otherwise, so its current limits, its
// published motor constants and the voltage it derives in the FOC modes all describe the wrong motor when the
// robot has, say, Kraken X44 steer motors: its back-EMF then disagrees with the plant's and a swerve steer module
// can run away to free speed. The plant knows what it simulates and says so through the motorFamily input
// (frames.h); this writes the matching TalonFXSimState motor type once per device, and again whenever the plant
// changes its mind (a new mapping, a new run of the robot program).
void VendorSimDeviceBridge::applyMotorTypes() {
    if (host_ == nullptr) return;
    for (auto& [id, a] : announced_) {
        if (!a.wantedMotorType || a.wantedMotorType == a.appliedMotorType || a.motorTypeUnavailable) continue;
        if (!ensureNative()) return;  // the CTRE module is not loaded yet: keep the wish for a later tick
        if (!native_->hasPhysicsApi()) {
            a.motorTypeUnavailable = true;
            host_->logger().debug(kCategory, a.descriptor.key().toString() +
                                                 ": simulated motor type not settable (no CTRE physics API); the "
                                                 "firmware keeps its default motor");
            continue;
        }
        const std::string nativeBus = extractPhoenix6SimDeviceBus(a.descriptor.nativeName)
                                          .value_or(!a.descriptor.bus.empty() && a.descriptor.bus != sdk::kBusUnknown
                                                        ? a.descriptor.bus
                                                        : options_.configBus);
        const int status = native_->setPhysicsInput(CtreDeviceType::P6_TalonFX, a.descriptor.id, kPhysicsMotorType,
                                                    static_cast<double>(*a.wantedMotorType), nativeBus);
        if (status == 0) {
            a.appliedMotorType = a.wantedMotorType;
            host_->logger().info(kCategory, a.descriptor.key().toString() + ": simulated motor set to " +
                                                (*a.wantedMotorType == sim_motor_type::kKrakenX44 ? "Kraken X44" : "Kraken X60"));
        } else if (status != kCtreSimDeviceNotFound) {  // not found: the device may still be coming up, retry
            a.motorTypeUnavailable = true;
            host_->logger().debug(kCategory, a.descriptor.key().toString() + ": simulated motor type refused: " +
                                                 std::to_string(status) + "; the firmware keeps its default motor");
        }
    }
}

bool VendorSimDeviceBridge::ensureNative() {
    if (native_) return true;
    if (!options_.nativeProvider) return false;
    if (nativeRetryIn_ > 0) {
        --nativeRetryIn_;
        return false;
    }
    native_ = options_.nativeProvider();
    if (!native_) {  // CTRE module not loaded (yet): look again later
        nativeRetryIn_ = kNativeRetryPolls;
        return false;
    }
    return true;
}

std::size_t VendorSimDeviceBridge::readPendingConfigs(std::size_t maxDevices) {
    std::size_t n = 0;
    while (n < maxDevices && readOneConfig()) ++n;
    return n;
}

void VendorSimDeviceBridge::applyInputs(std::span<const sdk::SignalSample> samples) {
    guarded_.beginWrites();
    filtered_.clear();
    for (auto sample : samples) {
        if (disabled_.contains(sample.device)) continue;
        const auto device = announced_.find(sample.device);
        if (device != announced_.end() && device->second.motorFamilySignal &&
            *device->second.motorFamilySignal == sample.signal) {
            // Not a SimDevice value: remembered here and written natively from collectOutputs (quiescent).
            Announced& a = device->second;
            const auto family = static_cast<sdk::MotorFamily>(static_cast<int>(sample.value));
            a.wantedMotorType = ctreSimMotorTypeFor(family);
            if (!a.wantedMotorType && family != sdk::MotorFamily::Unknown && a.unsupportedFamilyLogged != family) {
                a.unsupportedFamilyLogged = family;
                host_->logger().debug(kCategory, a.descriptor.key().toString() +
                                                     ": the firmware sim has no motor type for the plant's motor; "
                                                     "it keeps its default Kraken X60");
            }
            continue;
        }
        const auto config = configs_.find(sample.device);
        if (device != announced_.end() && device->second.descriptor.type == ctre::kTypeCanCoder &&
            config != configs_.end()) {
            const auto offset = config->second.magnetOffsetRot();
            const auto clockwise = config->second.clockwisePositive();
            if (offset && std::isfinite(*offset) && clockwise) {
                const double sign = *clockwise ? -1.0 : 1.0;
                // Firmware reports sign * raw + magnetOffset. Slots carry the calibrated model
                // frame.
                if (device->second.positionSignal == sample.signal)
                    sample.value = sign * (sample.value - *offset);
                if (device->second.velocitySignal == sample.signal) sample.value *= sign;
            }
        }
        filtered_.push_back(sample);
    }
    inner_.applyInputs(filtered_);
    guarded_.endWrites();
}

void VendorSimDeviceBridge::applyLoopback(sdk::DeviceId id) {
    if (disabled_.count(id) == 0) inner_.applyLoopback(id);
}

void VendorSimDeviceBridge::stop() noexcept {
    if (hooksInstalled_ && options_.hooks) {
        options_.hooks->uninstall();
        hooksInstalled_ = false;
    }
    inner_.stop();
    guarded_.setLogger(nullptr);
    recording_.reset();
    host_ = nullptr;
    announced_.clear();
    configs_.clear();
    disabled_.clear();
    std::lock_guard lock(observationMutex_);
    observations_.clear();
}

TimeSyncAdvice VendorSimDeviceBridge::timeSyncAdvice() const {
    if (options_.timeSync == TimeSyncPolicy::Ignore || announced_.empty()) return {};
    TimeSyncAdvice advice;
    advice.paceToWallClock = true;
    advice.maxRealtimeFactor = 1.0;
    advice.pauseUnsafe = true;
    advice.reason =
        "CTRE Phoenix firmware simulation runs on the wall clock, not on HAL sim time (docs/reference/bridges.md): pace lock-step "
        "ticks to at most 1x real time while Phoenix devices are live";
    return advice;
}

void VendorSimDeviceBridge::onDeviceObserved(const CtreDeviceObservation& observation) {
    std::lock_guard lock(observationMutex_);
    if (observations_.size() < kMaxPendingObservations) observations_.push_back(observation);
}

void VendorSimDeviceBridge::setInputWritesEnabled(sdk::DeviceId id, bool enabled) {
    if (enabled) {
        disabled_.erase(id);
    } else {
        disabled_.insert(id);
    }
}

const CtreConfigSnapshot* VendorSimDeviceBridge::configOf(sdk::DeviceId id) const {
    const auto it = configs_.find(id);
    return it == configs_.end() ? nullptr : &it->second;
}

void VendorSimDeviceBridge::drainObservations() {
    std::vector<CtreDeviceObservation> batch;
    {
        std::lock_guard lock(observationMutex_);
        batch.swap(observations_);
    }
    if (batch.empty()) return;
    std::vector<CtreDeviceObservation> unresolved;
    for (auto& obs : batch) {
        bool matched = false;
        for (const auto& [id, info] : announced_) {
            const auto type = ctreDeviceTypeFromDescriptorType(info.descriptor.type);
            if (type && *type == obs.type && info.descriptor.id == obs.id) {
                inner_.observeBus(id, obs.bus);
                matched = true;
                break;
            }
        }
        if (!matched) unresolved.push_back(std::move(obs));  // the device may be announced by a later poll
    }
    if (unresolved.empty()) return;
    std::lock_guard lock(observationMutex_);
    for (auto& obs : unresolved)
        if (observations_.size() < kMaxPendingObservations) observations_.push_back(std::move(obs));
}

bool VendorSimDeviceBridge::readOneConfig(std::vector<sdk::SignalSample>* out) {
    if (host_ == nullptr || !options_.nativeProvider || announced_.empty()) return false;
    const auto wantsConfig = [this](const Announced& a) {
        return !a.configDone && a.descriptor.family == ctre::kFamilyPhoenix6 && a.configAttempts < options_.configReadAttempts;
    };
    const auto pending = std::find_if(announced_.begin(), announced_.end(),
                                      [&](const auto& kv) { return wantsConfig(kv.second); });
    if (pending == announced_.end()) return false;
    if (!ensureNative()) return false;

    Announced& a = pending->second;
    const sdk::DeviceId id = pending->first;
    const auto type = ctreDeviceTypeFromDescriptorType(a.descriptor.type);
    if (!type || !native_->hasConfigReadback()) {
        a.configDone = true;
        if (a.descriptor.type == ctre::kTypeCanCoder)
            host_->logger().warn(
                kCategory,
                a.descriptor.key().toString() +
                    ": config read-back unavailable; encoder inputs remain uncalibrated");
        return false;
    }
    ++a.configAttempts;
    const std::string configBus = extractPhoenix6SimDeviceBus(a.descriptor.nativeName)
                                      .value_or(!a.descriptor.bus.empty() && a.descriptor.bus != sdk::kBusUnknown
                                                    ? a.descriptor.bus
                                                    : options_.configBus);
    sdk::Result<std::string> text = native_->readConfigs(*type, a.descriptor.id, configBus);
    if (!text) {
        if (text.error().code == sdk::ErrorCode::Unsupported || a.configAttempts >= options_.configReadAttempts) {
            a.configDone = true;
            const auto message = a.descriptor.key().toString() +
                                 ": config read-back unavailable: " + text.error().message;
            if (a.descriptor.type == ctre::kTypeCanCoder)
                host_->logger().warn(kCategory, message + "; encoder inputs remain uncalibrated");
            else
                host_->logger().debug(kCategory, message);
        }
        return false;
    }
    CtreConfigSnapshot snapshot = CtreConfigSnapshot::parse(text.value(), native_->phoenixMajorVersion());
    if (a.descriptor.type == ctre::kTypeCanCoder &&
        (!snapshot.magnetOffsetRot() || !std::isfinite(*snapshot.magnetOffsetRot()) ||
         !snapshot.clockwisePositive()))
        host_->logger().warn(
            kCategory, a.descriptor.key().toString() +
                           ": incomplete CANcoder calibration; encoder inputs remain uncalibrated");
    a.configDone = true;
    host_->logger().info(kCategory, a.descriptor.key().toString() + " config: " + snapshot.summary());
    const CtreConfigSnapshot& stored = configs_[id] = std::move(snapshot);
    emitNeutralCoast(id, a, stored, out);
    if (options_.onConfig) options_.onConfig(id, a.descriptor, stored);
    return true;
}

void VendorSimDeviceBridge::emitNeutralCoast(sdk::DeviceId id, Announced& a, const CtreConfigSnapshot& snapshot,
                                             std::vector<sdk::SignalSample>* out) {
    if (!a.neutralCoastSignal || out == nullptr) return;
    const std::optional<int> mode = snapshot.neutralMode();
    if (!mode) return;
    const bool coast = (*mode == 0);
    if (!a.emittedNeutralCoast || *a.emittedNeutralCoast != coast) {
        a.emittedNeutralCoast = coast;
        out->push_back({id, static_cast<std::uint16_t>(*a.neutralCoastSignal), coast ? 1.0 : 0.0});
    }
}

void VendorSimDeviceBridge::refreshOneNeutralMode(std::vector<sdk::SignalSample>& out) {
    if (options_.neutralModeRefreshTicks <= 0 || host_ == nullptr || !options_.nativeProvider || announced_.empty())
        return;
    if (options_.isRobotDisabled && !options_.isRobotDisabled()) {
        neutralRefreshCooldown_ = 0;
        for (auto& [id, a] : announced_) {
            (void)id;
            a.neutralTicks = 0;
            a.neutralRefreshStage = 0;
        }
        return;
    }

    // Bounded 2-stage check while disabled/neutral (1x and 6x neutralModeRefreshTicks: ~0.3 s and
    // ~1.8 s at 200 Hz with base=60) catches both immediate and post-braking Brake<->Coast switches.
    // In real runs (base >= 20), skip devices that were never driven (readOneConfig already read
    // their initial mode at boot) and devices already known to be in Coast, and space consecutive
    // ~62 ms CTRE get_configs reads so disabled pacing stays smooth instead of dropping to ~0.3x.
    const int base = options_.neutralModeRefreshTicks;
    const bool realRun = base >= 20;
    const int thresholds[2] = {
        base,
        std::max(base + 1, base * 5),
    };

    sdk::DeviceId dueId{};
    Announced* dueAnnounced = nullptr;
    for (auto& [id, a] : announced_) {
        if (!a.configDone || !a.isNeutral || !a.neutralCoastSignal.has_value()) continue;
        if (a.descriptor.family != ctre::kFamilyPhoenix6 || a.descriptor.type != ctre::kTypeTalonFx) continue;
        if (realRun && (!a.everDriven || a.emittedNeutralCoast.value_or(false))) continue;
        if (a.neutralRefreshStage >= 2) continue;
        ++a.neutralTicks;
        if (dueAnnounced == nullptr && a.neutralTicks >= thresholds[a.neutralRefreshStage]) {
            dueId = id;
            dueAnnounced = &a;
        }
    }
    if (neutralRefreshCooldown_ > 0) {
        --neutralRefreshCooldown_;
        return;
    }
    if (dueAnnounced == nullptr) return;
    if (!ensureNative() || !native_->hasConfigReadback()) return;

    ++dueAnnounced->neutralRefreshStage;
    if (realRun) neutralRefreshCooldown_ = 20;  // ~100 ms between ~62 ms reads while disabled after a run
    const std::string configBus = extractPhoenix6SimDeviceBus(dueAnnounced->descriptor.nativeName)
                                      .value_or(!dueAnnounced->descriptor.bus.empty() &&
                                                        dueAnnounced->descriptor.bus != sdk::kBusUnknown
                                                    ? dueAnnounced->descriptor.bus
                                                    : options_.configBus);
    sdk::Result<std::string> text =
        native_->readConfigs(CtreDeviceType::P6_TalonFX, dueAnnounced->descriptor.id, configBus);
    if (text) {
        CtreConfigSnapshot snapshot = CtreConfigSnapshot::parse(text.value(), native_->phoenixMajorVersion());
        const CtreConfigSnapshot& stored = configs_[dueId] = std::move(snapshot);
        emitNeutralCoast(dueId, *dueAnnounced, stored, &out);
    }
}

}  // namespace wpiemu::bridges::vendor
