#include "wpiemu/bridges/vendor/ctre_native.h"

#include <bit>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <set>

#include "wpiemu/bridges/vendor/ctre_rules.h"
#include "wpiemu/sdk/core/strings.h"

namespace wpiemu::bridges::vendor {

std::string_view ctreModelName(CtreDeviceType type) {
    switch (type) {
        case CtreDeviceType::P6_TalonFX: return "talon fx";
        case CtreDeviceType::P6_TalonFXS: return "talon fxs";
        case CtreDeviceType::P6_CANcoder: return "cancoder";
        case CtreDeviceType::P6_Pigeon2: return "pigeon 2";
        case CtreDeviceType::P6_CANdle: return "candle";
        case CtreDeviceType::P6_CANrange: return "canrange";
        case CtreDeviceType::P6_CANdi: return "candi";
        default: return {};
    }
}

std::optional<CtreDeviceType> ctreDeviceTypeFromDescriptorType(std::string_view t) {
    if (t == ctre::kTypeTalonFx) return CtreDeviceType::P6_TalonFX;
    if (t == ctre::kTypeTalonFxs) return CtreDeviceType::P6_TalonFXS;
    if (t == ctre::kTypeCanCoder) return CtreDeviceType::P6_CANcoder;
    if (t == ctre::kTypePigeon2) return CtreDeviceType::P6_Pigeon2;
    if (t == ctre::kTypeCanDle) return CtreDeviceType::P6_CANdle;
    if (t == ctre::kTypeCanRange) return CtreDeviceType::P6_CANrange;
    if (t == ctre::kTypeCanDi) return CtreDeviceType::P6_CANdi;
    if (t == ctre::kTypeTalonSrx) return CtreDeviceType::TalonSRX;
    if (t == ctre::kTypeVictorSpx) return CtreDeviceType::VictorSPX;
    if (t == ctre::kTypePigeonImu) return CtreDeviceType::PigeonIMU;
    return std::nullopt;
}

namespace {

const std::set<int>& floatSpns(int phoenixMajor) {
    static const std::set<int> kFloat26{spn::kCancoderMagnetOffset,    spn::kStatorCurrentLimit,
                                        spn::kSupplyCurrentLimit,      spn::kPeakForwardDutyCycle,
                                        spn::kPeakReverseDutyCycle,    spn::kPeakForwardVoltage,
                                        spn::kPeakReverseVoltage,      spn::kSensorToMechanismRatio,
                                        spn::kRotorToSensorRatio};
    static const std::set<int> kFloat27{spn27::kCancoderMagnetOffset,    spn27::kStatorCurrentLimit,
                                        spn27::kSupplyCurrentLimit,      spn27::kPeakForwardDutyCycle,
                                        spn27::kPeakReverseDutyCycle,    spn27::kPeakForwardVoltage,
                                        spn27::kPeakReverseVoltage,      spn27::kSensorToMechanismRatio,
                                        spn27::kRotorToSensorRatio};
    return phoenixMajor >= 27 ? kFloat27 : kFloat26;
}

}  // namespace

std::optional<int> ctreSimMotorTypeFor(sdk::MotorFamily family) {
    switch (family) {
        case sdk::MotorFamily::KrakenX60: return sim_motor_type::kKrakenX60;
        case sdk::MotorFamily::KrakenX44: return sim_motor_type::kKrakenX44;
        default: return std::nullopt;
    }
}

CtreConfigSnapshot CtreConfigSnapshot::parse(std::string_view text, int phoenixMajor) {
    CtreConfigSnapshot snap;
    snap.phoenixMajor_ = phoenixMajor;
    while (!text.empty()) {
        const auto nl = text.find('\n');
        std::string_view line = sdk::asciiTrim(text.substr(0, nl));
        text = nl == std::string_view::npos ? std::string_view{} : text.substr(nl + 1);
        const auto comma = line.find(',');
        if (comma == std::string_view::npos) continue;
        const std::optional<int> id = sdk::parseInteger<int>(sdk::asciiTrim(line.substr(0, comma)));
        if (!id) continue;
        snap.raw_[*id] = std::string(sdk::asciiTrim(line.substr(comma + 1)));
    }
    return snap;
}

std::optional<double> CtreConfigSnapshot::number(int spnId) const {
    const auto it = raw_.find(spnId);
    if (it == raw_.end()) return std::nullopt;
    std::string_view token = it->second;
    if (token.starts_with("f_")) {
        token.remove_prefix(2);
        const std::string text(token);  // from_chars(double) is missing in older libc++
        char* end = nullptr;
        const double d = std::strtod(text.c_str(), &end);
        if (end != text.c_str() && *end == '\0') return d;
        return std::nullopt;
    }
    if (token.starts_with("s_")) token.remove_prefix(2);
    if (floatSpns(phoenixMajor_).count(spnId) != 0) {
        std::uint32_t bits = 0;
        if (token.starts_with('-')) {
            const std::optional<std::int32_t> signedBits = sdk::parseInteger<std::int32_t>(token);
            if (!signedBits) return std::nullopt;
            bits = static_cast<std::uint32_t>(*signedBits);
        } else if (const std::optional<std::uint32_t> unsignedBits = sdk::parseInteger<std::uint32_t>(token)) {
            bits = *unsignedBits;
        } else {
            return std::nullopt;
        }
        return static_cast<double>(std::bit_cast<float>(bits));
    }
    if (const std::optional<long long> n = sdk::parseInteger<long long>(token)) return static_cast<double>(*n);
    return std::nullopt;
}

std::optional<int> CtreConfigSnapshot::integer(int spnId) const {
    const auto v = number(spnId);
    if (!v) return std::nullopt;
    return static_cast<int>(*v);
}

std::optional<bool> CtreConfigSnapshot::clockwisePositive() const {
    const auto inverted = integer(phoenixMajor_ >= 27 ? spn27::kInverted : spn::kInverted);
    if (inverted) return *inverted == 1;
    const auto direction =
        integer(phoenixMajor_ >= 27 ? spn27::kCancoderSensorDirection : spn::kCancoderSensorDirection);
    if (direction) return *direction == 1;
    return std::nullopt;
}

std::string CtreConfigSnapshot::summary() const {
    std::string out;
    const auto add = [&out](const char* label, const std::string& value) {
        if (!out.empty()) out += ' ';
        out += label;
        out += '=';
        out += value;
    };
    const auto fmt = [](double d) {
        char buf[32];
        std::snprintf(buf, sizeof buf, "%g", d);
        return std::string(buf);
    };
    if (const auto cw = clockwisePositive()) add("cw+", *cw ? "true" : "false");
    if (const auto v = sensorToMechanismRatio()) add("sensorToMechanism", fmt(*v));
    if (const auto v = rotorToSensorRatio()) add("rotorToSensor", fmt(*v));
    if (const auto v = feedbackSensorSource()) add("feedbackSource", std::to_string(*v));
    if (const auto v = remoteSensorId()) add("remoteSensorId", std::to_string(*v));
    if (const auto v = magnetOffsetRot()) add("magnetOffsetRot", fmt(*v));
    if (const auto v = forwardLimitType()) add("fwdLimitType", std::to_string(*v));
    if (const auto v = reverseLimitType()) add("revLimitType", std::to_string(*v));
    if (out.empty()) out = std::to_string(raw_.size()) + " config entries";
    return out;
}

std::optional<std::string> extractPhoenix6SimDeviceBus(std::string_view nativeName) {
    constexpr std::string_view kMarker = " (v6)[";
    const auto pos = nativeName.find(kMarker);
    if (pos == std::string_view::npos) return std::nullopt;
    const auto busStart = pos + kMarker.size();
    const auto busEnd = nativeName.find("][", busStart);
    if (busEnd == std::string_view::npos || busEnd == busStart) return std::nullopt;
    return std::string(nativeName.substr(busStart, busEnd - busStart));
}

CtreSimNative::CtreSimNative(std::shared_ptr<const ISymbolResolver> resolver) : resolver_(std::move(resolver)) {
    if (!resolver_) return;
    encodeDevice_ = reinterpret_cast<EncodeDeviceFn>(resolver_->resolve("c_ctre_phoenix6_encode_device"));
    getConfigsNoMalloc_ = reinterpret_cast<GetConfigsNoMallocFn>(resolver_->resolve("c_ctre_phoenix6_get_configs_no_malloc"));
    getConfigs_ = reinterpret_cast<GetConfigsFn>(resolver_->resolve("c_ctre_phoenix6_get_configs"));
    freeMemory_ = reinterpret_cast<FreeMemoryFn>(resolver_->resolve("c_ctre_phoenix6_free_memory"));
    getPhysicsRaw_ = resolver_->resolve("c_ctre_phoenix6_platform_sim_get_physics_value");
    setPhysicsRaw_ = resolver_->resolve("c_ctre_phoenix6_platform_sim_set_physics_input");
    useV27Abi_ = (getConfigsNoMalloc_ == nullptr && getConfigs_ != nullptr);
}

sdk::Result<std::string> CtreSimNative::readConfigs(CtreDeviceType type, int id, std::string_view bus) const {
    if (!hasConfigReadback()) return sdk::makeError(sdk::ErrorCode::Unsupported, "CTRE config API not available");
    const std::string_view model = ctreModelName(type);
    if (model.empty()) return sdk::makeError(sdk::ErrorCode::Unsupported, "no config API for this CTRE device type");
    const std::string modelStr(model);
    const std::string busStr(bus.empty() ? std::string_view("rio") : bus);

    std::uint32_t hash = 0;
    const int encoded = encodeDevice_(id, modelStr.c_str(), busStr.c_str(), &hash);
    if (encoded < 0) return sdk::makeError(sdk::ErrorCode::InvalidArgument, "encode_device failed: " + std::to_string(encoded));

    if (getConfigsNoMalloc_ != nullptr) {
        std::string buffer(64 * 1024, '\0');
        const int status = getConfigsNoMalloc_(0, busStr.c_str(), static_cast<int>(hash), configTimeoutSeconds,
                                               buffer.data(), static_cast<std::uint32_t>(buffer.size()), false);
        if (status < 0) return sdk::makeError(sdk::ErrorCode::IoError, "get_configs failed: " + std::to_string(status));
        buffer.resize(std::strlen(buffer.c_str()));
        if (buffer.empty()) return sdk::makeError(sdk::ErrorCode::NotFound, "device returned no configuration");
        return buffer;
    }

    char* raw = nullptr;
    const int status =
        getConfigs_(0, busStr.c_str(), static_cast<int>(hash), configTimeoutSeconds, &raw, false);
    std::string out;
    if (raw != nullptr) {
        out = raw;
        freeMemory_(raw);
    }
    if (status < 0) return sdk::makeError(sdk::ErrorCode::IoError, "get_configs failed: " + std::to_string(status));
    if (out.empty()) return sdk::makeError(sdk::ErrorCode::NotFound, "device returned no configuration");
    return out;
}

int CtreSimNative::getPhysicsValue(CtreDeviceType type, int id, const char* key, double* value,
                                   std::string_view bus) const {
    if (getPhysicsRaw_ == nullptr) return kCtreNativeUnavailable;
    if (useV27Abi_) {
        const std::string busStr(bus.empty() ? std::string_view("rio") : bus);
        return reinterpret_cast<GetPhysicsV27Fn>(getPhysicsRaw_)(
            static_cast<int>(type), busStr.c_str(), id, key, value);
    }
    return reinterpret_cast<GetPhysicsV26Fn>(getPhysicsRaw_)(static_cast<int>(type), id, key, value);
}

int CtreSimNative::setPhysicsInput(CtreDeviceType type, int id, const char* key, double value,
                                   std::string_view bus) {
    if (setPhysicsRaw_ == nullptr) return kCtreNativeUnavailable;
    if (useV27Abi_) {
        const std::string busStr(bus.empty() ? std::string_view("rio") : bus);
        return reinterpret_cast<SetPhysicsV27Fn>(setPhysicsRaw_)(
            static_cast<int>(type), busStr.c_str(), id, key, value);
    }
    return reinterpret_cast<SetPhysicsV26Fn>(setPhysicsRaw_)(static_cast<int>(type), id, key, value);
}

std::shared_ptr<ICtreSimNative> makeCtreSimNative(std::shared_ptr<const ISymbolResolver> resolver) {
    if (!resolver) {
        std::unique_ptr<ModuleSymbolResolver> module =
            ModuleSymbolResolver::open(ctreSimModuleName(), ModuleLoadMode::AttachOnly);
        if (!module) return nullptr;
        resolver = std::move(module);
    }
    auto native = std::make_shared<CtreSimNative>(std::move(resolver));
    if (!native->hasConfigReadback() && !native->hasPhysicsApi()) return nullptr;
    return native;
}

}  // namespace wpiemu::bridges::vendor
