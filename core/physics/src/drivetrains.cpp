#include "wpiemu/core/physics/drivetrains.h"

#include <algorithm>
#include <cmath>

#include "wpiemu/core/physics/chassis_builder.h"
#include "wpiemu/sdk/core/sim_context.h"
#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/devices/device_hub.h"

namespace wpiemu::core::physics {
namespace {

using namespace sdk;

constexpr float kMinHeadingLength = 1e-4f;

double finiteOrZero(double v) { return std::isfinite(v) ? v : 0.0; }

int driveMotorCount(const WheelSpec& w) { return std::clamp(w.driveMotorCount, 1, kMaxMotorsPerAxis); }

// Voltage of drive motor `i`: its own entry when the command lists motors (extras repeat motor 0).
double driveVoltage(const WheelCommand& cmd, int i) {
    if (cmd.driveMotors <= 0) return cmd.driveVoltageV;
    const int n = std::min(cmd.driveMotors, kMaxMotorsPerAxis);
    return cmd.driveMotorVoltagesV[static_cast<std::size_t>(i < n ? i : 0)];
}

bool isRoller(WheelKind kind) { return kind == WheelKind::Omni || kind == WheelKind::Mecanum; }

}  // namespace

TractionDrivetrain::WheelPolicy TractionDrivetrain::policyFor(Layout layout, const WheelSpec& wheel) {
    WheelPolicy p;
    p.tractionAngleRad = wheel.tire.tractionAngleRad;
    switch (layout) {
        case Layout::Swerve:
            p.steered = isSteered(wheel);
            break;
        case Layout::Tank:
            break;
        case Layout::Mecanum: {
            // WPILib X layout (+y left): FL and RR -45 deg, FR and RL +45 deg.
            if (p.tractionAngleRad == 0.f) {
                const float handedness = wheel.positionM.x * wheel.positionM.y;
                if (handedness > 0.f) p.tractionAngleRad = -0.25f * kPiF;
                else if (handedness < 0.f) p.tractionAngleRad = 0.25f * kPiF;
            }
            break;
        }
    }
    return p;
}

TractionDrivetrain::TractionDrivetrain(Layout layout, std::string kind, const DrivetrainBuildArgs& args,
                                       TractionOptions options)
    : kind_(std::move(kind)),
      spec_(&args.spec),
      chassis_(args.chassis),
      world_(&args.world),
      body_(args.chassisBody),
      tire_(&args.tire),
      options_(std::move(options)),
      mass_(chassisMassProperties(args.chassis)),
      terrainPatches_(args.terrainPatches.begin(), args.terrainPatches.end()) {
    if (!options_.motorModels)
        options_.motorModels = [](const MotorSpec& s) { return std::make_unique<DcMotorModel>(s); };
    steerable_ = layout == Layout::Swerve;

    wheels_.reserve(spec_->wheels.size());
    for (const WheelSpec& ws : spec_->wheels) {
        Wheel w;
        w.spec = &ws;
        w.hubLocal = wheelHubLocal(chassis_, ws);
        w.policy = policyFor(layout, ws);
        w.tire = ws.tire;
        w.tire.tractionAngleRad = w.policy.tractionAngleRad;
        if (isRoller(ws.kind)) w.tire.lateralScale = std::min(w.tire.lateralScale, kRollerLateralScaleMax);
        w.driveMotor = options_.motorModels(ws.driveMotor);
        if (w.policy.steered) w.steerMotor = options_.motorModels(ws.steerMotor);
        wheels_.push_back(std::move(w));
    }
    states_.assign(wheels_.size(), WheelState{});
    ground_.assign(wheels_.size(), Ground{});
    groundedXY_.reserve(wheels_.size());
    groundedLoads_.reserve(wheels_.size());
    groundedIndex_.reserve(wheels_.size());
}

TractionDrivetrain::~TractionDrivetrain() = default;

std::vector<SlotSpec> TractionDrivetrain::slotSpecs() const { return tractionSlotSpecs(*spec_, steerable_); }

void TractionDrivetrain::setChassisMass(const MassProperties& composed) {
    if (composed.massKg > 0.f && std::isfinite(composed.massKg)) mass_ = composed;
}

void TractionDrivetrain::reset() {
    for (Wheel& w : wheels_) {
        w.omega = 0.0;
        w.steerOmega = 0.0;
    }
    states_.assign(wheels_.size(), WheelState{});
    ground_.assign(wheels_.size(), Ground{});
    hasLastVelocity_ = false;
    lastVelocity_ = {};
    accelX_ = accelY_ = 0.f;
}

TractionDrivetrain::CoupledDrive TractionDrivetrain::solveCoupledDrive(const Wheel& w, const WheelCommand& cmd,
                                                                       float dt) const {
    const WheelSpec& s = *w.spec;
    const double driveGear = std::max(static_cast<double>(s.driveGearRatio), 1e-6);
    const int driveCount = driveMotorCount(s);
    const double driveEta = std::clamp(static_cast<double>(s.driveEfficiency), 0.01, 1.0);
    const double couple =
        (w.policy.steered && std::isfinite(s.couplingGearRatio)) ? static_cast<double>(s.couplingGearRatio) : 0.0;
    // Coaxial swerve bevel kinematic constraint: drive rotor omega = G_d * wheelOmega + G_c * steerOmega.
    const double driveRotorOmega = driveGear * w.omega + couple * w.steerOmega;
    const double driveLimit = s.driveCurrentLimitA;

    // Each motor has its own voltage (a reversed one fights the others); torque, damping and current add up.
    // When neutral coast is active at ~0 V, terminals are open (zero electrical braking torque and damping).
    double driveTorqueSum = 0.0, driveDampingSum = 0.0, driveSupplyA = 0.0;
    for (int i = 0; i < driveCount; ++i) {
        const double voltageV = finiteOrZero(driveVoltage(cmd, i));
        if (cmd.driveCoast && std::abs(voltageV) < 1e-6) continue;
        driveTorqueSum += w.driveMotor->limitedTorqueNm(voltageV, driveRotorOmega, driveLimit);
        driveDampingSum += w.driveMotor->dampingNmS(voltageV, driveRotorOmega, driveLimit);
        driveSupplyA += w.driveMotor->supplyCurrentA(voltageV, driveRotorOmega, driveLimit);
    }

    const double rotorJ = static_cast<double>(options_.rotorInertiaKgM2);
    const ReflectedShaftDrive reflectedDrive = reflectShaftDrive(driveTorqueSum, driveDampingSum, driveSupplyA,
                                                                 driveCount, driveGear, driveEta, rotorJ,
                                                                 static_cast<double>(s.inertiaKgM2));

    CoupledDrive out;
    out.driveSupplyCurrentA = reflectedDrive.supplyCurrentA;
    if (!w.policy.steered) {
        out.wheelDrive.omegaRadPerSec = static_cast<float>(w.omega);
        out.wheelDrive.torqueNm = static_cast<float>(reflectedDrive.torqueNm);
        out.wheelDrive.dampingNmS = static_cast<float>(reflectedDrive.dampingNmS);
        out.wheelDrive.inertiaKgM2 = static_cast<float>(reflectedDrive.inertiaKgM2);
        return out;
    }

    const double steerGear = std::max(static_cast<double>(s.steerGearRatio), 1e-6);
    const double steerEta = std::clamp(static_cast<double>(options_.steerEfficiency), 0.01, 1.0);
    const double steerV = finiteOrZero(cmd.steerVoltageV);
    const bool steerCoasting = cmd.steerCoast && std::abs(steerV) < 1e-6;

    double steerMotorTorqueNm = 0.0;
    double steerMotorDampingNmS = 0.0;
    double steerSupplyA = 0.0;
    if (!steerCoasting) {
        const ReflectedShaftDrive reflectedSteer = reflectSingleMotorShaftDrive(
            *w.steerMotor, steerV, w.steerOmega, 0.0, steerGear, steerEta, rotorJ, static_cast<double>(s.steerInertiaKgM2));
        steerMotorTorqueNm = reflectedSteer.torqueNm;
        steerMotorDampingNmS = reflectedSteer.dampingNmS;
        steerSupplyA = reflectedSteer.supplyCurrentA;
    }
    const double baseSteerInertia =
        std::max(1e-9, rotorJ * steerGear * steerGear + static_cast<double>(s.steerInertiaKgM2));
    const double dtD = static_cast<double>(dt);

    out.steerSupplyCurrentA = steerSupplyA;
    if (couple == 0.0) {
        out.wheelDrive.omegaRadPerSec = static_cast<float>(w.omega);
        out.wheelDrive.torqueNm = static_cast<float>(reflectedDrive.torqueNm);
        out.wheelDrive.dampingNmS = static_cast<float>(reflectedDrive.dampingNmS);
        out.wheelDrive.inertiaKgM2 = static_cast<float>(reflectedDrive.inertiaKgM2);
        out.steerRhsNm = steerMotorTorqueNm;
        out.crossMatrix = 0.0;
        out.steerMatrix = baseSteerInertia + dtD * steerMotorDampingNmS;
        return out;
    }

    // Coupled 2-DOF Euler-Lagrange system for (wheelOmega, steerOmega):
    //   [I_ww + dt B_ww,  I_ws + dt B_ws] [d_w] = dt * [G_d eta tau_d - reff * fLong]
    //   [I_ws + dt B_ws,  I_ss + dt B_ss] [d_s]        [G_s eta_s tau_s + G_c eta tau_d]
    // Eliminate d_s via Schur complement so ITireModel::solve sees exact effective wheel inertia/damping/torque.
    const double iWw = std::max(1e-9, reflectedDrive.inertiaKgM2);
    const double iSs = std::max(1e-9, baseSteerInertia + static_cast<double>(driveCount) * rotorJ * couple * couple);
    const double iWs = static_cast<double>(driveCount) * rotorJ * driveGear * couple;

    const double bSs = steerMotorDampingNmS + driveEta * couple * couple * driveDampingSum;
    const double bWs = driveEta * driveGear * couple * driveDampingSum;

    const double aWw = iWw + dtD * reflectedDrive.dampingNmS;
    const double aWs = iWs + dtD * bWs;
    const double aSs = iSs + dtD * bSs;

    const double rW = reflectedDrive.torqueNm;
    const double rS = steerMotorTorqueNm + driveEta * couple * driveTorqueSum;

    const double schurInertia = std::max(1e-9, iWw - (iWs * iWs) / iSs);
    const double aEff = std::max(schurInertia, aWw - (aWs * aWs) / aSs);
    const double rWEff = rW - (aWs / aSs) * rS;

    out.wheelDrive.omegaRadPerSec = static_cast<float>(w.omega);
    out.wheelDrive.torqueNm = static_cast<float>(rWEff);
    out.wheelDrive.dampingNmS = static_cast<float>(dtD > 0.0 ? std::max(0.0, (aEff - schurInertia) / dtD) : 0.0);
    out.wheelDrive.inertiaKgM2 = static_cast<float>(schurInertia);
    out.steerRhsNm = rS;
    out.crossMatrix = aWs;
    out.steerMatrix = aSs;
    return out;
}

void TractionDrivetrain::advanceSteer(Wheel& w, WheelState& st, const CoupledDrive& coupled, double deltaWheelOmega,
                                      float dt) const {
    const double steerMatrix = std::max(1e-9, coupled.steerMatrix);
    const double deltaSteerOmega =
        (static_cast<double>(dt) * coupled.steerRhsNm - coupled.crossMatrix * deltaWheelOmega) / steerMatrix;
    const double steerOmegaNext = w.steerOmega + deltaSteerOmega;
    if (std::isfinite(steerOmegaNext)) w.steerOmega = steerOmegaNext;
    st.steerAngleRad += w.steerOmega * dt;
    st.steerOmegaRadPerSec = w.steerOmega;
    st.steerMotorCurrentA = coupled.steerSupplyCurrentA;
}

void TractionDrivetrain::step(std::span<const WheelCommand> commands, float dt) {
    if (!(dt > 0.f) || !std::isfinite(dt) || wheels_.empty()) return;
    prepareMotionStep(dt);
    for (std::size_t i = 0; i < wheels_.size(); ++i)
        advanceWheel(i, i < commands.size() ? commands[i] : WheelCommand{}, dt);
}

std::vector<MotionAxisBinding> TractionDrivetrain::motionAxes() {
    std::vector<MotionAxisBinding> out;
    for (std::size_t i = 0; i < wheels_.size(); ++i) {
        const SlotAddress address{slot_owner::kDrivetrain, driveSlotName(wheels_[i].spec->name, 0)};
        MotionAxisInfo info{address, PlantKind::Angular, {}};
        for (int m = 0; m < driveMotorCount(*wheels_[i].spec); ++m)
            info.motorSlots.push_back({slot_owner::kDrivetrain, driveSlotName(wheels_[i].spec->name, m)});
        out.push_back(
            {std::move(info),
             [this, i] {
                 return PlantState{states_[i].driveWheelAngleRad,
                                   states_[i].driveWheelOmegaRadPerSec};
             },
             [this, i](SimContext& ctx, double dt, std::optional<PlantState> motion) {
                 advanceWheel(i, wheelCommandFromHub(ctx.devices(), *wheels_[i].spec),
                              static_cast<float>(dt), motion);
             }});
    }
    return out;
}

void TractionDrivetrain::prepareMotionStep(float dt) {
    const std::size_t n = wheels_.size();
    const bool bodyOk = world_->isValid(body_);

    const Pose3 pose = bodyOk ? world_->pose(body_) : Pose3{};
    const Quat rot = pose.rotation;
    const Vec3 up = rot.rotate({0.f, 0.f, 1.f});
    const Vec3 down = -up;

    // Acceleration produced by the tire forces (previous step), expressed in the chassis frame, low-passed.
    if (bodyOk) {
        const Vec3 v = world_->linearVelocity(body_);
        const Vec3 a = hasLastVelocity_ ? (v - lastVelocity_) / dt : Vec3{};
        lastVelocity_ = v;
        hasLastVelocity_ = true;
        const Vec3 aBody = rot.conjugate().rotate(a + Vec3{0.f, 0.f, options_.gravityMps2});
        const float tau = spec_->loadTransferTauS;
        const float alpha = tau > 0.f ? dt / (tau + dt) : 1.f;
        accelX_ += alpha * (aBody.x - accelX_);
        accelY_ += alpha * (aBody.y - accelY_);
    }

    // Pass 1: ground contact per wheel (rays only find the contact point and normal; no springs).
    groundedXY_.clear();
    groundedIndex_.clear();
    for (std::size_t i = 0; i < n; ++i) {
        Ground g;
        if (bodyOk) {
            const Wheel& w = wheels_[i];
            const Vec3 hub = pose.transformPoint(w.hubLocal);
            const RayHit hit = world_->rayCastClosest(hub, down, w.spec->radiusM + options_.groundRayExtraM, layer::Field);
            if (hit.hit) {
                g.contact = true;
                g.point = hit.point;
                g.normal = length(hit.normal) > 0.5f ? normalized(hit.normal) : up;
            }
        }
        ground_[i] = g;
        if (g.contact) {
            groundedIndex_.push_back(i);
            groundedXY_.push_back({wheels_[i].hubLocal.x - mass_.comLocal.x, wheels_[i].hubLocal.y - mass_.comLocal.y});
        }
    }

    // Quasi-static normal loads over the wheels that touch the ground.
    groundedLoads_.assign(groundedXY_.size(), 0.f);
    const float gNormal = options_.gravityMps2 * std::max(0.f, up.z);
    quasiStaticLoads(groundedXY_, mass_.massKg, chassis_.comHeightM + mass_.comLocal.z, accelX_, accelY_, gNormal,
                     groundedLoads_);
    wheelLoads_.assign(n, 0.f);
    for (std::size_t i = 0; i < groundedIndex_.size(); ++i)
        wheelLoads_[groundedIndex_[i]] = groundedLoads_[i];
}

void TractionDrivetrain::advanceWheel(std::size_t i, WheelCommand cmd, float dt,
                                      std::optional<PlantState> motion) {
    const std::size_t n = wheels_.size();
    const Quat rot = world_->isValid(body_) ? world_->pose(body_).rotation : Quat{};
    Wheel& w = wheels_[i];
    WheelState& st = states_[i];
    const double prevWheelOmega = w.omega;

    CoupledDrive coupled;
    double supply = 0.0;
    WheelDrive drive;
    if (motion) {
        if (w.policy.steered) coupled = solveCoupledDrive(w, cmd, dt);
        w.omega = motion->velocity;
        drive.omegaRadPerSec = static_cast<float>(w.omega);
        drive.inertiaKgM2 = w.spec->inertiaKgM2;
    } else {
        coupled = solveCoupledDrive(w, cmd, dt);
        drive = coupled.wheelDrive;
        supply = coupled.driveSupplyCurrentA;
    }

    TireInput in;
    in.chassisShareMassKg = mass_.massKg / static_cast<float>(n);
    in.wheelRadiusM = w.spec->radiusM;
    in.dt = dt;
    in.prescribedMotion = motion.has_value();

    Vec3 axisLong, axisLat;
    bool contact = ground_[i].contact;
    const float load = wheelLoads_[i];
    if (contact) {
        const Vec3& nrm = ground_[i].normal;
        const float delta = static_cast<float>(st.steerAngleRad);
        const Vec3 fwd = rot.rotate({std::cos(delta), std::sin(delta), 0.f});
        Vec3 h = fwd - nrm * dot(fwd, nrm);
        if (length(h) < kMinHeadingLength) {
            contact = false;
        } else {
            h = normalized(h);
            const float phi = w.policy.tractionAngleRad;
            axisLong = h * std::cos(phi) + cross(nrm, h) * std::sin(phi);
            axisLat = cross(nrm, axisLong);
            const Vec3 vc = world_->pointVelocity(body_, ground_[i].point);
            in.vLongMps = dot(vc, axisLong);
            in.vLatMps = dot(vc, axisLat);
            in.normalLoadN = load;
        }
    }

    TireParams effectiveTire = w.tire;
    if (contact && !terrainPatches_.empty()) {
        effectiveTire.mu *= terrainFrictionScaleAt(terrainPatches_, ground_[i].point);
    }
    TireOutput out = tire_->solve(effectiveTire, in, drive);
    // A (third-party) tire model must never poison the wheel or the body: no force, keep the
    // previous spin.
    if (!std::isfinite(out.fLongN) || !std::isfinite(out.fLatN)) out.fLongN = out.fLatN = 0.f;
    if (!std::isfinite(out.omegaNext)) out.omegaNext = static_cast<float>(w.omega);
    if (!std::isfinite(out.slipRatio)) out.slipRatio = 0.f;
    if (!std::isfinite(out.slipAngleTan)) out.slipAngleTan = 0.f;

    st.airborne = !contact || !(load > 0.f);
    st.normalLoadN = contact ? load : 0.f;
    st.slipRatio = out.slipRatio;
    st.slipAngleTan = out.slipAngleTan;
    if (contact) {
        const Vec3 force = axisLong * out.fLongN + axisLat * out.fLatN;
        world_->applyForce(body_, force, ground_[i].point);
        st.contactPoint = ground_[i].point;
        st.force = force;
    } else {
        st.contactPoint = {};
        st.force = {};
    }

    w.omega = motion ? motion->velocity : out.omegaNext;
    if (motion)
        st.driveWheelAngleRad = motion->position;
    else
        st.driveWheelAngleRad += w.omega * dt;
    st.driveWheelOmegaRadPerSec = w.omega;
    st.driveMotorCurrentA = finiteOrZero(supply);
    st.driveCoast = cmd.driveCoast;

    if (w.policy.steered) advanceSteer(w, st, coupled, w.omega - prevWheelOmega, dt);
}

Status registerDrivetrains(DrivetrainRegistry& registry) {
    const auto infoFor = [](std::string_view kind) {
        for (DrivetrainEntry& e : builtinDrivetrainInfos())
            if (e.kind == kind) return std::move(e.info);
        return DrivetrainInfo{};
    };
    if (auto s = registry.registerDrivetrain(
            drivetrain_kind::kSwerve, infoFor(drivetrain_kind::kSwerve),
            [](const DrivetrainBuildArgs& a) { return std::make_unique<SwerveDrivetrain>(a); });
        !s.ok())
        return s;
    if (auto s = registry.registerDrivetrain(
            drivetrain_kind::kTank, infoFor(drivetrain_kind::kTank),
            [](const DrivetrainBuildArgs& a) { return std::make_unique<TankDrivetrain>(a); });
        !s.ok())
        return s;
    return registry.registerDrivetrain(
        drivetrain_kind::kMecanum, infoFor(drivetrain_kind::kMecanum),
        [](const DrivetrainBuildArgs& a) { return std::make_unique<MecanumDrivetrain>(a); });
}

}  // namespace wpiemu::core::physics
