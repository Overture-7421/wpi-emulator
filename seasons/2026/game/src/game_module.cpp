// 2026 (REBUILT) game module: the thin IGameModule facade over the plugin's parts (field layout,
// fuel game state, zone kinds, config schema, HUD/editor descriptors). The module
// itself holds no session state.
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include "wpiemu/plugins/game_2026/april_tags.h"
#include "wpiemu/plugins/game_2026/config.h"
#include "wpiemu/plugins/game_2026/field_dimensions.h"
#include "wpiemu/plugins/game_2026/field_layout.h"
#include "wpiemu/plugins/game_2026/fuel_zones.h"
#include "wpiemu/plugins/game_2026/game_state.h"
#include "wpiemu/plugins/game_2026/game_sounds.h"
#include "wpiemu/plugins/game_2026/game_ui.h"
#include "wpiemu/plugins/game_2026/game_values.h"
#include "wpiemu/plugins/game_2026/plugin.h"
#include "wpiemu/plugins/game_2026/plugin_info.h"
#include "wpiemu/sdk/game/game_module.h"
#include "wpiemu/sdk/game/plugin_registry.h"

namespace wpiemu::plugins::game_2026 {

namespace {

class Game2026Module final : public sdk::IGameModule {
public:
    sdk::GameMetadata metadata() const override {
        sdk::GameMetadata m;
        m.id = std::string(pluginId());
        m.displayName = "REBUILT (2026)";
        m.year = gameYear();
        m.description = "FRC 2026 REBUILT: fuel, hubs with active/inactive shifts, bumps, trenches, towers.";
        m.pluginVersion = 1;
        m.minSdkMajor = 1;
        return m;
    }

    // The plugin owns zone kinds, not mechanism templates: the pickup and the shooter are RobotConfig::zones.
    sdk::Status registerMechanisms(sdk::MechanismFactory&) override { return sdk::okStatus(); }

    sdk::Result<std::unique_ptr<sdk::IField>> createField(sdk::IPhysicsWorld& world) override {
        auto field = Game2026Field::create(world, buildFieldLayout());
        if (!field.ok()) return field.error();
        return std::unique_ptr<sdk::IField>(std::move(field).value());
    }

    sdk::Result<std::unique_ptr<sdk::IGameState>> createGameState(sdk::SimContext& ctx) override {
        const sdk::PluginSection* section = ctx.config().findPlugin(pluginId());
        GameConfig config = parseConfig(section != nullptr ? section->data : sdk::Value::makeObject());
        auto state = std::make_unique<Game2026State>(ctx, std::move(config), buildFieldLayout());
        state->reset(ctx);  // valid immediately; the runtime resets again before the first tick
        return std::unique_ptr<sdk::IGameState>(std::move(state));
    }

    sdk::PluginConfigSchema contributeConfigSchema() const override { return configSchema(); }

    std::vector<sdk::HudWidgetDescriptor> contributeHud() const override { return hudWidgets(); }
    std::vector<sdk::ZoneKindInfo> contributeZoneKinds() const override { return zoneKinds(); }
    std::vector<sdk::GameValueInfo> contributeGameValues() const override { return gameValueInfos(); }
    std::vector<sdk::SoundCueInfo> contributeSoundCues() const override { return soundCueInfos(); }

    sdk::AprilTagLayout aprilTagLayout() const override { return game2026AprilTagLayout(); }

    // Authored for blue and rotated 180 degrees about the field centre for red (field_layout.cpp).
    sdk::FieldFrame fieldFrame() const override {
        return {dim::kFieldLengthM, dim::kFieldWidthM, sdk::FieldSymmetry::Rotational};
    }

    std::optional<sdk::MatchTiming> matchTiming() const override {
        return sdk::MatchTiming{20.0, 3.0, 110.0, 30.0};
    }

    // 2026 REBUILT rule G303: bumpers must overlap the alliance's ROBOT STARTING LINE and must not
    // contact the BUMP, HUB, TRENCH supports, or field perimeter.
    sdk::Status validateStartPose(sdk::Alliance alliance, const sdk::RobotStartPose& pose,
                                  const sdk::ChassisSpec& chassis) const override {
        if (!std::isfinite(pose.xM) || !std::isfinite(pose.yM) || !std::isfinite(pose.headingRad)) {
            return sdk::makeError(sdk::ErrorCode::InvalidArgument, "Start pose coordinates must be finite");
        }

        // Canonicalize to Blue frame (Red is rotated 180 deg about field center).
        sdk::RobotStartPose bluePose = pose;
        if (alliance == sdk::Alliance::Red) {
            bluePose.xM = dim::kFieldLengthM - pose.xM;
            bluePose.yM = dim::kFieldWidthM - pose.yM;
            bluePose.headingRad = static_cast<float>(sdk::wrapAngleRad(static_cast<double>(pose.headingRad) + sdk::kPi));
        }

        const auto corners = sdk::robotFootprintCorners(bluePose, sdk::chassisFootprintXY(chassis));
        float minX = corners[0].x, maxX = corners[0].x;
        float minY = corners[0].y, maxY = corners[0].y;
        for (const sdk::Vec3& pt : corners) {
            minX = std::min(minX, pt.x);
            maxX = std::max(maxX, pt.x);
            minY = std::min(minY, pt.y);
            maxY = std::max(maxY, pt.y);
        }

        constexpr float kWallTolM = 0.02f;
        if (minX < -kWallTolM || maxX > dim::kFieldLengthM + kWallTolM ||
            minY < -kWallTolM || maxY > dim::kFieldWidthM + kWallTolM) {
            return sdk::makeError(sdk::ErrorCode::InvalidArgument,
                                  "Robot starting position must stay inside the field perimeter");
        }

        // G303.D: bumpers must overlap the alliance's 2-inch ROBOT STARTING LINE (with 3 cm placement tolerance).
        constexpr float kLineTolM = 0.03f;
        const float lineMinX = dim::kAllianceZoneDepthM - dim::kStartingLineTapeWidthM;
        const float lineMaxX = dim::kAllianceZoneDepthM;
        if (maxX < lineMinX - kLineTolM || minX > lineMaxX + kLineTolM) {
            const char* side = (alliance == sdk::Alliance::Blue) ? "Blue" : "Red";
            return sdk::makeError(
                sdk::ErrorCode::InvalidArgument,
                std::string("2026 REBUILT G303: bumpers must overlap the ") + side + " Robot Starting Line");
        }

        // 2D SAT oriented-rectangle vs axis-aligned obstacle box (shrunk by 2 cm tolerance).
        auto overlapsBox = [&](float bxMin, float bxMax, float byMin, float byMax) -> bool {
            constexpr float kClearM = 0.02f;
            bxMin += kClearM;
            bxMax -= kClearM;
            byMin += kClearM;
            byMax -= kClearM;
            if (bxMin >= bxMax || byMin >= byMax) return false;
            if (maxX <= bxMin || minX >= bxMax || maxY <= byMin || minY >= byMax) return false;

            const std::array<sdk::Vec3, 4> boxPts = {
                sdk::Vec3{bxMin, byMin, 0.f}, sdk::Vec3{bxMax, byMin, 0.f},
                sdk::Vec3{bxMax, byMax, 0.f}, sdk::Vec3{bxMin, byMax, 0.f},
            };
            const float c = std::cos(bluePose.headingRad);
            const float s = std::sin(bluePose.headingRad);
            const std::array<std::pair<float, float>, 2> axes = {{{c, s}, {-s, c}}};
            for (const auto& [ax, ay] : axes) {
                float rMin = 1e9f, rMax = -1e9f;
                for (const sdk::Vec3& p : corners) {
                    const float proj = p.x * ax + p.y * ay;
                    rMin = std::min(rMin, proj);
                    rMax = std::max(rMax, proj);
                }
                float bMin = 1e9f, bMax = -1e9f;
                for (const sdk::Vec3& p : boxPts) {
                    const float proj = p.x * ax + p.y * ay;
                    bMin = std::min(bMin, proj);
                    bMax = std::max(bMax, proj);
                }
                if (rMax <= bMin || bMax <= rMin) return false;
            }
            return true;
        };

        // G303.E: cannot contact the Hub, Bumps, or Trench support posts.
        const float cx = dim::kHubCenterXM;
        const float cy = dim::kHubCenterYM;
        if (overlapsBox(cx - dim::kHubSizeM * 0.5f, cx + dim::kHubSizeM * 0.5f,
                        cy - dim::kHubSizeM * 0.5f, cy + dim::kHubSizeM * 0.5f)) {
            return sdk::makeError(sdk::ErrorCode::InvalidArgument,
                                  "2026 REBUILT G303: robot cannot contact the Hub at match start");
        }
        const float bumpOffsetY = dim::kHubSizeM * 0.5f + dim::kBumpWidthM * 0.5f;
        for (const float side : {-1.f, 1.f}) {
            const float bcy = cy + side * bumpOffsetY;
            if (overlapsBox(cx - dim::kBumpDepthM * 0.5f, cx + dim::kBumpDepthM * 0.5f,
                            bcy - dim::kBumpWidthM * 0.5f, bcy + dim::kBumpWidthM * 0.5f)) {
                return sdk::makeError(sdk::ErrorCode::InvalidArgument,
                                      "2026 REBUILT G303: robot cannot contact a Bump at match start");
            }
        }
        const float postCenterOffset = dim::kTrenchOpeningM + dim::kTrenchPostWidthM * 0.5f;
        for (const bool high : {false, true}) {
            const float py = high ? (dim::kFieldWidthM - postCenterOffset) : postCenterOffset;
            if (overlapsBox(cx - dim::kTrenchDepthM * 0.5f, cx + dim::kTrenchDepthM * 0.5f,
                            py - dim::kTrenchPostWidthM * 0.5f, py + dim::kTrenchPostWidthM * 0.5f)) {
                return sdk::makeError(sdk::ErrorCode::InvalidArgument,
                                      "2026 REBUILT G303: robot cannot contact a Trench support at match start");
            }
        }
        return sdk::okStatus();
    }

    std::vector<sdk::StartPosition> legalStartPresets(const sdk::ChassisSpec& chassis) const override {
        const sdk::FootprintXY fp = sdk::chassisFootprintXY(chassis);
        const float lineCenterX = dim::kAllianceZoneDepthM - dim::kStartingLineTapeWidthM * 0.5f;
        const float bumpFrontX = dim::kHubCenterXM - dim::kBumpDepthM * 0.5f;
        const float hubX = lineCenterX - fp.maxX;
        const float bumpX = std::min(lineCenterX, bumpFrontX - 0.025f) - fp.maxX;
        const float bumpOffsetY = dim::kHubSizeM * 0.5f + dim::kBumpWidthM * 0.5f;
        const float trenchY = dim::kTrenchOpeningM * 0.5f;

        struct Entry {
            const char* blueId;
            const char* redId;
            const char* label;
            float x;
            float y;
        };
        // Ordered so indices 0, 2, 4 (Left Trench, Center Hub, Right Trench) give well-separated defaults for stations 1..3.
        const Entry entries[] = {
            {"blue_left_trench", "red_left_trench", "Left Trench", lineCenterX, dim::kFieldWidthM - trenchY},
            {"blue_left_bump", "red_left_bump", "Left Bump", bumpX, dim::kHubCenterYM + bumpOffsetY},
            {"blue_center", "red_center", "Center (Hub)", hubX, dim::kHubCenterYM},
            {"blue_right_bump", "red_right_bump", "Right Bump", bumpX, dim::kHubCenterYM - bumpOffsetY},
            {"blue_right_trench", "red_right_trench", "Right Trench", lineCenterX, trenchY},
        };

        std::vector<sdk::StartPosition> out;
        out.reserve(10);
        const sdk::FieldFrame frame = fieldFrame();
        for (const Entry& e : entries) {
            const sdk::RobotStartPose bluePose{e.x, e.y, 0.f};
            out.push_back({e.blueId, std::string("Blue — ") + e.label, sdk::Alliance::Blue, bluePose});
        }
        for (const Entry& e : entries) {
            const sdk::RobotStartPose bluePose{e.x, e.y, 0.f};
            const sdk::RobotStartPose redPose =
                sdk::flipToOtherAlliance(bluePose, frame).value_or(sdk::RobotStartPose{dim::kFieldLengthM - e.x, dim::kFieldWidthM - e.y, sdk::kPiF});
            out.push_back({e.redId, std::string("Red — ") + e.label, sdk::Alliance::Red, redPose});
        }
        return out;
    }

    // All per-tick game logic lives in Game2026State::step (it needs per-session state).
    void onTick(sdk::SimContext&, double) override {}
};

}  // namespace

WPIEMU_REGISTER_GAME_PLUGIN(Game2026Module)

}  // namespace wpiemu::plugins::game_2026
