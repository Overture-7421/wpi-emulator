#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include "wpiemu/plugins/game_2027/april_tags.h"
#include "wpiemu/plugins/game_2027/config.h"
#include "wpiemu/plugins/game_2027/field_dimensions.h"
#include "wpiemu/plugins/game_2027/field_layout.h"
#include "wpiemu/plugins/game_2027/game_sounds.h"
#include "wpiemu/plugins/game_2027/game_state.h"
#include "wpiemu/plugins/game_2027/game_ui.h"
#include "wpiemu/plugins/game_2027/game_values.h"
#include "wpiemu/plugins/game_2027/plugin.h"
#include "wpiemu/plugins/game_2027/plugin_info.h"
#include "wpiemu/plugins/game_2027/zones.h"
#include "wpiemu/sdk/game/game_module.h"
#include "wpiemu/sdk/game/plugin_registry.h"

namespace wpiemu::plugins::game_2027 {
namespace {

class Game2027Module final : public sdk::IGameModule {
public:
    sdk::GameMetadata metadata() const override {
        sdk::GameMetadata m;
        m.id = std::string(pluginId());
        m.displayName = "STORMY SEAS (Overture 7421 training game)";
        m.year = gameYear();
        m.description =
            "Overture 7421 internal training game (2027 preview): Boulders, Gold & Diamond Doubloons, Power-Up Flags, "
            "and 2-robot Coopertition Plank balance.";
        m.pluginVersion = 1;
        m.minSdkMajor = 1;
        return m;
    }

    sdk::Status registerMechanisms(sdk::MechanismFactory&) override { return sdk::okStatus(); }

    sdk::Result<std::unique_ptr<sdk::IField>> createField(sdk::IPhysicsWorld& world) override {
        auto field = Game2027Field::create(world, buildFieldLayout());
        if (!field.ok()) return field.error();
        return std::unique_ptr<sdk::IField>(std::move(field).value());
    }

    sdk::Result<std::unique_ptr<sdk::IGameState>> createGameState(sdk::SimContext& ctx) override {
        const sdk::PluginSection* section = ctx.config().findPlugin(pluginId());
        GameConfig config = parseConfig(section != nullptr ? section->data : sdk::Value::makeObject());
        auto state = std::make_unique<Game2027State>(ctx, std::move(config), buildFieldLayout());
        state->reset(ctx);
        return std::unique_ptr<sdk::IGameState>(std::move(state));
    }

    sdk::PluginConfigSchema contributeConfigSchema() const override { return configSchema(); }
    std::vector<sdk::HudWidgetDescriptor> contributeHud() const override { return hudWidgets(); }
    std::vector<sdk::ZoneKindInfo> contributeZoneKinds() const override { return zoneKinds(); }
    std::vector<sdk::GameValueInfo> contributeGameValues() const override { return gameValueInfos(); }
    std::vector<sdk::SoundCueInfo> contributeSoundCues() const override { return soundCueInfos(); }
    sdk::AprilTagLayout aprilTagLayout() const override { return game2027AprilTagLayout(); }

    sdk::FieldFrame fieldFrame() const override {
        return {dim::kFieldLengthM, dim::kFieldWidthM, sdk::FieldSymmetry::Rotational};
    }

    std::optional<sdk::MatchTiming> matchTiming() const override {
        return sdk::MatchTiming{dim::kAutoDurationS, dim::kGapDurationS, dim::kTeleopDurationS, dim::kEndgameDurationS};
    }

    // Manual G301: robot must start on its alliance's STARTING LINE and inside the field perimeter.
    sdk::Status validateStartPose(sdk::Alliance alliance, const sdk::RobotStartPose& pose,
                                  const sdk::ChassisSpec& chassis) const override {
        if (!std::isfinite(pose.xM) || !std::isfinite(pose.yM) || !std::isfinite(pose.headingRad)) {
            return sdk::makeError(sdk::ErrorCode::InvalidArgument, "Start pose coordinates must be finite");
        }
        const auto corners = sdk::robotFootprintCorners(pose, sdk::chassisFootprintXY(chassis));
        float minX = corners[0].x, maxX = corners[0].x;
        float minY = corners[0].y, maxY = corners[0].y;
        for (const sdk::Vec3& pt : corners) {
            minX = std::min(minX, pt.x);
            maxX = std::max(maxX, pt.x);
            minY = std::min(minY, pt.y);
            maxY = std::max(maxY, pt.y);
        }
        constexpr float kTolM = 0.03f;
        if (minX < -kTolM || maxX > dim::kFieldLengthM + kTolM || minY < -kTolM || maxY > dim::kFieldWidthM + kTolM) {
            return sdk::makeError(sdk::ErrorCode::InvalidArgument,
                                  "STORMY SEAS G301: robot must start inside the field perimeter");
        }
        const float lineX = (alliance == sdk::Alliance::Blue) ? dim::kBlueStartLineXM : dim::kRedStartLineXM;
        if (minX > lineX + 0.06f || maxX < lineX - 0.06f) {
            return sdk::makeError(sdk::ErrorCode::InvalidArgument,
                                  "STORMY SEAS G301: robot bumpers must overlap the alliance Starting Line");
        }
        return sdk::okStatus();
    }

    std::vector<sdk::StartPosition> legalStartPresets(const sdk::ChassisSpec&) const override {
        std::vector<sdk::StartPosition> out;
        struct Row {
            const char* blueId;
            const char* redId;
            const char* label;
            float blueY;
        };
        const Row rows[3] = {
            {"blue_left", "red_left", "Left (Starting Line)", 6.0f},
            {"blue_center", "red_center", "Center (Starting Line)", 4.0f},
            {"blue_right", "red_right", "Right (Starting Line)", 2.0f},
        };
        for (const Row& r : rows) {
            sdk::StartPosition bp;
            bp.id = r.blueId;
            bp.label = std::string("Blue ") + r.label;
            bp.alliance = sdk::Alliance::Blue;
            bp.pose = {dim::kBlueStartLineXM, r.blueY, 0.f};
            out.push_back(bp);

            sdk::StartPosition rp;
            rp.id = r.redId;
            rp.label = std::string("Red ") + r.label;
            rp.alliance = sdk::Alliance::Red;
            rp.pose = {dim::kRedStartLineXM, dim::kFieldWidthM - r.blueY, sdk::kPiF};
            out.push_back(rp);
        }
        return out;
    }
};

}  // namespace

WPIEMU_REGISTER_GAME_PLUGIN(Game2027Module)

}  // namespace wpiemu::plugins::game_2027
