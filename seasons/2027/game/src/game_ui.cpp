#include "wpiemu/plugins/game_2027/game_ui.h"

#include <string>
#include <utility>

namespace wpiemu::plugins::game_2027 {
namespace {

using sdk::HudAnchor;
using sdk::HudWidgetDescriptor;
using sdk::HudWidgetKind;

HudWidgetDescriptor widget(std::string id, std::string title, HudWidgetKind kind, std::string_view valueKey,
                           HudAnchor anchor, int order) {
    HudWidgetDescriptor w;
    w.id = "game_2027." + std::move(id);
    w.title = std::move(title);
    w.kind = kind;
    w.valueKey = std::string(valueKey);
    w.anchor = anchor;
    w.order = order;
    return w;
}

}  // namespace

std::vector<HudWidgetDescriptor> hudWidgets() {
    std::vector<HudWidgetDescriptor> w;

    HudWidgetDescriptor board =
        widget("scoreboard", "STORMY SEAS", HudWidgetKind::Scoreboard, hud::kPhase, HudAnchor::TopCenter, 0);
    board.sides = {
        {"BLUE", std::string(hud::kBlueScore), std::string(hud::kBlueFlags), "#1a73e8"},
        {"RED", std::string(hud::kRedScore), std::string(hud::kRedFlags), "#d93025"},
    };
    w.push_back(std::move(board));

    w.push_back(widget("plank_status", "THE PLANK", HudWidgetKind::Text, hud::kPlankStatus, HudAnchor::TopRight, 0));
    w.push_back(widget("diamonds_status", "Diamonds", HudWidgetKind::Text, hud::kDiamondsStatus, HudAnchor::TopRight, 1));
    w.push_back(widget("verify_checklist", "Milestones", HudWidgetKind::Text, hud::kChecklist, HudAnchor::TopLeft, 0));

    w.push_back(widget("held_boulders", "Boulders", HudWidgetKind::Counter, hud::kHeldBoulders, HudAnchor::BottomLeft, 0));
    w.push_back(widget("held_doubloons", "Doubloons", HudWidgetKind::Counter, hud::kHeldDoubloons, HudAnchor::BottomLeft, 1));
    w.push_back(widget("blue_vault", "Blue Vault", HudWidgetKind::Counter, hud::kBlueVaulted, HudAnchor::BottomRight, 0));
    w.push_back(widget("red_vault", "Red Vault", HudWidgetKind::Counter, hud::kRedVaulted, HudAnchor::BottomRight, 1));

    return w;
}

}  // namespace wpiemu::plugins::game_2027
