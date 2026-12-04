#pragma once

// Shared Qt IRuntimeHost adapter and HostScene builder for networked 3v3 matches.
// Used by both wpiemu_app (MultiplayerPanelModel) and standalone wpiemu_client (RemoteRuntimeHost)
// so polling, HostStatus mapping, sound cues, snapshot deduplication, and scene derivation live in
// one module.

#include <QObject>
#include <QString>
#include <QTimer>

#include <array>
#include <functional>
#include <memory>
#include <string>

#include "contract/runtime_host.h"
#include "host/multiplayer_client.h"
#include "host/multiplayer_host.h"
#include "wpiemu/core/config/config_pipeline.h"
#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/game/plugin_registry.h"

namespace wpiemu::app::match_ui {

// Builds a HostScene for a multiplayer session (host or joined client), resolving the plugin's
// field description or falling back to the default FRC field.
HostScene buildMatchScene(const sdk::GamePluginRegistry* plugins, core::config::PluginRegistrar* registrar,
                          const std::string& gamePluginId,
                          const std::shared_ptr<const sdk::RobotConfig>& localConfig,
                          sdk::proto::AllianceStation station);

class MatchRuntimeAdapter final : public IRuntimeHost {
    Q_OBJECT
public:
    struct Config {
        const sdk::GamePluginRegistry* plugins = nullptr;
        core::config::PluginRegistrar* registrar = nullptr;
        std::function<void()> onStop{};
        std::function<void()> onPollExtras{};      // e.g. drain local robot bridge logs
        std::function<QString()> hostDetailText{}; // optional override for host status detail
        std::function<QString()> clientDetailText{};
        int pollIntervalMs = 16;                   // ~60 Hz UI refresh
        int steadyEmitDivider = 10;                // ~6 Hz steady-state matchStateChanged()
    };

    explicit MatchRuntimeAdapter(Config config, QObject* parent = nullptr);
    ~MatchRuntimeAdapter() override;

    // Bind to an active host or client session (non-owning; caller must clearSession() before destroying it).
    void bindHost(host::MultiplayerHost* host, const std::string& gamePluginId,
                  std::shared_ptr<const sdk::RobotConfig> localConfig, sdk::proto::AllianceStation station);
    void bindClient(host::MultiplayerClient* client, std::shared_ptr<const sdk::RobotConfig> localConfig,
                    sdk::proto::AllianceStation initialStation, bool includeLocalConfigInScene = true);
    void clearSession();

    void rebuildScene(const std::string& gamePluginId, std::shared_ptr<const sdk::RobotConfig> localConfig,
                      sdk::proto::AllianceStation station);
    void emitLog(const HostLogLine& line) { emit logLine(line); }
    void pumpNow();

    const std::string& activeGamePluginId() const { return activeGamePluginId_; }
    bool active() const { return host_ != nullptr || client_ != nullptr; }

    // ---- IRuntimeHost --------------------------------------------------------------------
    HostStatus status() const override { return status_; }
    HostScene scene() const override { return scene_; }
    std::shared_ptr<const sdk::ISimSnapshot> latestSnapshot() const override;
    QString startPosition() const override { return {}; }

public slots:
    void launch() override {}
    void startSimulation() override {}
    void stopSimulation() override {}
    void stop() override;
    void restart() override {}
    // Real-time-only multiplayer policy: pause/step/reset/timeScale are intentionally disabled.
    void resetSimulation() override {}
    void setStartPosition(const QString&) override {}
    void setPaused(bool) override {}
    void stepTicks(int) override {}
    void setTimeScale(double) override {}
    void setDriverStation(const wpiemu::sdk::proto::DsState& state) override;

signals:
    void matchStateChanged();

private:
    void setStatus(const HostStatus& status);
    void pump();

    Config config_;
    host::MultiplayerHost* host_ = nullptr;
    host::MultiplayerClient* client_ = nullptr;
    std::shared_ptr<const sdk::RobotConfig> localConfig_;
    bool includeLocalConfigInScene_ = true;
    std::string activeGamePluginId_;
    bool clientSceneBuilt_ = false;

    HostStatus status_;
    HostScene scene_;
    const sdk::ISimSnapshot* lastPublishedSnap_ = nullptr;
    bool lastAllReady_ = false;
    host::ClientSessionState lastClientState_ = host::ClientSessionState::Disconnected;
    core::match::MatchPhase lastPhase_ = core::match::MatchPhase::Lobby;
    int uiEmitDivider_ = 0;
    QTimer pollTimer_;
};

}  // namespace wpiemu::app::match_ui
