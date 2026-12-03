#pragma once

// Main window for the standalone simplified multiplayer client (wpiemu_client).
// Page 0: Join form (invite link, relay preset + UDP reachability test, display name, role,
//         alliance preference, custom robot.json picker + control map editor).
// Page 1: Live 3D match view (embedded RunPage with HUD, sounds, gamepad/keyboard input,
//         match phase/score bar, RTT readout, Ready/Rejoin/Leave buttons, and roster list).

#include <QComboBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMainWindow>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QStackedWidget>

#include <memory>

#include "client/remote_runtime_host.h"
#include "runview/run_page.h"
#include "wpiemu/core/match/manual_brain.h"
#include "wpiemu/sdk/config/robot_config.h"

namespace wpiemu::app::client {

class ClientWindow final : public QMainWindow {
    Q_OBJECT
public:
    ClientWindow(host::HostMatchRegistries registries, QString appVersion, QWidget* parent = nullptr,
                 const QString& settingsFile = {});
    ~ClientWindow() override;

    // Introspection for offscreen UI tests.
    QStackedWidget* pages() const { return pages_; }
    RemoteRuntimeHost& runtimeHost() { return host_; }
    runview::RunPage* runPage() const { return runPage_; }
    QLineEdit* inviteEdit() const { return inviteEdit_; }
    QComboBox* roleCombo() const { return roleCombo_; }
    QComboBox* relayPresetCombo() const { return relayPresetCombo_; }
    QWidget* customServerWidget() const { return customServerRow_; }
    QLineEdit* relayHostEdit() const { return relayHostEdit_; }
    QPushButton* joinButton() const { return joinBtn_; }
    QPushButton* readyButton() const { return runPage_ ? runPage_->driverStationPanel()->readyButton() : nullptr; }

private:
    void buildJoinPage();
    void buildMatchPage();
    void loadSettings();
    void saveSettings() const;
    void updateServerFields();
    void refreshJoinStartPositions();
    QString activeRelayHost() const;
    std::uint16_t activeRelayPort() const;
    void pickRobotFile();
    void editControls();
    void testRelayReachability();
    void joinMatch();
    void leaveMatch();
    void refreshMatchUi();
    static sdk::RobotConfig makeDefaultRobot();

    std::unique_ptr<QSettings> settings_;
    QString appVersion_;
    RemoteRuntimeHost host_;
    sdk::RobotConfig robotConfig_;
    core::match::ManualInputMap inputMap_;
    QString robotFilePath_;

    QStackedWidget* pages_ = nullptr;
    // Join page widgets
    QLineEdit* displayNameEdit_ = nullptr;
    QComboBox* roleCombo_ = nullptr;
    QComboBox* allianceCombo_ = nullptr;
    QComboBox* startPosCombo_ = nullptr;
    std::vector<sdk::StartPosition> joinStartOptions_;
    QString selectedStartOptionId_;
    QLineEdit* inviteEdit_ = nullptr;
    QFormLayout* serverForm_ = nullptr;
    QComboBox* relayPresetCombo_ = nullptr;
    QWidget* customServerRow_ = nullptr;
    QLineEdit* relayHostEdit_ = nullptr;
    QSpinBox* relayPortSpin_ = nullptr;
    QLabel* relayProbeLabel_ = nullptr;
    QLabel* robotFileLabel_ = nullptr;
    QPushButton* pickRobotBtn_ = nullptr;
    QPushButton* controlsBtn_ = nullptr;
    QPushButton* joinBtn_ = nullptr;
    QLabel* joinErrorLabel_ = nullptr;

    // Match page widgets
    QLabel* matchPhaseLabel_ = nullptr;
    QLabel* matchScoreLabel_ = nullptr;
    QLabel* connectionLabel_ = nullptr;
    QPushButton* rejoinBtn_ = nullptr;
    QListWidget* rosterList_ = nullptr;
    QStringList lastRosterLines_;
    runview::RunPage* runPage_ = nullptr;
};

}  // namespace wpiemu::app::client
