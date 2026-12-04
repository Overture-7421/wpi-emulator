#pragma once

#include <QWidget>

#include "driver_station_model.h"
#include "enable_switch.h"
#include "joystick_manager.h"
#include "match_tab_view.h"
#include "sim_stats.h"
#include "ui_density.h"

class QAction;
class QDialog;
class QHBoxLayout;
class QLabel;
class QMenu;
class QPushButton;
class QTimer;
class QToolButton;

namespace wpiemu::app::runview {

class JoystickEditor;
class StatusChip;

// Controls how the Driver Station adapts to solo runs vs 3v3 multiplayer roles.
enum class DriverStationPresentation {
    Solo,                 // Full local Driver Station (default)
    MultiplayerHost,      // Host in Run view: Enable starts the 3v3 Practice match; E-Stop aborts it
    MultiplayerEmulator,  // Connected wpiemu_app client: banner explains DS is controlled by server; read-only live state + Ready + Joysticks
    SimplifiedClient,     // Standalone wpiemu_client: simplified bar (host-controlled status, Ready toggle, Controls/Joysticks)
};

// Live server-authoritative match state reflected in multiplayer DS presentations.
struct RemoteDriverStationState {
    QString phaseName;        // "Lobby", "Countdown", "Auto", "Gap", "Teleop", "Ended", "Auto (Free)", "Teleop (Free)", "Test (Free)"
    double phaseRemainingS = 0.0;
    bool matchActive = false;
    bool robotEnabled = false;
    bool isAuto = false;
    bool isTest = false;
    bool isFreePlay = false;
    bool allPlayersReady = false;
    bool localReady = false;
    bool isSpectator = false;
    QString stationText;      // e.g. "Red 1", "Blue 2", "Spectator"
};

// Compact single-row Driver Station bar: Enable switch, E-STOP, mode selector, multiplayer controls/status,
// status chips, Match menu, drawer toggle, Joysticks popup cog, and bar hide button.
class DriverStationPanel : public QWidget {
    Q_OBJECT
public:
    DriverStationPanel(DriverStationModel& model, JoystickManager& joysticks, QWidget* parent = nullptr);

    // Enter disables the robot immediately and Space latches the emergency stop (like the real DS).
    // RunPage attaches these actions to itself so they keep firing even when the bar is hidden.
    QAction* disableAction() const { return disableAction_; }
    QAction* eStopAction() const { return eStopAction_; }
    JoystickEditor* joystickEditor() const { return editor_; }
    QAbstractButton* enableButton() const { return enable_; }
    EnableSwitch* enableSwitch() const { return enable_; }
    QPushButton* eStopButton() const { return eStop_; }
    QPushButton* readyButton() const { return readyButton_; }
    QPushButton* controlsButton() const { return controlsButton_; }
    QLabel* remoteBannerLabel() const { return remoteBanner_; }
    QPushButton* modeButton(DsMode mode) const { return modeButtons_[static_cast<int>(mode)]; }
    QToolButton* drawerButton() const { return drawerButton_; }
    QToolButton* hideButton() const { return hideButton_; }
    QToolButton* matchMenuButton() const { return matchMenuButton_; }

    void setPresentation(DriverStationPresentation mode);
    DriverStationPresentation presentation() const { return presentation_; }
    void setRemoteState(const RemoteDriverStationState& state);
    void setMatchPanelState(const MatchPanelState& state);
    void setDrawerOpen(bool open);
    void applyDensity(const DensityMetrics& metrics);

    // Tab 0 opens the drawer on Setup (emits setupRequested); tab 1 opens the Joysticks popup.
    void showSettings(int tab);
    QDialog* settingsDialog() const { return settingsDialog_; }
    void setRobotConnected(bool connected);
    void refresh();   // model -> widgets; also driven by the model's changed() signal

protected:
    void resizeEvent(QResizeEvent* event) override;

signals:
    // Match phase and remaining time ("Teleop  2:15"); empty when no Practice match is running.
    void matchClockChanged(const QString& text);
    void hostStartMatchRequested();
    void hostStartFreeModeRequested(wpiemu::sdk::proto::RobotMode mode);
    void hostDisableFreeModeRequested();
    void hostEStopMatchRequested();
    void hostReturnToLobbyRequested();
    void clientReadyToggled(bool ready);
    void configureControlsRequested();
    void drawerToggled(bool open);
    void setupRequested();
    void hideBarRequested();
    void matchCopyRequested();
    void matchLobbyRequested();
    void matchLeaveRequested();
    void matchRejoinRequested();
    void matchTabRequested();

private:
    void refreshClock();
    void refreshLiveMode();
    void applyPresentationVisibility();
    void updateResponsiveVisibility();
    void rebuildMatchMenu();

    DriverStationModel& model_;
    JoystickManager& joysticks_;
    DriverStationPresentation presentation_ = DriverStationPresentation::Solo;
    DsMode hostSelectedMode_ = DsMode::Practice;
    RemoteDriverStationState remoteState_;
    MatchPanelState matchState_;
    DensityMetrics metrics_;
    bool robotConnected_ = false;

    QHBoxLayout* barLayout_ = nullptr;
    QLabel* remoteBanner_ = nullptr;
    QWidget* modeRowWidget_ = nullptr;
    QWidget* clientRowWidget_ = nullptr;
    QPushButton* readyButton_ = nullptr;
    QPushButton* controlsButton_ = nullptr;

    EnableSwitch* enable_ = nullptr;
    QPushButton* eStop_ = nullptr;
    QPushButton* modeButtons_[4]{};
    QString lastClock_;
    StatusChip* robotChip_ = nullptr;
    StatusChip* joystickChip_ = nullptr;
    QToolButton* matchMenuButton_ = nullptr;
    QMenu* matchMenu_ = nullptr;
    QToolButton* drawerButton_ = nullptr;
    QToolButton* settingsButton_ = nullptr;
    QToolButton* hideButton_ = nullptr;
    QDialog* settingsDialog_ = nullptr;
    JoystickEditor* editor_ = nullptr;
    QAction* disableAction_ = nullptr;
    QAction* eStopAction_ = nullptr;
    QTimer* clockTimer_ = nullptr;
    bool updating_ = false;
};

}  // namespace wpiemu::app::runview
