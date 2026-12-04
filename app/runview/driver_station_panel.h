#pragma once

#include <QWidget>

#include "driver_station_model.h"
#include "enable_switch.h"
#include "joystick_manager.h"
#include "sim_stats.h"

class QAction;
class QButtonGroup;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QFrame;
class QLabel;
class QLineEdit;
class QPushButton;
class QRadioButton;
class QTabWidget;
class QDialog;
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

// Built-in Driver Station: mode (Auto / Teleop / Practice / Test), enable / disable / e-stop, match clock,
// alliance and the joystick editor.
class DriverStationPanel : public QWidget {
    Q_OBJECT
public:
    DriverStationPanel(DriverStationModel& model, JoystickManager& joysticks, QWidget* parent = nullptr);

    // Enter disables the robot immediately and Space latches the emergency stop (like the real DS).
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

    void setPresentation(DriverStationPresentation mode);
    DriverStationPresentation presentation() const { return presentation_; }
    void setRemoteState(const RemoteDriverStationState& state);

    // Opens the Setup (0) or Joysticks (1) popup.
    void showSettings(int tab);
    QDialog* settingsDialog() const { return settingsDialog_; }
    void setRobotConnected(bool connected);
    void setStats(const SimStatsValues& values);   // sim time, rates, battery and physics load for the stats group
    void refresh();   // model -> widgets; also driven by the model's changed() signal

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

private:
    void refreshClock();
    void refreshLiveMode();
    void applyPresentationVisibility();

    DriverStationModel& model_;
    JoystickManager& joysticks_;
    DriverStationPresentation presentation_ = DriverStationPresentation::Solo;
    DsMode hostSelectedMode_ = DsMode::Practice;
    RemoteDriverStationState remoteState_;

    QLabel* titleLabel_ = nullptr;
    QLabel* remoteBanner_ = nullptr;
    QWidget* modeRowWidget_ = nullptr;
    QWidget* bigRowWidget_ = nullptr;
    QWidget* clientRowWidget_ = nullptr;
    QPushButton* readyButton_ = nullptr;
    QPushButton* controlsButton_ = nullptr;
    QFrame* statsFrame_ = nullptr;

    EnableSwitch* enable_;
    QPushButton* eStop_;
    QPushButton* modeButtons_[4];
    QRadioButton* redAlliance_;
    QRadioButton* blueAlliance_;
    QComboBox* station_;
    QDoubleSpinBox* autoSeconds_;
    QDoubleSpinBox* gapSeconds_;
    QDoubleSpinBox* teleopSeconds_;
    QLineEdit* message_;
    QString lastClock_;
    QLabel* statValues_[6];
    StatusChip* robotChip_;
    StatusChip* joystickChip_;
    QTabWidget* tabs_;
    QDialog* settingsDialog_;
    QToolButton* settingsButton_;
    JoystickEditor* editor_;
    QAction* disableAction_;
    QAction* eStopAction_;
    QTimer* clockTimer_;
    bool updating_ = false;
};

}  // namespace wpiemu::app::runview
