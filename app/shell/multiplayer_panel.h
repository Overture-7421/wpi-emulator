#pragma once

// Multiplayer windows in app/shell (bind strictly to MultiplayerPanelModel in app/common):
//  - MultiplayerDialog: compact pre-match Host / Join setup dialog (no room code or roster clutter).
//  - MatchLobbyDialog: dedicated in-match window showing the room code, live roster, and host admin controls.

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QSpinBox>

#include "common/app_services.h"
#include "common/multiplayer_service.h"

namespace wpiemu::app {

class MultiplayerDialog final : public QDialog {
    Q_OBJECT
public:
    explicit MultiplayerDialog(AppServices& services, QWidget* parent = nullptr);
    ~MultiplayerDialog() override;

    MultiplayerPanelModel& model() { return model_; }
    QComboBox* hostConnectionCombo() const { return modeCombo_; }
    QWidget* hostCustomServerWidget() const { return customRelayRow_; }
    QComboBox* joinConnectionCombo() const { return joinServerCombo_; }
    QWidget* joinDirectIpWidget() const { return joinDirectRow_; }
    QLineEdit* joinDirectHostEdit() const { return joinDirectHostEdit_; }

private:
    void buildHostTab(QWidget* tab);
    void buildJoinTab(QWidget* tab);
    void updateHostConnectionFields();
    void updateJoinServerFields();
    void refreshProjectControls();

    AppServices& services_;
    MultiplayerPanelModel& model_;

    // Host tab widgets (match setup only)
    QFormLayout* hostForm_ = nullptr;
    QLineEdit* hostNameEdit_ = nullptr;
    QComboBox* gameCombo_ = nullptr;
    QComboBox* modeCombo_ = nullptr;
    QWidget* customRelayRow_ = nullptr;
    QLineEdit* relayHostEdit_ = nullptr;
    QSpinBox* relayPortSpin_ = nullptr;
    QWidget* directAdvertiseRow_ = nullptr;
    QLineEdit* directAdvertiseEdit_ = nullptr;
    QSpinBox* directPortSpin_ = nullptr;
    QLabel* hostProjectLabel_ = nullptr;
    QCheckBox* spectatorsCheck_ = nullptr;
    QPushButton* hostCreateBtn_ = nullptr;

    // Join tab widgets (connection setup only)
    QFormLayout* joinForm_ = nullptr;
    QLineEdit* joinInviteEdit_ = nullptr;
    QLineEdit* joinNameEdit_ = nullptr;
    QComboBox* joinServerCombo_ = nullptr;
    QWidget* joinDirectRow_ = nullptr;
    QLineEdit* joinDirectHostEdit_ = nullptr;
    QSpinBox* joinDirectPortSpin_ = nullptr;
    QWidget* joinCustomServerRow_ = nullptr;
    QLineEdit* joinCustomHostEdit_ = nullptr;
    QSpinBox* joinCustomPortSpin_ = nullptr;
    QLabel* joinProjectLabel_ = nullptr;
    QPushButton* joinBtn_ = nullptr;
};

class MatchLobbyDialog final : public QDialog {
    Q_OBJECT
public:
    explicit MatchLobbyDialog(MultiplayerPanelModel& model, QWidget* parent = nullptr);
    ~MatchLobbyDialog() override;

    QLineEdit* shareCodeEdit() const { return inviteOutEdit_; }
    QListWidget* rosterList() const { return rosterList_; }

private:
    void refreshUi();

    MultiplayerPanelModel& model_;

    QGroupBox* codeGroup_ = nullptr;
    QLabel* shareCodeTitle_ = nullptr;
    QLabel* shareCodeHint_ = nullptr;
    QLineEdit* inviteOutEdit_ = nullptr;
    QPushButton* copyInviteBtn_ = nullptr;
    QCheckBox* spectatorsCheck_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    QLabel* robotStatusLabel_ = nullptr;
    QListWidget* rosterList_ = nullptr;
    QWidget* adminRowWidget_ = nullptr;
    QComboBox* stationAssignCombo_ = nullptr;
    QPushButton* assignStationBtn_ = nullptr;
    QPushButton* kickBtn_ = nullptr;
    QPushButton* readyBtn_ = nullptr;
    QPushButton* lobbyBtn_ = nullptr;
    QPushButton* leaveBtn_ = nullptr;
};

}  // namespace wpiemu::app
