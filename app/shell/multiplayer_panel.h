#pragma once

// Dialog for hosting a 3v3 match or joining an existing match as an emulator client.
// Binds strictly to MultiplayerPanelModel (app/common) — no direct app/host dependency.

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QFormLayout>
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
    QLineEdit* shareCodeEdit() const { return inviteOutEdit_; }

signals:
    void viewFieldRequested();

private:
    void buildHostTab(QWidget* tab);
    void buildJoinTab(QWidget* tab);
    void updateHostConnectionFields();
    void updateJoinServerFields();
    void refreshHostStartPositions();
    void refreshJoinStartPositions();
    void refreshProjectControls();
    void refreshUi();

    AppServices& services_;
    MultiplayerPanelModel& model_;

    // Host tab widgets
    QFormLayout* hostForm_ = nullptr;
    QLineEdit* hostNameEdit_ = nullptr;
    QComboBox* modeCombo_ = nullptr;
    QWidget* customRelayRow_ = nullptr;
    QLineEdit* relayHostEdit_ = nullptr;
    QSpinBox* relayPortSpin_ = nullptr;
    QLineEdit* directAdvertiseEdit_ = nullptr;
    QComboBox* gameCombo_ = nullptr;
    QComboBox* hostAllianceCombo_ = nullptr;
    QComboBox* hostStartPosCombo_ = nullptr;
    std::vector<sdk::StartPosition> hostStartOptions_;
    QLabel* hostProjectLabel_ = nullptr;
    QCheckBox* spectatorsCheck_ = nullptr;
    QPushButton* hostToggleBtn_ = nullptr;
    QPushButton* hostViewFieldBtn_ = nullptr;
    QLabel* shareCodeTitle_ = nullptr;
    QLabel* shareCodeHint_ = nullptr;
    QLineEdit* inviteOutEdit_ = nullptr;
    QPushButton* copyInviteBtn_ = nullptr;
    QLabel* hostStatusLabel_ = nullptr;
    QLabel* hostRobotStatusLabel_ = nullptr;
    QListWidget* hostRosterList_ = nullptr;
    QComboBox* stationAssignCombo_ = nullptr;
    QPushButton* assignStationBtn_ = nullptr;
    QPushButton* kickBtn_ = nullptr;
    QPushButton* startMatchBtn_ = nullptr;
    QPushButton* abortMatchBtn_ = nullptr;
    QPushButton* lobbyBtn_ = nullptr;

    // Join tab widgets
    QFormLayout* joinForm_ = nullptr;
    QLineEdit* joinNameEdit_ = nullptr;
    QLineEdit* joinInviteEdit_ = nullptr;
    QComboBox* joinAllianceCombo_ = nullptr;
    QComboBox* joinStartPosCombo_ = nullptr;
    std::vector<sdk::StartPosition> joinStartOptions_;
    QComboBox* joinServerCombo_ = nullptr;
    QWidget* joinCustomServerRow_ = nullptr;
    QLineEdit* joinCustomHostEdit_ = nullptr;
    QSpinBox* joinCustomPortSpin_ = nullptr;
    QLabel* joinProjectLabel_ = nullptr;
    QPushButton* joinToggleBtn_ = nullptr;
    QPushButton* joinViewFieldBtn_ = nullptr;
    QPushButton* clientReadyBtn_ = nullptr;
    QLabel* clientStatusLabel_ = nullptr;
    QLabel* joinRobotStatusLabel_ = nullptr;
    QListWidget* clientRosterList_ = nullptr;
};

}  // namespace wpiemu::app
