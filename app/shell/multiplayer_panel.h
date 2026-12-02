#pragma once

// Dialog for hosting a 3v3 match or joining an existing match as an emulator client.
// Binds strictly to MultiplayerPanelModel (app/common) — no direct app/host dependency.

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>

#include "common/app_services.h"
#include "common/multiplayer_service.h"

namespace wpiemu::app {

class MultiplayerDialog final : public QDialog {
    Q_OBJECT
public:
    explicit MultiplayerDialog(AppServices& services, QWidget* parent = nullptr);
    ~MultiplayerDialog() override;

    MultiplayerPanelModel& model() { return model_; }

private:
    void buildHostTab(QWidget* tab);
    void buildJoinTab(QWidget* tab);
    void refreshUi();
    sdk::RobotConfig activeRobotConfig() const;

    AppServices& services_;
    MultiplayerPanelModel model_;

    // Host tab widgets
    QLineEdit* hostNameEdit_ = nullptr;
    QComboBox* modeCombo_ = nullptr;
    QLineEdit* relayHostEdit_ = nullptr;
    QComboBox* gameCombo_ = nullptr;
    QCheckBox* spectatorsCheck_ = nullptr;
    QPushButton* hostToggleBtn_ = nullptr;
    QLineEdit* inviteOutEdit_ = nullptr;
    QPushButton* copyInviteBtn_ = nullptr;
    QLabel* hostStatusLabel_ = nullptr;
    QListWidget* hostRosterList_ = nullptr;
    QComboBox* stationAssignCombo_ = nullptr;
    QPushButton* assignStationBtn_ = nullptr;
    QPushButton* kickBtn_ = nullptr;
    QPushButton* startMatchBtn_ = nullptr;
    QPushButton* abortMatchBtn_ = nullptr;
    QPushButton* lobbyBtn_ = nullptr;

    // Join tab widgets
    QLineEdit* joinNameEdit_ = nullptr;
    QLineEdit* joinInviteEdit_ = nullptr;
    QComboBox* joinAllianceCombo_ = nullptr;
    QPushButton* joinToggleBtn_ = nullptr;
    QPushButton* clientReadyBtn_ = nullptr;
    QLabel* clientStatusLabel_ = nullptr;
    QListWidget* clientRosterList_ = nullptr;
};

}  // namespace wpiemu::app
