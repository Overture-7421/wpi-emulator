#pragma once

#include <QString>
#include <QWidget>

#include <vector>

class QLabel;
class QLineEdit;
class QListWidget;
class QPushButton;

namespace wpiemu::app::runview {

struct MatchRosterRow {
    QString name;
    QString role;
    QString station;
    bool ready = false;
    bool connected = true;
    double rttMs = 0.0;

    bool operator==(const MatchRosterRow&) const = default;
};

struct MatchPanelState {
    bool visible = false;
    bool isHost = false;
    QString roleText;
    QString scoreText;
    QString statusText;
    QString shareCode;
    QString copyLabel;
    bool canRejoin = false;
    bool showLobbyButton = true;
    QString leaveLabel;
    std::vector<MatchRosterRow> roster;

    bool operator==(const MatchPanelState&) const = default;
};

// Drawer "Match" tab: shows the live roster, room code + Copy (host), status, and match actions.
class MatchTabView final : public QWidget {
    Q_OBJECT
public:
    explicit MatchTabView(QWidget* parent = nullptr);

    void setState(const MatchPanelState& state);
    QListWidget* rosterList() const { return rosterList_; }

signals:
    void copyRequested();
    void lobbyRequested();
    void leaveRequested();
    void rejoinRequested();

private:
    QLabel* summaryLabel_ = nullptr;
    QLineEdit* codeEdit_ = nullptr;
    QPushButton* copyButton_ = nullptr;
    QPushButton* lobbyButton_ = nullptr;
    QPushButton* rejoinButton_ = nullptr;
    QPushButton* leaveButton_ = nullptr;
    QListWidget* rosterList_ = nullptr;
};

}  // namespace wpiemu::app::runview
