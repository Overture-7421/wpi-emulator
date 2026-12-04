#include "driver_station_panel.h"

#include <QAction>
#include <QButtonGroup>
#include <QDialog>
#include <QHBoxLayout>
#include <QLabel>
#include <QMenu>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QPushButton>
#include <QResizeEvent>
#include <QSignalBlocker>
#include <QStyle>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "hud_model.h"
#include "joystick_editor.h"
#include "status_chip.h"
#include "wpiemu/sdk/core/units.h"

namespace wpiemu::app::runview {
namespace {

constexpr int kHideChipsWidth = 880;
constexpr int kHideBannerWidth = 740;

// Single-line QLabel that keeps the full string in text() (for tooltips and tests)
// while painting an elided string so it never expands or wraps the single-row bar.
class ElidedBannerLabel final : public QLabel {
public:
    explicit ElidedBannerLabel(QWidget* parent = nullptr) : QLabel(parent) {
        setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        setMinimumWidth(0);
    }

    QSize sizeHint() const override { return {120, QLabel::sizeHint().height()}; }
    QSize minimumSizeHint() const override { return {0, QLabel::minimumSizeHint().height()}; }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const QRect r = rect().adjusted(0, 1, 0, -1);
        p.setPen(QPen(QColor(79, 140, 255, 140), 1.0));
        p.setBrush(QColor(59, 111, 182, 42));
        p.drawRoundedRect(r, 6, 6);

        QFont f = font();
        f.setWeight(QFont::DemiBold);
        p.setFont(f);
        p.setPen(palette().color(QPalette::WindowText));
        const QRect textRect = r.adjusted(8, 0, -8, 0);
        const QString elided = p.fontMetrics().elidedText(text(), Qt::ElideRight, std::max(0, textRect.width()));
        p.drawText(textRect, Qt::AlignVCenter | Qt::AlignLeft, elided);
    }
};

QIcon cogIcon(const QColor& color) {
    const qreal dpr = 2.0;
    QPixmap pm(QSize(20, 20) * dpr);
    pm.setDevicePixelRatio(dpr);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    p.translate(10, 10);
    p.setPen(Qt::NoPen);
    p.setBrush(color);
    QPainterPath gear;
    constexpr int kTeeth = 8;
    for (int i = 0; i < kTeeth * 2; ++i) {
        const double r = (i % 2 == 0) ? 9.0 : 6.6;
        const double a0 = (i - 0.35) * sdk::kPi / kTeeth, a1 = (i + 0.35) * sdk::kPi / kTeeth;
        const QPointF p0(r * std::cos(a0), r * std::sin(a0)), p1(r * std::cos(a1), r * std::sin(a1));
        if (i == 0) gear.moveTo(p0);
        else gear.lineTo(p0);
        gear.lineTo(p1);
    }
    gear.closeSubpath();
    QPainterPath hole;
    hole.addEllipse(QPointF(0, 0), 2.9, 2.9);
    p.drawPath(gear.subtracted(hole));
    return QIcon(pm);
}

QIcon chevronDownIcon(const QColor& color) {
    const qreal dpr = 2.0;
    QPixmap pm(QSize(18, 18) * dpr);
    pm.setDevicePixelRatio(dpr);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QPen(color, 1.8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    QPainterPath path;
    path.moveTo(4.0, 6.5);
    path.lineTo(9.0, 11.5);
    path.lineTo(14.0, 6.5);
    p.drawPath(path);
    return QIcon(pm);
}

QIcon drawerIcon(const QColor& color) {
    const qreal dpr = 2.0;
    QPixmap pm(QSize(18, 18) * dpr);
    pm.setDevicePixelRatio(dpr);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QPen(color, 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawRoundedRect(QRectF(2.5, 3.0, 13.0, 12.0), 2.0, 2.0);
    p.drawLine(QPointF(2.5, 10.5), QPointF(15.5, 10.5));
    return QIcon(pm);
}

QString readyButtonStyle(const QColor& c) {
    return QStringLiteral(
               "QPushButton { background: rgba(%1,%2,%3,30); border: 2px solid rgb(%1,%2,%3); border-radius: 6px; font-weight: bold;"
               " padding: 2px 10px; }"
               "QPushButton:hover { background: rgba(%1,%2,%3,70); }"
               "QPushButton:checked { background: rgb(%1,%2,%3); color: white; }"
               "QPushButton:disabled { border-color: rgba(%1,%2,%3,70); background: transparent; }")
        .arg(c.red())
        .arg(c.green())
        .arg(c.blue());
}

}  // namespace

DriverStationPanel::DriverStationPanel(DriverStationModel& model, JoystickManager& joysticks, QWidget* parent)
    : QWidget(parent), model_(model), joysticks_(joysticks) {
    setObjectName(QStringLiteral("runview.driverStation"));
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);

    enable_ = new EnableSwitch(this);

    eStop_ = new QPushButton(tr("E-STOP"), this);
    eStop_->setObjectName(QStringLiteral("runview.eStopButton"));
    eStop_->setSizePolicy(QSizePolicy::Minimum, QSizePolicy::Fixed);
    eStop_->setStyleSheet(QStringLiteral(
        "QPushButton { background: #b3261e; color: white; font-weight: bold; border-radius: 6px; padding: 2px 10px; }"
        "QPushButton:hover { background: #d3342b; }"
        "QPushButton:disabled { background: #5c2a27; color: #aaa; }"));

    auto* modeGroup = new QButtonGroup(this);
    modeGroup->setExclusive(true);
    struct ModeInfo {
        DsMode mode;
        const char* name;
        const char* tip;
    };
    const ModeInfo modes[4] = {
        {DsMode::Auto, QT_TR_NOOP("Auto"), QT_TR_NOOP("Autonomous: Enable runs until you disable")},
        {DsMode::Teleop, QT_TR_NOOP("Teleop"), QT_TR_NOOP("Teleoperated: Enable runs until you disable")},
        {DsMode::Practice, QT_TR_NOOP("Practice"), QT_TR_NOOP("Enable runs autonomous, a short gap, then teleop on the match clock")},
        {DsMode::Test, QT_TR_NOOP("Test"), QT_TR_NOOP("Test mode: Enable runs until you disable")},
    };
    modeRowWidget_ = new QWidget(this);
    modeRowWidget_->setSizePolicy(QSizePolicy::Minimum, QSizePolicy::Fixed);
    auto* modeRow = new QHBoxLayout(modeRowWidget_);
    modeRow->setContentsMargins(0, 0, 0, 0);
    modeRow->setSpacing(3);
    for (int i = 0; i < 4; ++i) {
        modeButtons_[i] = new QPushButton(tr(modes[i].name), modeRowWidget_);
        modeButtons_[i]->setCheckable(true);
        modeButtons_[i]->setStyleSheet(QStringLiteral(
            "QPushButton { padding: 2px 8px; }"
            "QPushButton:checked { background: palette(highlight); color: palette(highlighted-text); font-weight: 600; }"
            "QPushButton[live=\"true\"] { background: #2e9e5b; color: white; font-weight: 600; border-color: #2e9e5b; }"));
        modeButtons_[i]->setToolTip(tr(modes[i].tip));
        modeGroup->addButton(modeButtons_[i], static_cast<int>(modes[i].mode));
        modeRow->addWidget(modeButtons_[i]);
    }

    clientRowWidget_ = new QWidget(this);
    clientRowWidget_->setSizePolicy(QSizePolicy::Minimum, QSizePolicy::Fixed);
    auto* clientRow = new QHBoxLayout(clientRowWidget_);
    clientRow->setContentsMargins(0, 0, 0, 0);
    clientRow->setSpacing(6);
    readyButton_ = new QPushButton(tr("Ready"), clientRowWidget_);
    readyButton_->setObjectName(QStringLiteral("runview.dsReadyButton"));
    readyButton_->setCheckable(true);
    readyButton_->setStyleSheet(readyButtonStyle(toneColor(Tone::Success)));
    controlsButton_ = new QPushButton(tr("Controls…"), clientRowWidget_);
    controlsButton_->setObjectName(QStringLiteral("runview.dsControlsButton"));
    clientRow->addWidget(readyButton_);
    clientRow->addWidget(controlsButton_);
    clientRowWidget_->hide();

    remoteBanner_ = new ElidedBannerLabel(this);
    remoteBanner_->setObjectName(QStringLiteral("runview.dsRemoteBanner"));
    remoteBanner_->hide();

    robotChip_ = new StatusChip(this);
    joystickChip_ = new StatusChip(this);

    matchMenu_ = new QMenu(this);
    matchMenu_->setObjectName(QStringLiteral("runview.matchMenu"));
    matchMenuButton_ = new QToolButton(this);
    matchMenuButton_->setObjectName(QStringLiteral("runview.matchMenuButton"));
    matchMenuButton_->setText(tr("Match"));
    matchMenuButton_->setPopupMode(QToolButton::InstantPopup);
    matchMenuButton_->setToolButtonStyle(Qt::ToolButtonTextOnly);
    matchMenuButton_->setMenu(matchMenu_);
    matchMenuButton_->setCursor(Qt::PointingHandCursor);
    matchMenuButton_->hide();

    const QColor iconColor = palette().color(QPalette::WindowText);
    drawerButton_ = new QToolButton(this);
    drawerButton_->setObjectName(QStringLiteral("runview.drawerToggleButton"));
    drawerButton_->setIcon(drawerIcon(iconColor));
    drawerButton_->setIconSize(QSize(18, 18));
    drawerButton_->setCheckable(true);
    drawerButton_->setAutoRaise(true);
    drawerButton_->setCursor(Qt::PointingHandCursor);
    drawerButton_->setToolTip(tr("Show or hide the drawer (Console, Stats, Setup) (Ctrl+J)"));
    drawerButton_->setAccessibleName(tr("Toggle drawer"));

    settingsButton_ = new QToolButton(this);
    settingsButton_->setObjectName(QStringLiteral("runview.dsSettingsButton"));
    settingsButton_->setIcon(cogIcon(iconColor));
    settingsButton_->setIconSize(QSize(18, 18));
    settingsButton_->setAutoRaise(true);
    settingsButton_->setCursor(Qt::PointingHandCursor);
    settingsButton_->setToolTip(tr("Joysticks and keyboard bindings"));
    settingsButton_->setAccessibleName(tr("Joysticks"));

    hideButton_ = new QToolButton(this);
    hideButton_->setObjectName(QStringLiteral("runview.dsHideButton"));
    hideButton_->setIcon(chevronDownIcon(iconColor));
    hideButton_->setIconSize(QSize(16, 16));
    hideButton_->setAutoRaise(true);
    hideButton_->setCursor(Qt::PointingHandCursor);
    hideButton_->setToolTip(tr("Hide Driver Station bar (Ctrl+D)"));
    hideButton_->setAccessibleName(tr("Hide Driver Station bar"));

    editor_ = new JoystickEditor(joysticks_, this);
    settingsDialog_ = new QDialog(this);
    settingsDialog_->setObjectName(QStringLiteral("runview.dsSettings"));
    settingsDialog_->setWindowTitle(tr("Driver Station — Joysticks"));
    auto* dialogLayout = new QVBoxLayout(settingsDialog_);
    dialogLayout->addWidget(editor_);
    settingsDialog_->resize(560, 560);

    barLayout_ = new QHBoxLayout(this);
    barLayout_->addWidget(enable_);
    barLayout_->addWidget(eStop_);
    barLayout_->addWidget(modeRowWidget_);
    barLayout_->addWidget(clientRowWidget_);
    barLayout_->addWidget(remoteBanner_, 1);
    barLayout_->addStretch(0);
    barLayout_->addWidget(robotChip_);
    barLayout_->addWidget(joystickChip_);
    barLayout_->addWidget(matchMenuButton_);
    barLayout_->addWidget(drawerButton_);
    barLayout_->addWidget(settingsButton_);
    barLayout_->addWidget(hideButton_);

    disableAction_ = new QAction(tr("Disable robot"), this);
    disableAction_->setShortcuts({QKeySequence(Qt::Key_Return), QKeySequence(Qt::Key_Enter)});
    disableAction_->setShortcutContext(Qt::WindowShortcut);
    eStopAction_ = new QAction(tr("Emergency stop"), this);
    eStopAction_->setShortcut(QKeySequence(Qt::Key_Space));
    eStopAction_->setShortcutContext(Qt::WindowShortcut);

    connect(settingsButton_, &QToolButton::clicked, this, [this] { showSettings(1); });
    connect(drawerButton_, &QToolButton::toggled, this, [this](bool on) { emit drawerToggled(on); });
    connect(hideButton_, &QToolButton::clicked, this, &DriverStationPanel::hideBarRequested);

    connect(enable_, &QAbstractButton::clicked, this, [this] {
        if (presentation_ == DriverStationPresentation::MultiplayerHost) {
            if (remoteState_.phaseName == QLatin1String("Ended")) {
                emit hostReturnToLobbyRequested();
            } else if (remoteState_.isFreePlay) {
                emit hostDisableFreeModeRequested();
            } else if (!remoteState_.matchActive) {
                if (hostSelectedMode_ == DsMode::Practice) {
                    emit hostStartMatchRequested();
                } else {
                    const auto mode = hostSelectedMode_ == DsMode::Auto
                                          ? sdk::proto::RobotMode::Autonomous
                                          : (hostSelectedMode_ == DsMode::Test ? sdk::proto::RobotMode::Test
                                                                               : sdk::proto::RobotMode::Teleop);
                    emit hostStartFreeModeRequested(mode);
                }
            }
            refresh();
            return;
        }
        if (presentation_ != DriverStationPresentation::Solo) {
            refresh();
            return;
        }
        if (model_.enabled()) model_.disable();
        else model_.setEnabled(true);
        refresh();
    });
    connect(disableAction_, &QAction::triggered, this, [this] {
        if (presentation_ == DriverStationPresentation::MultiplayerHost) {
            if (remoteState_.isFreePlay) emit hostDisableFreeModeRequested();
            return;
        }
        if (presentation_ == DriverStationPresentation::Solo) model_.disable();
    });
    connect(eStopAction_, &QAction::triggered, this, [this] {
        if (presentation_ == DriverStationPresentation::MultiplayerHost) {
            if (remoteState_.matchActive) emit hostEStopMatchRequested();
            return;
        }
        if (presentation_ == DriverStationPresentation::Solo) model_.eStop();
    });
    connect(eStop_, &QPushButton::clicked, this, [this] {
        if (presentation_ == DriverStationPresentation::MultiplayerHost) {
            if (remoteState_.matchActive) emit hostEStopMatchRequested();
            return;
        }
        if (presentation_ != DriverStationPresentation::Solo) return;
        if (model_.eStopped()) model_.clearEStop();
        else model_.eStop();
    });
    connect(readyButton_, &QPushButton::toggled, this, [this](bool on) {
        if (!updating_) emit clientReadyToggled(on);
    });
    connect(controlsButton_, &QPushButton::clicked, this, [this] {
        if (presentation_ == DriverStationPresentation::SimplifiedClient) {
            emit configureControlsRequested();
        } else {
            showSettings(1);
        }
    });
    connect(modeGroup, &QButtonGroup::idClicked, this, [this](int id) {
        if (!updating_) {
            if (presentation_ == DriverStationPresentation::Solo) {
                model_.setDsMode(static_cast<DsMode>(id));
            } else if (presentation_ == DriverStationPresentation::MultiplayerHost && !remoteState_.matchActive) {
                hostSelectedMode_ = static_cast<DsMode>(id);
            }
        }
        refresh();
    });

    connect(&model_, &DriverStationModel::changed, this, &DriverStationPanel::refresh);
    connect(&joysticks_, &JoystickManager::slotChanged, this, [this] { refresh(); });
    connect(&joysticks_, &JoystickManager::sourcesChanged, this, [this] { refresh(); });

    clockTimer_ = new QTimer(this);
    clockTimer_->setInterval(100);
    connect(clockTimer_, &QTimer::timeout, this, &DriverStationPanel::refreshClock);
    clockTimer_->start();

    applyDensity(metricsFor(Density::Comfortable));
    applyPresentationVisibility();
    refresh();
}

void DriverStationPanel::applyDensity(const DensityMetrics& metrics) {
    metrics_ = metrics;
    setFixedHeight(metrics.barHeight);
    barLayout_->setContentsMargins(metrics.barMarginH, metrics.barMarginV, metrics.barMarginH, metrics.barMarginV);
    barLayout_->setSpacing(metrics.barSpacing);

    const int h = metrics.controlHeight;
    enable_->setFixedHeight(h);
    eStop_->setFixedHeight(h);
    for (int i = 0; i < 4; ++i) modeButtons_[i]->setFixedHeight(h);
    readyButton_->setFixedHeight(h);
    controlsButton_->setFixedHeight(h);
    remoteBanner_->setFixedHeight(h);
    matchMenuButton_->setFixedHeight(h);
    drawerButton_->setFixedSize(h, h);
    settingsButton_->setFixedSize(h, h);
    hideButton_->setFixedSize(std::max(24, h - 6), h);
}

void DriverStationPanel::setDrawerOpen(bool open) {
    if (drawerButton_->isChecked() == open) return;
    const QSignalBlocker block(drawerButton_);
    drawerButton_->setChecked(open);
}

void DriverStationPanel::setRobotConnected(bool connected) {
    robotConnected_ = connected;
    robotChip_->setStatus(connected ? Tone::Success : Tone::Neutral,
                          connected ? tr("Simulating") : tr("No sim"),
                          connected ? tr("The robot program is running in the simulation")
                                    : tr("Waiting for the robot to connect"));
    updateResponsiveVisibility();
    refresh();
}

void DriverStationPanel::setPresentation(DriverStationPresentation mode) {
    if (presentation_ == mode) return;
    presentation_ = mode;
    applyPresentationVisibility();
    refresh();
}

void DriverStationPanel::setRemoteState(const RemoteDriverStationState& state) {
    remoteState_ = state;
    if (presentation_ != DriverStationPresentation::Solo) refresh();
}

void DriverStationPanel::setMatchPanelState(const MatchPanelState& state) {
    matchState_ = state;
    matchMenuButton_->setVisible(state.visible);
    rebuildMatchMenu();
}

void DriverStationPanel::rebuildMatchMenu() {
    matchMenu_->clear();
    if (!matchState_.visible) return;
    if (matchState_.isHost && !matchState_.shareCode.isEmpty()) {
        const QString copyText = matchState_.copyLabel.isEmpty() ? tr("Copy Code") : matchState_.copyLabel;
        connect(matchMenu_->addAction(copyText), &QAction::triggered, this, &DriverStationPanel::matchCopyRequested);
    }
    if (matchState_.showLobbyButton) {
        connect(matchMenu_->addAction(tr("Lobby & Roster…")), &QAction::triggered, this,
                &DriverStationPanel::matchLobbyRequested);
    }
    connect(matchMenu_->addAction(tr("Show Match Tab")), &QAction::triggered, this,
            &DriverStationPanel::matchTabRequested);
    if (matchState_.canRejoin) {
        connect(matchMenu_->addAction(tr("Rejoin Match")), &QAction::triggered, this,
                &DriverStationPanel::matchRejoinRequested);
    }
    matchMenu_->addSeparator();
    const QString leaveText = matchState_.leaveLabel.isEmpty() ? tr("Leave Match") : matchState_.leaveLabel;
    connect(matchMenu_->addAction(leaveText), &QAction::triggered, this, &DriverStationPanel::matchLeaveRequested);
}

void DriverStationPanel::applyPresentationVisibility() {
    const bool isSimple = (presentation_ == DriverStationPresentation::SimplifiedClient);
    const bool isClient = (presentation_ == DriverStationPresentation::MultiplayerEmulator || isSimple);

    enable_->setVisible(!isSimple);
    eStop_->setVisible(!isSimple);
    modeRowWidget_->setVisible(!isSimple);
    clientRowWidget_->setVisible(isClient);
    settingsButton_->setVisible(!isSimple);
    updateResponsiveVisibility();
}

void DriverStationPanel::updateResponsiveVisibility() {
    const int w = width();
    const bool narrowChips = (w > 0 && w < kHideChipsWidth);
    const bool narrowBanner = (w > 0 && w < kHideBannerWidth);
    const bool isSolo = (presentation_ == DriverStationPresentation::Solo);
    const bool isSimple = (presentation_ == DriverStationPresentation::SimplifiedClient);

    remoteBanner_->setVisible(!isSolo && !narrowBanner);
    // When banner is hidden (Solo or narrow), give the trailing spacer stretch so right-side icons stay right-aligned.
    barLayout_->setStretch(4, remoteBanner_->isVisibleTo(this) ? 1 : 0);
    barLayout_->setStretch(5, remoteBanner_->isVisibleTo(this) ? 0 : 1);
    joystickChip_->setVisible(!narrowChips);
    robotChip_->setVisible(!narrowChips && !isSimple && (!robotConnected_ || !model_.robotAvailable()));
}

void DriverStationPanel::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    updateResponsiveVisibility();
}

void DriverStationPanel::refresh() {
    updating_ = true;

    if (presentation_ == DriverStationPresentation::Solo) {
        const bool enabled = model_.enabled();
        enable_->setKind(EnableSwitch::Kind::Switch);
        enable_->setLocked(model_.eStopped());
        enable_->setChecked(enabled);
        enable_->setText(enabled ? tr("ENABLED") : tr("DISABLED"));
        enable_->setToolTip(enabled ? tr("Disable the robot immediately") : tr("Enable the robot in the selected mode"));
        enable_->setEnabled(model_.canEnable() || enabled);
        eStop_->setText(model_.eStopped() ? tr("E-STOPPED") : tr("E-STOP"));
        eStop_->setToolTip(model_.eStopped()
                               ? tr("Clear the emergency stop so the robot can be enabled again")
                               : tr("Latch an emergency stop (Space). Cleared by clearing it here or restarting the robot."));
        eStop_->setEnabled(model_.robotAvailable() || model_.eStopped());
        for (int i = 0; i < 4; ++i) modeButtons_[i]->setEnabled(true);
        modeButtons_[std::clamp(static_cast<int>(model_.dsMode()), 0, 3)]->setChecked(true);
    } else if (presentation_ == DriverStationPresentation::MultiplayerHost) {
        const QString phase = remoteState_.phaseName.isEmpty() ? tr("Lobby") : remoteState_.phaseName;
        const QString station = remoteState_.stationText.isEmpty() ? tr("Red 1") : remoteState_.stationText;
        const bool isPractice = (hostSelectedMode_ == DsMode::Practice);
        const auto modeLabel = [&](DsMode m) {
            switch (m) {
                case DsMode::Auto: return tr("Auto");
                case DsMode::Teleop: return tr("Teleop");
                case DsMode::Test: return tr("Test");
                case DsMode::Practice: return tr("Practice");
            }
            return tr("Practice");
        };
        const QString banner =
            remoteState_.matchActive
                ? tr("Hosting • %1 • %2").arg(station, phase)
                : (phase == QLatin1String("Ended")
                       ? tr("Hosting • %1 • Match Ended").arg(station)
                       : (!isPractice
                              ? tr("Hosting • %1 • %2").arg(station, modeLabel(hostSelectedMode_))
                              : (remoteState_.allPlayersReady
                                     ? tr("Hosting • %1 • All ready").arg(station)
                                     : tr("Hosting • %1 • Waiting for Ready").arg(station))));
        remoteBanner_->setText(banner);
        remoteBanner_->setToolTip(banner);
        const bool canSwitchMode = !remoteState_.matchActive && phase != QLatin1String("Ended");
        for (int i = 0; i < 4; ++i) modeButtons_[i]->setEnabled(canSwitchMode);
        modeButtons_[std::clamp(static_cast<int>(hostSelectedMode_), 0, 3)]->setChecked(true);

        enable_->setLocked(false);
        if (remoteState_.isFreePlay) {
            enable_->setKind(EnableSwitch::Kind::Switch);
            enable_->setChecked(true);
            enable_->setText(tr("Disable (%1)").arg(phase));
            enable_->setEnabled(true);
            enable_->setToolTip(tr("Disable all robots and return to the Lobby (Enter)."));
        } else if (remoteState_.matchActive) {
            enable_->setKind(EnableSwitch::Kind::Action);
            enable_->setChecked(true);
            enable_->setText(tr("Running (%1)").arg(phase));
            enable_->setEnabled(false);
            enable_->setToolTip(tr("The remote Practice match is in progress. Use E-STOP MATCH to abort."));
        } else if (phase == QLatin1String("Ended")) {
            enable_->setKind(EnableSwitch::Kind::Action);
            enable_->setChecked(false);
            enable_->setText(tr("Return to Lobby"));
            enable_->setEnabled(true);
            enable_->setToolTip(tr("Reset the field and return all players to the Lobby for another match."));
        } else if (isPractice) {
            enable_->setKind(EnableSwitch::Kind::Action);
            enable_->setChecked(false);
            enable_->setText(tr("Start Match"));
            enable_->setEnabled(remoteState_.allPlayersReady);
            enable_->setToolTip(remoteState_.allPlayersReady
                                    ? tr("Start the remote Practice match (Countdown → Auto → Teleop)")
                                    : tr("Waiting for all connected players to click Ready"));
        } else {
            enable_->setKind(EnableSwitch::Kind::Switch);
            enable_->setChecked(false);
            enable_->setText(tr("Enable (%1)").arg(modeLabel(hostSelectedMode_)));
            enable_->setEnabled(true);
            enable_->setToolTip(tr("Enable all connected robots immediately in untimed %1 mode.")
                                    .arg(modeLabel(hostSelectedMode_)));
        }
        eStop_->setText(tr("E-STOP"));
        eStop_->setEnabled(remoteState_.matchActive);
        eStop_->setToolTip(tr("Immediately emergency-stop the remote match for all players (Space)."));
    } else {
        const QString phase = remoteState_.phaseName.isEmpty() ? tr("Lobby") : remoteState_.phaseName;
        const QString station = remoteState_.stationText.isEmpty()
                                    ? (remoteState_.isSpectator ? tr("Spectator") : tr("Assigned by host"))
                                    : remoteState_.stationText;
        const QString banner =
            remoteState_.isSpectator
                ? tr("Spectating • Match controlled by host (%1)").arg(phase)
                : tr("Driver Station controlled by match host (FMS) • %1 • %2").arg(station, phase);
        remoteBanner_->setText(banner);
        remoteBanner_->setToolTip(banner);

        for (int i = 0; i < 4; ++i) modeButtons_[i]->setEnabled(false);
        const DsMode shownMode =
            remoteState_.isFreePlay
                ? (remoteState_.isAuto ? DsMode::Auto : (remoteState_.isTest ? DsMode::Test : DsMode::Teleop))
                : DsMode::Practice;
        modeButtons_[static_cast<int>(shownMode)]->setChecked(true);

        enable_->setKind(EnableSwitch::Kind::Switch);
        enable_->setLocked(false);
        enable_->setChecked(remoteState_.robotEnabled);
        enable_->setText(remoteState_.robotEnabled ? tr("Enabled by Host (%1)").arg(phase)
                                                   : tr("Controlled by Host (%1)").arg(phase));
        enable_->setEnabled(false);
        enable_->setToolTip(tr("Enable / Disable and match modes are controlled by the match host."));
        eStop_->setText(tr("E-STOP"));
        eStop_->setEnabled(false);
        eStop_->setToolTip(tr("Only the match host can E-Stop the shared match."));

        readyButton_->setVisible(!remoteState_.isSpectator);
        readyButton_->setChecked(remoteState_.localReady);
        readyButton_->setText(remoteState_.localReady ? tr("Ready ✓") : tr("Ready"));
        readyButton_->setToolTip(remoteState_.localReady ? tr("Click to cancel Ready") : tr("Mark yourself ready for the match"));
        readyButton_->setEnabled(!remoteState_.matchActive && !remoteState_.isSpectator);
        controlsButton_->setVisible(!remoteState_.isSpectator);
    }

    int connected = 0;
    for (int i = 0; i < joy::kSlotCount; ++i)
        if (joysticks_.slotConnected(i) && !joysticks_.slot(i).sourceId.isEmpty()) ++connected;
    joystickChip_->setStatus(connected > 0 ? Tone::Success : Tone::Neutral, tr("Joy: %1").arg(connected),
                             tr("Joystick ports with a connected device"));
    if (!model_.robotAvailable() && presentation_ != DriverStationPresentation::SimplifiedClient) {
        robotChip_->setStatus(Tone::Neutral, tr("No sim"), tr("Waiting for the robot to connect"));
    }
    updateResponsiveVisibility();
    updating_ = false;
    refreshClock();
}

void DriverStationPanel::showSettings(int tab) {
    if (tab == 0 && presentation_ == DriverStationPresentation::Solo) {
        emit setupRequested();
        return;
    }
    settingsDialog_->show();
    settingsDialog_->raise();
    settingsDialog_->activateWindow();
}

void DriverStationPanel::refreshLiveMode() {
    if (presentation_ != DriverStationPresentation::Solo) {
        for (int i = 0; i < 4; ++i) {
            const bool live = remoteState_.robotEnabled &&
                              ((i == static_cast<int>(DsMode::Auto) && remoteState_.isAuto) ||
                               (i == static_cast<int>(DsMode::Test) && remoteState_.isTest) ||
                               (i == static_cast<int>(DsMode::Teleop) && !remoteState_.isAuto && !remoteState_.isTest));
            if (modeButtons_[i]->property("live").toBool() == live) continue;
            modeButtons_[i]->setProperty("live", live);
            modeButtons_[i]->style()->unpolish(modeButtons_[i]);
            modeButtons_[i]->style()->polish(modeButtons_[i]);
        }
        return;
    }

    const MatchSegment* seg = model_.matchActive() ? model_.match().current() : nullptr;
    for (int i = 0; i < 4; ++i) {
        const bool live = seg != nullptr && seg->enabled &&
                          ((i == static_cast<int>(DsMode::Auto) && seg->mode == sdk::proto::RobotMode::Autonomous) ||
                           (i == static_cast<int>(DsMode::Teleop) && seg->mode == sdk::proto::RobotMode::Teleop));
        if (modeButtons_[i]->property("live").toBool() == live) continue;
        modeButtons_[i]->setProperty("live", live);
        modeButtons_[i]->style()->unpolish(modeButtons_[i]);
        modeButtons_[i]->style()->polish(modeButtons_[i]);
    }
}

void DriverStationPanel::refreshClock() {
    refreshLiveMode();
    QString text;
    if (presentation_ != DriverStationPresentation::Solo) {
        if (remoteState_.matchActive && !remoteState_.isFreePlay && !remoteState_.phaseName.isEmpty()) {
            text = QStringLiteral("%1  %2").arg(remoteState_.phaseName, formatClock(remoteState_.phaseRemainingS));
        }
    } else if (model_.matchActive()) {
        text = QStringLiteral("%1  %2").arg(model_.matchPhaseText(), formatClock(model_.match().remainingS()));
    }
    if (text == lastClock_) return;
    lastClock_ = text;
    emit matchClockChanged(text);
}

}  // namespace wpiemu::app::runview
