#include "driver_station_panel.h"

#include <QAction>
#include <QButtonGroup>
#include <QCheckBox>
#include <QDialog>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFontDatabase>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QPushButton>
#include <QRadioButton>
#include <QStyle>
#include <QTabWidget>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "hud_model.h"
#include "joystick_editor.h"
#include "status_chip.h"
#include "ui/widget_support.h"
#include "wpiemu/sdk/core/units.h"

namespace wpiemu::app::runview {
namespace {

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
        // Alternate outer/inner radius with a short flat on each tooth.
        const double r = (i % 2 == 0) ? 9.0 : 6.6;
        const double a0 = (i - 0.35) * sdk::kPi / kTeeth, a1 = (i + 0.35) * sdk::kPi / kTeeth;
        const QPointF p0(r * std::cos(a0), r * std::sin(a0)), p1(r * std::cos(a1), r * std::sin(a1));
        if (i == 0) gear.moveTo(p0); else gear.lineTo(p0);
        gear.lineTo(p1);
    }
    gear.closeSubpath();
    QPainterPath hole;
    hole.addEllipse(QPointF(0, 0), 2.9, 2.9);
    p.drawPath(gear.subtracted(hole));
    return QIcon(pm);
}

QString bigButtonStyle(const QColor& c) {
    return QStringLiteral(
               "QPushButton { background: rgba(%1,%2,%3,30); border: 2px solid rgb(%1,%2,%3); border-radius: 8px; font-weight: bold;"
               " font-size: 15px; padding: 6px; }"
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

    titleLabel_ = new QLabel(tr("Driver Station"), this);
    QFont bold = titleLabel_->font();
    bold.setBold(true);
    bold.setPointSizeF(bold.pointSizeF() * 1.15);
    titleLabel_->setFont(bold);
    robotChip_ = new StatusChip(this);
    joystickChip_ = new StatusChip(this);

    remoteBanner_ = new QLabel(this);
    remoteBanner_->setObjectName(QStringLiteral("runview.dsRemoteBanner"));
    remoteBanner_->setWordWrap(true);
    remoteBanner_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Minimum);
    remoteBanner_->setStyleSheet(QStringLiteral(
        "QLabel { background: rgba(59,111,182,42); border: 1px solid rgba(79,140,255,140);"
        " border-radius: 6px; padding: 4px 8px; font-weight: 600; }"));
    remoteBanner_->hide();

    enable_ = new EnableSwitch(this);
    enable_->setMinimumHeight(48);
    eStop_ = new QPushButton(tr("EMERGENCY STOP"), this);
    eStop_->setMinimumHeight(34);
    eStop_->setStyleSheet(QStringLiteral("QPushButton { background: #b3261e; color: white; font-weight: bold; border-radius: 6px; }"
                                         "QPushButton:hover { background: #d3342b; }"
                                         "QPushButton:disabled { background: #5c2a27; color: #aaa; }"));

    // Mode selector: Auto / Teleop / Practice / Test. Practice runs auto -> gap -> teleop on Enable.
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
    modeRowWidget_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    auto* modeRow = new QHBoxLayout(modeRowWidget_);
    modeRow->setContentsMargins(0, 0, 0, 0);
    modeRow->setSpacing(4);
    for (int i = 0; i < 4; ++i) {
        modeButtons_[i] = new QPushButton(tr(modes[i].name), modeRowWidget_);
        modeButtons_[i]->setCheckable(true);
        modeButtons_[i]->setMinimumHeight(30);
        // The app theme has no checked state for push buttons, so the selected mode needs its own highlight.
        // During a Practice match the segment that is running right now is marked "live" (green).
        modeButtons_[i]->setStyleSheet(QStringLiteral("QPushButton:checked { background: palette(highlight); color: palette(highlighted-text); font-weight: 600; }"
                                                      "QPushButton[live=\"true\"] { background: #2e9e5b; color: white; font-weight: 600; border-color: #2e9e5b; }"));
        modeButtons_[i]->setToolTip(tr(modes[i].tip));
        modeGroup->addButton(modeButtons_[i], static_cast<int>(modes[i].mode));
        modeRow->addWidget(modeButtons_[i], 1);
    }

    settingsButton_ = new QToolButton(this);
    settingsButton_->setObjectName(QStringLiteral("runview.dsSettingsButton"));
    settingsButton_->setIcon(cogIcon(palette().color(QPalette::WindowText)));
    settingsButton_->setIconSize(QSize(20, 20));
    settingsButton_->setAutoRaise(true);
    settingsButton_->setCursor(Qt::PointingHandCursor);
    settingsButton_->setToolTip(tr("Driver Station settings: alliance, station, game message, Practice timings and joysticks"));
    settingsButton_->setAccessibleName(tr("Driver Station settings"));

    enable_->setMinimumHeight(48);
    eStop_->setMinimumHeight(48);
    bigRowWidget_ = new QWidget(this);
    bigRowWidget_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    bigRowWidget_->setMinimumHeight(48);
    auto* bigRow = new QHBoxLayout(bigRowWidget_);
    bigRow->setContentsMargins(0, 0, 0, 0);
    bigRow->addWidget(enable_, 3);
    bigRow->addWidget(eStop_, 2);

    // Multiplayer client row (Ready toggle + Joysticks/Controls shortcut)
    clientRowWidget_ = new QWidget(this);
    clientRowWidget_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    clientRowWidget_->setMinimumHeight(36);
    auto* clientRow = new QHBoxLayout(clientRowWidget_);
    clientRow->setContentsMargins(0, 0, 0, 0);
    clientRow->setSpacing(8);
    readyButton_ = new QPushButton(tr("Ready"), clientRowWidget_);
    readyButton_->setObjectName(QStringLiteral("runview.dsReadyButton"));
    readyButton_->setCheckable(true);
    readyButton_->setMinimumHeight(36);
    readyButton_->setStyleSheet(bigButtonStyle(toneColor(Tone::Success)));
    controlsButton_ = new QPushButton(tr("Controls / Joysticks…"), clientRowWidget_);
    controlsButton_->setObjectName(QStringLiteral("runview.dsControlsButton"));
    controlsButton_->setMinimumHeight(36);
    clientRow->addWidget(readyButton_, 2);
    clientRow->addWidget(controlsButton_, 1);
    clientRowWidget_->hide();

    auto* head = new QHBoxLayout;
    head->addWidget(titleLabel_);
    head->addStretch(1);
    head->setSpacing(6);
    head->addWidget(robotChip_);
    head->addWidget(joystickChip_);
    head->addWidget(settingsButton_);

    // ---- Setup tab ----
    redAlliance_ = new QRadioButton(tr("Red"), this);
    blueAlliance_ = new QRadioButton(tr("Blue"), this);
    redAlliance_->setStyleSheet(QStringLiteral("QRadioButton { color: #e5484d; font-weight: bold; }"));
    blueAlliance_->setStyleSheet(QStringLiteral("QRadioButton { color: #4f8cff; font-weight: bold; }"));
    station_ = ui::quietWheel(new QComboBox(this));
    for (int s = 1; s <= 3; ++s) station_->addItem(tr("Station %1").arg(s), s);
    auto* allianceRow = new QHBoxLayout;
    allianceRow->addWidget(redAlliance_);
    allianceRow->addWidget(blueAlliance_);
    allianceRow->addWidget(station_, 1);

    message_ = new QLineEdit(this);
    message_->setPlaceholderText(tr("Game-specific message (e.g. field data)"));
    message_->setClearButtonEnabled(true);
    message_->setMaxLength(64);

    auto makeSeconds = [this](const SecondsRange& range) {
        auto* box = ui::quietWheel(new QDoubleSpinBox(this));
        box->setRange(range.min, range.max);
        box->setDecimals(0);
        box->setSuffix(tr(" s"));
        return box;
    };
    autoSeconds_ = makeSeconds(kAutoSecondsRange);
    gapSeconds_ = makeSeconds(kGapSecondsRange);
    teleopSeconds_ = makeSeconds(kTeleopSecondsRange);

    auto* setupTab = new QWidget(this);
    auto* form = new QFormLayout;
    form->setLabelAlignment(Qt::AlignLeft);
    form->addRow(tr("Alliance"), allianceRow);
    form->addRow(tr("Game message"), message_);

    auto* practiceBox = new QGroupBox(tr("Practice match"), this);
    practiceBox->setObjectName(QStringLiteral("runview.dsPracticeGroup"));
    auto* practiceForm = new QFormLayout(practiceBox);
    practiceForm->setLabelAlignment(Qt::AlignLeft);
    practiceForm->addRow(tr("Autonomous"), autoSeconds_);
    practiceForm->addRow(tr("Gap"), gapSeconds_);
    practiceForm->addRow(tr("Teleop"), teleopSeconds_);
    auto* setupLayout = new QVBoxLayout(setupTab);
    setupLayout->addLayout(form);
    setupLayout->addWidget(practiceBox);
    setupLayout->addStretch(1);

    editor_ = new JoystickEditor(joysticks_, this);
    settingsDialog_ = new QDialog(this);
    settingsDialog_->setObjectName(QStringLiteral("runview.dsSettings"));
    settingsDialog_->setWindowTitle(tr("Driver Station settings"));
    tabs_ = new QTabWidget(settingsDialog_);
    tabs_->addTab(setupTab, tr("Setup"));
    tabs_->addTab(editor_, tr("Joysticks"));
    auto* dialogLayout = new QVBoxLayout(settingsDialog_);
    dialogLayout->addWidget(tabs_);
    settingsDialog_->resize(560, 600);
    connect(settingsButton_, &QToolButton::clicked, this, [this] {
        showSettings(presentation_ == DriverStationPresentation::Solo ? 0 : 1);
    });

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(10, 6, 10, 6);
    layout->setSpacing(6);
    layout->addLayout(head);
    layout->addWidget(remoteBanner_);
    layout->addWidget(modeRowWidget_);
    layout->addWidget(bigRowWidget_);
    layout->addWidget(clientRowWidget_);

    // Simulation stats: a distinct, framed group below the Enable / E-STOP row.
    statsFrame_ = new QFrame(this);
    auto* statsFrame = statsFrame_;
    statsFrame->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    statsFrame->setObjectName(QStringLiteral("runview.dsStats"));
    statsFrame->setProperty("statsGroup", true);
    statsFrame->setStyleSheet(QStringLiteral("QFrame[statsGroup=\"true\"] { background: palette(base); border: 1px solid palette(mid); border-radius: 6px; }"
                                             "QFrame[statsGroup=\"true\"] QLabel { border: none; background: transparent; }"));
    auto* statsRow = new QHBoxLayout(statsFrame);
    statsRow->setContentsMargins(10, 4, 10, 4);
    statsRow->setSpacing(6);
    struct StatInfo {
        const char* caption;
        const char* tip;
    };
    const StatInfo stats[6] = {
        {QT_TR_NOOP("Sim time"), QT_TR_NOOP("Simulated time")},
        {QT_TR_NOOP("Tick rate"), QT_TR_NOOP("Simulation ticks per second")},
        {QT_TR_NOOP("Speed"), QT_TR_NOOP("Simulation speed relative to real time")},
        {QT_TR_NOOP("Battery"), QT_TR_NOOP("Simulated battery voltage")},
        {QT_TR_NOOP("Physics"), QT_TR_NOOP("Physics step time")},
        {QT_TR_NOOP("Entities"), QT_TR_NOOP("Instanced entities (game pieces)")},
    };
    const QFont mono = QFontDatabase::systemFont(QFontDatabase::FixedFont);
    for (int i = 0; i < 6; ++i) {
        auto* cell = new QVBoxLayout;
        cell->setSpacing(0);
        auto* caption = ui::captionLabel(tr(stats[i].caption), statsFrame);
        statValues_[i] = new QLabel(QStringLiteral("—"), statsFrame);
        statValues_[i]->setFont(mono);
        cell->addWidget(caption);
        cell->addWidget(statValues_[i]);
        statsRow->addLayout(cell, 1);
        caption->setToolTip(tr(stats[i].tip));
        statValues_[i]->setToolTip(tr(stats[i].tip));
    }
    layout->addWidget(statsFrame);
    layout->addStretch(1);

    disableAction_ = new QAction(tr("Disable robot"), this);
    disableAction_->setShortcuts({QKeySequence(Qt::Key_Return), QKeySequence(Qt::Key_Enter)});
    disableAction_->setShortcutContext(Qt::WindowShortcut);
    eStopAction_ = new QAction(tr("Emergency stop"), this);
    eStopAction_->setShortcut(QKeySequence(Qt::Key_Space));
    eStopAction_->setShortcutContext(Qt::WindowShortcut);
    addAction(disableAction_);
    addAction(eStopAction_);

    // ---- wiring (widgets -> model) ----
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
    connect(redAlliance_, &QRadioButton::toggled, this, [this](bool on) {
        if (on && !updating_) model_.setAlliance(sdk::Alliance::Red);
    });
    connect(blueAlliance_, &QRadioButton::toggled, this, [this](bool on) {
        if (on && !updating_) model_.setAlliance(sdk::Alliance::Blue);
    });
    connect(station_, &QComboBox::activated, this, [this](int i) { model_.setStation(station_->itemData(i).toInt()); });
    connect(message_, &QLineEdit::textEdited, this, [this](const QString& t) { model_.setGameMessage(t); });
    auto matchSettingsChanged = [this] {
        if (updating_) return;
        MatchSettings s = model_.matchSettings();
        s.autoSeconds = autoSeconds_->value();
        s.gapSeconds = gapSeconds_->value();
        s.teleopSeconds = teleopSeconds_->value();
        model_.setMatchSettings(s);
    };
    connect(autoSeconds_, &QDoubleSpinBox::editingFinished, this, matchSettingsChanged);
    connect(gapSeconds_, &QDoubleSpinBox::editingFinished, this, matchSettingsChanged);
    connect(teleopSeconds_, &QDoubleSpinBox::editingFinished, this, matchSettingsChanged);

    connect(&model_, &DriverStationModel::changed, this, &DriverStationPanel::refresh);
    connect(&joysticks_, &JoystickManager::slotChanged, this, [this] { refresh(); });
    connect(&joysticks_, &JoystickManager::sourcesChanged, this, [this] { refresh(); });

    clockTimer_ = new QTimer(this);
    clockTimer_->setInterval(100);
    connect(clockTimer_, &QTimer::timeout, this, &DriverStationPanel::refreshClock);
    clockTimer_->start();

    refresh();
}

void DriverStationPanel::setStats(const SimStatsValues& v) {
    if (!v.hasData) {
        statValues_[0]->setText(QStringLiteral("—"));
        for (int i = 1; i < 6; ++i) statValues_[i]->clear();
        return;
    }
    statValues_[0]->setText(v.paused ? tr("%1 (paused)").arg(formatSimTime(v.simTimeS)) : formatSimTime(v.simTimeS));
    statValues_[1]->setText(tr("%1 Hz").arg(v.tickRateHz, 0, 'f', 0));
    statValues_[2]->setText(tr("%1×").arg(v.realtimeFactor, 0, 'f', 2));
    statValues_[3]->setText(tr("%1 V").arg(v.batteryV, 0, 'f', 1));
    const QColor c = v.batteryV < 7.0 ? toneColor(Tone::Error) : (v.batteryV < 9.0 ? toneColor(Tone::Warning) : palette().color(QPalette::WindowText));
    statValues_[3]->setStyleSheet(QStringLiteral("color: %1;").arg(c.name()));
    statValues_[4]->setText(tr("%1 ms").arg(v.physicsStepMs, 0, 'f', 2));
    const QString physicsTip = tr("Physics step time");
    const QString threadsTip = v.physicsWorkers > 1 ? tr("%1 (%2 threads)").arg(physicsTip).arg(v.physicsWorkers) : physicsTip;
    statValues_[4]->setToolTip(threadsTip);
    statValues_[5]->setText(QString::number(v.entities));
}

void DriverStationPanel::setRobotConnected(bool connected) {
    robotChip_->setStatus(connected ? Tone::Success : Tone::Neutral,     connected ? tr("Simulating") : tr("No simulation"),
                              connected ? tr("The robot program is running in the simulation") : tr("Waiting for the robot to connect"));
    robotChip_->setVisible(!connected);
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

void DriverStationPanel::applyPresentationVisibility() {
    const bool isSolo = (presentation_ == DriverStationPresentation::Solo);
    const bool isSimple = (presentation_ == DriverStationPresentation::SimplifiedClient);
    const bool isClient = (presentation_ == DriverStationPresentation::MultiplayerEmulator || isSimple);

    remoteBanner_->setVisible(!isSolo);
    modeRowWidget_->setVisible(!isSimple);
    bigRowWidget_->setVisible(!isSimple);
    clientRowWidget_->setVisible(isClient);
    statsFrame_->setVisible(!isSimple);
    settingsButton_->setVisible(!isSimple);
    tabs_->setTabEnabled(0, isSolo);
    titleLabel_->setText(isSimple ? tr("Match Controls") : tr("Driver Station"));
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
        eStop_->setText(model_.eStopped() ? tr("E-STOPPED") : tr("EMERGENCY STOP"));
        eStop_->setToolTip(model_.eStopped() ? tr("Clear the emergency stop so the robot can be enabled again")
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
        remoteBanner_->setText(
            remoteState_.matchActive
                ? tr("Hosting Remote Match • %1 • %2 (Real-Time)").arg(station, phase)
                : (phase == QLatin1String("Ended")
                       ? tr("Hosting Remote Match • %1 • Match Ended").arg(station)
                       : (!isPractice
                              ? tr("Hosting Remote Match • %1 • %2 mode — toggle Enable").arg(station, modeLabel(hostSelectedMode_))
                              : (remoteState_.allPlayersReady
                                     ? tr("Hosting Remote Match • %1 • All players ready — click Start Match").arg(station)
                                     : tr("Hosting Remote Match • %1 • Waiting for all players to Ready up").arg(station)))));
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
            enable_->setText(tr("Match Running (%1)").arg(phase));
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
        eStop_->setText(tr("E-STOP MATCH"));
        eStop_->setEnabled(remoteState_.matchActive);
        eStop_->setToolTip(tr("Immediately emergency-stop the remote match for all players (Space)."));
    } else {
        // MultiplayerEmulator or SimplifiedClient: Driver Station is controlled by the match host (FMS).
        const QString phase = remoteState_.phaseName.isEmpty() ? tr("Lobby") : remoteState_.phaseName;
        const QString station = remoteState_.stationText.isEmpty()
                                    ? (remoteState_.isSpectator ? tr("Spectator") : tr("Assigned by host"))
                                    : remoteState_.stationText;
        remoteBanner_->setText(
            remoteState_.isSpectator
                ? tr("Spectating • Match controlled by host (%1)").arg(phase)
                : tr("Driver Station controlled by match host (FMS) • %1 • %2").arg(station, phase));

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
        eStop_->setText(tr("Host Controls E-Stop"));
        eStop_->setEnabled(false);
        eStop_->setToolTip(tr("Only the match host can E-Stop the shared match."));

        readyButton_->setVisible(!remoteState_.isSpectator);
        readyButton_->setChecked(remoteState_.localReady);
        readyButton_->setText(remoteState_.localReady ? tr("Ready ✓ (Click to cancel)") : tr("Ready for Match"));
        readyButton_->setEnabled(!remoteState_.matchActive && !remoteState_.isSpectator);
        controlsButton_->setVisible(!remoteState_.isSpectator);
    }

    redAlliance_->setChecked(model_.alliance() == sdk::Alliance::Red);
    blueAlliance_->setChecked(model_.alliance() == sdk::Alliance::Blue);
    station_->setCurrentIndex(model_.station() - 1);
    if (!message_->hasFocus()) message_->setText(model_.gameMessage());
    const MatchSettings& ms = model_.matchSettings();
    autoSeconds_->setValue(ms.autoSeconds);
    teleopSeconds_->setValue(ms.teleopSeconds);
    gapSeconds_->setValue(ms.gapSeconds);

    int connected = 0;
    for (int i = 0; i < joy::kSlotCount; ++i)
        if (joysticks_.slotConnected(i) && !joysticks_.slot(i).sourceId.isEmpty()) ++connected;
    joystickChip_->setStatus(connected > 0 ? Tone::Success : Tone::Neutral, tr("Joysticks: %1").arg(connected),
                             tr("Joystick ports with a connected device"));
    if (presentation_ == DriverStationPresentation::SimplifiedClient) {
        robotChip_->setVisible(false);
    } else if (!model_.robotAvailable()) {
        robotChip_->setStatus(Tone::Neutral, tr("No simulation"), tr("Waiting for the robot to connect"));
        robotChip_->setVisible(true);
    }
    updating_ = false;
    refreshClock();
}

void DriverStationPanel::showSettings(int tab) {
    const int target = presentation_ == DriverStationPresentation::Solo ? std::clamp(tab, 0, 1) : 1;
    tabs_->setCurrentIndex(target);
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
