#include "run_page.h"

#include <QAbstractSpinBox>
#include <QAction>
#include <QActionGroup>
#include <QApplication>
#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFontDatabase>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QMenu>
#include <QPushButton>
#include <QSplitter>
#include <QStyle>
#include <QSignalBlocker>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>

#include "joystick_editor.h"
#include "wpiemu/sdk/core/units.h"

namespace wpiemu::app::runview {
namespace {

constexpr int kPollMs = 7;          // ~144 Hz cap
constexpr int kDsPublishMs = 10;   // 100 Hz joystick publish for low-latency local robot control

bool isModifier(int key) {
    return key == Qt::Key_Shift || key == Qt::Key_Control || key == Qt::Key_Alt || key == Qt::Key_Meta || key == Qt::Key_AltGr ||
           key == Qt::Key_CapsLock;
}

bool typingInto(const QWidget* w) {
    return w != nullptr && (w->testAttribute(Qt::WA_InputMethodEnabled) || qobject_cast<const QAbstractSpinBox*>(w) != nullptr);
}

}  // namespace

RunPage::RunPage(IRuntimeHost& host, QWidget* parent) : RunPage(host, RunPageOptions{}, parent) {}

RunPage::RunPage(IRuntimeHost& host, RunPageOptions options, QWidget* parent)
    : QWidget(parent),
      host_(host),
      options_(options),
      ownedSettings_(options.settings == nullptr ? std::make_unique<QSettings>() : nullptr),
      ownedProvider_(options.gamepads == nullptr && options.useDefaultGamepadBackend ? createDefaultJoystickProvider() : nullptr),
      ownedSfx_(options.sfx == nullptr && options.useDefaultSfxBackend ? createDefaultSfxOutput() : nullptr),
      settings_(options.settings != nullptr ? options.settings : ownedSettings_.get()),
      ds_(settings_),
      joysticks_(options.gamepads != nullptr ? options.gamepads : ownedProvider_.get(), settings_),
      sfx_(options.sfx != nullptr ? options.sfx : ownedSfx_.get()),
      densityMode_(options.densityMode) {
    setObjectName(QStringLiteral("runview.page"));
    sfx_.setActive(false);   // until the page is shown
    build();
}

RunPage::~RunPage() {
    if (qApp != nullptr) qApp->removeEventFilter(this);
    // The QML context points at members that are destroyed before the child widgets: drop the view first.
    delete viewport_;
    viewport_ = nullptr;
}

void RunPage::build() {
    theme_.setPalette(palette());

    buildActions();

    viewport_ = new RunViewport(scene_, hud_, theme_, viewOptions_, this);

    stateWindow_ = new StateWindow(theme_, this);
    stateWindow_->restoreGeometry(settings_->value(QStringLiteral("runview/stateWindow/geometry")).toByteArray());
    connect(stateWindow_, &StateWindow::closed, this, [this] {
        saveStateWindowGeometry();
        const QSignalBlocker block(stateAction_);
        stateAction_->setChecked(false);
    });

    // State, restart (with its robot-code option) and speed float at the bottom-right of the 3D view, beside Home view.
    viewport_->addStateControl(stateAction_);
    startButton_ = viewport_->addStartPositionControl(startMenu_);
    allianceButton_ = viewport_->addAllianceControl();
    connect(allianceButton_, &QToolButton::clicked, this, [this] {
        if (dsPanel_->presentation() != DriverStationPresentation::Solo) {
            if (mpLobbySetup_.visible && mpLobbySetup_.editable) {
                emit multiplayerAllianceRequested(mpLobbySetup_.alliance == sdk::Alliance::Red ? sdk::Alliance::Blue
                                                                                               : sdk::Alliance::Red);
            }
            return;
        }
        ds_.setAlliance(ds_.alliance() == sdk::Alliance::Red ? sdk::Alliance::Blue : sdk::Alliance::Red);
    });
    connect(&ds_, &DriverStationModel::changed, this, &RunPage::updateAllianceButton);
    connect(&ds_, &DriverStationModel::changed, this, [this] {
        scene_.setDriverStation(ds_.alliance(), ds_.station());
        updateDriverPovLabel();
    });
    connect(&scene_, &SceneModel::cameraViewChanged, this, [this] {
        syncCameraActions();
        settings_->setValue(QStringLiteral("runview/camera/view"),
                            QString::fromStdString(cameraViewKey(scene_.cameraView())));
    });
    connect(&scene_, &SceneModel::followRobotChanged, this, [this] {
        settings_->setValue(QStringLiteral("runview/camera/follow"), scene_.followRobot());
    });
    updateAllianceButton();
    matchMenu_ = new QMenu(this);
    matchMenu_->setObjectName(QStringLiteral("runview.matchMenu"));
    matchButton_ = viewport_->addMatchControl(matchMenu_);
    viewport_->addRestartControl(restartAction_, restartMenu_);
    viewport_->addSpeedControl(speedCombo_);
    viewport_->addCameraControl(cameraMenu_);
    console_ = new ConsolePanel(this);
    statsView_ = new DsStatsView(this);
    setupView_ = new DsSetupView(ds_, this);
    matchTab_ = new MatchTabView(this);
    drawer_ = new RunDrawer(console_, statsView_, setupView_, matchTab_, this);
    dsPanel_ = new DriverStationPanel(ds_, joysticks_, this);

    // Re-home Enter (Disable) and Space (E-stop) onto RunPage so they stay active when the bar is hidden.
    addAction(dsPanel_->disableAction());
    addAction(dsPanel_->eStopAction());

    // Slim 16 px pull tab shown at the bottom edge when the Driver Station bar is hidden.
    pullTab_ = new QPushButton(this);
    pullTab_->setObjectName(QStringLiteral("runview.dsPullTab"));
    pullTab_->setCursor(Qt::PointingHandCursor);
    pullTab_->setFocusPolicy(Qt::NoFocus);
    pullTab_->setToolTip(tr("Show Driver Station bar (Ctrl+D)"));
    pullTab_->setAccessibleName(tr("Show Driver Station bar"));
    pullTab_->hide();
    connect(pullTab_, &QPushButton::clicked, this, [this] { setDriverStationBarVisible(true); });

    verticalSplit_ = new QSplitter(Qt::Vertical, this);
    verticalSplit_->setObjectName(QStringLiteral("runview.verticalSplit"));
    verticalSplit_->addWidget(viewport_);
    verticalSplit_->addWidget(drawer_);
    verticalSplit_->setStretchFactor(0, 1);
    verticalSplit_->setStretchFactor(1, 0);
    verticalSplit_->setChildrenCollapsible(false);
    viewport_->setMinimumSize(320, 180);

    connect(verticalSplit_, &QSplitter::splitterMoved, this, [this](int, int) {
        if (drawerVisible_ && drawer_->height() > 0) {
            savedDrawerHeight_ = drawer_->height();
            saveLayoutSettings();
        }
    });

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);
    layout->addWidget(verticalSplit_, 1);
    layout->addWidget(dsPanel_, 0);
    layout->addWidget(pullTab_, 0);

    connect(dsPanel_, &DriverStationPanel::drawerToggled, this, &RunPage::setDrawerVisible);
    connect(dsPanel_, &DriverStationPanel::setupRequested, this, [this] { openDrawerTab(DrawerTab::Setup); });
    connect(dsPanel_, &DriverStationPanel::hideBarRequested, this, [this] { setDriverStationBarVisible(false); });
    connect(matchTab_, &MatchTabView::copyRequested, this, &RunPage::matchCopyRequested);
    connect(matchTab_, &MatchTabView::lobbyRequested, this, &RunPage::matchLobbyRequested);
    connect(matchTab_, &MatchTabView::leaveRequested, this, &RunPage::matchLeaveRequested);
    connect(matchTab_, &MatchTabView::rejoinRequested, this, &RunPage::matchRejoinRequested);
    connect(drawer_, &RunDrawer::closeRequested, this, [this] { setDrawerVisible(false); });
    connect(drawer_, &RunDrawer::currentTabChanged, this, [this](DrawerTab) {
        syncConsoleAction();
        saveLayoutSettings();
    });
    connect(&ds_, &DriverStationModel::changed, this, &RunPage::updatePullTabAppearance);

    connect(&host_, &IRuntimeHost::statusChanged, this, &RunPage::applyStatus);
    connect(&host_, &IRuntimeHost::sceneChanged, this, &RunPage::onSceneChanged);
    connect(&host_, &IRuntimeHost::startPositionChanged, this, &RunPage::rebuildStartMenu);
    connect(&host_, &IRuntimeHost::logLine, console_, &ConsolePanel::append);
    connect(&ds_, &DriverStationModel::stateReady, &host_, &IRuntimeHost::setDriverStation);
    connect(&ds_, &DriverStationModel::sfxRequested, &sfx_, &SfxPlayer::play);
    connect(&host_, &IRuntimeHost::soundCue, &sfx_, &SfxPlayer::play);
    connect(&sfx_, &SfxPlayer::problem, this, [this](const QString& message) {
        console_->append(emulatorLogLine(sdk::LogLevel::Warn, tr("sound"), message));
    });
    connect(viewport_->overlay(), &StateOverlay::restartRequested, this, [this] {
        ds_.disable();
        host_.restart();
    });
    connect(dsPanel_, &DriverStationPanel::matchClockChanged, viewport_, &RunViewport::setMatchClock);
    connect(viewport_, &RunViewport::homeRequested, this, [this] { scene_.resetCamera(); });
    connect(viewport_->overlay(), &StateOverlay::showConsoleRequested, this, [this] { setConsoleVisible(true); });
    connect(viewport_->overlay(), &StateOverlay::problemActionRequested, this, &RunPage::problemActionRequested);
    connect(&scene_, &SceneModel::zoneLabelsChanged, this, &RunPage::rebuildZoneMenu);
    connect(&joysticks_, &JoystickManager::gamepadConnected, this, [this](const JoystickSourceInfo& info, int slot) {
        console_->append(emulatorLogLine(sdk::LogLevel::Info, tr("gamepad"),
                                         tr("%1 connected, assigned to joystick port %2").arg(info.name).arg(slot)));
    });

    pollTimer_ = new QTimer(this);
    pollTimer_->setTimerType(Qt::PreciseTimer);
    cameraClock_.start();
    pollTimer_->setInterval(kPollMs);
    connect(pollTimer_, &QTimer::timeout, this, [this] { pollNow(); });
    pollTimer_->start();
    dsTimer_ = new QTimer(this);
    dsTimer_->setInterval(kDsPublishMs);
    connect(dsTimer_, &QTimer::timeout, this, &RunPage::publishDriverStation);
    dsTimer_->start();

    // Restore persisted layout state without emitting signals back into saveLayoutSettings().
    {
        const QSignalBlocker blockDrawer(drawer_);
        barVisible_ = settings_->value(QStringLiteral("runview/layout/barVisible"), true).toBool();
        savedDrawerHeight_ = settings_->value(QStringLiteral("runview/layout/drawerHeight"), 0).toInt();
        if (settings_->contains(QStringLiteral("runview/layout/drawerVisible"))) {
            drawerVisible_ = settings_->value(QStringLiteral("runview/layout/drawerVisible"), true).toBool();
            drawerDefaultEvaluated_ = true;
        } else {
            drawerVisible_ = (densityMode_ != DensityMode::Compact);
        }
        const int savedTab = settings_->value(QStringLiteral("runview/layout/drawerTab"), 0).toInt();
        drawer_->setCurrentTab(static_cast<DrawerTab>(std::clamp(savedTab, 0, 2)));
    }

    applyDensityMetrics();
    dsPanel_->setVisible(barVisible_);
    pullTab_->setVisible(!barVisible_);
    if (dsBarAction_ != nullptr) {
        const QSignalBlocker block(dsBarAction_);
        dsBarAction_->setChecked(barVisible_);
    }
    drawer_->setVisible(drawerVisible_);
    dsPanel_->setDrawerOpen(drawerVisible_);
    syncConsoleAction();
    updatePullTabAppearance();

    onSceneChanged();
    applyStatus();
}

void RunPage::buildActions() {    restartAction_ = new QAction(reloadIcon(), tr("Restart"), this);
    restartAction_->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_R));
    restartAction_->setToolTip(tr("Put the robot (at the selected start position) and game pieces back to their starting state; the robot code keeps running (Ctrl+R). Use the arrow to also restart the robot code."));
    startMenu_ = new QMenu(this);
    auto* restartMenu = new QMenu(this);
    restartMenu_ = restartMenu;
    connect(restartMenu->addAction(tr("Restart physics only")), &QAction::triggered, restartAction_, &QAction::trigger);
    restartRobotAction_ = restartMenu->addAction(tr("Restart robot code"));
    restartRobotAction_->setShortcut(QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_R));
    restartAction_->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    restartRobotAction_->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    addAction(restartAction_);
    addAction(restartRobotAction_);
    restartRobotAction_->setToolTip(tr("Reboot the robot code and reset the physics and game state (Ctrl+Shift+R)"));

    speedCombo_ = new QComboBox(this);
    speedCombo_->setObjectName(QStringLiteral("runview.speed"));
    speedCombo_->setToolTip(tr("Simulation speed relative to real time"));
    for (double s : {0.1, 0.25, 0.5, 1.0, 2.0, 4.0}) speedCombo_->addItem(QStringLiteral("%1×").arg(s), s);
    speedCombo_->setCurrentIndex(3);
    speedCombo_->setFixedSize(58, 34);

    cameraMenu_ = new QMenu(tr("Camera view"), this);
    cameraMenu_->setObjectName(QStringLiteral("runview.cameraMenu"));
    cameraActionGroup_ = new QActionGroup(cameraMenu_);
    cameraActionGroup_->setExclusive(true);
    homeCameraAction_ = cameraMenu_->addAction(tr("Field overview"));
    homeCameraAction_->setObjectName(QStringLiteral("runview.camera.home"));
    homeCameraAction_->setCheckable(true);
    homeCameraAction_->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_0));
    homeCameraAction_->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    homeCameraAction_->setToolTip(tr("Show the whole field (Ctrl+0)"));
    cameraActionGroup_->addAction(homeCameraAction_);
    driverCameraAction_ = cameraMenu_->addAction(QString());
    driverCameraAction_->setObjectName(QStringLiteral("runview.camera.driver"));
    driverCameraAction_->setCheckable(true);
    driverCameraAction_->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_9));
    driverCameraAction_->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    driverCameraAction_->setToolTip(tr("Set the 3D camera viewpoint at your Driver Station; this is not a simulated robot camera (Ctrl+9)."));
    cameraActionGroup_->addAction(driverCameraAction_);
    cameraMenu_->addSection(tr("Blue alliance"));
    for (int number = 1; number <= 3; ++number) {
        QAction* action = cameraMenu_->addAction(tr("Station %1").arg(number));
        action->setObjectName(QStringLiteral("runview.camera.blue%1").arg(number));
        action->setData(QStringLiteral("blue%1").arg(number));
        action->setCheckable(true);
        cameraActionGroup_->addAction(action);
        stationCameraActions_.push_back(action);
    }
    cameraMenu_->addSection(tr("Red alliance"));
    for (int number = 1; number <= 3; ++number) {
        QAction* action = cameraMenu_->addAction(tr("Station %1").arg(number));
        action->setObjectName(QStringLiteral("runview.camera.red%1").arg(number));
        action->setData(QStringLiteral("red%1").arg(number));
        action->setCheckable(true);
        cameraActionGroup_->addAction(action);
        stationCameraActions_.push_back(action);
    }
    cameraMenu_->addSeparator();
    followCameraAction_ = cameraMenu_->addAction(tr("Follow robot"));
    followCameraAction_->setObjectName(QStringLiteral("runview.camera.follow"));
    followCameraAction_->setCheckable(true);
    followCameraAction_->setShortcut(QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_F));
    followCameraAction_->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    initialCameraView_ = parseCameraViewKey(
                             settings_->value(QStringLiteral("runview/camera/view"), QStringLiteral("home"))
                                 .toString().toStdString())
                             .value_or(CameraView{});
    const bool follow = settings_->value(QStringLiteral("runview/camera/follow"), true).toBool();
    followCameraAction_->setChecked(follow);
    scene_.setFollowRobot(follow);
    addAction(homeCameraAction_);
    addAction(driverCameraAction_);
    addAction(followCameraAction_);
    updateDriverPovLabel();
    connect(homeCameraAction_, &QAction::triggered, this, [this] { scene_.resetCamera(); });
    connect(driverCameraAction_, &QAction::triggered, this, [this] { scene_.showDriverView(); });
    for (QAction* action : stationCameraActions_) {
        connect(action, &QAction::triggered, this, [this, action] {
            const auto view = parseCameraViewKey(action->data().toString().toStdString());
            if (view) scene_.showStationView(view->alliance, view->number);
        });
    }
    connect(followCameraAction_, &QAction::toggled, &scene_, &SceneModel::setFollowRobot);
    connect(&scene_, &SceneModel::followRobotChanged, this, [this] {
        const QSignalBlocker blocker(followCameraAction_);
        followCameraAction_->setChecked(scene_.followRobot());
    });
    syncCameraActions();

    // Overlay and console toggles are exposed through viewActions() so the shell can list them in its View menu.
    hudAction_ = new QAction(tr("Game HUD"), this);
    hudAction_->setCheckable(true);
    hudAction_->setChecked(viewOptions_.showHud());
    stateAction_ = new QAction(tr("Robot state"), this);
    stateAction_->setCheckable(true);
    stateAction_->setToolTip(tr("Open a window with the live state of mechanisms, sensors, zones and cameras"));
    zonesAction_ = new QAction(tr("Zones (intake, shooter, ...)"), this);
    zonesAction_->setCheckable(true);
    zonesAction_->setChecked(scene_.zonesVisible());
    zoneMenu_ = new QMenu(tr("Individual zones"), this);
    zoneMenu_->setEnabled(false);
    tagsAction_ = new QAction(tr("AprilTags"), this);
    tagsAction_->setCheckable(true);
    tagsAction_->setChecked(scene_.tagsVisible());
    tagsAction_->setToolTip(tr("Show the field AprilTags; tags seen by a camera are highlighted"));

    consoleAction_ = new QAction(tr("Console"), this);
    consoleAction_->setCheckable(true);
    consoleAction_->setChecked(true);
    consoleAction_->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_J));
    consoleAction_->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    consoleAction_->setToolTip(tr("Show or hide the console drawer (Ctrl+J)"));
    addAction(consoleAction_);

    dsBarAction_ = new QAction(tr("Driver Station bar"), this);
    dsBarAction_->setCheckable(true);
    dsBarAction_->setChecked(true);
    dsBarAction_->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_D));
    dsBarAction_->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    dsBarAction_->setToolTip(tr("Show or hide the Driver Station bar (Ctrl+D)"));
    addAction(dsBarAction_);

    connect(restartAction_, &QAction::triggered, this, [this] {
        ds_.onSimReset();
        host_.resetSimulation();
    });
    connect(restartRobotAction_, &QAction::triggered, this, [this] {
        ds_.disable();
        ds_.onSimReset();
        host_.restart();
        host_.startSimulation();
    });
    connect(speedCombo_, &QComboBox::activated, this, [this](int i) { host_.setTimeScale(speedCombo_->itemData(i).toDouble()); });
    connect(hudAction_, &QAction::toggled, &viewOptions_, &ViewportOptions::setShowHud);
    connect(stateAction_, &QAction::toggled, this, [this](bool on) { setStateWindowVisible(on); });
    connect(zonesAction_, &QAction::toggled, &scene_, &SceneModel::setZonesVisible);
    connect(tagsAction_, &QAction::toggled, &scene_, &SceneModel::setTagsVisible);
    connect(consoleAction_, &QAction::toggled, this, [this](bool on) { setConsoleVisible(on); });
    connect(dsBarAction_, &QAction::toggled, this, [this](bool on) { setDriverStationBarVisible(on); });
}

QList<QAction*> RunPage::viewActions() const {
    return {hudAction_, stateAction_, zonesAction_, zoneMenu_->menuAction(), cameraMenu_->menuAction(), tagsAction_,
            consoleAction_, dsBarAction_};
}

void RunPage::syncConsoleAction() {
    if (consoleAction_ == nullptr) return;
    const bool on = consoleVisible();
    if (consoleAction_->isChecked() != on) {
        const QSignalBlocker block(consoleAction_);
        consoleAction_->setChecked(on);
    }
}

void RunPage::saveLayoutSettings() {
    if (settings_ == nullptr) return;
    settings_->setValue(QStringLiteral("runview/layout/barVisible"), barVisible_);
    settings_->setValue(QStringLiteral("runview/layout/drawerVisible"), drawerVisible_);
    settings_->setValue(QStringLiteral("runview/layout/drawerTab"), static_cast<int>(drawer_->currentTab()));
    if (savedDrawerHeight_ > 0) {
        settings_->setValue(QStringLiteral("runview/layout/drawerHeight"), savedDrawerHeight_);
    }
}

void RunPage::setConsoleVisible(bool visible) {
    if (visible) {
        openDrawerTab(DrawerTab::Console);
    } else {
        setDrawerVisible(false);
    }
}

bool RunPage::consoleVisible() const {
    return drawerVisible_ && drawer_ != nullptr && drawer_->currentTab() == DrawerTab::Console;
}

void RunPage::setDrawerVisible(bool visible) {
    drawerDefaultEvaluated_ = true;
    drawerVisible_ = visible;
    if (drawer_ != nullptr) drawer_->setVisible(visible);
    if (dsPanel_ != nullptr) dsPanel_->setDrawerOpen(visible);
    if (visible) applyDrawerGeometry();
    syncConsoleAction();
    saveLayoutSettings();
}

void RunPage::openDrawerTab(DrawerTab tab) {
    if (drawer_ != nullptr) drawer_->setCurrentTab(tab);
    setDrawerVisible(true);
}

void RunPage::setDriverStationBarVisible(bool visible) {
    barVisible_ = visible;
    if (dsPanel_ != nullptr) dsPanel_->setVisible(visible);
    if (pullTab_ != nullptr) pullTab_->setVisible(!visible);
    if (dsBarAction_ != nullptr && dsBarAction_->isChecked() != visible) {
        const QSignalBlocker block(dsBarAction_);
        dsBarAction_->setChecked(visible);
    }
    updatePullTabAppearance();
    saveLayoutSettings();
}

void RunPage::setDensityMode(DensityMode mode) {
    if (densityMode_ == mode) return;
    densityMode_ = mode;
    updateDensity();
}

void RunPage::updateDensity() {
    const QSize sz = size().isValid() && width() > 0 && height() > 0 ? size() : QSize(1366, 660);
    const Density next = resolveDensity(densityMode_, sz, density_);
    const bool changed = (next != density_);
    density_ = next;
    if (!drawerDefaultEvaluated_ && width() > 0 && height() > 0) {
        drawerDefaultEvaluated_ = true;
        drawerVisible_ = (density_ == Density::Comfortable);
        if (drawer_ != nullptr) drawer_->setVisible(drawerVisible_);
        if (dsPanel_ != nullptr) dsPanel_->setDrawerOpen(drawerVisible_);
        syncConsoleAction();
    }
    if (changed || dsPanel_->height() != metricsFor(density_).barHeight) {
        applyDensityMetrics();
    }
    if (drawerVisible_) applyDrawerGeometry();
}

void RunPage::applyDensityMetrics() {
    const DensityMetrics m = metricsFor(density_);
    if (dsPanel_ != nullptr) dsPanel_->applyDensity(m);
    if (drawer_ != nullptr) drawer_->applyDensity(m);
    if (pullTab_ != nullptr) pullTab_->setFixedHeight(m.pullTabHeight);
}

void RunPage::applyDrawerGeometry() {
    if (!drawerVisible_ || verticalSplit_ == nullptr || drawer_ == nullptr) return;
    const DensityMetrics m = metricsFor(density_);
    const int availH = verticalSplit_->height() > 0 ? verticalSplit_->height() : std::max(300, height() - m.barHeight);
    const int maxDrawerH = std::max(m.drawerMinHeight, (availH * 45) / 100);
    const int desired = savedDrawerHeight_ > 0 ? savedDrawerHeight_ : m.drawerDefaultHeight;
    const int clamped = std::clamp(desired, m.drawerMinHeight, maxDrawerH);
    verticalSplit_->setSizes({std::max(180, availH - clamped), clamped});
}

void RunPage::updatePullTabAppearance() {
    if (pullTab_ == nullptr) return;
    const bool isSolo = (dsPanel_ == nullptr || dsPanel_->presentation() == DriverStationPresentation::Solo);
    const bool eStopped = isSolo && ds_.eStopped();
    const bool enabled = isSolo ? ds_.enabled() : sdk::isEnabledPhase(lastRemoteDsState_.phase);

    QColor bg;
    QColor fg = Qt::white;
    QString text;
    if (eStopped) {
        bg = toneColor(Tone::Error);
        text = tr("▲ E-STOPPED — Show Driver Station (Ctrl+D)");
    } else if (enabled) {
        bg = toneColor(Tone::Success);
        text = tr("▲ ENABLED — Show Driver Station (Ctrl+D)");
    } else {
        bg = palette().color(QPalette::Mid);
        fg = palette().color(QPalette::WindowText);
        text = tr("▲ Driver Station (Ctrl+D)");
    }
    pullTab_->setText(text);
    pullTab_->setStyleSheet(QStringLiteral(
                                "QPushButton { background: %1; color: %2; border: none; font-size: 11px; font-weight: 600; padding: 0; }"
                                "QPushButton:hover { background: %3; }")
                                .arg(bg.name(), fg.name(), bg.lighter(112).name()));
}

void RunPage::setMultiplayerPresentation(DriverStationPresentation mode) {
    const bool modeChanged = (dsPanel_->presentation() != mode);
    dsPanel_->setPresentation(mode);
    const bool solo = (mode == DriverStationPresentation::Solo);
    const bool simple = (mode == DriverStationPresentation::SimplifiedClient);

    viewport_->setSoloControlsVisible(solo);
    if (drawer_ != nullptr) drawer_->setSetupEnabled(solo);
    if (setupView_ != nullptr) setupView_->setEditable(solo);
    if (solo) {
        mpLobbySetup_ = MultiplayerLobbySetupState{};
        setMatchPanel(MatchPanelState{});
        if (startButton_ != nullptr) startButton_->setVisible(true);
        if (allianceButton_ != nullptr) {
            allianceButton_->setVisible(true);
            allianceButton_->setEnabled(true);
        }
        updateAllianceButton();
        rebuildStartMenu();
    } else {
        if (startButton_ != nullptr) startButton_->setVisible(mpLobbySetup_.visible);
        if (allianceButton_ != nullptr) allianceButton_->setVisible(mpLobbySetup_.visible);
    }

    if (modeChanged && simple) {
        setDrawerVisible(false);
    }
    updatePullTabAppearance();
}

void RunPage::setRemoteDriverStationState(const RemoteDriverStationState& state) {
    lastRemoteDsState_ = state;
    dsPanel_->setRemoteState(state);
    updatePullTabAppearance();
}

void RunPage::rebuildMatchMenu(const MatchPanelState& state) {
    if (matchMenu_ == nullptr) return;
    for (QAction* a : matchMenu_->actions()) {
        matchMenu_->removeAction(a);
        a->deleteLater();
    }
    if (!state.visible) return;
    if (state.isHost && !state.shareCode.isEmpty()) {
        const QString copyText = state.copyLabel.isEmpty() ? tr("Copy Invite Code") : state.copyLabel;
        connect(matchMenu_->addAction(copyText), &QAction::triggered, this, &RunPage::matchCopyRequested);
    }
    if (state.showLobbyButton) {
        connect(matchMenu_->addAction(tr("Lobby & Roster…")), &QAction::triggered, this,
                &RunPage::matchLobbyRequested);
    }
    connect(matchMenu_->addAction(tr("Show Match Tab")), &QAction::triggered, this,
            [this] { openDrawerTab(DrawerTab::Match); });
    if (state.canRejoin) {
        connect(matchMenu_->addAction(tr("Rejoin Match")), &QAction::triggered, this,
                &RunPage::matchRejoinRequested);
    }
    matchMenu_->addSeparator();
    const QString leaveText = state.leaveLabel.isEmpty() ? tr("Leave Match") : state.leaveLabel;
    connect(matchMenu_->addAction(leaveText), &QAction::triggered, this, &RunPage::matchLeaveRequested);
}

void RunPage::setMatchPanel(const MatchPanelState& state) {
    const bool menuChanged = !hasMatchMenuState_ || lastMatchPanelState_.visible != state.visible ||
                             lastMatchPanelState_.isHost != state.isHost ||
                             lastMatchPanelState_.shareCode != state.shareCode ||
                             lastMatchPanelState_.copyLabel != state.copyLabel ||
                             lastMatchPanelState_.showLobbyButton != state.showLobbyButton ||
                             lastMatchPanelState_.canRejoin != state.canRejoin ||
                             lastMatchPanelState_.leaveLabel != state.leaveLabel;
    const bool visChanged = !hasMatchMenuState_ || lastMatchPanelState_.visible != state.visible;
    lastMatchPanelState_ = state;
    hasMatchMenuState_ = true;

    if (menuChanged) rebuildMatchMenu(state);
    if (visChanged && viewport_ != nullptr) viewport_->setMatchControlVisible(state.visible);
    if (matchTab_ != nullptr) matchTab_->setState(state);
    if (visChanged && drawer_ != nullptr) drawer_->setMatchTabVisible(state.visible);
}

void RunPage::setMultiplayerLobbySetup(const MultiplayerLobbySetupState& state) {
    const bool menuChanged = mpLobbySetup_.visible != state.visible || mpLobbySetup_.editable != state.editable ||
                             mpLobbySetup_.alliance != state.alliance ||
                             mpLobbySetup_.selectedOptionId != state.selectedOptionId ||
                             mpLobbySetup_.options != state.options;
    const bool allianceChanged = mpLobbySetup_.alliance != state.alliance || mpLobbySetup_.editable != state.editable ||
                                 mpLobbySetup_.visible != state.visible || mpLobbySetup_.notice != state.notice;
    mpLobbySetup_ = state;

    if (dsPanel_->presentation() == DriverStationPresentation::Solo) return;

    if (startButton_ != nullptr) {
        startButton_->setVisible(mpLobbySetup_.visible);
        startButton_->setEnabled(mpLobbySetup_.visible && mpLobbySetup_.editable);
    }
    if (allianceButton_ != nullptr) {
        allianceButton_->setVisible(mpLobbySetup_.visible);
        allianceButton_->setEnabled(mpLobbySetup_.visible && mpLobbySetup_.editable);
    }
    if (allianceChanged) {
        updateAllianceButton();
        scene_.setDriverStation(mpLobbySetup_.alliance, ds_.station());
    }
    if (menuChanged) rebuildStartMenu();
}

void RunPage::openCustomMultiplayerStartDialog() {
    if (!mpLobbySetup_.visible || !mpLobbySetup_.editable) return;
    QDialog dlg(this);
    dlg.setWindowTitle(tr("Custom Starting Position"));
    auto* root = new QVBoxLayout(&dlg);
    auto* form = new QFormLayout();

    auto* xSpin = new QDoubleSpinBox(&dlg);
    xSpin->setRange(-2.0, 25.0);
    xSpin->setDecimals(3);
    xSpin->setSingleStep(0.05);
    xSpin->setSuffix(tr(" m"));
    xSpin->setValue(static_cast<double>(mpLobbySetup_.currentPose.xM));

    auto* ySpin = new QDoubleSpinBox(&dlg);
    ySpin->setRange(-2.0, 15.0);
    ySpin->setDecimals(3);
    ySpin->setSingleStep(0.05);
    ySpin->setSuffix(tr(" m"));
    ySpin->setValue(static_cast<double>(mpLobbySetup_.currentPose.yM));

    auto* hSpin = new QDoubleSpinBox(&dlg);
    hSpin->setRange(-180.0, 180.0);
    hSpin->setDecimals(1);
    hSpin->setSingleStep(15.0);
    hSpin->setSuffix(QStringLiteral("°"));
    hSpin->setValue(sdk::radToDeg(static_cast<double>(mpLobbySetup_.currentPose.headingRad)));

    form->addRow(tr("Field X:"), xSpin);
    form->addRow(tr("Field Y:"), ySpin);
    form->addRow(tr("Heading:"), hSpin);
    root->addLayout(form);

    auto* statusLbl = new QLabel(&dlg);
    statusLbl->setWordWrap(true);
    root->addWidget(statusLbl);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    root->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);

    auto currentPose = [&]() {
        return sdk::RobotStartPose{static_cast<float>(xSpin->value()), static_cast<float>(ySpin->value()),
                                   static_cast<float>(sdk::degToRad(hSpin->value()))};
    };
    auto revalidate = [&]() {
        bool legal = true;
        QString msg = tr("Legal starting position for %1 alliance.")
                          .arg(mpLobbySetup_.alliance == sdk::Alliance::Red ? tr("Red") : tr("Blue"));
        if (mpLobbySetup_.validatePose) {
            const auto st = mpLobbySetup_.validatePose(mpLobbySetup_.alliance, currentPose());
            if (!st) {
                legal = false;
                msg = QString::fromStdString(st.error().message);
            }
        }
        statusLbl->setText(legal ? tr("✓ %1").arg(msg) : tr("✗ %1").arg(msg));
        statusLbl->setStyleSheet(legal ? QStringLiteral("color: #2e9e5b;") : QStringLiteral("color: #e5484d;"));
        if (auto* okBtn = buttons->button(QDialogButtonBox::Ok)) okBtn->setEnabled(legal);
    };
    connect(xSpin, qOverload<double>(&QDoubleSpinBox::valueChanged), &dlg, revalidate);
    connect(ySpin, qOverload<double>(&QDoubleSpinBox::valueChanged), &dlg, revalidate);
    connect(hSpin, qOverload<double>(&QDoubleSpinBox::valueChanged), &dlg, revalidate);
    revalidate();

    if (dlg.exec() == QDialog::Accepted) {
        emit multiplayerStartPoseRequested(false, currentPose(), QStringLiteral("__custom__"));
    }
}

void RunPage::rebuildZoneMenu() {
    zoneMenu_->clear();
    const QStringList labels = scene_.zoneLabels();
    zoneMenu_->setEnabled(!labels.isEmpty());
    for (const QString& label : labels) {
        QAction* a = zoneMenu_->addAction(label);
        a->setCheckable(true);
        a->setChecked(scene_.zoneLabelShown(label));
        connect(a, &QAction::toggled, this, [this, label](bool on) { scene_.setZoneLabelShown(label, on); });
    }
}

void RunPage::rebuildStartMenu() {
    // Called from the menu's own actions (through startPositionChanged): never delete an action that is emitting.
    for (QAction* a : startMenu_->actions()) {
        startMenu_->removeAction(a);
        a->deleteLater();
    }
    for (QActionGroup* g : startMenu_->findChildren<QActionGroup*>(Qt::FindDirectChildrenOnly)) g->deleteLater();

    if (dsPanel_ != nullptr && dsPanel_->presentation() != DriverStationPresentation::Solo) {
        auto* group = new QActionGroup(startMenu_);
        group->setExclusive(true);
        const QString current = mpLobbySetup_.selectedOptionId;
        QString currentLabel = tr("Station Default");

        QAction* defAct = startMenu_->addAction(tr("Station Default (Legal)"));
        defAct->setCheckable(true);
        defAct->setChecked(current.isEmpty());
        defAct->setEnabled(mpLobbySetup_.editable);
        group->addAction(defAct);
        connect(defAct, &QAction::triggered, this, [this] {
            emit multiplayerStartPoseRequested(true, sdk::RobotStartPose{}, QString());
        });

        auto addCategory = [&](bool presets, const QString& title) {
            bool any = false;
            for (const MultiplayerStartOption& opt : mpLobbySetup_.options) {
                if (opt.alliance != mpLobbySetup_.alliance || opt.isGamePreset != presets) continue;
                if (!any) startMenu_->addSection(title);
                any = true;
                const QString text = opt.legal ? opt.label : tr("%1 (Illegal)").arg(opt.label);
                QAction* a = startMenu_->addAction(text);
                a->setCheckable(true);
                a->setChecked(opt.id == current);
                a->setEnabled(mpLobbySetup_.editable && opt.legal);
                if (!opt.legal && !opt.reason.isEmpty()) a->setToolTip(opt.reason);
                group->addAction(a);
                const sdk::RobotStartPose pose = opt.pose;
                const QString optId = opt.id;
                connect(a, &QAction::triggered, this, [this, pose, optId] {
                    emit multiplayerStartPoseRequested(false, pose, optId);
                });
                if (opt.id == current) currentLabel = opt.label;
            }
        };
        const QString side = mpLobbySetup_.alliance == sdk::Alliance::Red ? tr("Red") : tr("Blue");
        addCategory(true, tr("%1 Legal Starting Positions").arg(side));
        addCategory(false, tr("Robot Config Positions (%1)").arg(side));

        startMenu_->addSeparator();
        QAction* customAct = startMenu_->addAction(tr("Custom Position…"));
        customAct->setEnabled(mpLobbySetup_.editable);
        connect(customAct, &QAction::triggered, this, &RunPage::openCustomMultiplayerStartDialog);
        if (current == QLatin1String("__custom__")) currentLabel = tr("Custom");

        if (startButton_ != nullptr) {
            startButton_->setEnabled(mpLobbySetup_.visible && mpLobbySetup_.editable);
            startButton_->setToolTip(
                mpLobbySetup_.editable
                    ? tr("Starting position: %1. Choose any legal starting position for this game in the lobby.")
                          .arg(currentLabel)
                    : tr("Starting position: %1 (locked while match is running)").arg(currentLabel));
        }
        return;
    }

    const QString current = host_.startPosition();
    auto* group = new QActionGroup(startMenu_);
    group->setExclusive(true);
    const auto addEntry = [&](const QString& text, const QString& id) {
        QAction* a = startMenu_->addAction(text);
        a->setCheckable(true);
        a->setChecked(id == current);
        group->addAction(a);
        connect(a, &QAction::triggered, this, [this, id] { selectStartPosition(id); });
    };
    addEntry(tr("Default (robot setup)"), QString());
    QString currentLabel = tr("Default");
    for (const sdk::Alliance alliance : {sdk::Alliance::Blue, sdk::Alliance::Red}) {
        bool any = false;
        for (const sdk::StartPosition& p : startPositions_) {
            if (p.alliance != alliance) continue;
            if (!any) startMenu_->addSection(alliance == sdk::Alliance::Blue ? tr("Blue alliance") : tr("Red alliance"));
            any = true;
            const QString id = QString::fromStdString(p.id);
            const QString label = p.label.empty() ? id : QString::fromStdString(p.label);
            addEntry(label, id);
            if (id == current) currentLabel = label;
        }
    }
    startButton_->setToolTip(startPositions_.empty()
                                 ? tr("No start positions yet: add them in the editor under Robot > Start positions")
                                 : tr("Start position: %1. Choose where the robot is placed on restart.").arg(currentLabel));
}

void RunPage::updateAllianceButton() {
    const bool mp = dsPanel_ != nullptr && dsPanel_->presentation() != DriverStationPresentation::Solo;
    const sdk::Alliance activeAlliance = mp ? mpLobbySetup_.alliance : ds_.alliance();
    const bool red = activeAlliance == sdk::Alliance::Red;
    allianceButton_->setText(red ? tr("RED") : tr("BLUE"));
    if (mp) {
        allianceButton_->setToolTip(
            mpLobbySetup_.editable
                ? tr("Assigned to %1 alliance. Click to switch to %2 alliance (if a slot is open).")
                      .arg(red ? tr("Red") : tr("Blue"), red ? tr("Blue") : tr("Red"))
                : tr("Assigned to %1 alliance (locked during match).").arg(red ? tr("Red") : tr("Blue")));
    } else {
        allianceButton_->setToolTip(
            tr("Running as the %1 alliance. Click to switch to %2.")
                .arg(red ? tr("Red") : tr("Blue"), red ? tr("Blue") : tr("Red")));
    }
    allianceButton_->setAccessibleName(tr("Alliance: %1").arg(red ? tr("Red") : tr("Blue")));
    allianceButton_->setStyleSheet(QStringLiteral(
        "QToolButton { color: white; font-weight: 700; border-radius: 8px; border: 1px solid rgba(255,255,255,90); background: %1; }"
        "QToolButton:hover { border-color: white; }"
        "QToolButton:disabled { opacity: 0.7; }")
                                       .arg(red ? QStringLiteral("#c93a3f") : QStringLiteral("#3a6fd8")));
}

void RunPage::selectStartPosition(const QString& id) {
    const sdk::StartPosition* position = nullptr;
    for (const sdk::StartPosition& p : startPositions_)
        if (QString::fromStdString(p.id) == id) position = &p;
    host_.setStartPosition(position != nullptr ? id : QString());
    if (position != nullptr) {
        ds_.setAlliance(position->alliance);
        console_->append(emulatorLogLine(sdk::LogLevel::Info, tr("start position"),
                                         tr("%1: x %2 m, y %3 m, heading %4°")
                                             .arg(position->label.empty() ? id : QString::fromStdString(position->label))
                                             .arg(static_cast<double>(position->pose.xM), 0, 'f', 2)
                                             .arg(static_cast<double>(position->pose.yM), 0, 'f', 2)
                                             .arg(sdk::radToDeg(static_cast<double>(position->pose.headingRad)), 0, 'f', 1)));
    }
    ds_.onSimReset();
    host_.resetSimulation();
}

void RunPage::applyProjectDefaults(const HostScene& scene) {
    if (scene.projectPath.isEmpty()) {
        // No project: forget what was applied so reopening the same project applies its default again.
        defaultsProject_.clear();
        defaultsStation_.reset();
        return;
    }
    if (scene.projectPath == defaultsProject_ && defaultsStation_ == scene.defaultStation) return;
    defaultsProject_ = scene.projectPath;
    defaultsStation_ = scene.defaultStation;
    ds_.setAlliance(sdk::proto::allianceOf(scene.defaultStation));
    ds_.setStation(sdk::proto::stationNumberOf(scene.defaultStation));
}

void RunPage::onSceneChanged() {
    lastPolledSnapshot_.reset();
    hasPolledSnapshot_ = false;
    const HostScene info = host_.scene();
    ds_.setSeasonTiming(info.matchTiming, info.gameId);
    applyProjectDefaults(info);
    startPositions_ = info.config ? info.config->startPositions : std::vector<sdk::StartPosition>{};
    scene_.setSceneInfo(info);
    if (!cameraViewRestored_) {
        scene_.restoreView(initialCameraView_);
        cameraViewRestored_ = true;
    }
    sfx_.setCatalog(info.gameId, info.soundCues);
    hud_.setDescriptors(info.hud);
    stateWindow_->model()->setScene(info);
    rebuildZoneMenu();
    rebuildStartMenu();
}

void RunPage::applyStatus() {
    const HostStatus status = host_.status();
    const auto snapshot = host_.latestSnapshot();
    const StatusPresentation p = presentStatus(status, snapshot != nullptr && snapshot->robotConnected());
    viewport_->overlay()->setPresentation(p);
    refreshControls(snapshot.get());

    const bool available = status.live() && status.simulating;
    ds_.setRobotAvailable(available);
    dsPanel_->setRobotConnected(available);

    if (p.tone == Tone::Error && !consoleAutoShown_) {
        consoleAutoShown_ = true;
        setConsoleVisible(true);
    } else if (p.tone != Tone::Error) {
        consoleAutoShown_ = false;
    }
}

void RunPage::refreshControls(const sdk::ISimSnapshot* snapshot) {
    const bool paused = snapshot != nullptr && snapshot->paused();
    const RunControlState c = deriveControlState(host_.status(), paused);
    restartAction_->setEnabled(c.simulating);
    restartRobotAction_->setEnabled(c.canRestart);
    if (dsPanel_ == nullptr || dsPanel_->presentation() == DriverStationPresentation::Solo) {
        startButton_->setEnabled(c.simulating && !startPositions_.empty());
    } else {
        startButton_->setEnabled(mpLobbySetup_.visible && mpLobbySetup_.editable);
        if (allianceButton_ != nullptr) allianceButton_->setEnabled(mpLobbySetup_.visible && mpLobbySetup_.editable);
    }
    speedCombo_->setEnabled(c.simulating);
}

void RunPage::pollNow() {
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (!cameraClock_.isValid()) cameraClock_.start();
    const qint64 cameraNowNs = cameraClock_.nsecsElapsed();
    const double cameraDt = lastCameraNs_ == 0
                                ? 0.0
                                : static_cast<double>(cameraNowNs - lastCameraNs_) / 1'000'000'000.0;
    lastCameraNs_ = cameraNowNs;

    const auto snapshot = host_.latestSnapshot();
    const sdk::ISimSnapshot* s = snapshot.get();
    const bool snapshotChanged = !hasPolledSnapshot_ || snapshot != lastPolledSnapshot_;
    if (snapshotChanged) {
        lastPolledSnapshot_ = snapshot;
        hasPolledSnapshot_ = true;
        if (s != nullptr) ds_.onSimTime(s->simTimeUs());
        scene_.update(s);
        hud_.update(s);
        if (stateWindow_->isVisible()) stateWindow_->showSnapshot(s);
        refreshControls(s);
    } else if (s != nullptr) {
        // Sub-snapshot 144 Hz interpolation between physics/network frames so 144 Hz displays stay smooth.
        scene_.advanceFrame(cameraDt);
    }
    scene_.advanceCamera(cameraDt);

    if ((snapshotChanged && stats_.update(s, now)) || now - lastLabelMs_ > 250) {
        if (!snapshotChanged) (void)stats_.update(s, now);
        lastLabelMs_ = now;
        refreshStatsLabels();
    }
}

void RunPage::updateDriverPovLabel() {
    const QString alliance = ds_.alliance() == sdk::Alliance::Blue ? tr("Blue") : tr("Red");
    driverCameraAction_->setText(tr("Driver POV (%1 %2)").arg(alliance).arg(ds_.station()));
}

void RunPage::syncCameraActions() {
    const CameraView& view = scene_.cameraView();
    const auto setChecked = [](QAction* action, bool checked) {
        const QSignalBlocker blocker(action);
        action->setChecked(checked);
    };
    setChecked(homeCameraAction_, view.kind == CameraView::Kind::Home);
    setChecked(driverCameraAction_, view.kind == CameraView::Kind::DriverPov);
    for (QAction* action : stationCameraActions_) {
        const auto station = parseCameraViewKey(action->data().toString().toStdString());
        setChecked(action, station && view.kind == CameraView::Kind::Station &&
                               station->alliance == view.alliance && station->number == view.number);
    }
}

void RunPage::refreshStatsLabels() {
    if (statsView_ != nullptr) statsView_->setStats(stats_.values());
}

void RunPage::publishDriverStation() {
    const auto& js = joysticks_.sample();
    ds_.publish(js, QDateTime::currentMSecsSinceEpoch());
}

bool RunPage::handleKey(int qtKey, bool down) {
    if (isModifier(qtKey)) return false;
    // Enter disables and Space latches the e-stop, like the real DS: they must reach the shortcuts, not the joystick keys.
    if (down && (qtKey == Qt::Key_Space || qtKey == Qt::Key_Return || qtKey == Qt::Key_Enter) && !joysticks_.learning()) return false;
    const bool handled = joysticks_.handleKey(qtKey, down);
    if (handled) publishDriverStation();
    return handled;
}

// The Driver Station settings popup is a separate window: it only receives keys while a binding is being learned.
bool RunPage::keysReachJoystick() const {
    if (window()->isActiveWindow()) return true;
    return joysticks_.learning() && QApplication::activeWindow() == dsPanel_->joystickEditor()->window();
}

bool RunPage::eventFilter(QObject* watched, QEvent* event) {
    switch (event->type()) {
        case QEvent::ShortcutOverride:
            if (joysticks_.learning() && isVisible()) {
                event->accept();
                return true;
            }
            break;
        case QEvent::KeyPress:
        case QEvent::KeyRelease: {
            const auto* key = static_cast<QKeyEvent*>(event);
            if (key->isAutoRepeat() || !isVisible() || !keysReachJoystick()) break;
            const bool down = event->type() == QEvent::KeyPress;
            if (down && !joysticks_.learning() && typingInto(QApplication::focusWidget())) break;
            if (handleKey(key->key(), down)) return true;
            break;
        }
        case QEvent::ApplicationDeactivate:
        case QEvent::WindowDeactivate: joysticks_.releaseAllKeys(); break;
        default: break;
    }
    return QWidget::eventFilter(watched, event);
}

void RunPage::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    updateDensity();
}

void RunPage::changeEvent(QEvent* e) {
    QWidget::changeEvent(e);
    if (e->type() == QEvent::PaletteChange || e->type() == QEvent::ApplicationPaletteChange) {
        theme_.setPalette(palette());
        updatePullTabAppearance();
    }
}

void RunPage::showEvent(QShowEvent* e) {
    QWidget::showEvent(e);
    updateDensity();
    sfx_.setActive(true);
    qApp->installEventFilter(this);
    theme_.setPalette(palette());
    if (pollTimer_ != nullptr && !pollTimer_->isActive()) pollTimer_->start();
    if (dsTimer_ != nullptr && !dsTimer_->isActive()) dsTimer_->start();
    pollNow();
    if (stateAction_ != nullptr && stateAction_->isChecked() && stateWindow_->isHidden()) stateWindow_->show();
}

void RunPage::hideEvent(QHideEvent* e) {
    QWidget::hideEvent(e);
    sfx_.setActive(false);   // leaving Run silences it; switching windows does not
    if (qApp != nullptr) qApp->removeEventFilter(this);
    joysticks_.releaseAllKeys();
    if (pollTimer_ != nullptr) pollTimer_->stop();
    if (dsTimer_ != nullptr) dsTimer_->stop();
    // The shell's stacked widget does not hide child windows; the action stays checked so showEvent restores it.
    if (stateWindow_ != nullptr && stateWindow_->isVisible()) {
        saveStateWindowGeometry();
        stateWindow_->hide();
    }
}

void RunPage::setSoundEffects(bool enabled, int volumePercent) {
    sfx_.setEnabled(enabled);
    sfx_.setVolumePercent(volumePercent);
}

void RunPage::saveStateWindowGeometry() {
    settings_->setValue(QStringLiteral("runview/stateWindow/geometry"), stateWindow_->saveGeometry());
}

void RunPage::setStateWindowVisible(bool visible) {
    if (visible) {
        stateWindow_->showSnapshot(host_.latestSnapshot().get());
        stateWindow_->show();
        stateWindow_->raise();
        stateWindow_->activateWindow();
    } else {
        saveStateWindowGeometry();
        stateWindow_->hide();
    }
}

}  // namespace wpiemu::app::runview
