#include <doctest/doctest.h>

#include <QApplication>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QTest>
#include <QToolButton>

#include "fake_joystick.h"
#include "fake_run_backend.h"
#include "run_page.h"

using namespace wpiemu::app::runview;

namespace {

struct LayoutFixture {
    QTemporaryDir dir;
    QSettings settings{dir.filePath(QStringLiteral("layout.ini")), QSettings::IniFormat};
    FakeRunBackend backend;
    FakeJoystickProvider gamepads;
    RunPage page;

    explicit LayoutFixture(QSize size = QSize(1366, 660), DensityMode density = DensityMode::Auto)
        : backend([] {
              FakeRunBackend::Options bo;
              bo.startupDelayMs = 0;
              return bo;
          }()),
          page(backend, [&] {
              RunPageOptions o;
              o.settings = &settings;
              o.gamepads = &gamepads;
              o.useDefaultSfxBackend = false;
              o.densityMode = density;
              return o;
          }()) {
        page.resize(size);
        page.show();
        QApplication::processEvents();
    }

    void connectRobot() {
        backend.startSimulation();
        QApplication::processEvents();
        page.pollNow();
    }
};

}  // namespace

TEST_CASE("run layout: 1366x660 and 1280x620 resolve Compact, close drawer by default, and give large viewport") {
    for (const QSize sz : {QSize(1366, 660), QSize(1280, 620)}) {
        LayoutFixture f(sz);
        CHECK(f.page.effectiveDensity() == Density::Compact);
        CHECK_FALSE(f.page.drawerVisible());
        CHECK(f.page.driverStationBarVisible());
        CHECK(f.page.driverStationPanel()->height() == 42);
        CHECK(f.page.viewport()->height() >= sz.height() - 42 - 4);

        // Opening drawer still leaves >= 400 px for the 3D viewport.
        f.page.setDrawerVisible(true);
        QApplication::processEvents();
        CHECK(f.page.drawerVisible());
        CHECK(f.page.viewport()->height() >= 400);

        // Hiding the bar leaves only the 16 px pull tab below the viewport (drawer closed).
        f.page.setDrawerVisible(false);
        f.page.setDriverStationBarVisible(false);
        QApplication::processEvents();
        CHECK_FALSE(f.page.driverStationBarVisible());
        CHECK(f.page.pullTab()->isVisibleTo(&f.page));
        CHECK(f.page.pullTab()->height() == 16);
        CHECK(f.page.viewport()->height() >= sz.height() - 16 - 4);
    }
}

TEST_CASE("run layout: Enter (disable) and Space (E-stop) still work with the Driver Station bar hidden") {
    LayoutFixture f(QSize(1280, 620));
    f.connectRobot();
    f.page.driverStation().setEnabled(true);
    f.page.publishDriverStation();
    REQUIRE(f.backend.lastDriverStation().enabled);

    // Hide the Driver Station bar via Ctrl+D action.
    f.page.driverStationBarAction()->trigger();
    QApplication::processEvents();
    CHECK_FALSE(f.page.driverStationBarVisible());
    CHECK(f.page.pullTab()->text().contains(QStringLiteral("ENABLED")));

    // Trigger Enter disable shortcut while bar is hidden.
    f.page.driverStationPanel()->disableAction()->trigger();
    f.page.publishDriverStation();
    CHECK_FALSE(f.backend.lastDriverStation().enabled);

    // Re-enable, then trigger Space E-stop while bar is still hidden.
    f.page.driverStation().setEnabled(true);
    f.page.publishDriverStation();
    REQUIRE(f.backend.lastDriverStation().enabled);
    f.page.driverStationPanel()->eStopAction()->trigger();
    f.page.publishDriverStation();
    CHECK(f.backend.lastDriverStation().eStop);
    CHECK_FALSE(f.backend.lastDriverStation().enabled);
    CHECK(f.page.pullTab()->text().contains(QStringLiteral("E-STOPPED")));

    // Clicking the pull tab restores the bar.
    f.page.pullTab()->click();
    QApplication::processEvents();
    CHECK(f.page.driverStationBarVisible());
}

TEST_CASE("run layout: settings persistence round-trip and showSettings(0) opens Setup tab") {
    QTemporaryDir dir;
    const QString ini = dir.filePath(QStringLiteral("persist.ini"));
    {
        QSettings s(ini, QSettings::IniFormat);
        FakeRunBackend backend;
        FakeJoystickProvider gamepads;
        RunPageOptions o;
        o.settings = &s;
        o.gamepads = &gamepads;
        o.useDefaultSfxBackend = false;
        RunPage page(backend, o);
        page.resize(1500, 900);
        page.show();
        QApplication::processEvents();
        CHECK(page.effectiveDensity() == Density::Comfortable);
        CHECK(page.drawerVisible());

        page.driverStationPanel()->showSettings(0);
        QApplication::processEvents();
        CHECK(page.drawer()->currentTab() == DrawerTab::Setup);

        page.setDriverStationBarVisible(false);
        page.setDrawerVisible(false);
        s.sync();
    }
    {
        QSettings s(ini, QSettings::IniFormat);
        FakeRunBackend backend;
        FakeJoystickProvider gamepads;
        RunPageOptions o;
        o.settings = &s;
        o.gamepads = &gamepads;
        o.useDefaultSfxBackend = false;
        RunPage page(backend, o);
        page.resize(1500, 900);
        page.show();
        QApplication::processEvents();
        CHECK_FALSE(page.driverStationBarVisible());
        CHECK_FALSE(page.drawerVisible());
        CHECK(page.drawer()->currentTab() == DrawerTab::Setup);
    }
}

TEST_CASE("run layout: single-row Driver Station bar keeps constant height and non-overlapping children across presentations") {
    LayoutFixture f(QSize(1280, 620));
    auto* ds = f.page.driverStationPanel();
    const int expectedH = metricsFor(Density::Compact).barHeight;

    for (const auto mode : {DriverStationPresentation::Solo, DriverStationPresentation::MultiplayerHost,
                            DriverStationPresentation::MultiplayerEmulator, DriverStationPresentation::SimplifiedClient}) {
        f.page.setMultiplayerPresentation(mode);
        RemoteDriverStationState rs;
        rs.stationText = QStringLiteral("Blue 1");
        rs.phase = wpiemu::sdk::MatchPhase::Lobby;
        rs.allPlayersReady = true;
        f.page.setRemoteDriverStationState(rs);
        QApplication::processEvents();

        CHECK(ds->height() == expectedH);
        const QRect barRect = ds->rect();
        if (mode != DriverStationPresentation::SimplifiedClient) {
            const QRect enRect(ds->enableButton()->mapTo(ds, QPoint(0, 0)), ds->enableButton()->size());
            const QRect esRect(ds->eStopButton()->mapTo(ds, QPoint(0, 0)), ds->eStopButton()->size());
            CHECK(barRect.contains(enRect));
            CHECK(barRect.contains(esRect));
            CHECK_FALSE(enRect.intersects(esRect));
        }
        if (mode == DriverStationPresentation::MultiplayerEmulator || mode == DriverStationPresentation::SimplifiedClient) {
            const QRect readyRect(ds->readyButton()->mapTo(ds, QPoint(0, 0)), ds->readyButton()->size());
            CHECK(barRect.contains(readyRect));
        }
    }
}
