#include <QApplication>
#include <QCommandLineParser>
#include <cstdio>
#include <string_view>

#include "client/client_window.h"
#include "wpiemu/core/mechanisms/mechanism_templates.h"
#include "wpiemu/core/physics/chassis_simulator.h"
#include "wpiemu/sdk/game/builtin_plugins.h"

#ifndef WPIEMU_APP_VERSION
#define WPIEMU_APP_VERSION "0.0.0"
#endif

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (std::string_view(argv[i]) == "--version") {
            std::printf("wpiemu_client %s\n", WPIEMU_APP_VERSION);
            return 0;
        }
    }

    QApplication app(argc, argv);
    app.setApplicationName(QStringLiteral("WPI Emulator Client"));
    app.setApplicationVersion(QStringLiteral(WPIEMU_APP_VERSION));
    app.setOrganizationName(QStringLiteral("Overture7421"));

    wpiemu::sdk::GamePluginRegistry plugins;
    wpiemu::sdk::MechanismFactory mechanisms;
    wpiemu::sdk::DrivetrainRegistry drivetrains;
    wpiemu::sdk::TireModelRegistry tireModels;
    (void)wpiemu::sdk::registerBuiltinGamePlugins(plugins);
    (void)wpiemu::core::physics::registerPhysicsComponents(drivetrains, tireModels);
    (void)wpiemu::core::mechanisms::registerGenericMechanisms(mechanisms);

    wpiemu::app::host::HostMatchRegistries regs;
    regs.plugins = &plugins;
    regs.mechanisms = &mechanisms;
    regs.drivetrains = &drivetrains;
    regs.tireModels = &tireModels;

    wpiemu::app::client::ClientWindow window(regs, QStringLiteral(WPIEMU_APP_VERSION));
    window.show();
    return app.exec();
}
