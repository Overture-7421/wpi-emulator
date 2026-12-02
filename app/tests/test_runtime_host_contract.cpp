#include <doctest/doctest.h>

#include <QFile>
#include <QTemporaryDir>

#include <memory>
#include <optional>

#include "common/real_runtime_host.h"
#include "gui_support.h"
#include "runtime_host_contract.h"
#include "scoped_env.h"
#include "shell/shell_controller.h"

using namespace wpiemu::app;
using namespace wpiemu::app::testing;
using wpiemu::test_support::ScopedEnv;
namespace sdk = wpiemu::sdk;

namespace {

#if defined(_WIN32)
constexpr const char* kContractWaitScript = "@echo off\r\necho fake gradle started\r\n:loop\r\nping -n 2 127.0.0.1 >nul\r\ngoto loop\r\n";
constexpr const char* kContractWrapper = "/gradlew.bat";
#else
constexpr const char* kContractWaitScript = "#!/bin/sh\necho fake gradle started\nwhile true; do sleep 1; done\n";
constexpr const char* kContractWrapper = "/gradlew";
#endif

struct RealHostContractRig {
    GuiEnvironment env{true, true};
    ShellController controller{*env.services};
    TestProject project;
    QTemporaryDir extensionDir;
    ScopedEnv extensionEnv{"WPIEMU_EXTENSION", std::nullopt};

    RealHostContractRig() {
        writeFile(project.path() + kContractWrapper, kContractWaitScript);
#if !defined(_WIN32)
        QFile::setPermissions(project.path() + kContractWrapper,
                              QFile::permissions(project.path() + kContractWrapper) | QFile::ExeOwner);
#endif
        env.addProject(project);
        const QString extension = extensionDir.path() + "/halsim_wpiemu_fake";
        writeFile(extension, "x");
        extensionEnv.set(extension.toStdString());

        REQUIRE(controller.openProject(project.path()) == OpenOutcome::NeedsSetup);
        ProjectSession& session = env.services->session();
        sdk::RobotConfig cfg = defaultRobotConfig(*env.services);
        cfg.startPositions.push_back({"blue_left", "Blue left", sdk::Alliance::Blue, {2.0f, 4.0f, 0.0f}});
        REQUIRE(session.commit(cfg, session.prefs()).ok());
    }

    ~RealHostContractRig() {
        env.services->runtime().stop();
        wpiemu::test_support::waitHostUntil([this] { return !env.services->runtime().status().active(); }, 15000);
    }

    RealRuntimeHost& realHost() const {
        auto* real = dynamic_cast<RealRuntimeHost*>(&env.services->runtime());
        REQUIRE(real != nullptr);
        return *real;
    }

    IRuntimeHost& host() { return env.services->runtime(); }
    double effectiveTimeScale() const { return realHost().timeScale(); }
    QString validStartPositionId() const { return QStringLiteral("blue_left"); }
};

}  // namespace

TEST_CASE("real host contract: RealRuntimeHost satisfies shared IRuntimeHost invariants") {
    wpiemu::test_support::verifyRuntimeHostContract([] { return std::make_unique<RealHostContractRig>(); });
}
