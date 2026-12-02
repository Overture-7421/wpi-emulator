#include <doctest/doctest.h>

#include <QSignalSpy>

#include <memory>

#include "fake_run_backend.h"
#include "runtime_host_contract.h"

using namespace wpiemu::app;
using namespace wpiemu::app::runview;
namespace sdk = wpiemu::sdk;

namespace {

struct FakeHostContractRig {
    FakeRunBackend backend;

    FakeHostContractRig() : backend([] {
        FakeRunBackend::Options o;
        o.autoRun = false;
        o.startupDelayMs = 10;
        return o;
    }()) {}

    IRuntimeHost& host() { return backend; }
    double effectiveTimeScale() const { return backend.timeScale(); }
    QString validStartPositionId() const { return QStringLiteral("blue_left"); }
};

}  // namespace

TEST_CASE("runview host contract: FakeRunBackend satisfies shared IRuntimeHost invariants") {
    wpiemu::test_support::verifyRuntimeHostContract([] { return std::make_unique<FakeHostContractRig>(); });
}

TEST_CASE("runview host contract: FakeRunBackend delivers scripted sound cues only while simulating") {
    FakeRunBackend::Options opts;
    opts.autoRun = false;
    opts.startupDelayMs = 0;
    FakeRunBackend backend(opts);
    QSignalSpy cues(&backend, &IRuntimeHost::soundCue);

    backend.triggerSoundCue(QStringLiteral("end_game"));
    CHECK(cues.count() == 0);

    backend.startSimulation();
    REQUIRE(backend.status().simulating);
    backend.triggerSoundCue(QStringLiteral("end_game"));
    backend.triggerSoundCue(QStringLiteral("match_end"));
    REQUIRE(cues.count() == 2);
    CHECK(cues.at(0).at(0).toString() == QStringLiteral("end_game"));
    CHECK(cues.at(1).at(0).toString() == QStringLiteral("match_end"));

    backend.stopSimulation();
    backend.triggerSoundCue(QStringLiteral("end_game"));
    CHECK(cues.count() == 2);
}
