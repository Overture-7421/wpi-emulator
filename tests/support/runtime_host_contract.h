#pragma once

// Shared IRuntimeHost contract assertions instantiated against both RealRuntimeHost (in app/tests)
// and FakeRunBackend (in tests/app_runview) without coupling runview tests to app/common or core.

#include <doctest/doctest.h>

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QSignalSpy>
#include <QString>

#include "contract/runtime_host.h"

namespace wpiemu::test_support {

template <class Pred>
inline bool waitHostUntil(Pred&& pred, int timeoutMs = 15000) {
    QElapsedTimer timer;
    timer.start();
    while (timer.elapsed() < timeoutMs) {
        QCoreApplication::processEvents();
        if (pred()) return true;
    }
    QCoreApplication::processEvents();
    return pred();
}

// `Rig` must expose:
//   IRuntimeHost& host()
//   double effectiveTimeScale() const
//   QString validStartPositionId() const   (a known StartPosition::id in host().scene().config)
template <class MakeRig>
void verifyRuntimeHostContract(MakeRig&& makeRig) {
    {
        auto rig = makeRig();
        app::IRuntimeHost& host = rig->host();
        QSignalSpy cues(&host, &app::IRuntimeHost::soundCue);

        // Before starting: no snapshot and no sound cue.
        CHECK_FALSE(host.status().active());
        CHECK(host.latestSnapshot() == nullptr);
        QCoreApplication::processEvents();
        CHECK(cues.count() == 0);

        // Time-scale clamping matches [kMinTimeScale, kMaxTimeScale].
        host.setTimeScale(0.001);
        CHECK(rig->effectiveTimeScale() == doctest::Approx(app::IRuntimeHost::kMinTimeScale));
        host.setTimeScale(999.0);
        CHECK(rig->effectiveTimeScale() == doctest::Approx(app::IRuntimeHost::kMaxTimeScale));
        host.setTimeScale(2.5);
        CHECK(rig->effectiveTimeScale() == doctest::Approx(2.5));

        // Start-position selection: known id selects, repeat is silent, unknown id clears.
        QSignalSpy posChanged(&host, &app::IRuntimeHost::startPositionChanged);
        const QString knownId = rig->validStartPositionId();
        REQUIRE_FALSE(knownId.isEmpty());
        CHECK(host.startPosition().isEmpty());
        host.setStartPosition(knownId);
        CHECK(host.startPosition() == knownId);
        CHECK(posChanged.count() == 1);
        host.setStartPosition(knownId);
        CHECK(posChanged.count() == 1);
        host.setStartPosition(QStringLiteral("__nonexistent_start_pos__"));
        CHECK(host.startPosition().isEmpty());
        CHECK(posChanged.count() == 2);
        host.setStartPosition(QStringLiteral("__still_nonexistent__"));
        CHECK(posChanged.count() == 2);

        // stop() before launch is a safe no-op.
        host.stop();
        CHECK_FALSE(host.status().active());
    }

    {
        auto rig = makeRig();
        app::IRuntimeHost& host = rig->host();
        QSignalSpy cues(&host, &app::IRuntimeHost::soundCue);

        // launch() brings the host into an active state and a second launch() while alive is idempotent
        // (runGeneration does not advance).
        host.launch();
        REQUIRE(waitHostUntil([&] { return host.status().active(); }));
        const std::uint64_t gen = host.status().runGeneration;
        host.launch();
        QCoreApplication::processEvents();
        CHECK(host.status().active());
        CHECK(host.status().runGeneration == gen);
        CHECK(cues.count() == 0);

        // stop() reaches a non-active terminal state and is idempotent when called again.
        host.stop();
        REQUIRE(waitHostUntil([&] { return !host.status().active(); }));
        const auto terminalProcess = host.status().process;
        host.stop();
        QCoreApplication::processEvents();
        CHECK_FALSE(host.status().active());
        CHECK(host.status().process == terminalProcess);
    }
}

}  // namespace wpiemu::test_support
