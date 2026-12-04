#include <doctest/doctest.h>

#include "ui_density.h"

using namespace wpiemu::app::runview;

TEST_CASE("ui_density: key round-trip and fallback") {
    CHECK(densityModeKey(DensityMode::Auto) == QStringLiteral("auto"));
    CHECK(densityModeKey(DensityMode::Comfortable) == QStringLiteral("comfortable"));
    CHECK(densityModeKey(DensityMode::Compact) == QStringLiteral("compact"));

    CHECK(densityModeFromKey(QStringLiteral("auto")) == DensityMode::Auto);
    CHECK(densityModeFromKey(QStringLiteral("comfortable")) == DensityMode::Comfortable);
    CHECK(densityModeFromKey(QStringLiteral("compact")) == DensityMode::Compact);
    CHECK(densityModeFromKey(QStringLiteral("unknown"), DensityMode::Compact) == DensityMode::Compact);
}

TEST_CASE("ui_density: target laptop and desktop sizes with hysteresis") {
    // Target small laptop sizes resolve to Compact.
    CHECK(resolveDensity(DensityMode::Auto, QSize(1366, 660), Density::Comfortable) == Density::Compact);
    CHECK(resolveDensity(DensityMode::Auto, QSize(1280, 620), Density::Comfortable) == Density::Compact);
    CHECK(resolveDensity(DensityMode::Auto, QSize(1199, 900), Density::Comfortable) == Density::Compact);
    CHECK(resolveDensity(DensityMode::Auto, QSize(1600, 719), Density::Comfortable) == Density::Compact);

    // Desktop sizes resolve to Comfortable.
    CHECK(resolveDensity(DensityMode::Auto, QSize(1500, 900), Density::Compact) == Density::Comfortable);
    CHECK(resolveDensity(DensityMode::Auto, QSize(1920, 1080), Density::Compact) == Density::Comfortable);
    CHECK(resolveDensity(DensityMode::Auto, QSize(1240, 760), Density::Compact) == Density::Comfortable);

    // Hysteresis band: 1200..1239 width or 720..759 height keeps current density.
    CHECK(resolveDensity(DensityMode::Auto, QSize(1220, 740), Density::Compact) == Density::Compact);
    CHECK(resolveDensity(DensityMode::Auto, QSize(1220, 740), Density::Comfortable) == Density::Comfortable);

    // Explicit overrides ignore window size.
    CHECK(resolveDensity(DensityMode::Comfortable, QSize(1280, 620), Density::Compact) == Density::Comfortable);
    CHECK(resolveDensity(DensityMode::Compact, QSize(1920, 1080), Density::Comfortable) == Density::Compact);
}

TEST_CASE("ui_density: metrics contract") {
    const DensityMetrics comfy = metricsFor(Density::Comfortable);
    const DensityMetrics compact = metricsFor(Density::Compact);

    CHECK(comfy.barHeight == 52);
    CHECK(compact.barHeight == 42);
    CHECK(comfy.controlHeight == 40);
    CHECK(compact.controlHeight == 32);
    CHECK(comfy.pullTabHeight == 16);
    CHECK(compact.pullTabHeight == 16);
    CHECK(comfy.drawerDefaultHeight > compact.drawerDefaultHeight);
    CHECK(compact.drawerMinHeight >= 96);
}
