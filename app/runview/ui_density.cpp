#include "ui_density.h"

namespace wpiemu::app::runview {

namespace {
constexpr int kCompactHeightThreshold = 720;
constexpr int kCompactWidthThreshold = 1200;
constexpr int kComfortableHeightThreshold = 760;
constexpr int kComfortableWidthThreshold = 1240;
}  // namespace

QString densityModeKey(DensityMode mode) {
    switch (mode) {
        case DensityMode::Comfortable: return QStringLiteral("comfortable");
        case DensityMode::Compact: return QStringLiteral("compact");
        case DensityMode::Auto: break;
    }
    return QStringLiteral("auto");
}

DensityMode densityModeFromKey(const QString& key, DensityMode fallback) {
    if (key == QLatin1String("comfortable")) return DensityMode::Comfortable;
    if (key == QLatin1String("compact")) return DensityMode::Compact;
    if (key == QLatin1String("auto")) return DensityMode::Auto;
    return fallback;
}

Density resolveDensity(DensityMode mode, const QSize& pageSize, Density current) {
    if (mode == DensityMode::Comfortable) return Density::Comfortable;
    if (mode == DensityMode::Compact) return Density::Compact;

    const int w = pageSize.width();
    const int h = pageSize.height();
    if (h < kCompactHeightThreshold || w < kCompactWidthThreshold) return Density::Compact;
    if (h >= kComfortableHeightThreshold && w >= kComfortableWidthThreshold) return Density::Comfortable;
    return current;
}

DensityMetrics metricsFor(Density density) {
    DensityMetrics m;
    if (density == Density::Compact) {
        m.barHeight = 42;
        m.controlHeight = 32;
        m.pullTabHeight = 16;
        m.drawerDefaultHeight = 130;
        m.drawerMinHeight = 96;
        m.barMarginH = 6;
        m.barMarginV = 4;
        m.barSpacing = 4;
        return m;
    }
    m.barHeight = 52;
    m.controlHeight = 40;
    m.pullTabHeight = 16;
    m.drawerDefaultHeight = 170;
    m.drawerMinHeight = 96;
    m.barMarginH = 10;
    m.barMarginV = 6;
    m.barSpacing = 8;
    return m;
}

}  // namespace wpiemu::app::runview
