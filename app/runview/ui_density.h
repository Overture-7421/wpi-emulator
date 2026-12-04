#pragma once

#include <QSize>
#include <QString>

namespace wpiemu::app::runview {

enum class DensityMode { Auto, Comfortable, Compact };
enum class Density { Comfortable, Compact };

QString densityModeKey(DensityMode mode);
DensityMode densityModeFromKey(const QString& key, DensityMode fallback = DensityMode::Auto);

// Resolves effective density from the user's mode and the current RunPage size, with hysteresis
// in Auto mode so resizing near a breakpoint does not oscillate:
//  - enters Compact when height < 720 or width < 1200
//  - returns to Comfortable when height >= 760 and width >= 1240
//  - keeps `current` inside the hysteresis band.
Density resolveDensity(DensityMode mode, const QSize& pageSize, Density current);

struct DensityMetrics {
    int barHeight = 52;
    int controlHeight = 40;
    int pullTabHeight = 16;
    int drawerDefaultHeight = 170;
    int drawerMinHeight = 96;
    int barMarginH = 10;
    int barMarginV = 6;
    int barSpacing = 8;
};

DensityMetrics metricsFor(Density density);

}  // namespace wpiemu::app::runview
