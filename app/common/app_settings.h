#pragma once

#include <QObject>
#include <QString>
#include <QStringList>

#include "common/key_value_store.h"
#include "common/unit_system.h"
#include "wpiemu/sdk/core/units.h"

namespace wpiemu::app {

enum class ThemeMode { System, Light, Dark };

QString themeModeKey(ThemeMode mode);
ThemeMode themeModeFromKey(const QString& key, ThemeMode fallback = ThemeMode::System);

enum class RunViewDensityMode { Auto, Comfortable, Compact };

QString runViewDensityModeKey(RunViewDensityMode mode);
RunViewDensityMode runViewDensityModeFromKey(const QString& key,
                                             RunViewDensityMode fallback = RunViewDensityMode::Auto);

// Physics step rates offered in the UI; the step is 1e6 / rate microseconds (always an integer).
inline constexpr int kPhysicsRatesHz[] = {100, 200, 250, 500, 1000};
inline constexpr int kDefaultPhysicsRateHz = 200;
int sanitizePhysicsRateHz(int hz);

// Threads for the physics step, chosen per machine and applied at the next robot launch. 0 = Auto.
inline constexpr int kPhysicsThreadChoices[] = {0, 1, 2, 4, 8};
inline constexpr int kDefaultPhysicsThreads = 0;
int sanitizePhysicsThreads(int threads);

// Match sound effects (Practice cues): on or off, and a 0..100 volume.
inline constexpr int kDefaultSoundVolumePercent = 70;
int sanitizeSoundVolume(int percent);

struct AppSettingsData {
    ThemeMode theme = ThemeMode::System;
    UnitSystem units = UnitSystem::Imperial;
    RunViewDensityMode runViewDensity = RunViewDensityMode::Auto;
    int physicsRateHz = kDefaultPhysicsRateHz;
    int physicsThreads = kDefaultPhysicsThreads;
    QString wpilibHome;   // override of the WPILib install dir (empty = auto-detect)
    QString jdkHome;      // override of the JDK used for gradle (empty = auto-detect)
    bool reopenLastProject = true;
    bool soundEffects = true;
    int soundVolumePercent = kDefaultSoundVolumePercent;
    bool checkForUpdates = true;   // look for a newer release on every start
    QString language;     // UI locale override, empty = system
    int relayPreset = 0;  // 0 = Production, 1 = Development, 2 = Custom
    QString customRelayHost;  // custom relay hostname/IP when relayPreset == 2

    bool operator==(const AppSettingsData&) const = default;
};

// Observable application preferences (view-model for the settings dialog and everything that
// reacts to them). Persists through an injected store.
class AppSettings : public QObject {
    Q_OBJECT
public:
    explicit AppSettings(IKeyValueStore& store, QObject* parent = nullptr);

    const AppSettingsData& data() const { return data_; }
    void update(const AppSettingsData& next);

    std::int64_t stepUs() const { return sdk::frequencyToUs(data_.physicsRateHz); }

signals:
    void changed(const wpiemu::app::AppSettingsData& data);

private:
    void load();
    void save() const;

    IKeyValueStore& store_;
    AppSettingsData data_;
};

}  // namespace wpiemu::app
