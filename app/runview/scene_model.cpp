#include "scene_model.h"

#include <QCoreApplication>
#include <QFile>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "ui/scene_support.h"

namespace wpiemu::app::runview {

using ui::parseColor;
using ui::toQt;

// ---- EntityInstancing --------------------------------------------------------------------------
EntityInstancing::EntityInstancing(QObject* parent) : QQuick3DInstancing(nullptr) { setParent(parent); }

void EntityInstancing::setInstances(const std::vector<sdk::Vec3>& positions,
                                    const std::vector<sdk::Quat>& orientations) {
    const bool hasRot = orientations.size() == positions.size() && !orientations.empty();
    const bool posEqual = positions.size() == lastPositions_.size() &&
                          std::equal(positions.begin(), positions.end(), lastPositions_.begin(),
                                     [](const sdk::Vec3& a, const sdk::Vec3& b) {
                                         return a.x == b.x && a.y == b.y && a.z == b.z;
                                     });
    const bool rotEqual =
        (!hasRot && lastOrientations_.empty()) ||
        (hasRot && orientations.size() == lastOrientations_.size() &&
         std::equal(orientations.begin(), orientations.end(), lastOrientations_.begin(),
                    [](const sdk::Quat& a, const sdk::Quat& b) {
                        return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
                    }));
    if (posEqual && rotEqual) return;
    lastPositions_ = positions;
    if (hasRot) lastOrientations_ = orientations;
    else lastOrientations_.clear();
    const auto entrySize = static_cast<qsizetype>(sizeof(InstanceTableEntry));
    buffer_.resize(entrySize * static_cast<qsizetype>(positions.size()));
    auto* out = reinterpret_cast<InstanceTableEntry*>(buffer_.data());
    for (std::size_t i = 0; i < positions.size(); ++i) {
        if (hasRot) {
            out[i] = calculateTableEntryFromQuaternion(toQt(positions[i]), QVector3D(1, 1, 1),
                                                       toQt(orientations[i]), Qt::white);
        } else {
            out[i] = calculateTableEntry(toQt(positions[i]), QVector3D(1, 1, 1), QVector3D(0, 0, 0), Qt::white);
        }
    }
    count_ = static_cast<int>(positions.size());
    markDirty();
}

QByteArray EntityInstancing::getInstanceBuffer(int* instanceCount) {
    *instanceCount = count_;
    return buffer_;
}

// ---- PartListModel -----------------------------------------------------------------------------
PartListModel::PartListModel(QObject* parent) : QAbstractListModel(parent) {}

PartListModel::Item PartListModel::makeItem(const ScenePart& part) {
    Item it;
    it.name = QString::fromStdString(part.name);
    it.shape = part.shape == sdk::PrimitiveKind::Cylinder ? 1 : 0;
    it.position = toQt(part.pose.position);
    it.rotation = ui::meshRotation(part.shape, part.pose.rotation);
    it.scale = ui::meshScale(part.shape, part.size);
    it.color = parseColor(part.color);
    if (part.highlighted) it.color = it.color.lighter(140);
    if (part.translucent) it.color.setAlphaF(part.opacity);
    return it;
}

int PartListModel::rowCount(const QModelIndex& parent) const { return parent.isValid() ? 0 : static_cast<int>(items_.size()); }

QVariant PartListModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid() || index.row() < 0 || index.row() >= rowCount()) return {};
    const Item& it = items_[static_cast<std::size_t>(index.row())];
    switch (role) {
        case NameRole: return it.name;
        case ShapeRole: return it.shape;
        case PositionRole: return it.position;
        case RotationRole: return it.rotation;
        case ScaleRole: return it.scale;
        case ColorRole: return it.color;
        case ShownRole: return it.label.isEmpty() || !hidden_.contains(it.label);
        case LabelRole: return it.label;
        default: return {};
    }
}

QHash<int, QByteArray> PartListModel::roleNames() const {
    return {{NameRole, "partName"}, {ShapeRole, "shape"},   {PositionRole, "partPosition"}, {RotationRole, "partRotation"},
            {ScaleRole, "partScale"}, {ColorRole, "partColor"}, {ShownRole, "shown"},        {LabelRole, "label"}};
}

void PartListModel::setParts(const std::vector<ScenePart>& parts, const std::vector<std::string>& labels) {
    beginResetModel();
    items_.clear();
    items_.reserve(parts.size());
    for (std::size_t i = 0; i < parts.size(); ++i) {
        Item it = makeItem(parts[i]);
        if (i < labels.size()) it.label = QString::fromStdString(labels[i]);
        items_.push_back(std::move(it));
    }
    endResetModel();
}

void PartListModel::updatePoses(const std::vector<ScenePart>& parts, const std::vector<char>& changed) {
    const std::size_t n = std::min({parts.size(), items_.size(), changed.size()});
    for (std::size_t i = 0; i < n; ++i) {
        if (!changed[i]) continue;
        const QString label = items_[i].label;
        const QColor previousColor = items_[i].color;
        items_[i] = makeItem(parts[i]);
        items_[i].label = label;
        const QModelIndex idx = index(static_cast<int>(i));
        if (items_[i].color != previousColor) emit dataChanged(idx, idx, {PositionRole, RotationRole, ScaleRole, ColorRole});
        else emit dataChanged(idx, idx, {PositionRole, RotationRole, ScaleRole});
    }
}

void PartListModel::setLabelShown(const QString& label, bool shown) {
    if (shown == !hidden_.contains(label)) return;
    if (shown) hidden_.remove(label);
    else hidden_.insert(label);
    for (std::size_t i = 0; i < items_.size(); ++i)
        if (items_[i].label == label) {
            const QModelIndex idx = index(static_cast<int>(i));
            emit dataChanged(idx, idx, {ShownRole});
        }
}

// ---- TagMarkerModel ----------------------------------------------------------------------------
TagMarkerModel::TagMarkerModel(QObject* parent) : QAbstractListModel(parent) {}

int TagMarkerModel::rowCount(const QModelIndex& parent) const { return parent.isValid() ? 0 : static_cast<int>(items_.size()); }

QVariant TagMarkerModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid() || index.row() < 0 || index.row() >= rowCount()) return {};
    const Item& it = items_[static_cast<std::size_t>(index.row())];
    switch (role) {
        case PositionRole: return it.position;
        case RotationRole: return it.rotation;
        case SizeRole: return it.size;
        case ImageRole: return it.image;
        default: return {};
    }
}

QHash<int, QByteArray> TagMarkerModel::roleNames() const {
    return {{PositionRole, "markerPosition"}, {RotationRole, "markerRotation"}, {SizeRole, "markerSize"}, {ImageRole, "markerImage"}};
}

void TagMarkerModel::setDecals(const std::vector<TagDecal>& decals) {
    beginResetModel();
    items_.clear();
    for (const auto& d : decals) {
        const QString path = QStringLiteral("/wpiemu/runview/assets/apriltags/36h11/tag36_11_%1.png").arg(d.id, 5, 10, QLatin1Char('0'));
        if (!QFile::exists(QLatin1Char(':') + path)) continue;
        Item it;
        it.position = toQt(d.pose.position);
        it.rotation = toQt(d.pose.rotation);
        it.size = d.sizeM;
        it.image = QUrl(QStringLiteral("qrc:") + path);
        items_.push_back(std::move(it));
    }
    endResetModel();
}

// ---- EntityGroupModel --------------------------------------------------------------------------
EntityGroupModel::EntityGroupModel(QObject* parent) : QAbstractListModel(parent) {}

int EntityGroupModel::rowCount(const QModelIndex& parent) const { return parent.isValid() ? 0 : static_cast<int>(groups_.size()); }

QVariant EntityGroupModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid() || index.row() < 0 || index.row() >= rowCount()) return {};
    const Group& g = groups_[static_cast<std::size_t>(index.row())];
    switch (role) {
        case NameRole: return g.name;
        case SphereRole: return g.sphere;
        case ScaleRole: return g.scale;
        case ColorRole: return g.color;
        case InstancingRole: return QVariant::fromValue<QObject*>(g.instancing);
        default: return {};
    }
}

QHash<int, QByteArray> EntityGroupModel::roleNames() const {
    return {{NameRole, "groupName"}, {SphereRole, "isSphere"}, {ScaleRole, "groupScale"},
            {ColorRole, "groupColor"}, {InstancingRole, "entityInstancing"}};
}

int EntityGroupModel::totalInstances() const {
    int n = 0;
    for (const auto& g : groups_) n += g.instancing != nullptr ? g.instancing->count() : 0;
    return n;
}

void EntityGroupModel::update(std::span<const sdk::EntityGroupSample> groups) {
    auto scaleOf = [](const sdk::EntityGroupSample& s) {
        return s.shape == "box" ? ui::meshScale(sdk::PrimitiveKind::Box, s.halfExtentsM * 2.f)
                                : QVector3D(1, 1, 1) * (s.radiusM * 2.f / ui::kBuiltinMeshSize);
    };
    bool structural = groups.size() != groups_.size();
    for (std::size_t i = 0; !structural && i < groups.size(); ++i)
        structural = groups_[i].name.toStdString() != groups[i].group || groups_[i].sphere != (groups[i].shape != "box");

    if (structural) {
        beginResetModel();
        for (auto& g : groups_) delete g.instancing;
        groups_.clear();
        for (const auto& s : groups) {
            Group g;
            g.name = QString::fromStdString(s.group);
            g.sphere = s.shape != "box";
            g.scale = scaleOf(s);
            g.color = parseColor(s.color, QColor(QStringLiteral("#ffd000")));
            g.instancing = new EntityInstancing(this);
            groups_.push_back(std::move(g));
        }
        endResetModel();
    }
    for (std::size_t i = 0; i < groups.size(); ++i) {
        Group& g = groups_[i];
        const QVector3D scale = scaleOf(groups[i]);
        const QColor color = parseColor(groups[i].color, QColor(QStringLiteral("#ffd000")));
        if (scale != g.scale || color != g.color) {
            g.scale = scale;
            g.color = color;
            const QModelIndex idx = index(static_cast<int>(i));
            emit dataChanged(idx, idx, {ScaleRole, ColorRole});
        }
        g.instancing->setInstances(groups[i].positions, groups[i].orientations);
    }
}

// ---- RemoteRobotModel --------------------------------------------------------------------------
RemoteRobotModel::RemoteRobotModel(QObject* parent) : QAbstractListModel(parent) {}

RemoteRobotModel::~RemoteRobotModel() {
    for (auto& e : entries_) delete e.parts;
}

int RemoteRobotModel::rowCount(const QModelIndex& parent) const {
    return parent.isValid() ? 0 : static_cast<int>(entries_.size());
}

QVariant RemoteRobotModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid() || index.row() < 0 || index.row() >= rowCount()) return {};
    const Entry& e = entries_[static_cast<std::size_t>(index.row())];
    switch (role) {
        case RobotIdRole: return e.id;
        case DisplayNameRole: return e.displayName;
        case StationLabelRole: return e.stationLabel;
        case AllianceColorRole: return e.allianceColor;
        case PositionRole: return e.position;
        case RotationRole: return e.rotation;
        case ConnectedRole: return e.connected;
        case EnabledRole: return e.enabled;
        case PartsModelRole: return QVariant::fromValue<QObject*>(e.parts);
        default: return {};
    }
}

QHash<int, QByteArray> RemoteRobotModel::roleNames() const {
    return {
        {RobotIdRole, "robotId"},
        {DisplayNameRole, "displayName"},
        {StationLabelRole, "stationLabel"},
        {AllianceColorRole, "allianceColor"},
        {PositionRole, "robotPosition"},
        {RotationRole, "robotRotation"},
        {ConnectedRole, "robotConnected"},
        {EnabledRole, "robotEnabled"},
        {PartsModelRole, "robotParts"},
    };
}

QString RemoteRobotModel::formatStation(sdk::proto::AllianceStation station) {
    const bool red = sdk::proto::allianceOf(station) == sdk::Alliance::Red;
    return QStringLiteral("%1%2").arg(red ? QStringLiteral("R") : QStringLiteral("B"))
        .arg(sdk::proto::stationNumberOf(station));
}

QColor RemoteRobotModel::colorForStation(sdk::proto::AllianceStation station) {
    return sdk::proto::allianceOf(station) == sdk::Alliance::Red ? QColor(QStringLiteral("#d9383a"))
                                                                 : QColor(QStringLiteral("#2e6fe0"));
}

std::shared_ptr<const sdk::RobotConfig> RemoteRobotModel::fallbackConfig() {
    static const auto kDefault = []() {
        auto cfg = std::make_shared<sdk::RobotConfig>();
        cfg->chassis.sizeM = {0.75f, 0.75f, 0.24f};
        cfg->chassis.comHeightM = 0.18f;
        cfg->chassis.groundClearanceM = 0.04f;
        return cfg;
    }();
    return kDefault;
}

void RemoteRobotModel::clear() {
    if (entries_.empty()) return;
    beginResetModel();
    for (auto& e : entries_) delete e.parts;
    entries_.clear();
    endResetModel();
}

void RemoteRobotModel::update(std::span<const sdk::RobotSnapshot> robots, bool skipLocal) {
    std::vector<const sdk::RobotSnapshot*> filtered;
    filtered.reserve(robots.size());
    for (const sdk::RobotSnapshot& r : robots) {
        if (skipLocal && r.isLocal) continue;
        filtered.push_back(&r);
    }

    bool structural = filtered.size() != entries_.size();
    for (std::size_t i = 0; !structural && i < filtered.size(); ++i) {
        const sdk::RobotSnapshot& r = *filtered[i];
        const auto cfg = r.config ? r.config : fallbackConfig();
        structural = entries_[i].id != r.id.value || entries_[i].config.get() != cfg.get() ||
                     entries_[i].allianceColor != colorForStation(r.station);
    }

    if (structural) {
        beginResetModel();
        for (auto& e : entries_) delete e.parts;
        entries_.clear();
        entries_.reserve(filtered.size());
        for (const sdk::RobotSnapshot* rp : filtered) {
            const sdk::RobotSnapshot& r = *rp;
            Entry e;
            e.id = r.id.value;
            e.displayName = QString::fromStdString(r.displayName);
            e.stationLabel = formatStation(r.station);
            e.allianceColor = colorForStation(r.station);
            e.position = toQt(r.chassis.pose.position);
            e.rotation = toQt(r.chassis.pose.rotation);
            e.basePose = r.chassis.pose;
            e.linearVelocity = r.chassis.linearVelocity;
            e.angularVelocity = r.chassis.angularVelocity;
            e.connected = r.connected;
            e.enabled = r.enabled;
            e.config = r.config ? r.config : fallbackConfig();
            e.rig.setConfig(e.config, e.allianceColor.name().toStdString());
            e.rig.updateState(r.chassis.pose, r.wheels, r.mechanisms, true);
            e.parts = new PartListModel(this);
            e.parts->setParts(e.rig.parts());
            entries_.push_back(std::move(e));
        }
        endResetModel();
        return;
    }

    for (std::size_t i = 0; i < filtered.size(); ++i) {
        const sdk::RobotSnapshot& r = *filtered[i];
        Entry& e = entries_[i];
        const QVector3D pos = toQt(r.chassis.pose.position);
        const QQuaternion rot = toQt(r.chassis.pose.rotation);
        const QString name = QString::fromStdString(r.displayName);
        const QString st = formatStation(r.station);
        e.basePose = r.chassis.pose;
        e.linearVelocity = r.chassis.linearVelocity;
        e.angularVelocity = r.chassis.angularVelocity;
        const bool changed = pos != e.position || rot != e.rotation || name != e.displayName || st != e.stationLabel ||
                             r.connected != e.connected || r.enabled != e.enabled;
        if (changed) {
            e.position = pos;
            e.rotation = rot;
            e.displayName = name;
            e.stationLabel = st;
            e.connected = r.connected;
            e.enabled = r.enabled;
            const QModelIndex idx = index(static_cast<int>(i));
            emit dataChanged(idx, idx,
                             {PositionRole, RotationRole, DisplayNameRole, StationLabelRole, ConnectedRole, EnabledRole});
        }
        if (e.rig.updateState(r.chassis.pose, r.wheels, r.mechanisms, true)) {
            e.parts->updatePoses(e.rig.parts(), e.rig.changed());
        }
    }
}

void RemoteRobotModel::advanceFrame(float extrapS) {
    if (extrapS <= 0.f) return;
    for (std::size_t i = 0; i < entries_.size(); ++i) {
        Entry& e = entries_[i];
        const float linSq = sdk::dot(e.linearVelocity, e.linearVelocity);
        const float angAbs = std::abs(e.angularVelocity.z);
        if (linSq < 1e-6f && angAbs < 1e-4f) continue;

        const sdk::Vec3 p = e.basePose.position + e.linearVelocity * extrapS;
        const sdk::Quat q =
            angAbs > 1e-4f ? (sdk::Quat::fromYaw(e.angularVelocity.z * extrapS) * e.basePose.rotation).normalized()
                           : e.basePose.rotation;
        const QVector3D nextPos = toQt(p);
        const QQuaternion nextRot = toQt(q);
        if (nextPos != e.position || nextRot != e.rotation) {
            e.position = nextPos;
            e.rotation = nextRot;
            const QModelIndex idx = index(static_cast<int>(i));
            emit dataChanged(idx, idx, {PositionRole, RotationRole});
        }
    }
}

// ---- ViewportTheme -----------------------------------------------------------------------------
ViewportTheme::ViewportTheme(QObject* parent) : QObject(parent) { setPalette(QPalette()); }

void ViewportTheme::setPalette(const QPalette& p) {
    const QColor window = p.color(QPalette::Window);
    dark_ = window.lightnessF() < 0.5;
    background_ = dark_ ? QColor(QStringLiteral("#12151a")) : QColor(QStringLiteral("#dfe5ee"));
    ground_ = dark_ ? QColor(QStringLiteral("#1a1e25")) : QColor(QStringLiteral("#c9d1de"));
    panel_ = dark_ ? QColor(24, 28, 34, 215) : QColor(255, 255, 255, 215);
    panelBorder_ = dark_ ? QColor(255, 255, 255, 40) : QColor(0, 0, 0, 40);
    text_ = dark_ ? QColor(QStringLiteral("#e8ecf2")) : QColor(QStringLiteral("#1b2230"));
    muted_ = dark_ ? QColor(QStringLiteral("#9aa5b6")) : QColor(QStringLiteral("#586377"));
    accent_ = p.color(QPalette::Highlight);
    emit changed();
}

// ---- SceneModel --------------------------------------------------------------------------------
SceneModel::SceneModel(QObject* parent)
    : QObject(parent),
      field_(this),
      robot_(this),
      zones_(this),
      tags_(this),
      tagMarkers_(this),
      entities_(this),
      remoteRobots_(this) {
    resetCamera();
}

void SceneModel::resetCamera() {
    const std::string previousKey = cameraViewKey(cameraRig_.view());
    cameraRig_.showHome();
    refreshCamera();
    notifyCameraViewChanged(previousKey);
}

void SceneModel::setSceneInfo(const HostScene& info) {
    info_ = info;
    rig_.setConfig(info_.config);
    robot_.setParts(rig_.parts());

    const FieldParts fp = buildFieldParts(info_.field.get());
    field_.setParts(fp.parts);
    fieldLength_ = fp.lengthM;
    fieldWidth_ = fp.widthM;
    fieldCenter_ = toQt(fp.center);
    cameraRig_.setField(fp.lengthM, fp.widthM, fp.center, info_.field);
    refreshCamera();
    emit fieldChanged();

    zoneRig_.setScene(info_.config, info_.panels, info_.zoneKinds);
    zones_.setParts(zoneRig_.parts(), zoneRig_.labels());
    QStringList labels;
    for (const auto& l : zoneRig_.labels()) {
        const QString q = QString::fromStdString(l);
        if (!labels.contains(q)) labels << q;
    }
    if (labels != zoneLabels_) {
        zoneLabels_ = labels;
        emit zoneLabelsChanged();
    }

    tagRig_.setLayout(info_.tags);
    tags_.setParts(tagRig_.parts());
    tagMarkers_.setDecals(tagRig_.decals());
}

void SceneModel::setZonesVisible(bool v) {
    if (v == zonesVisible_) return;
    zonesVisible_ = v;
    emit zonesVisibleChanged();
}

void SceneModel::setTagsVisible(bool v) {
    if (v == tagsVisible_) return;
    tagsVisible_ = v;
    emit tagsVisibleChanged();
}

void SceneModel::refreshCamera() {
    const OrbitCamera& camera = cameraRig_.camera();
    const QVector3D pos = toQt(camera.position());
    const QQuaternion rot = toQt(camera.rotation());
    if (pos == cameraPosition_ && rot == cameraRotation_ && camera.fovDeg == cameraFov_) return;
    cameraPosition_ = pos;
    cameraRotation_ = rot;
    cameraFov_ = camera.fovDeg;
    emit cameraChanged();
}

void SceneModel::notifyCameraViewChanged(const std::string& previousKey) {
    if (cameraViewKey(cameraRig_.view()) != previousKey) emit cameraViewChanged();
}

void SceneModel::showDriverView() {
    const std::string previousKey = cameraViewKey(cameraRig_.view());
    cameraRig_.showDriverPov();
    refreshCamera();
    notifyCameraViewChanged(previousKey);
}

void SceneModel::showStationView(sdk::Alliance alliance, int number) {
    const std::string previousKey = cameraViewKey(cameraRig_.view());
    cameraRig_.showStation(alliance, number);
    refreshCamera();
    notifyCameraViewChanged(previousKey);
}

void SceneModel::restoreView(const CameraView& view) {
    const std::string previousKey = cameraViewKey(cameraRig_.view());
    cameraRig_.restoreView(view);
    refreshCamera();
    notifyCameraViewChanged(previousKey);
}

void SceneModel::setDriverStation(sdk::Alliance alliance, int number) {
    cameraRig_.setDriverStation(alliance, number);
    refreshCamera();
}

void SceneModel::setFollowRobot(bool follow) {
    if (follow == cameraRig_.follow()) return;
    cameraRig_.setFollow(follow);
    emit followRobotChanged();
}

void SceneModel::advanceFrame(double dtSeconds) {
    if (paused_ || dtSeconds <= 0.0) return;
    constexpr float kMaxExtrapS = 0.025f;
    extrapAgeS_ = std::min(extrapAgeS_ + static_cast<float>(dtSeconds), kMaxExtrapS);

    if (robotVisible_) {
        const float linSq = sdk::dot(chassisLinearVel_, chassisLinearVel_);
        const float angAbs = std::abs(chassisAngularVel_.z);
        if (linSq > 1e-6f || angAbs > 1e-4f) {
            const sdk::Vec3 p = baseChassisPose_.position + chassisLinearVel_ * extrapAgeS_;
            const sdk::Quat q =
                angAbs > 1e-4f ? (sdk::Quat::fromYaw(chassisAngularVel_.z * extrapAgeS_) * baseChassisPose_.rotation).normalized()
                               : baseChassisPose_.rotation;
            cameraRig_.setRobot(p);
            const QVector3D pos = toQt(p);
            const QQuaternion rot = toQt(q);
            if (pos != chassisPosition_ || rot != chassisRotation_) {
                chassisPosition_ = pos;
                chassisRotation_ = rot;
                emit poseChanged();
            }
        }
    }
    remoteRobots_.advanceFrame(extrapAgeS_);
}

void SceneModel::advanceCamera(double dtSeconds) {
    cameraRig_.advance(dtSeconds);
    refreshCamera();
}

void SceneModel::updateZones(const sdk::ISimSnapshot* snapshot) {
    if (zoneRig_.update(snapshot)) zones_.updatePoses(zoneRig_.parts(), zoneRig_.changed());
}

void SceneModel::updateVision(const sdk::ISimSnapshot* snapshot) {
    if (tagRig_.update(snapshot)) {
        tags_.updatePoses(tagRig_.parts(), tagRig_.changed());
    }
}

void SceneModel::update(const sdk::ISimSnapshot* snapshot) {
    const bool hadRemote = hasRemoteRobots();
    extrapAgeS_ = 0.f;
    if (snapshot != nullptr) {
        paused_ = snapshot->paused();
        const auto allRobots = snapshot->robots();
        bool hasLocalRobot = allRobots.empty();
        for (const sdk::RobotSnapshot& r : allRobots) {
            if (r.isLocal) {
                hasLocalRobot = true;
                break;
            }
        }
        if (hasLocalRobot) {
            const sdk::Pose3& pose = snapshot->chassis().pose;
            baseChassisPose_ = pose;
            chassisLinearVel_ = snapshot->chassis().linearVelocity;
            chassisAngularVel_ = snapshot->chassis().angularVelocity;
            cameraRig_.setRobot(pose.position);
            const QVector3D pos = toQt(pose.position);
            const QQuaternion rot = toQt(pose.rotation);
            if (pos != chassisPosition_ || rot != chassisRotation_ || !robotVisible_) {
                chassisPosition_ = pos;
                chassisRotation_ = rot;
                robotVisible_ = true;
                emit poseChanged();
            }
            if (rig_.update(snapshot)) robot_.updatePoses(rig_.parts(), rig_.changed());
            updateZones(snapshot);
        } else if (robotVisible_) {
            cameraRig_.setRobot(std::nullopt);
            chassisLinearVel_ = {};
            chassisAngularVel_ = {};
            robotVisible_ = false;
            emit poseChanged();
        }
        remoteRobots_.update(allRobots, hasLocalRobot);
        entities_.update(snapshot->entityGroups());
        updateVision(snapshot);
    } else {
        paused_ = true;
        chassisLinearVel_ = {};
        chassisAngularVel_ = {};
        if (robotVisible_) {
            cameraRig_.setRobot(std::nullopt);
            robotVisible_ = false;
            emit poseChanged();
        }
        remoteRobots_.clear();
        entities_.update({});
    }
    if (hasRemoteRobots() != hadRemote) emit remoteRobotsChanged();
}

}  // namespace wpiemu::app::runview
