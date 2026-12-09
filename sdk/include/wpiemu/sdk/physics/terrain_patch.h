#pragma once

// Drivable terrain ramp/bump patches for tilted chassis and variable-friction traction testing.
// Header-only in SDK (like default_field.h) so runtime, physics, and season plugins share the
// exact same collider geometry and footprint friction query.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/core/result.h"
#include "wpiemu/sdk/physics/materials.h"
#include "wpiemu/sdk/physics/physics_types.h"
#include "wpiemu/sdk/physics/physics_world.h"

namespace wpiemu::sdk {

// Drivable ramp or bump patch placed on the field (`layer::Field`).
// Profile along local X: symmetrical triangular bump when `plateauLengthM <= 0`, or trapezoidal
// ramp-plateau-ramp when `plateauLengthM > 0`. `frictionScale` scales tire mu while grounded on it.
struct TerrainPatch {
    std::string name;
    Vec3 centerM{};              // base center on the floor (z = base height, typically 0)
    float lengthM = 1.0f;        // span along local X (climb direction)
    float widthM = 2.0f;         // span along local Y
    float ridgeHeightM = 0.15f;  // peak height above centerM.z
    float plateauLengthM = 0.f;  // flat crest length along local X (< lengthM)
    float yawRad = 0.f;          // orientation in field XY plane
    float frictionScale = 1.f;   // tire friction multiplier on this patch (> 0)

    bool operator==(const TerrainPatch&) const = default;
};

namespace terrain_patch_detail {

struct PrismMesh {
    std::vector<float> xyz;
    std::vector<std::uint32_t> triangles;
};

// Builds a closed convex triangular or trapezoidal prism in patch-local coordinates.
inline PrismMesh buildPatchPrism(const TerrainPatch& p) {
    const float halfL = p.lengthM * 0.5f;
    const float halfW = p.widthM * 0.5f;
    const float halfP = std::clamp(p.plateauLengthM * 0.5f, 0.f, std::max(0.f, halfL - 1e-3f));

    std::vector<std::pair<float, float>> prof;
    if (halfP <= 1e-4f) {
        prof = {{-halfL, 0.f}, {halfL, 0.f}, {0.f, p.ridgeHeightM}};
    } else {
        prof = {{-halfL, 0.f}, {halfL, 0.f}, {halfP, p.ridgeHeightM}, {-halfP, p.ridgeHeightM}};
    }
    const std::uint32_t n = static_cast<std::uint32_t>(prof.size());
    PrismMesh m;
    m.xyz.reserve(static_cast<std::size_t>(2 * n) * 3);
    for (const float y : {-halfW, halfW}) {
        for (const auto& [x, z] : prof) {
            m.xyz.push_back(x);
            m.xyz.push_back(y);
            m.xyz.push_back(z);
        }
    }
    const Vec3 interior{0.f, 0.f, p.ridgeHeightM / 3.f};
    auto vtx = [n](std::uint32_t side, std::uint32_t i) { return side * n + i; };
    auto pt = [&](std::uint32_t idx) {
        return Vec3{m.xyz[idx * 3], m.xyz[idx * 3 + 1], m.xyz[idx * 3 + 2]};
    };
    auto tri = [&](std::uint32_t i0, std::uint32_t i1, std::uint32_t i2) {
        const Vec3 p0 = pt(i0), p1 = pt(i1), p2 = pt(i2);
        const Vec3 normal = cross(p1 - p0, p2 - p0);
        const Vec3 centroid = (p0 + p1 + p2) / 3.f;
        if (dot(normal, centroid - interior) >= 0.f) m.triangles.insert(m.triangles.end(), {i0, i1, i2});
        else m.triangles.insert(m.triangles.end(), {i0, i2, i1});
    };
    // End caps (fan from vertex 0)
    for (std::uint32_t side = 0; side < 2; ++side) {
        for (std::uint32_t i = 1; i + 1 < n; ++i) tri(vtx(side, 0), vtx(side, i), vtx(side, i + 1));
    }
    // Side quads around the perimeter
    for (std::uint32_t i = 0; i < n; ++i) {
        const std::uint32_t j = (i + 1) % n;
        tri(vtx(0, i), vtx(0, j), vtx(1, j));
        tri(vtx(0, i), vtx(1, j), vtx(1, i));
    }
    return m;
}

inline bool addSlabFallback(IPhysicsWorld& world, BodyId body, const TerrainPatch& p) {
    const float halfL = p.lengthM * 0.5f;
    const float halfP = std::clamp(p.plateauLengthM * 0.5f, 0.f, std::max(0.f, halfL - 1e-3f));
    const float run = std::max(1e-3f, halfL - halfP);
    const float angle = std::atan2(p.ridgeHeightM, run);
    const float slabLen = run / std::cos(angle);
    const float thickness = 0.08f;
    const Quat patchYaw = Quat::fromYaw(p.yawRad);

    for (const float side : {-1.f, 1.f}) {
        const Quat tilt = Quat::fromAxisAngle({0.f, 1.f, 0.f}, side * angle);
        const Vec3 localSurface{side * (halfP + run * 0.5f), 0.f, p.ridgeHeightM * 0.5f};
        const Vec3 localCenter = localSurface - tilt.rotate({0.f, 0.f, thickness * 0.5f});
        ShapeDesc slab;
        slab.geometry = BoxShape{{slabLen * 0.5f, p.widthM * 0.5f, thickness * 0.5f}};
        slab.local = {p.centerM + patchYaw.rotate(localCenter), (patchYaw * tilt).normalized()};
        slab.material = materials::kFieldStructure;
        slab.category = layer::Field;
        if (!world.addShape(body, slab).valid()) return false;
    }
    if (halfP > 1e-4f) {
        ShapeDesc top;
        top.geometry = BoxShape{{halfP, p.widthM * 0.5f, thickness * 0.5f}};
        top.local = {p.centerM + patchYaw.rotate({0.f, 0.f, p.ridgeHeightM - thickness * 0.5f}), patchYaw};
        top.material = materials::kFieldStructure;
        top.category = layer::Field;
        if (!world.addShape(body, top).valid()) return false;
    }
    return true;
}

}  // namespace terrain_patch_detail

// Spawns a single static `layer::Field` body holding every configured TerrainPatch collider.
// Returns an invalid BodyId (ok) when `patches` is empty.
inline Result<BodyId> addTerrainPatchesToWorld(IPhysicsWorld& world, std::span<const TerrainPatch> patches) {
    if (patches.empty()) return BodyId{};
    BodyDesc bd;
    bd.type = BodyType::Static;
    const BodyId body = world.createBody(bd);
    if (!body.valid()) return makeError(ErrorCode::Internal, "physics world refused the static terrain patch body");

    for (const TerrainPatch& p : patches) {
        const terrain_patch_detail::PrismMesh mesh = terrain_patch_detail::buildPatchPrism(p);
        ShapeDesc sd;
        sd.geometry = MeshShape{mesh.xyz.data(), mesh.xyz.size() / 3, mesh.triangles.data(), mesh.triangles.size() / 3};
        sd.local = Pose3{p.centerM, Quat::fromYaw(p.yawRad)};
        sd.material = materials::kFieldStructure;
        sd.category = layer::Field;
        if (world.addShape(body, sd).valid()) continue;
        if (!terrain_patch_detail::addSlabFallback(world, body, p)) {
            world.destroyBody(body);
            return makeError(ErrorCode::Internal, "physics world refused terrain patch '" + p.name + "'");
        }
    }
    return body;
}

// Returns the minimum `frictionScale` of any patch whose oriented 2D footprint contains `worldPoint`, or 1.0f.
inline float terrainFrictionScaleAt(std::span<const TerrainPatch> patches, const Vec3& worldPoint) {
    float scale = 1.f;
    for (const TerrainPatch& p : patches) {
        if (p.frictionScale == 1.f) continue;
        const Vec3 local = Quat::fromYaw(-p.yawRad).rotate(worldPoint - p.centerM);
        if (std::fabs(local.x) <= p.lengthM * 0.5f && std::fabs(local.y) <= p.widthM * 0.5f) {
            scale = std::min(scale, p.frictionScale);
        }
    }
    return scale;
}

}  // namespace wpiemu::sdk
