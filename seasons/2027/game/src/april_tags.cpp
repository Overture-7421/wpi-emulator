#include "wpiemu/plugins/game_2027/april_tags.h"

#include "wpiemu/plugins/game_2027/field_dimensions.h"
#include "wpiemu/sdk/core/math.h"

namespace wpiemu::plugins::game_2027 {

// Manual Table 5-2 + CAD (transformed to WPILib field frame: Blue wall at X = 0, Red wall at X = 16.54 m).
// Each tag's local +X is its outward normal facing into the field.
sdk::AprilTagLayout game2027AprilTagLayout() {
    namespace d = dim;
    using sdk::AprilTag;
    using sdk::Pose3;
    using sdk::Quat;

    sdk::AprilTagLayout layout;
    layout.fieldLengthM = d::kFieldLengthM;
    layout.fieldWidthM = d::kFieldWidthM;

    auto add = [&](int id, float x, float y, float z, float yawRad) {
        AprilTag tag;
        tag.id = id;
        tag.pose = Pose3{{x, y, z}, Quat::fromYaw(yawRad)};
        tag.sizeM = sdk::kFrcAprilTagSizeM;
        layout.tags.push_back(tag);
    };

    const float pi = sdk::kPiF;
    const float halfPi = sdk::kPiF * 0.5f;
    // Stand each tag's face plane 10 mm proud of its mounting surface along its outward normal
    // (exceeds the 8 mm backing panel + gap thickness rendered by TagRig, preventing occlusion and z-fighting).
    const float mountOffsetM = 0.010f;

    // Red Alliance Wall (X = kFieldLengthM, facing -X => yaw = pi)
    add(1, d::kFieldLengthM - mountOffsetM, d::kHighTargetY2M, d::kTagHighTargetZM, pi);       // Red Overhead High Target (S)
    add(2, d::kFieldLengthM - mountOffsetM, d::kHighTargetY1M, d::kTagHighTargetZM, pi);       // Red Overhead High Target (N)
    add(3, d::kFieldLengthM - mountOffsetM, d::kLowTargetY2M, d::kTagLowTargetZM, pi);         // Red Corner Low Target (S)
    add(4, d::kFieldLengthM - mountOffsetM, d::kLowTargetY1M, d::kTagLowTargetZM, pi);         // Red Corner Low Target (N)
    add(15, d::kFieldLengthM - mountOffsetM, d::kHalfWidthM, d::kTagDriverStationZM, pi);      // Red Driver Station 2 Header

    // Blue Alliance Wall (X = 0, facing +X => yaw = 0)
    add(9, mountOffsetM, d::kHighTargetY1M, d::kTagHighTargetZM, 0.f);                         // Blue Overhead High Target (N)
    add(10, mountOffsetM, d::kHighTargetY2M, d::kTagHighTargetZM, 0.f);                        // Blue Overhead High Target (S)
    add(11, mountOffsetM, d::kLowTargetY1M, d::kTagLowTargetZM, 0.f);                          // Blue Corner Low Target (N)
    add(12, mountOffsetM, d::kLowTargetY2M, d::kTagLowTargetZM, 0.f);                          // Blue Corner Low Target (S)
    add(16, mountOffsetM, d::kHalfWidthM, d::kTagDriverStationZM, 0.f);                        // Blue Driver Station 2 Header

    // Vaults (guardrail-mounted facing into field)
    add(5, d::kFieldLengthM - d::kBlueVaultCenterXM, d::kFieldWidthM - mountOffsetM, d::kTagVaultZM, -halfPi);  // Red Vault (Y = W, facing -Y)
    add(13, d::kBlueVaultCenterXM, mountOffsetM, d::kTagVaultZM, halfPi);                                       // Blue Vault (Y = 0, facing +Y)

    // Crow's Nests (corridor-facing)
    add(6, d::kHalfLengthM, d::kRedCrowsNestCenterYM + d::kCrowsNestWidthYM * 0.5f + mountOffsetM, d::kTagCrowsNestZM, halfPi);   // Red Crow's Nest
    add(14, d::kHalfLengthM, d::kBlueCrowsNestCenterYM - d::kCrowsNestWidthYM * 0.5f - mountOffsetM, d::kTagCrowsNestZM, -halfPi); // Blue Crow's Nest

    // Plank Enclosure (East/West faces facing toward respective alliance walls)
    add(7, d::kEnclosureMaxXM + mountOffsetM, d::kHalfWidthM, d::kTagPlankEnclosureZM, 0.f);    // Facing Red (+X)
    add(8, d::kEnclosureMinXM - mountOffsetM, d::kHalfWidthM, d::kTagPlankEnclosureZM, pi);     // Facing Blue (-X)

    return layout;
}

}  // namespace wpiemu::plugins::game_2027
