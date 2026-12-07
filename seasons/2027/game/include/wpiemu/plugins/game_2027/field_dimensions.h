#pragma once

// STORMY SEAS (game_2027) field dimensions in SI (metres) and WPILib NWU field frame:
// Blue alliance wall at X = 0, Red alliance wall at X = kFieldLengthM, Y = 0..kFieldWidthM.
// Provenance tags:
//   CAD    = extracted from Part Studio 1.glb via tools/extract_geometry.py (fx = 8.27 - cx, fy = 4.00 - cy)
//   MANUAL = STORMY SEAS Official Game Manual (Kickoff)
//   ASSUMED = engineering default where manual/CAD do not specify

#include <cmath>

namespace wpiemu::plugins::game_2027::dim {

// Field perimeter [MANUAL 5.2, CAD]
inline constexpr float kFieldLengthM = 16.54f;
inline constexpr float kFieldWidthM = 8.00f;
inline constexpr float kHalfLengthM = kFieldLengthM * 0.5f;  // 8.27 m
inline constexpr float kHalfWidthM = kFieldWidthM * 0.5f;    // 4.00 m

inline constexpr float kWallThicknessM = 0.10f;              // [CAD]
inline constexpr float kAllianceWallHeightM = 1.981f;        // 78 in [MANUAL 5.2, CAD]
inline constexpr float kGuardrailHeightM = 0.508f;           // 20 in [MANUAL 5.2, CAD]
inline constexpr float kGuardrailThicknessM = 0.05f;         // [CAD]

// Starting lines [MANUAL 5.3, CAD]
inline constexpr float kStartLineOffsetM = 2.44f;            // 8 ft [MANUAL 5.3, CAD]
inline constexpr float kBlueStartLineXM = kStartLineOffsetM;
inline constexpr float kRedStartLineXM = kFieldLengthM - kStartLineOffsetM;

// Targets & return chutes (Blue wall X = 0, mirrored to Red wall X = kFieldLengthM) [CAD]
inline constexpr float kLowTargetY1M = 0.628f;
inline constexpr float kLowTargetY2M = 7.372f;
inline constexpr float kLowTargetWidthM = 0.792f;
inline constexpr float kLowTargetMinZM = 0.991f;
inline constexpr float kLowTargetMaxZM = 1.448f;
inline constexpr float kLowTargetCenterZM = 0.5f * (kLowTargetMinZM + kLowTargetMaxZM);

inline constexpr float kHighTargetY1M = 2.327f;
inline constexpr float kHighTargetY2M = 5.673f;
inline constexpr float kHighTargetWidthM = 0.731f;
inline constexpr float kHighTargetMinZM = 2.083f;
inline constexpr float kHighTargetMaxZM = 2.540f;
inline constexpr float kHighTargetCenterZM = 0.5f * (kHighTargetMinZM + kHighTargetMaxZM);

inline constexpr float kReturnChuteDepthM = 0.732f;          // [CAD]
inline constexpr float kReturnChuteWidthM = 0.732f;          // [CAD]
inline constexpr float kReturnChuteHeightM = 0.356f;         // [CAD]

// Vaults (external bins outside side guardrails) [CAD]
// Blue Vault sits outside Y = 0 guardrail on Blue half; Red Vault outside Y = 8.00 on Red half.
inline constexpr float kBlueVaultMinXM = 2.479f;
inline constexpr float kBlueVaultMaxXM = 4.460f;
inline constexpr float kBlueVaultCenterXM = 0.5f * (kBlueVaultMinXM + kBlueVaultMaxXM);
inline constexpr float kBlueVaultCenterYM = -0.508f;
inline constexpr float kVaultLengthM = 1.981f;
inline constexpr float kVaultDepthM = 0.915f;
inline constexpr float kVaultHeightM = 1.880f;

// External sensor-triggered Boulder containers [CAD, USER]
// Container 0 (Red half, Y < 0): X in [10.556, 12.080]
// Container 1 (Blue half, Y > 8): X in [4.460, 5.984]
inline constexpr float kContainerLengthM = 1.524f;
inline constexpr float kContainerDepthM = 0.915f;
inline constexpr float kContainerHeightM = 0.457f;
inline constexpr float kContainer0CenterXM = 11.318f;        // Red half, low-Y side
inline constexpr float kContainer1CenterXM = 5.222f;         // Blue half, high-Y side
inline constexpr float kContainerPadDepthM = 0.50f;          // [USER] 1.52 m x 0.50 m carpet pad

// Crow's Nests (in opposing corridor) [CAD]
inline constexpr float kCrowsNestLengthXM = 1.220f;
inline constexpr float kCrowsNestWidthYM = 0.863f;
inline constexpr float kCrowsNestHeightM = 2.134f;
inline constexpr float kBlueCrowsNestCenterYM = 1.740f;      // in Red corridor
inline constexpr float kRedCrowsNestCenterYM = 6.260f;       // in Blue corridor

// Plank enclosure (central 16 ft x 12 ft) [MANUAL 5.3, CAD]
inline constexpr float kEnclosureMinXM = 5.832f;
inline constexpr float kEnclosureMaxXM = 10.708f;
inline constexpr float kEnclosureMinYM = 2.171f;
inline constexpr float kEnclosureMaxYM = 5.829f;
inline constexpr float kEnclosureBarHeightM = 0.152f;        // 6 in [CAD]
inline constexpr float kEnclosureBarWidthM = 0.152f;         // 6 in [CAD]
inline constexpr float kEnclosureRampRunM = 0.36f;           // [ASSUMED] drivable chamfered ramp run

// THE PLANK [MANUAL 5.5, CAD]
inline constexpr float kPlankLengthXM = 3.658f;              // 12 ft [MANUAL 5.5, CAD]
inline constexpr float kPlankWidthYM = 1.372f;               // 4.5 ft [MANUAL 5.5, CAD]
inline constexpr float kPlankThicknessM = 0.107f;            // [CAD]
inline constexpr float kPlankPivotZM = 0.655f;               // underside center [CAD]
inline constexpr float kPlankCenterZM = 0.7085f;             // deck center at level [CAD]
inline constexpr float kFulcrumLengthXM = 0.610f;            // [CAD]
inline constexpr float kFulcrumWidthYM = 1.574f;             // [CAD]
inline constexpr float kFulcrumHeightM = 0.610f;             // [CAD]
inline constexpr float kPlankMaxTiltRad = 0.368f;            // asin(0.655 / 1.829) ~= 21.1 deg [CAD, USER]

// Scoring elements [MANUAL Table 5-1, ASSUMED physical properties]
inline constexpr float kBoulderRadiusM = 0.1397f;            // 11 in diameter [MANUAL]
inline constexpr float kBoulderMassKg = 0.45f;               // [ASSUMED]
inline constexpr float kGoldDoubloonSizeM = 0.381f;          // 15 in cube [MANUAL]
inline constexpr float kGoldDoubloonHalfM = kGoldDoubloonSizeM * 0.5f;
inline constexpr float kGoldDoubloonMassKg = 0.60f;          // [ASSUMED]
inline constexpr float kDiamondDoubloonSizeM = 0.178f;       // 7 in cube [MANUAL]
inline constexpr float kDiamondDoubloonHalfM = kDiamondDoubloonSizeM * 0.5f;
inline constexpr float kDiamondDoubloonMassKg = 0.25f;       // [ASSUMED]

// Diamond initial positions [CAD]
inline constexpr float kBlueDiamondYM = 2.806f;              // [CAD]
inline constexpr float kRedDiamondYM = 5.194f;               // [CAD]

// AprilTag heights [MANUAL Table 5-2]
inline constexpr float kTagHighTargetZM = 1.880f;            // 74 in
inline constexpr float kTagLowTargetZM = 0.813f;             // 32 in
inline constexpr float kTagVaultZM = 0.610f;                 // 24 in
inline constexpr float kTagCrowsNestZM = 1.118f;             // 44 in
inline constexpr float kTagPlankEnclosureZM = 0.457f;        // 18 in
inline constexpr float kTagDriverStationZM = 1.880f;         // 74 in

// Match timing [MANUAL 6.4, USER]
inline constexpr double kAutoDurationS = 20.0;
inline constexpr double kGapDurationS = 3.0;
inline constexpr double kTeleopDurationS = 100.0;
inline constexpr double kEndgameDurationS = 60.0;
inline constexpr double kTeleopTotalDurationS = kTeleopDurationS + kEndgameDurationS;  // 160.0 s

}  // namespace wpiemu::plugins::game_2027::dim
