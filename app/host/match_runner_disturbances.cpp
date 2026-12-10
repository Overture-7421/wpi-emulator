#include "host/match_runner_disturbances.h"

namespace wpiemu::app::host {

ChassisWrench evaluateDisturbances(std::span<const ChassisDisturbance> disturbances, double simRelS,
                                   const sdk::Quat& chassisRotation) {
    ChassisWrench net;
    for (const ChassisDisturbance& d : disturbances) {
        if (d.durationS <= 0.0) continue;
        if (simRelS < d.startS || simRelS >= d.startS + d.durationS) continue;
        if (d.robotRelative) {
            net.forceWorldN += chassisRotation.rotate(d.forceN);
            net.torqueWorldNm += chassisRotation.rotate(d.torqueNm);
        } else {
            net.forceWorldN += d.forceN;
            net.torqueWorldNm += d.torqueNm;
        }
    }
    return net;
}

}  // namespace wpiemu::app::host
