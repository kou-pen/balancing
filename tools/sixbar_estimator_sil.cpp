#include "sixbar_estimator_sil.hpp"
#include "sixbar_bench.hpp"
#include <cmath>
#if defined(__arm__) || defined(__thumb__)
#error sixbar estimator SIL must not be linked into ARM firmware
#endif

namespace sixbar_estimator_sil {
balancing::LegSolveError forward(const balancing::LegJointState& joint,
                                  balancing::LegEstimate& out) noexcept {
    using balancing::LegSolveError;
    out={};
    if(!std::isfinite(joint.velocityRadS[0])||!std::isfinite(joint.velocityRadS[1]))
        return LegSolveError::InvalidCalibration;
    sixbar_bench::Pose p{};
    // 候補分岐外では旧幾何へのfallbackをせず、推定器に失敗を返す。
    if(!sixbar_bench::lookup(joint.angleRad[0],joint.angleRad[1],true,p))
        return LegSolveError::Unreachable;
    const float dl=p.dlength_dq1*joint.velocityRadS[0]+p.dlength_dq2*joint.velocityRadS[1];
    const float dt=p.dtheta_dq1*joint.velocityRadS[0]+p.dtheta_dq2*joint.velocityRadS[1];
    if(!std::isfinite(dl)||!std::isfinite(dt))return LegSolveError::InvalidCalibration;
    out={p.length_m,p.theta_rad,dl,dt,{p.dlength_dq1,p.dlength_dq2},
         {p.dtheta_dq1,p.dtheta_dq2},p.foot_x_m,p.foot_y_m};
    return LegSolveError::None;
}
}
