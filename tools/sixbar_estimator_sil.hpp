#pragma once
#include "balancing/control/estimator/LegKinematics.hpp"

// ホスト専用。候補幾何を既存の推定器のLegEstimate契約へ変換する。
// 機構入力角/速度[rad,rad/s]を受け、失敗時はゼロ。校正や安全認定はしない。
namespace sixbar_estimator_sil {
balancing::LegSolveError forward(const balancing::LegJointState& joint,
                                  balancing::LegEstimate& out) noexcept;
}
