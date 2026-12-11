#pragma once
#include "sixbar_bench.hpp"
#include <cstdint>

namespace sixbar_bench {
// 固定脚長モデルの未認定係数。順序はK11..K16,K21..K26,theta_eq。
// 呼出し側は左右の同一周期の実脚長[m]を渡す。非有限/非正値は拒否。
// 範囲外は端点評価するが、clampedで区別する。実機設定への変換はしない。
struct Scheduled {
    float value[13]{};
    bool clamped{};
};
bool schedule(float left_m,float right_m,Scheduled& out) noexcept;

// ガスばねの仮定曲線。穴中心基準[m]、伸長側基準反力[N]。
// 装着なしならゼロを返す。装着時のストローク外・不正値はfalse。
// 補助トルクは機構入力軸の符号。指令から差し引く側で用いる候補。
struct Spring {
    bool installed{};
    float force_n{},max_length_m{},stroke_m{},progression{};
};
struct SpringAssist {
    float length_m{},force_n{},support_n{},joint1_nm{},joint2_nm{};
};
bool springAssist(const Pose& pose,const Spring& spring,SpringAssist& out) noexcept;

// 実機DWTが初期化され進行していることを呼出し側が確認する。
// 同一入力を反復評価し、出力をvolatile sinkに反映する。IRQは止めない。
// 差分は32bit周回を許容（1回の測定は1周未満）。実機未計測。
struct CycleStats {std::uint32_t minimum{},maximum{},total{},count{};};
#if defined(__arm__) || defined(__thumb__)
bool measureCycles(bool lut,bool foot,CycleStats& out) noexcept;
#endif
}
