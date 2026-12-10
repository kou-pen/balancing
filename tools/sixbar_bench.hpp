#pragma once
// オフライン検証専用。実機の関節校正・駆動許可には接続しない。
namespace sixbar_bench {
struct Pose {
    float length_m, theta_rad, foot_x_m, foot_y_m;
    float dlength_dq1, dlength_dq2, dtheta_dq1, dtheta_dq2;
};
// q1/q2: 下向き0、同一連続分岐、rad。候補範囲外/非有限値でfalse、出力ゼロ。
// foot=falseなら車輪XYは0のまま。通常のLQR/VMC用に余分な三角関数を省く。
bool standard(float q1, float q2, bool foot, Pose& out) noexcept;
bool lookup(float q1, float q2, bool foot, Pose& out) noexcept;
// 正規化済み±π rad。失敗時出力ゼロ。sin/cos共通の象限処理。
bool sincos_lookup(float angle, float& sine, float& cosine) noexcept;
}
