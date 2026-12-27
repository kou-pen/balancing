#pragma once
#include "stm32f3xx_hal.h"
#include "balancing/power/BoardIO.hpp"

namespace balancing::power {

/** @brief V3回路の安全入力。短いLowパルスも次周期に渡す。
 * @spec{BOARD-F303-001}
 */
struct F303GpioInputs {
    bool estopOk{};
    bool hardwareFault{true};
    bool brakeActive{};
    std::uint16_t unsafePins{}; ///< Lowまたは立下りを観測した安全入力の生pin mask(診断用)
};

/** @brief V3 GPIO入力と出力適用。既定はON禁止、物理導通は確認しない。
 * @warning 発注版との差分・実装状態と物理遮断は実機確認が必要。
 * @spec{BOARD-F303-001}
 */
class F303BoardGpio {
public:
    /** @brief 起動固定の出力許可。既定はfalse、実機検証後のみtrue。
     * @spec{BOARD-F303-001}
     */
    explicit F303BoardGpio(bool activeOutputsVerified = false) noexcept
        : activeOutputsVerified_(activeOutputsVerified) {}

    /** @brief 起動時だけ出力設定を確定。起動前に捕捉した停止イベントは保持。
     * @pre 周辺開始前、IRQ排他中、実行中に変更しない。
     * @spec{BOARD-F303-001}
     */
    void configureOutputs(bool verified) noexcept { activeOutputsVerified_=verified; }

    /** @brief GPIO以外の周期・通信停止の最終確認。IRQ排他内で短時間に評価。
     * @spec{BOARD-F303-001}
     */
    using CommitAllowed = bool (*)(void*) noexcept;

    /** @brief EXTI falling edgeから安全入力のイベントを保存し両ENをLowにする。
     * @param pins HALのEXTI pin mask。安全入力以外は無視する。
     * @warning ON/状態遷移をISRで行わない。
     * @spec{BOARD-F303-001}
     */
    void captureFalling(std::uint16_t pins) noexcept;

    /** @brief 現在入力と未消費のfalling edgeを一度取得する。
     * @warning 呼出側がIRQを排他する。保留中EXTIは読み取るが消去しない。
     * @spec{BOARD-F303-001}
     */
    F303GpioInputs takeInputs() noexcept;

    /** @brief 出力モードが正常でTPS異常がないかを消費せず確認し、非常停止の有無を返す。
     * @pre IRQ排他中。
     * @spec{BOARD-F303-001}
     */
    bool healthyExceptEstop(bool& estopActive) const noexcept;

    /** @brief GPIO要求を一回のBSRR書込みで適用し、前後の安全入力を再確認。
     * @param output BoardIOが生成した論理要求。
     * @param allowed 周期・通信の追加確認。能動要求では必須。
     * @param context 追加確認関数へ渡す呼出側の文脈。
     * @return 適用成功。拒否時は両ENをLow要求する。
     * @warning ODRの確認は物理MOSFETの導通/遮断確認ではない。
     * @spec{BOARD-F303-001}
     */
    bool apply(const BoardOutput& output, CommitAllowed allowed = nullptr,
               void* context = nullptr) noexcept;

    /** @brief 適用後の出力ラッチと能動出力時の安全入力を確認する。
     * @param output 適用が成功した当該周期の要求。
     * @return モード・ODRと必要な安全条件が一致すればtrue。
     * @pre IRQ排他中。OFFの一致は物理電源の遮断証明ではない。
     * @spec{BOARD-F303-001}
     */
    bool matchesApplied(const BoardOutput& output) const noexcept;

    /** @brief 両ENを同時にLow要求する。ISRでも使用可能、ONは行わない。
     * @pre GPIOBクロック有効。状態遷移はApplicationで処理する。
     * @spec{BOARD-F303-001}
     */
    static void forceOff() noexcept;

private:
    bool safetyClear() const noexcept;
    bool activeOutputsVerified_;
    volatile std::uint16_t falling_{};
};
} // namespace balancing::power
