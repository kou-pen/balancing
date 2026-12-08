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
};

/** @brief V3のGPIO入力とOFF専用出力。物理導通の確認やONは未実装。
 * @warning 発注版との差分・実装状態と物理遮断は実機確認が必要。
 * @spec{BOARD-F303-001}
 */
class F303BoardGpio {
public:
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

    /** @brief OFF要求のみ適用する。ON要求は必ず拒否して両ENをLowにする。
     * @return OFF出力ラッチとモードを確認でき、論理要求が受理された場合true。
     * @warning 物理MOSFET導通/遮断の確認ではない。
     * @spec{BOARD-F303-001}
     */
    bool applyOffOnly(const BoardOutput& output) noexcept;

private:
    volatile std::uint16_t falling_{};
    static void forceOff() noexcept;
};
} // namespace balancing::power
