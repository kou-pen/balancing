#include "balancing/power/F303BoardGpio.hpp"
#include "main.h"

namespace balancing::power {
namespace {
// 回路 V3: U7 AND入力のPB5/PB6はHighで要求、R45/R46は10k pulldown。
// PB3/PB4はTPSのopen-drain fault、PB7は閉ループでHigh。
constexpr std::uint16_t faults = TPS_FLT_T_N_Pin | TPS_FLT_I_N_Pin;
constexpr std::uint16_t safety = faults | ESTOP_OK_Pin;
constexpr std::uint16_t enables = MCU_PRECHARGE_EN_Pin | MCU_MAIN_EN_Pin;
constexpr std::uint32_t modeMask = (3u << (5u*2u)) | (3u << (6u*2u));
constexpr std::uint32_t outputMode = (1u << (5u*2u)) | (1u << (6u*2u));
static_assert(enables == (GPIO_PIN_5 | GPIO_PIN_6), "V3 EN pin mapping");
}

void F303BoardGpio::forceOff() noexcept {
    // 同一ポートの両ENを一つのHAL reset書込みで落とす。
    // GPIOレベルとMOSFETの実際の遮断は別である。
    HAL_GPIO_WritePin(GPIOB, enables, GPIO_PIN_RESET);
}

void F303BoardGpio::captureFalling(std::uint16_t pins) noexcept {
    const auto event = static_cast<std::uint16_t>(pins & safety);
    if (!event) return;
    const auto saved = __get_PRIMASK();
    __disable_irq();
    // falling IRQなので、すでにHighへ復帰した短いパルスも保存する。
    falling_ = static_cast<std::uint16_t>(falling_ | event);
    forceOff();
    __set_PRIMASK(saved);
}

F303GpioInputs F303BoardGpio::takeInputs() noexcept {
    // 一つのIDRから全入力を採取し、保留中のEXTIも見落とさない。
    // PRはHAL ISRに消費させる。重複報告は許すが停止の消失は許さない。
    const auto levels = GPIOB->IDR;
    const auto events = falling_ | (EXTI->PR & safety);
    falling_ = 0;
    return {(levels & ESTOP_OK_Pin) != 0u && (events & ESTOP_OK_Pin) == 0u,
            (levels & faults) != faults || (events & faults) != 0u,
            (levels & BRAKE_ACTIVE_Pin) != 0u};
}

bool F303BoardGpio::safetyClear() const noexcept {
    // IRQ禁止は外部信号を止めない。立下りの保留も含めて再確認する。
    return (GPIOB->IDR & safety) == safety && !falling_ &&
           (EXTI->PR & safety) == 0u;
}

bool F303BoardGpio::matchesApplied(const BoardOutput& output) const noexcept {
    const auto requested = static_cast<std::uint32_t>(
        (output.prechargeOn ? MCU_PRECHARGE_EN_Pin : 0u) |
        (output.mainOn ? MCU_MAIN_EN_Pin : 0u));
    // 正常なFAULT/OFF保持を報告・更新できるよう、OFFでは停止解除を要求しない。
    return output.accepted && (GPIOB->MODER & modeMask) == outputMode &&
           (GPIOB->ODR & enables) == requested &&
           (!requested || (activeOutputsVerified_ && safetyClear()));
}

bool F303BoardGpio::apply(const BoardOutput& output, CommitAllowed allowed,
                         void* context) noexcept {
    const auto saved = __get_PRIMASK();
    __disable_irq();
    const auto requested = static_cast<std::uint32_t>(
        (output.prechargeOn ? MCU_PRECHARGE_EN_Pin : 0u) |
        (output.mainOn ? MCU_MAIN_EN_Pin : 0u));
    const auto modeOk = [] { return (GPIOB->MODER & modeMask) == outputMode; };
    const auto activeOk = [&] {
        return activeOutputsVerified_ && allowed && allowed(context) && safetyClear();
    };
    // OFFは停止・未検証中でも適用する。ONだけ追加許可とラッチの確認が必要。
    bool ok = output.accepted && modeOk() && (!requested || activeOk());
    if (ok && requested) {
        // BSRRで両ENのset/resetを一回のレジスタ書込みにまとめる。
        // 個別HAL書込みで一時的に意図しない出力組を作らない。
        GPIOB->BSRR = requested | ((static_cast<std::uint32_t>(enables) & ~requested) << 16u);
        // 書込み中に到着した停止・周期欠落を見逃さない。
        ok = activeOk() && modeOk() && (GPIOB->ODR & enables) == requested;
    } else {
        forceOff();
        ok = ok && (GPIOB->ODR & enables) == 0u;
    }
    if (!ok) forceOff();
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin,
                      ok && output.ledOn ? GPIO_PIN_SET : GPIO_PIN_RESET);
    __set_PRIMASK(saved);
    return ok;
}
} // namespace balancing::power
