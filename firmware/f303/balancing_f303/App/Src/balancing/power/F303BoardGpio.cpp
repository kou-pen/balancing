#include "balancing/power/F303BoardGpio.hpp"
#include "balancing/power/F303IrqGuard.hpp"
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
    // 同一ポートの両ENを1回のBRR書込みでLow要求する。
    // GPIOレベルとMOSFETの実際の遮断は別である。
    GPIOB->BRR = enables;
}

void F303BoardGpio::captureFalling(std::uint16_t pins) noexcept {
    const auto event = static_cast<std::uint16_t>(pins & safety);
    if (!event) return;
    PrimaskGuard guard;
    // falling IRQなので、すでにHighへ復帰した短いパルスも保存する。
    falling_ = static_cast<std::uint16_t>(falling_ | event);
    forceOff();
}

F303GpioInputs F303BoardGpio::takeInputs() noexcept {
    // 一つのIDRから全入力を採取し、保留中のEXTIも見落とさない。
    // PRはHAL ISRに消費させる。falling_の消費はPriority 0 EXTIと排他する。
    std::uint32_t levels{};
    std::uint32_t events{};
    {
        PrimaskGuard guard;
        levels = GPIOB->IDR;
        events = falling_ | (EXTI->PR & safety);
        falling_ = 0;
    }
    return {(levels & ESTOP_OK_Pin) != 0u && (events & ESTOP_OK_Pin) == 0u,
            (levels & faults) != faults || (events & faults) != 0u,
            (levels & BRAKE_ACTIVE_Pin) != 0u,
            static_cast<std::uint16_t>((events | ~levels) & safety)};
}

bool F303BoardGpio::healthyExceptEstop(bool& estopActive) const noexcept {
    PrimaskGuard guard;
    const std::uint32_t levels = GPIOB->IDR;
    const std::uint32_t events = falling_ | (EXTI->PR & safety);
    estopActive = (levels & ESTOP_OK_Pin) == 0u || (events & ESTOP_OK_Pin) != 0u;
    return (GPIOB->MODER & modeMask) == outputMode &&
           (levels & faults) == faults && (events & faults) == 0u;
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
    BasepriGuard busGuard;
    const auto requested = static_cast<std::uint32_t>(
        (output.prechargeOn ? MCU_PRECHARGE_EN_Pin : 0u) |
        (output.mainOn ? MCU_MAIN_EN_Pin : 0u));
    const auto modeOk = [] { return (GPIOB->MODER & modeMask) == outputMode; };
    const auto activeOk = [&] {
        return activeOutputsVerified_ && allowed && allowed(context);
    };
    // OFFは停止・未検証中でも適用する。ONだけ追加許可とラッチの確認が必要。
    bool ok = output.accepted && modeOk() && (!requested || activeOk());
    if (ok && requested) {
        {
            // Priority 0 EXTIとの競合を防ぐ極小区間のみPRIMASKを閉じる。
            PrimaskGuard gpioGuard;
            if (safetyClear()) {
                // BSRRで両ENのset/resetを一回のレジスタ書込みにまとめる。
                GPIOB->BSRR = requested | ((static_cast<std::uint32_t>(enables) & ~requested) << 16u);
                ok = safetyClear() && (GPIOB->ODR & enables) == requested;
            } else {
                ok = false;
            }
            if (!ok) forceOff();
        }
        // 書込み前後で到着したCAN停止・周期欠落を見逃さない。
        if (ok && !activeOk()) {
            ok = false;
            forceOff();
        }
    } else {
        forceOff();
    }
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin,
                      ok && output.ledOn ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return ok;
}
} // namespace balancing::power
