#include "balancing/power/F303Watchdog.hpp"
#include "balancing/power/F303IrqGuard.hpp"

namespace balancing::power {
namespace {
bool prescaler(std::uint16_t divisor, std::uint32_t& value) noexcept {
    switch (divisor) {
    case 4: value=IWDG_PRESCALER_4; return true;
    case 8: value=IWDG_PRESCALER_8; return true;
    case 16: value=IWDG_PRESCALER_16; return true;
    case 32: value=IWDG_PRESCALER_32; return true;
    case 64: value=IWDG_PRESCALER_64; return true;
    case 128: value=IWDG_PRESCALER_128; return true;
    case 256: value=IWDG_PRESCALER_256; return true;
    default: return false;
    }
}
}

void F303Watchdog::captureResetFlags() noexcept {
    if (captured_) return;
    // 複数のsticky flagが成立し得る。PORだけを理由に自動投入しない。
    resetFlags_ = RCC->CSR;
    captured_ = true;
    // RMVFで履歴を消費し、次回のリセットへ今回の原因を持ち越さない。
    __HAL_RCC_CLEAR_RESET_FLAGS();
}

ResetCause F303Watchdog::resetCause(std::optional<std::uint32_t> batteryFlags) const noexcept {
    // V18PWRRSTFは実基板の電源投入でPORと同時に立つ（2026-12-27測定）。
    // POR必須と完全一致は維持し、許可パターンに含めた場合だけ正常扱いにする。
    constexpr std::uint32_t normal = RCC_CSR_PORRSTF | RCC_CSR_PINRSTF | RCC_CSR_V18PWRRSTF;
    constexpr std::uint32_t abnormal = RCC_CSR_OBLRSTF |
        RCC_CSR_SFTRSTF | RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF;
    // POR/PDRだけでバッテリー接続と電源降下を区別できるとは限らない。
    // 許可済みの実機パターンがない限り、電源投入意図を作らない。
    if (captured_ && batteryFlags && (*batteryFlags & RCC_CSR_PORRSTF) &&
        !(*batteryFlags & ~normal) && (resetFlags_ & (normal | abnormal)) == *batteryFlags)
        return ResetCause::BatteryConnection;
    return ResetCause::AbnormalOrUnknown;
}

F303WatchdogState F303Watchdog::start(const F303WatchdogConfig& config) noexcept {
    // HAL_Initは開始キーを先に発行する。失敗でも既に走っている可能性が
    // あるため同じ起動中に設定を変更・再試行しない。
    if (state_ != F303WatchdogState::Undecided) return F303WatchdogState::Failed;
    state_ = F303WatchdogState::Failed;
    if (!captured_ || (FLASH->OBR & FLASH_OBR_IWDG_SW) == 0u) return state_;
    if (!config.enabled) return state_=F303WatchdogState::Disabled;
    std::uint32_t value{};
    if (!config.verified || !prescaler(config.divider,value) ||
        !config.reload || config.reload > 0xfffu ||
#if defined(NDEBUG)
        (DBGMCU->APB1FZ & DBGMCU_APB1_FZ_DBG_IWDG_STOP) != 0u ||
#endif
        __get_PRIMASK() != 0u) return state_;

    // 保存済みの原因は維持する。ハードウェアのsticky flagsは捕捉時に消費済み。
    handle_.Instance = IWDG;
    handle_.Init.Prescaler = value;
    handle_.Init.Reload = config.reload;
    handle_.Init.Window = IWDG_WINDOW_DISABLE;
    if (HAL_IWDG_Init(&handle_) == HAL_OK) state_ = F303WatchdogState::Started;
    return state_;
}

bool F303Watchdog::refreshAfterCycle(const CycleResult& cycle, std::uint64_t nowUs,
                                     WatchdogCommitAllowed allowed, void* context) noexcept {
    if (state_ != F303WatchdogState::Started || !cycle.ran) return false;
    // 不完了の周期も消費する。同じ時刻の結果を書き換えて再利用しない。
    if (seenCycle_ && nowUs <= lastCycleUs_) return false;
    seenCycle_ = true;
    lastCycleUs_ = nowUs;
    if (!cycle.completed || !cycle.watchdogEligible || !allowed) return false;

    // 制御全体をIRQ禁止にせず、最終確認とreloadだけ不可分にする。
    // GPIO適用側の独立した即時遮断は引き続き必要。
    BasepriGuard guard;
    if (!allowed(context)) return false;
    // 状態ONを要求しない。正常完了したFAULT保持周期でも更新する。
    // STM32F3 HALのHAL_IWDG_Refresh()は常にHAL_OKを返すため失敗ラッチは設けない。
    (void)HAL_IWDG_Refresh(&handle_);
    return true;
}
} // namespace balancing::power
