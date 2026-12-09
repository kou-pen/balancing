#include "balancing/device/F446Watchdog.hpp"
#include "stm32f4xx_hal.h"
#ifdef BALANCING_BENCH_BUILD
#include "balancing/bench/MotorBench.hpp"
#else
#include "balancing/app/F446RuntimeConfig.hpp"
#endif

namespace balancing {
namespace {
#ifdef BALANCING_BENCH_BUILD
constexpr F446WatchdogConfig boardConfig{}; // Benchは通常FW設定から独立
#endif
F446WatchdogSummary status{};
IWDG_HandleTypeDef handle{};
bool decided=false;

std::optional<std::uint32_t> iwdgPrescaler(std::uint16_t prescaler) noexcept
{
#ifdef IWDG_PRESCALER_4
    switch (prescaler) {
    case 4u: return IWDG_PRESCALER_4;
    case 8u: return IWDG_PRESCALER_8;
    case 16u: return IWDG_PRESCALER_16;
    case 32u: return IWDG_PRESCALER_32;
    case 64u: return IWDG_PRESCALER_64;
    case 128u: return IWDG_PRESCALER_128;
    case 256u: return IWDG_PRESCALER_256;
    default: return std::nullopt;
    }
#else
    switch (prescaler) {
    case 4u: return 0u;
    case 8u: return 1u;
    case 16u: return 2u;
    case 32u: return IWDG_PRESCALER_32;
    case 64u: return 4u;
    case 128u: return 5u;
    case 256u: return 6u;
    default: return std::nullopt;
    }
#endif
}

bool refresh(void*) noexcept
{
    // IWDGは開始後に停止できない。HAL異常を一度検出したら以後は更新せず、
    // リセットを妨げない。状態機械のFAULTとは別のハードウェア異常。
    if (status.state!=BF446_WATCHDOG_STARTED || status.refreshFailed) return false;
    if (HAL_IWDG_Refresh(&handle)!=HAL_OK) {
        status.refreshFailed=true;
        return false;
    }
    return true;
}
}

BF446WatchdogStartResult startF446Watchdog(const F446WatchdogConfig& cfg) noexcept
{
    // 初回判断がDisabledでも同じ起動で設定変更しない。
    // HAL_Initは開始キーを先に発行するため失敗後の再試行は特に禁止する。
    if (decided) return BF446_WATCHDOG_FAILED;
    decided=true;
    status.hardwareMode=(FLASH->OPTCR&FLASH_OPTCR_WDG_SW)==0u;
    status.debugFrozen=(DBGMCU->APB1FZ&DBGMCU_APB1_FZ_DBG_IWDG_STOP)!=0u;
    if (!status.captured || status.hardwareMode) {
        // ハードウェア自動起動設定は無効化できない。option byteは変更しない。
        return status.state=BF446_WATCHDOG_FAILED;
    }
    if (!cfg.enabled) return status.state=BF446_WATCHDOG_DISABLED;
    const auto prescaler=iwdgPrescaler(cfg.prescaler);
#if defined(NDEBUG)
    if (!cfg.verified || status.debugFrozen || !prescaler || !cfg.reload || cfg.reload>0x0fffu)
        return status.state=BF446_WATCHDOG_FAILED;
#else
    if (!cfg.verified || !prescaler || !cfg.reload || cfg.reload>0x0fffu)
        return status.state=BF446_WATCHDOG_FAILED;
#endif

    // IWDG起動前に更新先を一意に確定。起動失敗時も結合を戻さない。
    const WatchdogConfig refreshConfig{nullptr,refresh,true};
#ifdef BALANCING_BENCH_BUILD
    if (!bindBenchWatchdog(refreshConfig)) return status.state=BF446_WATCHDOG_FAILED;
#else
    if (!bindApplicationWatchdog(refreshConfig)) return status.state=BF446_WATCHDOG_FAILED;
#endif
    // 保存済みの原因だけ消去し、次回のリセット原因を区別できるようにする。
    // 無効時・設定拒否時にはRCC CSRを変更しない。
    __HAL_RCC_CLEAR_RESET_FLAGS();
    handle.Instance=IWDG;
    handle.Init.Prescaler=*prescaler;
    handle.Init.Reload=cfg.reload;
    status.attempted=true;
    const auto result=HAL_IWDG_Init(&handle);
    status.initResult=static_cast<std::uint32_t>(result);
    // Initは内部で初回reloadする。以後のreloadは完了証跡からだけ。
    // Init失敗時もIWDGがすでに動作中の可能性があるためmainは停止する。
    return status.state=result==HAL_OK?BF446_WATCHDOG_STARTED:BF446_WATCHDOG_FAILED;
}

F446WatchdogSummary f446WatchdogSummary() noexcept { return status; }
}

extern "C" void balancing_f446_watchdog_capture_reset_flags(void)
{
    using namespace balancing;
    if (status.captured) return;
    // CSR全体を保存。IWDGRSTFだけで唯一の原因と断定しない。
    status.rawResetFlags=RCC->CSR;
    status.captured=true;
}
extern "C" BF446WatchdogStartResult balancing_f446_watchdog_start(void)
{
#ifdef BALANCING_BENCH_BUILD
    return balancing::startF446Watchdog(balancing::boardConfig);
#else
    return balancing::startF446Watchdog(balancing::productionRuntimeConfig.watchdog);
#endif
}
