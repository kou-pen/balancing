#include "balancing/power/F303Watchdog.hpp"
#include <cstdlib>
#include <iostream>

using namespace balancing::power;
#define CHECK(x) do { if (!(x)) { std::cerr << "line " << __LINE__ << ": " << #x << '\n'; std::exit(1); } } while(false)
namespace {
RCC_TypeDef rcc;
FLASH_TypeDef flash;
DBGMCU_TypeDef debug;
IWDG_TypeDef iwdg;
std::uint32_t primask{};
unsigned initCalls{}, refreshCalls{}, guardCalls{};
bool initFail{}, refreshFail{}, guardAllowed{true};
IWDG_HandleTypeDef initCopy{};
void resetFixture() {
    rcc={}; flash.OBR=FLASH_OBR_IWDG_SW; debug={};
    primask=initCalls=refreshCalls=guardCalls=0;
    initFail=refreshFail=false; guardAllowed=true;
    initCopy={};
}
bool allow(void*) noexcept {
    CHECK(primask==1);
    ++guardCalls;
    return guardAllowed;
}
bool apply(void*,const BoardOutput& out) noexcept {
    // 模擬基板。電源端子を操作せず、FAULT時のOFF要求を確認する。
    CHECK(!out.prechargeOn && !out.mainOn);
    return true;
}
// 人工値。実機LSI・期限の確定を意味しない。
constexpr F303WatchdogConfig config{true,true,32,124};
}
RCC_TypeDef* RCC=&rcc;
FLASH_TypeDef* FLASH=&flash;
DBGMCU_TypeDef* DBGMCU=&debug;
IWDG_TypeDef* IWDG=&iwdg;
std::uint32_t __get_PRIMASK() { return primask; }
void __disable_irq() { primask=1; }
void __set_PRIMASK(std::uint32_t p) { primask=p; }
HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef* h) {
    CHECK(primask==0 && h->Instance==IWDG);
    ++initCalls; initCopy=*h;
    return initFail?HAL_ERROR:HAL_OK;
}
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef* h) {
    CHECK(primask==1 && h->Instance==IWDG);
    ++refreshCalls;
    return refreshFail?HAL_ERROR:HAL_OK;
}
int main() {
    using S=F303WatchdogState;
    resetFixture();
    {
        F303Watchdog w;
        rcc.CSR=0x2c000003u; w.captureResetFlags();
        CHECK(rcc.CSR==3u); // リセット履歴だけを消費しLSIなどの下位ビットを保存。
        rcc.CSR=RCC_CSR_SFTRSTF; w.captureResetFlags();
        CHECK(rcc.CSR==RCC_CSR_SFTRSTF); // 二重捕捉で今回の履歴を消さない。
        CHECK(w.resetFlags()==0x2c000003u);
        CHECK(w.resetCause(RCC_CSR_PORRSTF|RCC_CSR_PINRSTF)==ResetCause::AbnormalOrUnknown);
        CHECK(w.start({})==S::Disabled && initCalls==0);
        CHECK(w.start(config)==S::Failed && initCalls==0);
        CHECK(!w.refreshAfterCycle({true,true,true},1,allow,nullptr));
    }
    {
        F303Watchdog w;
        CHECK(w.start(config)==S::Failed);
        w.captureResetFlags();
        CHECK(w.start(config)==S::Failed && initCalls==0);
    }
    {
        F303Watchdog w; w.captureResetFlags();
        flash.OBR=0; // 自動起動のoption byte。無効設定でも成功扱いしない。
        CHECK(w.start({})==S::Failed && initCalls==0);
    }
    resetFixture();
    {
        F303Watchdog w;
        CHECK(w.resetCause(RCC_CSR_PORRSTF)==ResetCause::AbnormalOrUnknown);
    }
    // 人工POR/PINパターンは実機確定値ではない。全リセットフラグの組合せを確認。
    constexpr std::uint32_t flags[] = {RCC_CSR_PORRSTF,RCC_CSR_PINRSTF,RCC_CSR_V18PWRRSTF,
        RCC_CSR_OBLRSTF,RCC_CSR_SFTRSTF,RCC_CSR_IWDGRSTF,RCC_CSR_WWDGRSTF,RCC_CSR_LPWRRSTF};
    for (unsigned bits=0; bits<256; ++bits) {
        F303Watchdog w; rcc.CSR=1;
        std::uint32_t raw=0;
        for (unsigned i=0;i<8;++i) if (bits & (1u<<i)) raw|=flags[i];
        rcc.CSR|=raw; w.captureResetFlags();
        CHECK(rcc.CSR==1 && w.resetFlags()==(raw|1));
        CHECK(w.resetCause({})==ResetCause::AbnormalOrUnknown);
        for (const auto pattern : {RCC_CSR_PORRSTF,RCC_CSR_PORRSTF|RCC_CSR_PINRSTF,
                                   RCC_CSR_PORRSTF|RCC_CSR_PINRSTF|RCC_CSR_V18PWRRSTF})
            CHECK(w.resetCause(pattern)==(raw==pattern?ResetCause::BatteryConnection:ResetCause::AbnormalOrUnknown));
        CHECK(w.resetCause(RCC_CSR_PINRSTF)==ResetCause::AbnormalOrUnknown);
        // PORを含まないパターンは、一致しても電池接続にしない。
        CHECK(w.resetCause(RCC_CSR_PINRSTF|RCC_CSR_V18PWRRSTF)==ResetCause::AbnormalOrUnknown);
        CHECK(w.resetCause(raw|RCC_CSR_IWDGRSTF)==ResetCause::AbnormalOrUnknown);
    }
    resetFixture();
    for (auto cfg : {F303WatchdogConfig{true,false,32,124},F303WatchdogConfig{true,true,3,124},
                     F303WatchdogConfig{true,true,32,0},F303WatchdogConfig{true,true,32,4096}}) {
        F303Watchdog w; w.captureResetFlags();
        CHECK(w.start(cfg)==S::Failed && initCalls==0);
    }
    {
        F303Watchdog w; w.captureResetFlags(); debug.APB1FZ=DBGMCU_APB1_FZ_DBG_IWDG_STOP;
#if defined(NDEBUG)
        CHECK(w.start(config)==S::Failed && initCalls==0);
#else
        CHECK(w.start(config)==S::Started && initCalls==1);
#endif
    }
    resetFixture();
    {
        F303Watchdog w; w.captureResetFlags(); primask=1;
        CHECK(w.start(config)==S::Failed && initCalls==0 && primask==1);
    }
    resetFixture();
    {
        F303Watchdog w; w.captureResetFlags(); initFail=true;
        CHECK(w.start(config)==S::Failed && initCalls==1);
        initFail=false;
        CHECK(w.start(config)==S::Failed && initCalls==1);
        CHECK(!w.refreshAfterCycle({true,true,true},0,allow,nullptr));
    }
    resetFixture();
    {
        F303Watchdog w; w.captureResetFlags();
        CHECK(w.start(config)==S::Started && initCalls==1);
        CHECK(initCopy.Init.Prescaler==IWDG_PRESCALER_32 && initCopy.Init.Reload==124 &&
              initCopy.Init.Window==IWDG_WINDOW_DISABLE);
        // 実ApplicationのFAULT保持周期を使用。設定未検証でもOFF適用が
        // 正常完了する場合は仕様上IWDGを更新可能。
        Application app;
        CycleInput input{}; input.pendingTicks=1; input.nowUs=1000;
        auto r=app.runCycle(input,apply,nullptr);
        CHECK(r.ran && r.completed && r.watchdogEligible && r.power.state==PowerState::Fault);
        CHECK(w.refreshAfterCycle(r,input.nowUs,allow,nullptr) && refreshCalls==1 && primask==0);
        CHECK(!w.refreshAfterCycle(r,input.nowUs,allow,nullptr) && refreshCalls==1);
        CHECK(!w.refreshAfterCycle(r,0,allow,nullptr));
        input.pendingTicks=2; input.nowUs=2000;
        r=app.runCycle(input,apply,nullptr);
        CHECK(!r.completed && !w.refreshAfterCycle(r,input.nowUs,allow,nullptr));
        CHECK(!w.refreshAfterCycle({true,true,true},2000,allow,nullptr));
        input.pendingTicks=0; input.nowUs=3000;
        r=app.runCycle(input,apply,nullptr);
        CHECK(!r.ran && !w.refreshAfterCycle(r,input.nowUs,allow,nullptr));
        input.pendingTicks=1; input.nowUs=4000;
        r=app.runCycle(input,nullptr,nullptr);
        CHECK(!r.completed && !w.refreshAfterCycle(r,input.nowUs,allow,nullptr));
        input.nowUs=5000; r=app.runCycle(input,apply,nullptr);
        CHECK(!w.refreshAfterCycle(r,input.nowUs,nullptr,nullptr));
        input.nowUs=6000; r=app.runCycle(input,apply,nullptr);
        guardAllowed=false;
        CHECK(!w.refreshAfterCycle(r,input.nowUs,allow,nullptr) && primask==0);
        guardAllowed=true;
        CHECK(!w.refreshAfterCycle(r,input.nowUs,allow,nullptr)); // 拒否した周期を再利用しない。
        input.nowUs=7000; r=app.runCycle(input,apply,nullptr);
        CHECK(w.refreshAfterCycle(r,input.nowUs,allow,nullptr) && refreshCalls==2);
        CHECK(w.state()==S::Started);
    }
    std::cout<<"PASS F303 IWDG startup, reset flags, completed FAULT cycle, stale and rejected updates\n";
}
