#include "balancing/device/I2cPort.hpp"
namespace balancing {
namespace { constexpr std::uint16_t bnoAddress = 0x28u << 1u; }
I2cPort::I2cPort(I2C_HandleTypeDef& handle, I2cPortConfig config) noexcept
    : handle_{handle}, config_{config},
      state_{config.verified && config.timeoutUs ? I2cState::Idle : I2cState::Unverified}
{}
I2cState I2cPort::requestRead(std::uint8_t reg, std::uint8_t length, std::uint64_t nowUs) noexcept
{ return request(reg, length, false, 0, nowUs); }
I2cState I2cPort::requestWrite(std::uint8_t reg, std::uint8_t value, std::uint64_t nowUs) noexcept
{ return request(reg, 1, true, value, nowUs); }
I2cState I2cPort::request(std::uint8_t reg, std::uint8_t length, bool write,
                           std::uint8_t value, std::uint64_t nowUs) noexcept
{
    if (state_ != I2cState::Idle) return state_;
    if (length == 0 || length > transfer_.bytes.size()) {
        state_ = I2cState::Error;
        return state_;
    }
    // F4 HALのIT入口にもBUSY待機ループがある。バスが既にBUSYなら呼ばない。
    // 単一マスター前提。検査直後のハード異常によるHAL内待機は実機計測が必要。
    if (HAL_I2C_GetState(&handle_) != HAL_I2C_STATE_READY ||
        (handle_.Instance->SR2 & I2C_SR2_BUSY) != 0u) return I2cState::Busy;
    transfer_ = {};
    transfer_.reg = reg;
    transfer_.size = length;
    transfer_.write = write;
    transfer_.startedAtUs = nowUs;
    transfer_.bytes[0] = value;
    // 通知がHAL呼出し中に到着しても失わないよう、先に受理先を公開。
    const auto mask = __get_PRIMASK();
    __disable_irq();
    irqResult_ = 0;
    writing_ = write;
    awaiting_ = true;
    state_ = I2cState::Pending;
    __set_PRIMASK(mask);
    const auto result = write
        ? HAL_I2C_Mem_Write_IT(&handle_, bnoAddress, reg, I2C_MEMADD_SIZE_8BIT, transfer_.bytes.data(), length)
        : HAL_I2C_Mem_Read_IT(&handle_, bnoAddress, reg, I2C_MEMADD_SIZE_8BIT, transfer_.bytes.data(), length);
    if (result != HAL_OK) {
        const auto errMask = __get_PRIMASK();
        __disable_irq();
        awaiting_ = false;
        // HALが転送を開始していない保証を置かず、失敗後はバッファ再利用禁止。
        state_ = I2cState::Error;
        __set_PRIMASK(errMask);
    }
    return state_;
}
void I2cPort::onCompletion(I2C_HandleTypeDef* handle, bool write, bool error) noexcept
{
    if (handle == &handle_ && awaiting_ && (error || write == writing_)) {
        // IRQは終端通知のみ。物理量の変換や次転送は主ループに残す。
        if (error || irqResult_ == 0) irqResult_ = error ? 2 : 1;
    }
}
I2cState I2cPort::poll(std::uint64_t nowUs) noexcept
{
    if (state_ != I2cState::Pending) return state_;
    const auto mask = __get_PRIMASK();
    __disable_irq();
    const auto result = irqResult_;
    if (nowUs < transfer_.startedAtUs || nowUs - transfer_.startedAtUs >= config_.timeoutUs) {
        // 完了時刻は主ループ観測の上限。期限後に読んだ完了は採用しない。
        state_ = I2cState::TimedOut;
        awaiting_ = false;
    } else if (result != 0) {
        awaiting_ = false;
        state_ = result == 1 ? I2cState::Complete : I2cState::Error;
        transfer_.completedAtUs = nowUs;
    }
    __set_PRIMASK(mask);
    return state_;
}
bool I2cPort::recover() noexcept
{
    if (state_==I2cState::Unverified || handle_.Instance!=I2C1) return false;
    // I2Cだけを停止する。CAN/TIM/全IRQを長時間止めない。
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
    __DSB(); __ISB();
    awaiting_=false;
    irqResult_=0;
    const bool busBusy=(handle_.Instance->SR2&I2C_SR2_BUSY)!=0u;
    if (HAL_I2C_GetState(&handle_)!=HAL_I2C_STATE_READY || busBusy)
        (void)HAL_I2C_Master_Abort_IT(&handle_,bnoAddress);
    // このポートはIT専用。DMA所有者はいない。旧転送を周辺リセットで終了させる。
    const bool deinit=HAL_I2C_DeInit(&handle_)==HAL_OK;
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
#ifdef __arm__
    if (deinit && (busBusy || (handle_.Instance->SR2&I2C_SR2_BUSY)!=0u)) {
        // I2C_SR2_BUSY固着時、9クロックSCL+STOPをオープンドレインGPIOで出力しスレーブを解放。
        __HAL_RCC_GPIOB_CLK_ENABLE();
        GPIO_InitTypeDef gpio{};
        gpio.Pin=GPIO_PIN_6|GPIO_PIN_7;
        gpio.Mode=GPIO_MODE_OUTPUT_OD;
        gpio.Pull=GPIO_NOPULL;
        gpio.Speed=GPIO_SPEED_FREQ_VERY_HIGH;
        HAL_GPIO_Init(GPIOB,&gpio);
        HAL_GPIO_WritePin(GPIOB,GPIO_PIN_6|GPIO_PIN_7,GPIO_PIN_SET);
        const auto delayHalfCycle=[](void) noexcept {
            const std::uint32_t cycles=(SystemCoreClock>=200000u)?(SystemCoreClock/200000u):1u;
            if ((DWT->CTRL&DWT_CTRL_CYCCNTENA_Msk)!=0u) {
                const std::uint32_t start=DWT->CYCCNT;
                while (static_cast<std::uint32_t>(DWT->CYCCNT-start)<cycles) {}
            } else {
                for (volatile std::uint32_t n=cycles;n>0u;--n) {}
            }
        };
        delayHalfCycle();
        for (int clk=0;clk<9;++clk) {
            if (HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_7)==GPIO_PIN_SET) break;
            HAL_GPIO_WritePin(GPIOB,GPIO_PIN_6,GPIO_PIN_RESET);
            delayHalfCycle();
            HAL_GPIO_WritePin(GPIOB,GPIO_PIN_6,GPIO_PIN_SET);
            delayHalfCycle();
        }
        // STOPコンディション: SCL=Hの状態でSDA L->H
        HAL_GPIO_WritePin(GPIOB,GPIO_PIN_7,GPIO_PIN_RESET);
        delayHalfCycle();
        HAL_GPIO_WritePin(GPIOB,GPIO_PIN_6,GPIO_PIN_SET);
        delayHalfCycle();
        HAL_GPIO_WritePin(GPIOB,GPIO_PIN_7,GPIO_PIN_SET);
        delayHalfCycle();
    }
#endif
    const bool init=deinit && HAL_I2C_Init(&handle_)==HAL_OK;
    HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
    HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
    state_=init && HAL_I2C_GetState(&handle_)==HAL_I2C_STATE_READY &&
        !(handle_.Instance->SR2&I2C_SR2_BUSY)?I2cState::Idle:I2cState::Error;
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
    return state_==I2cState::Idle;
}

std::optional<I2cCompletion> I2cPort::takeCompletion() noexcept
{
    if (state_ != I2cState::Complete) return std::nullopt;
    state_ = I2cState::Idle;
    return transfer_;
}
}
