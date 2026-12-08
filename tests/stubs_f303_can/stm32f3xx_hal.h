#pragma once
// F303 HALの本ポートが使用する最小インターフェース。実機への操作なし。
#include <cstdint>
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR };
enum FunctionalState { DISABLE, ENABLE };
enum HAL_CAN_StateTypeDef { HAL_CAN_STATE_RESET, HAL_CAN_STATE_READY, HAL_CAN_STATE_LISTENING, HAL_CAN_STATE_ERROR };
struct CAN_HandleTypeDef {
    struct { FunctionalState AutoRetransmission{ENABLE}; FunctionalState AutoBusOff{ENABLE}; } Init;
    HAL_CAN_StateTypeDef State{HAL_CAN_STATE_READY};
    std::uint32_t ErrorCode{};
    void* Instance{};
};
struct CAN_FilterTypeDef {
    std::uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
    std::uint32_t FilterFIFOAssignment, FilterBank, FilterMode, FilterScale, FilterActivation, SlaveStartFilterBank;
};
struct CAN_RxHeaderTypeDef { std::uint32_t StdId, ExtId, IDE, RTR, DLC, Timestamp, FilterMatchIndex; };
struct CAN_TxHeaderTypeDef { std::uint32_t StdId, ExtId, IDE, RTR, DLC; FunctionalState TransmitGlobalTime; };
constexpr std::uint32_t CAN_FILTER_FIFO0=0, CAN_FILTERMODE_IDLIST=1, CAN_FILTERSCALE_32BIT=1;
constexpr std::uint32_t CAN_FILTER_ENABLE=1, CAN_FILTER_DISABLE=0, CAN_RX_FIFO0=0;
constexpr std::uint32_t CAN_ID_EXT=4, CAN_RTR_DATA=0, CAN_RTR_REMOTE=2;
constexpr std::uint32_t HAL_CAN_ERROR_RX_FOV0=0x200, HAL_CAN_ERROR_BOF=4;
constexpr std::uint32_t CAN_IT_RX_FIFO0_MSG_PENDING=2, CAN_IT_RX_FIFO0_OVERRUN=8,
    CAN_IT_BUSOFF=0x400, CAN_IT_ERROR=0x8000;
constexpr std::uint32_t CAN_TX_MAILBOX0=1, CAN_TX_MAILBOX1=2, CAN_TX_MAILBOX2=4;
constexpr std::uint32_t CAN_IT_TX_MAILBOX_EMPTY=1;
constexpr std::uint32_t CAN_FLAG_BOF=0x302;
constexpr std::uint32_t CAN_FLAG_RQCP0=0x500, CAN_FLAG_TXOK0=0x501, CAN_FLAG_ALST0=0x502, CAN_FLAG_TERR0=0x503,
    CAN_FLAG_RQCP1=0x508, CAN_FLAG_TXOK1=0x509, CAN_FLAG_ALST1=0x50a, CAN_FLAG_TERR1=0x50b,
    CAN_FLAG_RQCP2=0x510, CAN_FLAG_TXOK2=0x511, CAN_FLAG_ALST2=0x512, CAN_FLAG_TERR2=0x513;
// IWDGアダプタのレジスタとHAL入口。実際のリセットは発生させない。
struct RCC_TypeDef { std::uint32_t CSR{}; };
constexpr std::uint32_t RCC_CSR_V18PWRRSTF=1u<<23, RCC_CSR_OBLRSTF=1u<<25,
    RCC_CSR_PINRSTF=1u<<26, RCC_CSR_PORRSTF=1u<<27, RCC_CSR_SFTRSTF=1u<<28,
    RCC_CSR_IWDGRSTF=1u<<29, RCC_CSR_WWDGRSTF=1u<<30, RCC_CSR_LPWRRSTF=1u<<31;
struct FLASH_TypeDef { std::uint32_t OBR{}; };
struct DBGMCU_TypeDef { std::uint32_t APB1FZ{}; };
struct IWDG_TypeDef {};
extern RCC_TypeDef* RCC;
inline void __HAL_RCC_CLEAR_RESET_FLAGS() { RCC->CSR &= 0x007fffffu; }
extern FLASH_TypeDef* FLASH;
extern DBGMCU_TypeDef* DBGMCU;
extern IWDG_TypeDef* IWDG;
constexpr std::uint32_t FLASH_OBR_IWDG_SW=0x100, DBGMCU_APB1_FZ_DBG_IWDG_STOP=0x1000;
constexpr std::uint32_t IWDG_PRESCALER_4=0, IWDG_PRESCALER_8=1, IWDG_PRESCALER_16=2,
    IWDG_PRESCALER_32=3, IWDG_PRESCALER_64=4, IWDG_PRESCALER_128=5, IWDG_PRESCALER_256=6,
    IWDG_WINDOW_DISABLE=0xfff;
struct IWDG_HandleTypeDef {
    IWDG_TypeDef* Instance{};
    struct { std::uint32_t Prescaler{}, Reload{}, Window{}; } Init;
};
HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef*);
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef*);
std::uint32_t HAL_GetTick();
bool __HAL_CAN_GET_FLAG(CAN_HandleTypeDef*, std::uint32_t);
void __HAL_CAN_CLEAR_FLAG(CAN_HandleTypeDef*, std::uint32_t);
std::uint32_t __get_PRIMASK();
void __disable_irq();
void __set_PRIMASK(std::uint32_t);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef*, std::uint32_t);
HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef*, std::uint32_t);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_DeInit(CAN_HandleTypeDef*);
std::uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef*, std::uint32_t);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*, std::uint32_t);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*, const CAN_FilterTypeDef*);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*, std::uint32_t, CAN_RxHeaderTypeDef*, std::uint8_t*);
std::uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef*, std::uint32_t);
std::uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef*);
std::uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*, const CAN_TxHeaderTypeDef*, const std::uint8_t*, std::uint32_t*);
