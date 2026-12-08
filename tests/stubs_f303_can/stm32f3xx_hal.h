#pragma once
// F303 HALの本ポートが使用する最小インターフェース。実機への操作なし。
#include <cstdint>
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR };
enum FunctionalState { DISABLE, ENABLE };
enum HAL_CAN_StateTypeDef { HAL_CAN_STATE_RESET, HAL_CAN_STATE_READY, HAL_CAN_STATE_LISTENING };
struct CAN_HandleTypeDef {
    struct { FunctionalState AutoRetransmission{DISABLE}; } Init;
    HAL_CAN_StateTypeDef State{HAL_CAN_STATE_READY};
    std::uint32_t ErrorCode{};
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
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*, const CAN_FilterTypeDef*);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*, std::uint32_t, CAN_RxHeaderTypeDef*, std::uint8_t*);
std::uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef*, std::uint32_t);
std::uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef*);
std::uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*, const CAN_TxHeaderTypeDef*, const std::uint8_t*, std::uint32_t*);
