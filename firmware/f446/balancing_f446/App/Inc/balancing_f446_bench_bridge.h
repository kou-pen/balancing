#pragma once
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/** @brief BenchDebug専用の起動。未検証設定では拒否し、CANを開始しない。
 * @spec{BOARD-F446-001}
 */
bool balancing_f446_bench_start(CAN_HandleTypeDef* can1,CAN_HandleTypeDef* can2);
/** @brief 一周期の操作処理結果。送信完了・物理停止の証明ではない。
 * @spec{BEHAV-001}
 */
typedef enum {
    BF446_BENCH_NO_OPERATION,
    BF446_BENCH_REJECTED,
    BF446_BENCH_STARTED,
    BF446_BENCH_STOP_REQUESTED
} BF446_BenchResult;
/** @brief 単軸TIM7周期で明示操作を一度だけ処理する。停止優先。
 * @note permitは現在周期の独立した外部許可。保持しない。許可・IWDGが
 * 不成立なら開始拒否、駆動中はFAULT。主ループのみ。物理入力元は未接続。
 * @spec{BOARD-F446-001}
 * @spec{BEHAV-001}
 */
BF446_BenchResult balancing_f446_bench_service(uint32_t sequence,bool permit,bool start,bool stop,float output);
/** @brief 6軸選択時専用の周期入力。permitは毎周期の外部安全条件。
 * @note outputは6要素。startなしでは参照しない。停止優先、保持・再生しない。
 * 開始応答は周期終了時も有効化中の場合だけSTARTED。駆動成立を意味しない。
 * @spec{BEHAV-001}
 */
BF446_BenchResult balancing_f446_six_axis_bench_service(uint32_t sequence,bool permit,
    bool start,bool stop,const float output[6]);
/** @brief 選択バスのIRQを一度だけ採取する。1=CAN1、2=CAN2。
 * @spec{BOARD-F446-001}
 */
bool balancing_f446_bench_capture_irq(uint8_t bus);
#ifdef __cplusplus
}
#endif
