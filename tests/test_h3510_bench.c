/* SPDX-License-Identifier: GPL-3.0-only */
#include "can.h"
#include "h3510_test.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

CAN_HandleTypeDef hcan1;
enum scenario { NORMAL, WRONG_MODE, WRONG_RANGE, MISSING, HOT, FAST, TX_ERROR };
static enum scenario fault;
static uint32_t tick, release_at;
static uint8_t response[8];
static unsigned pending, reads, enabled, stopped, reached_target;
static int boot_held;

uint32_t HAL_GetTick(void) { return tick++; }
void HAL_Delay(uint32_t ms) { tick += ms; }

uint32_t HAL_GPIO_ReadPin(void *port, uint16_t pin)
{
    assert(port == GPIOB && pin == GPIO_PIN_2 && tick < 6000);
    if (boot_held && tick >= 100 && tick < 200) return GPIO_PIN_RESET;
    return tick < release_at ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef *can, uint32_t fifo)
{
    assert(can == &hcan1 && fifo == CAN_RX_FIFO0);
    return pending;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can, uint32_t fifo,
                                       CAN_RxHeaderTypeDef *hdr, uint8_t *data)
{
    assert(can == &hcan1 && fifo == CAN_RX_FIFO0 && pending);
    *hdr = (CAN_RxHeaderTypeDef){0, CAN_ID_STD, CAN_RTR_DATA, 8};
    memcpy(data, response, 8);
    pending = 0;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, CAN_TxHeaderTypeDef *hdr,
                                       uint8_t *data, uint32_t *mailbox)
{
    assert(can == &hcan1 && hdr->IDE == CAN_ID_STD && hdr->RTR == CAN_RTR_DATA);
    assert(hdr->DLC == 8);
    *mailbox = 1;
    unsigned id = hdr->StdId == 0x7FF ? data[0] : hdr->StdId;
    assert(id == 5 || id == 6);
    unsigned wheel = 1U << (id - 5);
    if (hdr->StdId == 0x7FF) {
        assert(data[1] == 0 && data[2] == 0x33 && !enabled);
        memcpy(response, data, 4);
        if (data[3] == 10) {
            uint32_t mode = (fault == WRONG_MODE && id == 6) ? 3 : 1;
            memcpy(response + 4, &mode, 4);
        } else {
            float ranges[] = {12.5f, 280.0f, 1.0f};
            assert(data[3] >= 21 && data[3] <= 23);
            if (fault == WRONG_RANGE && id == 6) ranges[1] = 30;
            memcpy(response + 4, &ranges[data[3] - 21], 4);
        }
        ++reads;
    } else {
        if (data[0] == 0xFF) {
            for (int i = 1; i < 7; ++i) assert(data[i] == 0xFF);
            if (data[7] == 0xFD) {
                stopped |= wheel;
                enabled &= ~wheel;
                return HAL_OK;
            }
            assert(data[7] == 0xFC && reads == 8);
            enabled |= wheel;
            stopped = 0;
        } else {
            assert(enabled == 3 && tick < release_at);
            unsigned v = (data[2] << 4) | (data[3] >> 4);
            assert((data[3] & 15) == 0 && data[4] == 0); /* Kp */
            assert(((data[5] << 4) | (data[6] >> 4)) == 98); /* Kd */
            assert((data[6] & 15) == 8 && data[7] == 0); /* torque midpoint */
            assert(id == 5 ? (v >= 2048 && v <= 2051) : (v >= 2044 && v <= 2048));
            if (v == 2051 || v == 2044) reached_target |= wheel;
            if (id == 6 && fault == MISSING) return HAL_OK;
            if (id == 6 && fault == TX_ERROR) return HAL_ERROR;
        }
        memset(response, 0, 8);
        response[0] = 0x10 | id;
        response[3] = fault == FAST ? 0x90 : 0x80;
        response[6] = fault == HOT ? 70 : 25;
    }
    pending = 1;
    return HAL_OK;
}

static void run(enum scenario scenario, unsigned duration)
{
    fault = scenario;
    release_at = duration;
    tick = reads = enabled = stopped = reached_target = pending = 0;
    assert(h3510_run_once() == (fault == NORMAL));
    assert(stopped == 3 && enabled == 0);
    if (fault != NORMAL) assert(tick < 100);
}

int main(void)
{
    boot_held = 1;
    release_at = 6000;
    h3510_wait_for_press();
    assert(tick >= 599 && tick < 610);
    boot_held = 0;
    run(NORMAL, 6000);
    assert(tick >= 5000 && tick < 5050 && reached_target == 3);
    run(NORMAL, 800);
    assert(tick >= 800 && tick < 820 && reached_target == 3);
    run(NORMAL, 0);
    assert(reads == 0);
    run(WRONG_MODE, 6000);
    run(WRONG_RANGE, 6000);
    run(MISSING, 6000);
    run(TX_ERROR, 6000);
    run(FAST, 6000);
    run(HOT, 6000);
    puts("H3510 bench checks passed");
    return 0;
}
