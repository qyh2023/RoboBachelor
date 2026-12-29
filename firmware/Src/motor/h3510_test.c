/* SPDX-License-Identifier: GPL-3.0-only */
#include "h3510_test.h"
#include "can.h"
#include <string.h>

/* Dedicated CAN1 bench: two MIT wheels only, Master ID 0, no CAN RX IRQ. */
#define LEFT_ID       0x05U
#define RIGHT_ID      0x06U
#define RUN_MS        5000U
#define REPLY_MS      8U
#define VMAX          280.0f
#define SPEED_RAD_S   0.5f
#define DAMPING       0.12f
#define TRIP_RAD_S    2.0f

static int pressed(void)
{
    return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2) == GPIO_PIN_SET;
}

void h3510_wait_for_press(void)
{
    /* A board white button, active high. Require release even after a reset. */
    uint32_t since = HAL_GetTick();
    while (HAL_GetTick() - since < 50U) {
        if (pressed()) since = HAL_GetTick();
    }
    since = HAL_GetTick();
    while (HAL_GetTick() - since < 400U) {
        if (!pressed()) since = HAL_GetTick();
    }
}

static int send_frame(uint16_t id, uint8_t data[8])
{
    CAN_TxHeaderTypeDef hdr = {0};
    uint32_t mailbox;
    hdr.StdId = id;
    hdr.IDE = CAN_ID_STD;
    hdr.RTR = CAN_RTR_DATA;
    hdr.DLC = 8;
    return HAL_CAN_AddTxMessage(&hcan1, &hdr, data, &mailbox) == HAL_OK;
}

static int command(uint8_t id, uint8_t cmd)
{
    uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,cmd};
    return send_frame(id, data);
}

void h3510_disable_both(void)
{
    for (unsigned n = 0; n < 3; ++n) {
        command(LEFT_ID, 0xFD);
        command(RIGHT_ID, 0xFD);
        HAL_Delay(2);
    }
}

/* Request only one reply at a time. Register reads and MIT share StdId 0. */
static int reply(uint8_t id, uint8_t rid, uint8_t data[8])
{
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < REPLY_MS && pressed()) {
        CAN_RxHeaderTypeDef hdr;
        if (!HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0)) continue;
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &hdr, data) != HAL_OK)
            return 0;
        if (hdr.IDE != CAN_ID_STD || hdr.StdId != 0 || hdr.RTR != CAN_RTR_DATA ||
            hdr.DLC != 8 || (data[0] & 0x0F) != id) continue;
        if (rid) {
            if (data[0] == id && data[1] == 0 && data[2] == 0x33 && data[3] == rid)
                return 1;
        } else {
            /* Enabled status, finite speed envelope and temperature cutoff. */
            unsigned v = ((unsigned)data[3] << 4) | (data[4] >> 4);
            float speed = (float)v * (2.0f * VMAX / 4095.0f) - VMAX;
            return (data[0] >> 4) == 1 && speed >= -TRIP_RAD_S &&
                   speed <= TRIP_RAD_S && data[6] < 70 && data[7] < 70;
        }
    }
    return 0;
}

static int matches(uint8_t id, uint8_t rid, uint32_t expected)
{
    uint8_t request[8] = {id, 0, 0x33, rid, 0, 0, 0, 0};
    uint8_t data[8];
    return pressed() && send_frame(0x7FF, request) && reply(id, rid, data) &&
           memcmp(data + 4, &expected, 4) == 0;
}

static int configured(uint8_t id)
{
    const float ranges[] = {12.5f, VMAX, 1.0f};
    if (!matches(id, 0x0A, 1U)) return 0; /* CTRL_MODE = MIT */
    for (unsigned i = 0; i < 3; ++i) {
        uint32_t bits;
        memcpy(&bits, &ranges[i], sizeof bits);
        if (!matches(id, 0x15U + i, bits)) return 0;
    }
    return 1;
}

/* MIT velocity damping. Zero position gain and zero feedforward torque.
 * The H3510 velocity field is much coarser than the joint motor's. */
static int set_speed(uint8_t id, float speed)
{
    uint16_t v = (uint16_t)((speed + VMAX) * (4095.0f / (2.0f * VMAX)) + 0.5f);
    uint16_t kd = (uint16_t)(DAMPING * (4095.0f / 5.0f) + 0.5f);
    uint8_t data[8] = {0x80, 0, (uint8_t)(v >> 4), (uint8_t)(v << 4), 0,
                       (uint8_t)(kd >> 4), (uint8_t)((kd << 4) | 8U), 0};
    uint8_t fb[8];
    return pressed() && send_frame(id, data) && reply(id, 0, fb);
}

static int exercise(void)
{
    uint8_t fb[8];
    uint32_t start;
    if (!configured(LEFT_ID) || !configured(RIGHT_ID)) return 0;
    for (uint8_t id = LEFT_ID; id <= RIGHT_ID; ++id) {
        if (!pressed() || !command(id, 0xFC) || !reply(id, 0, fb)) return 0;
    }

    start = HAL_GetTick();
    while (pressed()) {
        uint32_t elapsed = HAL_GetTick() - start;
        if (elapsed >= RUN_MS) break;
        float speed = SPEED_RAD_S;
        if (elapsed < 500U) speed *= (float)elapsed / 500.0f;
        if (elapsed > RUN_MS - 500U) speed *= (float)(RUN_MS - elapsed) / 500.0f;
        if (!set_speed(LEFT_ID, speed) || !set_speed(RIGHT_ID, -speed)) return 0;
        HAL_Delay(2);
    }
    return 1;
}

int h3510_run_once(void)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t data[8];
    int ok;
    h3510_disable_both();
    /* Drain only the three hardware FIFO slots. Reject a busy bench bus. */
    for (unsigned n = 0; n < 3 && HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0); ++n) {
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &hdr, data) != HAL_OK)
            return 0;
    }
    if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0)) return 0;
    ok = exercise();
    h3510_disable_both();
    return ok || !pressed();
}
