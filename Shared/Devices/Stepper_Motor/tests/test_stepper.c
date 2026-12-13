#include "Stepper_Motor.h"
#include "fdcan.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

FDCAN_HandleTypeDef hfdcan3;
static uint32_t now_ms = 100U;
static uint32_t free_slots = 3U;
static uint32_t send_count;
static FDCAN_TxHeaderTypeDef sent_header[4];
static uint8_t sent_data[4][8];

#define CHECK(condition) do { \
    if (!(condition)) { \
        printf("FAIL line %d: %s\n", __LINE__, #condition); \
        return 1; \
    } \
} while (0)

uint32_t DWT_GetTimeMs(void)
{
    return now_ms;
}

uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *bus)
{
    (void)bus;
    return free_slots;
}

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(
    FDCAN_HandleTypeDef *bus, const FDCAN_TxHeaderTypeDef *header, const uint8_t *data)
{
    if ((bus != &hfdcan3) || (send_count >= 4U) || (header->DataLength > 8U))
    {
        return HAL_ERROR;
    }
    sent_header[send_count] = *header;
    memcpy(sent_data[send_count], data, header->DataLength);
    ++send_count;
    return HAL_OK;
}

static Stepper_Motor_Info_t make_motor(void)
{
    Stepper_Motor_Info_t motor = {0};
    motor.Set.motor_Addr = 3U;
    motor.Set.pulses_per_rev = 3200U;
    return motor;
}

static void make_reply(uint8_t reply[30], uint16_t current, uint32_t position)
{
    memset(reply, 0, 30U);
    reply[0] = 0x43U;
    reply[1] = 0x1FU;
    reply[2] = 0x09U;
    reply[5] = (uint8_t)(current >> 8U);
    reply[6] = (uint8_t)current;
    reply[15] = 1U;
    reply[16] = 44U; /* 300 motor-axis RPM. */
    reply[18] = (uint8_t)(position >> 24U);
    reply[19] = (uint8_t)(position >> 16U);
    reply[20] = (uint8_t)(position >> 8U);
    reply[21] = (uint8_t)position;
    reply[28] = 1U;
    reply[29] = 0x6BU;
}

static void feed(Stepper_Motor_Info_t *motor, const uint8_t reply[30], uint32_t packet)
{
    FDCAN_RxHeaderTypeDef header = {
        .Identifier = 0x300U | packet,
        .IdType = FDCAN_EXTENDED_ID,
        .RxFrameType = FDCAN_DATA_FRAME,
        .DataLength = packet == 4U ? 2U : 8U,
        .FDFormat = FDCAN_CLASSIC_CAN,
    };
    uint8_t data[8] = {0x43U};
    memcpy(data + 1U, reply + packet * 7U + 1U, header.DataLength - 1U);
    Stepper_RxInfo_Unpack(motor, &header, data);
}

static int test_commands(void)
{
    Stepper_Motor_Info_t motor = make_motor();
    send_count = 0U;
    CHECK(Stepper_Motor_Set_Speed(&motor, 1.0F, 255U) == HAL_OK);
    CHECK(sent_header[0].Identifier == 0x300U);
    CHECK(sent_header[0].IdType == FDCAN_EXTENDED_ID);
    CHECK(sent_data[0][0] == 0xF6U && sent_data[0][1] == 0U);
    CHECK(sent_data[0][2] == 1U && sent_data[0][3] == 30U);
    send_count = 0U;
    CHECK(Stepper_Motor_Set_Speed(&motor, -1.0F, 255U) == HAL_OK);
    CHECK(sent_data[0][1] == 1U);
    send_count = 0U;
    CHECK(Stepper_Motor_Set_Speed(&motor, NAN, 255U) == HAL_ERROR);
    CHECK(Stepper_Motor_Set_Speed(&motor, INFINITY, 255U) == HAL_ERROR);
    CHECK(send_count == 0U);
    CHECK(Stepper_Motor_Set_Speed(&motor, 10000.0F, 255U) == HAL_OK);
    CHECK((((uint32_t)sent_data[0][2] << 8U) | sent_data[0][3]) == 2100U);
    send_count = 0U;
    CHECK(Stepper_Motor_Set_Position(&motor, 6.283185307F, 1.0F, 255U) == HAL_OK);
    CHECK(send_count == 2U);
    CHECK(sent_header[0].Identifier == 0x300U && sent_header[1].Identifier == 0x301U);
    const uint32_t pulse = ((uint32_t)sent_data[0][5] << 24U) |
        ((uint32_t)sent_data[0][6] << 16U) | ((uint32_t)sent_data[0][7] << 8U) |
        sent_data[1][1];
    CHECK(pulse == 96000U);
    send_count = 0U;
    free_slots = 1U;
    CHECK(Stepper_Motor_Set_Position(&motor, 1.0F, 1.0F, 255U) == HAL_BUSY);
    CHECK(send_count == 0U);
    free_slots = 3U;
    motor.Set.pulses_per_rev = 0U;
    CHECK(Stepper_Motor_Set_Position(&motor, 1.0F, 1.0F, 255U) == HAL_ERROR);
    Stepper_Motor_Call_Info(&motor);
    CHECK(send_count == 1U && sent_header[0].DataLength == 3U);
    CHECK(sent_data[0][0] == 0x43U && sent_data[0][1] == 0x7AU && sent_data[0][2] == 0x6BU);
    puts("PASS commands: speed units/sign/limit, invalid input, two-frame position, FIFO shortage and query");
    return 0;
}

static int test_feedback(void)
{
    Stepper_Motor_Info_t motor = make_motor();
    uint8_t reply[30];
    make_reply(reply, 1000U, 65536U);
    now_ms = 100U;
    for (uint32_t packet = 0U; packet < 4U; ++packet)
    {
        feed(&motor, reply, packet);
        CHECK(!motor.feedback_valid && motor.feedback_sequence == 0U);
    }
    feed(&motor, reply, 4U);
    CHECK(motor.feedback_valid && motor.feedback_sequence == 1U);
    CHECK(fabsf(motor.Data.total_position - 0.20943951F) < 0.00001F);
    CHECK(fabsf(motor.Data.speed - 1.04719755F) < 0.00001F);
    CHECK(motor.Data.phase_current == 1000.0F);
    CHECK(motor.last_feedback_time_ms == 100U);
    now_ms = 105U;
    reply[14] = 1U;
    reply[17] = 1U;
    for (uint32_t packet = 0U; packet < 5U; ++packet) feed(&motor, reply, packet);
    CHECK(motor.Data.total_position < 0.0F && motor.Data.speed < 0.0F);
    CHECK(motor.Data.position > 0.0F && motor.Data.position < 6.283185307F);
    reply[29] = 0U;
    for (uint32_t packet = 0U; packet < 5U; ++packet) feed(&motor, reply, packet);
    CHECK(motor.feedback_sequence == 2U && motor.last_feedback_time_ms == 105U);
    puts("PASS feedback: complete-only publication, sign, wrapped position and invalid terminator");
    return 0;
}

static int test_stale_fragments(void)
{
    Stepper_Motor_Info_t motor = make_motor();
    uint8_t reply[30];
    make_reply(reply, 1000U, 65536U);
    now_ms = 100U;
    feed(&motor, reply, 0U);
    feed(&motor, reply, 1U);
    now_ms = 201U;
    make_reply(reply, 2000U, 131072U);
    for (uint32_t packet = 2U; packet < 5U; ++packet) feed(&motor, reply, packet);
    CHECK(!motor.feedback_valid && motor.feedback_sequence == 0U);
    for (uint32_t packet = 0U; packet < 5U; ++packet) feed(&motor, reply, packet);
    CHECK(motor.feedback_valid && motor.feedback_sequence == 1U);
    CHECK(motor.Data.phase_current == 2000.0F);
    CHECK(fabsf(motor.Data.total_position - 0.41887902F) < 0.00001F);
    const uint32_t previous_time = motor.last_feedback_time_ms;
    now_ms = 300U;
    feed(&motor, reply, 0U);
    now_ms = 320U;
    for (uint32_t packet = 1U; packet < 5U; ++packet) feed(&motor, reply, packet);
    CHECK(motor.feedback_sequence == 1U && motor.last_feedback_time_ms == previous_time);
    now_ms = UINT32_MAX - 5U;
    feed(&motor, reply, 0U);
    now_ms = 3U;
    for (uint32_t packet = 1U; packet < 5U; ++packet) feed(&motor, reply, packet);
    CHECK(motor.feedback_sequence == 2U && motor.last_feedback_time_ms == 3U);
    puts("PASS timeout: stale/mixed fragments rejected, 20 ms boundary, recovery and clock wrap");
    return 0;
}

int main(void)
{
    return test_commands() || test_feedback() || test_stale_fragments();
}
