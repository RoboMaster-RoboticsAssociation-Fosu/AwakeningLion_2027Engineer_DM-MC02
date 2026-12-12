#include "arm_fault_system.h"
/**
 * @file test_arm_usb.c
 * @brief Native tests of production USB codecs, queue owner and persistent TX buffer.
 * @note Only FreeRTOS critical sections, ArmTask publication and USB hardware are replaced.
 *       Production function bodies are copied verbatim by run_usb_tests.py, excluding includes.
 */
#include "usb_task.h"
#include "bsp_usb.h"
#include "rc_system.h"
#include "CRC.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define APP_TX_DATA_SIZE 2048U
#define USBD_STATE_CONFIGURED 3U
#define USBD_OK 0U
#define USBD_FAIL 2U

#include "usb_task_scheduler_fixture.h"
typedef struct { uint32_t TxState; } USBD_CDC_HandleTypeDef;
typedef struct { uint8_t dev_state; void *pClassData; } USBD_HandleTypeDef;

static unsigned int critical_depth;
/* Host test substitutes the RTOS port for the production fault queue. */
void vPortEnterCritical(void) { ++critical_depth; }
void vPortExitCritical(void) { assert(critical_depth > 0U); --critical_depth; }
static uint32_t usb_time_ms;
uint32_t HAL_GetTick(void) { return usb_time_ms; }
#undef taskENTER_CRITICAL
#undef taskEXIT_CRITICAL
#undef taskENTER_CRITICAL_FROM_ISR
#undef taskEXIT_CRITICAL_FROM_ISR
#define taskENTER_CRITICAL() ((void)++critical_depth)
#define taskEXIT_CRITICAL() ((void)--critical_depth)
#define taskENTER_CRITICAL_FROM_ISR() (critical_depth++)
#define taskEXIT_CRITICAL_FROM_ISR(saved) ((void)(critical_depth = (saved)))

static ArmTaskSnapshot_t published_snapshot;

/** @brief Supply only the public ArmTask observation contract to the real USB publisher. */
void ArmTask_ReadSnapshot(ArmTaskSnapshot_t *snapshot)
{
    taskENTER_CRITICAL();
    *snapshot = published_snapshot;
    taskEXIT_CRITICAL();
}

USBD_HandleTypeDef hUsbDeviceHS;
uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];
static USBD_CDC_HandleTypeDef test_cdc;
static uint8_t *in_flight;
static uint16_t in_flight_length;

/** @brief Hardware replacement retains the actual pointer until completion, like USB CDC. */
static uint8_t CDC_Transmit_HS(uint8_t *data, uint16_t length)
{
    assert(critical_depth != 0U);
    assert(test_cdc.TxState == 0U);
    in_flight = data;
    in_flight_length = length;
    test_cdc.TxState = 1U;
    return USBD_OK;
}

/* BEGIN native scheduler/remote publication boundary; arbitration is tested with real bodies separately. */
void RcSystem_ClearWebRemote(void) { }
bool RcSystem_OnWebRemote(const uint8_t frame[SBUS_RX_BUF_LEN], uint32_t controller, uint32_t sequence, bool active)
{ (void)frame;(void)controller;(void)sequence;(void)active;return false; }
void RcSystem_ReadSourceStatus(RcSystemSourceStatus_t *status)
{ *status = (RcSystemSourceStatus_t){0}; }
/* END native scheduler/remote publication boundary. */

#include "bsp_usb_production.inc"
#include "usb_task_production.inc"

/** @brief Keep independent transport scenarios from inheriting earlier diagnostic events. */
static void discard_test_faults(void)
{
    ArmFaultEvent_t ignored;
    while (ArmFaultSystem_Take(&ignored)) {}
}

static const float golden_angles[8] = {0.0F, 1.0F, -1.0F, 2.0F, -2.0F, 0.5F, -0.5F, 12.5F};
static const uint8_t golden_command[] = {
    0xA5,0x5A,0x01,0x10,0x20,0x00,0xCD,0xAB,
    0x00,0x00,0x00,0x00,0x00,0x00,0x80,0x3F,
    0x00,0x00,0x80,0xBF,0x00,0x00,0x00,0x40,
    0x00,0x00,0x00,0xC0,0x00,0x00,0x00,0x3F,
    0x00,0x00,0x00,0xBF,0x00,0x00,0x48,0x41,0xF2,0x67
};

/** @brief Recover a complete received frame without depending on USB packet boundaries. */
static BoardLinkFrame_t parse_frame(const uint8_t *data, size_t length)
{
    BoardLinkParser_t parser = {{0}, 0U};
    BoardLinkFrame_t frame = {0};
    size_t index;
    unsigned int count = 0U;

    for (index = 0U; index < length; ++index)
    {
        if (BoardLinkProtocol_PushByte(&parser, data[index], &frame))
        {
            count++;
        }
    }
    assert(count == 1U);
    return frame;
}

/** @brief Reject malformed types/lengths/nonfinite targets without partially replacing a command. */
static void test_codecs(void)
{
    BoardLinkFrame_t frame = parse_frame(golden_command, sizeof(golden_command));
    ArmUsbCommand_t command;
    ArmUsbFeedback_t feedback = {{0}, {0}, {0}, 0xFFU};
    uint8_t output[ARM_USB_FEEDBACK_FRAME_BYTES];
    uint8_t untouched[ARM_USB_FEEDBACK_FRAME_BYTES];
    uint32_t joint;

    assert(Get_CRC16_Check_Sum((uint8_t *)"123456789", 9U, 0xFFFFU) == 0x6F91U);
    assert(frame.sequence == 0xABCDU);
    assert(ArmUsbMessages_DecodeCommand(&frame, &command));
    for (joint = 0U; joint < 8U; ++joint)
    {
        assert(command.target_angle_rad[joint] == golden_angles[joint]);
        feedback.angle_rad[joint] = golden_angles[joint];
        feedback.load_torque_nm[joint] = golden_angles[joint];
    }
    frame.type = ARM_USB_MESSAGE_FEEDBACK;
    assert(!ArmUsbMessages_DecodeCommand(&frame, &command));
    frame.type = ARM_USB_MESSAGE_COMMAND;
    frame.length--;
    assert(!ArmUsbMessages_DecodeCommand(&frame, &command));
    frame.length++;
    frame.payload[30] = 0xC0U;
    frame.payload[31] = 0x7FU; /* NaN at the last joint must not commit earlier fields. */
    assert(!ArmUsbMessages_DecodeCommand(&frame, &command));
    for (joint = 0U; joint < 8U; ++joint)
    {
        assert(command.target_angle_rad[joint] == golden_angles[joint]);
    }
    assert(!ArmUsbMessages_DecodeCommand(NULL, &command));
    assert(!ArmUsbMessages_DecodeCommand(&frame, NULL));
    assert(ArmUsbMessages_EncodeFeedback(&feedback, 0x1234U, output, sizeof(output)) == 107U);
    assert(output[0] == 0xA5U && output[1] == 0x5AU && output[3] == 0x11U);
    assert(output[4] == 97U && output[6] == 0x34U && output[7] == 0x12U);
    assert(output[104] == 0xFFU && output[105] == 0x47U && output[106] == 0x58U);
    frame = parse_frame(output, sizeof(output));
    assert(memcmp(frame.payload, &golden_command[8], 32U) == 0);
    assert(memcmp(&frame.payload[64], &golden_command[8], 32U) == 0);
    memset(output, 0xCC, sizeof(output));
    memcpy(untouched, output, sizeof(output));
    feedback.load_torque_nm[7] = NAN;
    assert(ArmUsbMessages_EncodeFeedback(&feedback, 0U, output, sizeof(output)) == 0U);
    assert(memcmp(output, untouched, sizeof(output)) == 0);
    feedback.load_valid_mask &= (uint8_t)~(1U << 7U);
    assert(ArmUsbMessages_EncodeFeedback(&feedback, 0U, output, sizeof(output)) == 107U);
    assert(ArmUsbMessages_EncodeFeedback(&feedback, 0U, output, sizeof(output) - 1U) == 0U);
    assert(ArmUsbMessages_EncodeFeedback(NULL, 0U, output, sizeof(output)) == 0U);
    assert(ArmUsbMessages_EncodeFeedback(&feedback, 0U, NULL, sizeof(output)) == 0U);
}

/** @brief Verify busy/disconnected sends never corrupt the buffer still owned by USB. */
static void test_transport(void)
{
    uint8_t first[] = {0xA5U, 0x5AU, 0xAAU};
    uint8_t second[] = {0x11U, 0x22U, 0x33U};

    hUsbDeviceHS.dev_state = 0U;
    hUsbDeviceHS.pClassData = NULL;
    assert(!USB_TransmitPersistent(first, sizeof(first)));
    hUsbDeviceHS.dev_state = USBD_STATE_CONFIGURED;
    assert(!USB_TransmitPersistent(first, sizeof(first)));
    hUsbDeviceHS.pClassData = &test_cdc;
    assert(!USB_TransmitPersistent(NULL, 1U));
    assert(!USB_TransmitPersistent(first, 0U));
    assert(!USB_TransmitPersistent(first, APP_TX_DATA_SIZE + 1U));
    assert(USB_TransmitPersistent(first, sizeof(first)));
    assert(in_flight == first);
    assert(in_flight_length == sizeof(first));
    assert(in_flight[0] == 0xA5U);
    assert(!USB_TransmitPersistent(second, sizeof(second)));
    assert(in_flight[0] == 0xA5U);
    test_cdc.TxState = 0U;
}

/** @brief Exercise actual owner functions with arbitrary packet fragmentation and stream resets. */
static void test_owner(void)
{
    BoardLinkFrame_t feedback;
    uint8_t corrupted[sizeof(golden_command)];
    uint8_t overflow[1024] = {0};
    uint32_t accepted;
    uint32_t joint;
    float unavailable_load;

    for (joint = 0U; joint < 8U; ++joint)
    {
        published_snapshot.joint_feedback[joint].valid = true;
        published_snapshot.joint_feedback[joint].angle_rad = golden_angles[joint];
        published_snapshot.joint_feedback[joint].velocity_rad_s = -golden_angles[joint];
    }
    UsbTask_OnReset();
    for (joint = 0U; joint < sizeof(golden_command); ++joint)
    {
        usb_time_ms = joint;
        UsbTask_OnRx(&golden_command[joint], 1U);
        test_cdc.TxState = 0U;
        UsbTask_OnTxComplete();
        usb_task_step();
    }
    assert(g_arm_usb.stats.rx_command_count == 1U);
    assert(g_arm_usb.session.legacy_sequence == 0xABCDU);
    for (joint = 0U; joint < 8U; ++joint)
    {
        assert(g_arm_usb.rx_data.legacy.target_angle_rad[joint] == golden_angles[joint]);
    }
    usb_time_ms += 10U;
    test_cdc.TxState = 0U;UsbTask_OnTxComplete();usb_task_step();
    feedback = parse_frame(in_flight, in_flight_length);
    assert(feedback.sequence == 0xABCDU && feedback.length == 97U);
    assert(memcmp(feedback.payload, &golden_command[8], 32U) == 0);
    assert(feedback.payload[96] == 0U); /* No gravity model: load estimate is explicitly unavailable. */
    memcpy(&unavailable_load, &feedback.payload[64], sizeof(unavailable_load));
    assert(isnan(unavailable_load));
    accepted = g_arm_usb.stats.rx_command_count;
    memcpy(corrupted, golden_command, sizeof(corrupted));
    corrupted[10] ^= 1U;
    UsbTask_OnRx(corrupted, sizeof(corrupted));
    UsbTask_OnRx(golden_command, sizeof(golden_command));
    test_cdc.TxState = 0U;
    usb_task_step();
    assert(g_arm_usb.stats.rx_command_count == accepted + 1U);
    accepted = g_arm_usb.stats.rx_command_count;
    UsbTask_OnRx(golden_command, 20U);
    test_cdc.TxState = 0U;
    usb_task_step();
    UsbTask_OnReset();
    UsbTask_OnRx(&golden_command[20], (uint32_t)sizeof(golden_command) - 20U);
    test_cdc.TxState = 0U;
    usb_task_step();
    assert(g_arm_usb.stats.rx_command_count == accepted);
    assert(g_arm_usb.session.legacy_sequence == 0U);
    UsbTask_OnRx(overflow, sizeof(overflow));
    UsbTask_OnRx(golden_command, sizeof(golden_command));
    test_cdc.TxState = 0U;
    usb_task_step();
    assert(g_arm_usb.stats.rx_overflow_count == 1U);
    assert(g_arm_usb.stats.rx_command_count == accepted + 1U);
    assert(critical_depth == 0U);
}

/** @brief Cross-language golden STOP plus formal diagnostics offsets and immutable failures. */
static void test_formal_control(void)
{
    uint8_t stop[52]={0xA5,0x5A,0x01,0x20,0x2A,0x00,0x45,0x23,
                      0x78,0x56,0x34,0x12,0x01,0,0,0,0x01};
    ArmUsbControl_t control={0};
    ArmUsbDiagnostics_t diagnostics={0};
    uint8_t encoded[ARM_USB_DIAGNOSTICS_FRAME_BYTES];
    BoardLinkFrame_t frame;
    float value;
    stop[50]=0xCC;stop[51]=0x81;
    frame=parse_frame(stop,sizeof(stop));
    assert(ArmUsbMessages_DecodeControl(&frame,&control));
    assert(control.session==0x12345678U && control.request_id==1U && control.action==ARM_USB_CONTROL_STOP);
    frame.payload[8]=0xFFU;
    assert(!ArmUsbMessages_DecodeControl(&frame,&control) && control.action==ARM_USB_CONTROL_STOP);
    frame.payload[8]=ARM_USB_CONTROL_CAPTURE_OPEN;
    assert(!ArmUsbMessages_DecodeControl(&frame,&control) && control.action==ARM_USB_CONTROL_STOP);
    /* Independent drive-angle action: 3rad is valid, while the original opening action still rejects it. */
    frame.payload[8]=ARM_USB_CONTROL_DRIVE_TARGET;frame.payload[9]=0x80U;
    memcpy(&frame.payload[38],(uint8_t[]){0U,0U,0x40U,0x40U},4U);
    assert(ArmUsbMessages_DecodeControl(&frame,&control) && control.value==3.0f);
    assert(control.action==ARM_USB_CONTROL_DRIVE_TARGET && control.target_mask==0x80U);
    frame.payload[8]=ARM_USB_CONTROL_TARGET;
    assert(!ArmUsbMessages_DecodeControl(&frame,&control) && control.action==ARM_USB_CONTROL_DRIVE_TARGET);
    frame.payload[8]=ARM_USB_CONTROL_DRIVE_TARGET;frame.payload[9]=0x40U;
    assert(!ArmUsbMessages_DecodeControl(&frame,&control) && control.target_mask==0x80U);
    /* Independent motor action uses one bit and value=rad, even for grip outside 0..1. */
    frame.payload[8]=ARM_USB_CONTROL_MOTOR_TARGET;frame.payload[9]=0x80U;
    assert(ArmUsbMessages_DecodeControl(&frame,&control) && control.value==3.0f);
    assert(control.action==ARM_USB_CONTROL_MOTOR_TARGET);
    frame.payload[9]=0xC0U;
    assert(!ArmUsbMessages_DecodeControl(&frame,&control) && control.target_mask==0x80U);
    frame.payload[9]=0U;
    assert(!ArmUsbMessages_DecodeControl(&frame,&control));
    frame.payload[9]=1U;
    assert(ArmUsbMessages_DecodeControl(&frame,&control) && control.target_mask==1U);
    frame.payload[8]=9U;
    assert(!ArmUsbMessages_DecodeControl(&frame,&control) && control.action==ARM_USB_CONTROL_MOTOR_TARGET);
    /* HOME 扩展帧保留原42字节控制帧，7个浮点和两个毫秒整数逐字段解析。 */
    frame.length=ARM_USB_HOME_CONTROL_BYTES;frame.payload[8]=ARM_USB_CONTROL_HOME;frame.payload[9]=0U;
    {
        float home[7]={0.3f,0.6f,1.0f,0.4f,0.02f,2.0f,0.2f};
        unsigned i;
        for(i=0U;i<7U;++i){memcpy(&frame.payload[42U+i*4U],&home[i],4U);}
        frame.payload[70]=100U;frame.payload[71]=frame.payload[72]=frame.payload[73]=0U;
        frame.payload[74]=0x88U;frame.payload[75]=0x13U;frame.payload[76]=frame.payload[77]=0U;
        assert(ArmUsbMessages_DecodeControl(&frame,&control));
        assert(control.home_parameters_present && control.home_parameters[5]==2.0f);
        assert(control.home_contact_duration_ms==100U && control.home_timeout_ms==5000U);
        frame.payload[8]=ARM_USB_CONTROL_STOP;
        assert(!ArmUsbMessages_DecodeControl(&frame,&control) && control.action==ARM_USB_CONTROL_HOME);
    }
    diagnostics.time_ms=0x12345678U;diagnostics.session=0x23456789U;diagnostics.applied_request_id=17U;
    diagnostics.position[6]=9.0f;diagnostics.position[7]=NAN;
    diagnostics.grip_drive_rad=-3.0f;diagnostics.valid_mask=0x7FU;
    diagnostics.motor_link[7]=4U;diagnostics.motor_fault_mask=0x80U;
    diagnostics.home_closing_torque_nm=1.25f;diagnostics.home_relative_speed_rad_s=-0.125f;
    diagnostics.home_contact_elapsed_ms=123U;diagnostics.home_contact_flags=15U;
    diagnostics.motion_feedback_mask = 0x80U;
    diagnostics.velocity_rad_s[7] = -1.5f;
    diagnostics.feedback_torque_nm[7] = 2.25f;
    assert(ArmUsbMessages_EncodeDiagnostics(&diagnostics,1U,encoded,sizeof(encoded))==sizeof(encoded));
    frame=parse_frame(encoded,sizeof(encoded));
    assert(frame.type==ARM_USB_MESSAGE_DIAGNOSTICS && frame.length==ARM_USB_DIAGNOSTICS_BYTES);
    memcpy(&value,&frame.payload[15U+7U*4U],sizeof(value));assert(isnan(value));
    memcpy(&value,&frame.payload[79],sizeof(value));assert(value==-3.0f);
    memcpy(&value,&frame.payload[108],sizeof(value));assert(value==1.25f);
    memcpy(&value,&frame.payload[112],sizeof(value));assert(value==-0.125f);
    assert(frame.payload[116]==123U && frame.payload[120]==15U && frame.payload[124]==3U);
    assert(frame.payload[192] == 0x80U);
    memcpy(&value, &frame.payload[128], sizeof(value)); assert(isnan(value));
    memcpy(&value, &frame.payload[156], sizeof(value)); assert(value == -1.5f);
    memcpy(&value, &frame.payload[188], sizeof(value)); assert(value == 2.25f);
    assert(frame.payload[14]==0x7FU && frame.payload[98]==4U && frame.payload[99]==0x80U);
    memset(encoded,0xCC,sizeof(encoded));
    assert(ArmUsbMessages_EncodeDiagnostics(&diagnostics,1U,encoded,sizeof(encoded)-1U)==0U);
    assert(encoded[0]==0xCCU && encoded[sizeof(encoded)-1U]==0xCCU);
    diagnostics.remote_source=3U;
    assert(ArmUsbMessages_EncodeDiagnostics(&diagnostics,1U,encoded,sizeof(encoded))==0U);
    assert(encoded[0]==0xCCU && encoded[sizeof(encoded)-1U]==0xCCU);
}

/** @brief Formal USB always emits one canonical frame, independent of UART7 view mode. */
static void test_minimal_feedback(void)
{
    uint32_t joint;
    BoardLinkFrame_t frame;
    float value;
    for (joint = 0U; joint < 8U; ++joint)
    {
        published_snapshot.joint_feedback[joint].angle_rad = (float)joint + 0.25f;
        published_snapshot.joint_feedback[joint].velocity_rad_s = (float)joint + 0.5f;
        published_snapshot.joint_feedback[joint].torque_nm = -(float)joint - 0.75f;
        published_snapshot.joint_feedback[joint].valid = true;
        published_snapshot.motor_link_state[joint] =
            joint == 1U ? ARM_MOTOR_LINK_OFFLINE : ARM_MOTOR_LINK_ENABLED;
        published_snapshot.motor_feedback[joint].angle_rad = (float)joint + 10.5f;
        published_snapshot.motor_feedback[joint].valid = true;
    }
    published_snapshot.gripper.opening = 0.6f;
    discard_test_faults();
    memset(&g_arm_usb,0,sizeof(g_arm_usb));
    g_arm_usb.session.id = 1U;
    test_cdc.TxState = 0U;
    usb_task_step();
    assert(in_flight_length == ARM_USB_TORQUE_FRAME_BYTES + ARM_USB_DYNAMICS_FRAME_BYTES + ARM_USB_DIAGNOSTICS_FRAME_BYTES);
    frame = parse_frame(in_flight + ARM_USB_TORQUE_FRAME_BYTES + ARM_USB_DYNAMICS_FRAME_BYTES, ARM_USB_DIAGNOSTICS_FRAME_BYTES);
    assert(frame.type == ARM_USB_MESSAGE_DIAGNOSTICS && frame.length == ARM_USB_DIAGNOSTICS_BYTES);
    for (joint = 0U; joint < 8U; ++joint)
    {
        float expected = joint == 7U ? 0.6f : (float)joint + 0.25f;
        memcpy(&value, &frame.payload[15U + joint * 4U], sizeof(value));
        assert(value == expected);
    }
    memcpy(&value, &frame.payload[79], sizeof(value));
    assert(value == 7.25f);
    assert(frame.payload[192] == 0xFDU);
    memcpy(&value, &frame.payload[132], sizeof(value)); assert(isnan(value));
    memcpy(&value, &frame.payload[188], sizeof(value)); assert(value == -7.75f);
}

/** @brief An unresolved opening is invalid even when its motor angle and closure are known. */
static void test_opening_validity_is_separate_from_raw_feedback(void)
{
    BoardLinkFrame_t diagnostics;
    float raw_position;
    discard_test_faults();
    memset(&g_arm_usb,0,sizeof(g_arm_usb));
    g_arm_usb.session.id=1U;test_cdc.TxState=0U;usb_time_ms+=10U;
    published_snapshot.gripper.homed=true;
    published_snapshot.gripper.configured_travel_rad=-8.6f;
    published_snapshot.gripper.opening=NAN;
    published_snapshot.joint_feedback[7].valid=true;
    published_snapshot.motor_feedback[7].valid=true;
    published_snapshot.motor_feedback[7].angle_rad=4.0f;
    published_snapshot.joint_feedback[7].angle_rad=4.0f;
    usb_task_step();
    diagnostics=parse_frame(in_flight + ARM_USB_TORQUE_FRAME_BYTES + ARM_USB_DYNAMICS_FRAME_BYTES,ARM_USB_DIAGNOSTICS_FRAME_BYTES);
    assert((diagnostics.payload[14]&0x80U)==0U);
    memcpy(&raw_position,&diagnostics.payload[79],sizeof(raw_position));
    assert(raw_position==4.0f); /* No opening estimate must never hide valid motor feedback. */
    published_snapshot.gripper.opening=0.5f;
    usb_time_ms+=10U;test_cdc.TxState=0U;UsbTask_OnTxComplete();usb_task_step();
    diagnostics=parse_frame(in_flight + ARM_USB_TORQUE_FRAME_BYTES + ARM_USB_DYNAMICS_FRAME_BYTES,ARM_USB_DIAGNOSTICS_FRAME_BYTES);
    assert((diagnostics.payload[14]&0x80U)!=0U);
}

/** @brief A busy USB preserves every queued group; completion drains FIFO without another sample tick. */
static void test_tx_fifo(void)
{
    uint8_t saved[ARM_USB_TX_GROUP_BYTES];
    uint32_t index;
    float position;
    discard_test_faults();
    memset(&g_arm_usb,0,sizeof(g_arm_usb));
    test_cdc.TxState=0U;usb_time_ms=1000U;
    published_snapshot.joint_feedback[0].valid=true;
    published_snapshot.joint_feedback[0].angle_rad=0.0f;
    usb_task_step();
    assert(g_arm_usb.tx_queue.busy && in_flight==g_arm_usb.tx_queue.in_flight);
    memcpy(saved,in_flight,in_flight_length);
    for(index=1U;index<=ARM_USB_TX_GROUP_COUNT+1U;++index)
    {
        usb_time_ms=1000U+index*10U;
        published_snapshot.joint_feedback[0].angle_rad=(float)index;
        usb_task_step();
        assert(memcmp(saved,in_flight,in_flight_length)==0);
    }
    assert(g_arm_usb.tx_queue.count==ARM_USB_TX_GROUP_COUNT);
    assert(g_arm_usb.stats.tx_overflow_count==1U);
    for(index=1U;index<=ARM_USB_TX_GROUP_COUNT;++index)
    {
        test_cdc.TxState=0U;UsbTask_OnTxComplete();usb_task_step();
        memcpy(&position,&in_flight[8],sizeof(position));
        assert(position==(float)index);
    }
    assert(g_arm_usb.tx_queue.count==0U && g_arm_usb.stats.tx_completed_count==ARM_USB_TX_GROUP_COUNT);
    /* RX overflow clears old queued history but must not overwrite a transfer still in progress. */
    memcpy(saved,in_flight,in_flight_length);
    {
        uint8_t overflow[ARM_USB_RX_RING_BYTES]={0};
        UsbTask_OnRx(overflow,sizeof(overflow));usb_task_step();
        assert(g_arm_usb.tx_queue.busy && memcmp(saved,in_flight,in_flight_length)==0);
    }
    test_cdc.TxState=0U;UsbTask_OnReset();usb_task_step();
    assert(g_arm_usb.session.id==0U && g_arm_usb.tx_queue.count==0U);
    assert(critical_depth==0U);
}

/** @brief A real USB sample delivers one fault before diagnostics, without repetition. */
static void test_structured_fault_frame(void)
{
    const FaultCode_t code = UINT32_C(0x01203031);
    BoardLinkFrame_t frame;
    ArmFaultEvent_t ignored;
    while (ArmFaultSystem_Take(&ignored)) {}
    memset(&g_arm_usb, 0, sizeof(g_arm_usb));
    g_arm_usb.session.id = 7U;
    hUsbDeviceHS.dev_state = USBD_STATE_CONFIGURED;
    hUsbDeviceHS.pClassData = &test_cdc;
    test_cdc.TxState = 0U;
    ArmFaultSystem_Report(7U, 9U, code);
    usb_task_step();
    assert(in_flight_length == ARM_USB_FAULT_FRAME_BYTES + ARM_USB_TORQUE_FRAME_BYTES +
           ARM_USB_DYNAMICS_FRAME_BYTES + ARM_USB_DIAGNOSTICS_FRAME_BYTES);
    frame = parse_frame(in_flight, ARM_USB_FAULT_FRAME_BYTES);
    assert(frame.type == ARM_USB_MESSAGE_FAULT && frame.length == ARM_USB_FAULT_BYTES);
    assert(frame.payload[0] == 7U && frame.payload[4] == 9U && frame.payload[8] != 0U);
    assert(frame.payload[12] == 0x31U && frame.payload[13] == 0x30U &&
           frame.payload[14] == 0x20U && frame.payload[15] == 0x01U);
    frame = parse_frame(in_flight + ARM_USB_FAULT_FRAME_BYTES, ARM_USB_TORQUE_FRAME_BYTES);
    assert(frame.type == ARM_USB_MESSAGE_TORQUE && frame.payload[4] == 7U);
    frame = parse_frame(in_flight + ARM_USB_FAULT_FRAME_BYTES + ARM_USB_TORQUE_FRAME_BYTES, ARM_USB_DYNAMICS_FRAME_BYTES);
    assert(frame.type == ARM_USB_MESSAGE_DYNAMICS && frame.payload[4] == 7U);
    frame = parse_frame(in_flight + ARM_USB_FAULT_FRAME_BYTES + ARM_USB_TORQUE_FRAME_BYTES + ARM_USB_DYNAMICS_FRAME_BYTES,
                        ARM_USB_DIAGNOSTICS_FRAME_BYTES);
    assert(frame.type == ARM_USB_MESSAGE_DIAGNOSTICS);
    test_cdc.TxState = 0U;
    UsbTask_OnTxComplete();
    usb_time_ms += 10U;
    usb_task_step();
    assert(in_flight_length == ARM_USB_TORQUE_FRAME_BYTES + ARM_USB_DYNAMICS_FRAME_BYTES + ARM_USB_DIAGNOSTICS_FRAME_BYTES);
}

/** The operational RX owner recovers missing point zero and fences a closed segment. */
static void test_compact_trajectory(void)
{
    memset(&g_arm_usb, 0, sizeof(g_arm_usb));
    memset(&published_snapshot, 0, sizeof(published_snapshot));
    usb_time_ms = 10U;
    g_arm_usb.session.id = 19U;
    g_arm_usb.session.control_time_ms = usb_time_ms;
    BoardLinkFrame_t key = {.type=ARM_USB_MESSAGE_POINT, .length=72U,
                            .payload={19,0,0,0, 21,0,0,0}};
    /* Exactly one changed float byte: first field, highest mantissa byte (offset 2). */
    BoardLinkFrame_t delta = {.type=ARM_USB_MESSAGE_DELTA, .length=20U,
        .sequence=1U, .payload={19,0,0,0,21,0,0,0,1,0,0,0,20,0,0,0,1,0,4,128}};
    arm_usb_dispatch_frame(&delta);
    assert(g_arm_usb.stream.received == 0U && !g_arm_usb.handoff.control_pending);
    key.sequence = 2U;
    arm_usb_dispatch_frame(&key);
    assert(g_arm_usb.stream.received == 2U);
    arm_usb_run_stream(usb_time_ms);
    ArmTaskCommand_t out = {.enabled=true};
    UsbTask_TakeArmCommand(&out, usb_time_ms);
    assert(out.application_request_update && out.application_request_id == 21U &&
           out.application_trajectory_time_ms == 0U && g_arm_usb.stream.applied == 0U);
    /* Re-send the same key after a lost ACK. It must not restart the controller. */
    key.sequence = 3U;
    arm_usb_dispatch_frame(&key);
    arm_usb_run_stream(usb_time_ms);
    UsbTask_TakeArmCommand(&out, usb_time_ms);
    assert(!out.application_request_update);
    published_snapshot.application_session = 19U;
    published_snapshot.application_request_id = 21U;
    published_snapshot.enabled = published_snapshot.application_accepted = true;
    published_snapshot.application_timed_reference = true;
    arm_usb_run_stream(usb_time_ms);
    assert(g_arm_usb.stream.applied == 1U && !g_arm_usb.handoff.control_pending);
    usb_time_ms += 20U;
    arm_usb_run_stream(usb_time_ms);
    UsbTask_TakeArmCommand(&out, usb_time_ms);
    uint32_t bits = 0;
    memcpy(&bits, out.joint_target_rad, sizeof(bits));
    assert(out.application_request_update && out.application_request_id == 22U &&
           out.application_trajectory_time_ms == 20U && bits == 0x00800000U);
    published_snapshot.application_request_id = 22U;
    arm_usb_run_stream(usb_time_ms);
    assert(g_arm_usb.stream.applied == 2U);
    BoardLinkFrame_t stop = {.type=ARM_USB_MESSAGE_CONTROL, .length=ARM_USB_CONTROL_BYTES,
        .sequence=4U, .payload={19,0,0,0,23,0,0,0,ARM_USB_CONTROL_STOP}};
    arm_usb_dispatch_frame(&stop);
    key.sequence = 5U;
    arm_usb_dispatch_frame(&key);
    arm_usb_run_stream(usb_time_ms);
    UsbTask_TakeArmCommand(&out, usb_time_ms);
    assert(out.application_stop && out.application_request_id == 23U &&
           g_arm_usb.stream.phase == ARM_USB_STREAM_CLOSED);
    ArmUsbPoint_t point;
    memset(&point, 0x55, sizeof(point));
    delta.length--;
    assert(!ArmUsbMessages_DecodePoint(&delta, key.payload+16, &point) && point.session==0x55555555U);
}

/** Verify the fixed wired state, multi-turn wrist and per-drive CAN timestamps. */
static void test_wired_effort_state(void)
{
    uint8_t frame[128], sources[8]={4,4,4,4,4,4,4,255}, completions[8]={2,2,2,2,2,2,2,255};
    uint32_t received[8]={UINT32_MAX,2,1,1,1,1,1,1};
    float q[7]={0}, dq[7]={0}, torque[8]={-1.25f,2.5f,NAN,0,0,0,0,0};
    q[6] = -20.0f;
    size_t n=ArmUsbMessages_EncodeWiredState(9002,3,4,2,255,q,dq,.5f,torque,2,received,
                                            sources,completions,7,frame,sizeof(frame));
    assert(n==96U && frame[3]==0x2d && frame[8+13]==255U);
    assert(frame[34]==0x60 && frame[35]==0x79 && frame[36]==0xfe && frame[37]==0xff);
    assert(frame[54]==6U && frame[55]==255U && frame[56]==244U && frame[57]==1U);
    assert(frame[70]==3U && frame[71]==0U && frame[72]==255U);
    assert(memcmp(frame+78,sources,8)==0 && memcmp(frame+86,completions,8)==0);
    assert(ArmUsbMessages_EncodeWiredState(9002,3,4,2,255,q,dq,.5f,torque,2,received,sources,completions,7,frame,95)==0);
}

/** @brief Verify that CDC callbacks wake the CubeMX task and check both fallback waits. */
static void test_usb_task_notifications(void)
{
    unsigned int before = usb_test_notifications;
    uint8_t byte = 0xa5U;
    UsbTask_OnReset();
    UsbTask_OnRx(&byte, 1U);
    UsbTask_OnTxComplete();
    assert(usb_test_notifications == before + 3U);

    for (uint32_t epoch = 0U; epoch < 2U; ++epoch)
    {
        memset(&g_arm_usb, 0, sizeof(g_arm_usb));
        published_snapshot.tcp_epoch = epoch;
        g_arm_usb.tx_data.arm = published_snapshot;
        if (setjmp(usb_test_blocked) == 0) { UsbTask_Run(); }
        assert(usb_test_wait_ticks == pdMS_TO_TICKS(epoch ? 1U : 10U));
    }
}

int main(void)
{
    /* The new optional diagnostic has its own type; old packet lengths are unchanged. */
    uint8_t trip[36];
    const uint8_t expected[]={5,2,0,0,192,191,0,0,128,191};
    assert(ArmUsbMessages_EncodeMotionTrip(7,1,2,3,5,2,-1.5f,-1.0f,8,trip,sizeof(trip))==sizeof(trip));
    assert(trip[3]==ARM_USB_MESSAGE_MOTION_TRIP && trip[8]==7 && trip[20]==3 &&
           memcmp(trip+24,expected,sizeof(expected))==0);
    assert(ArmUsbMessages_EncodeMotionTrip(7,1,2,3,5,2,-1.5f,-1.0f,8,trip,sizeof(trip)-1U)==0U);
    /* Same baseline in both lengths. Missing extension always decodes to zero. */
    BoardLinkFrame_t contact={0};
    contact.type=ARM_USB_MESSAGE_CONTROL;
    contact.length=ARM_USB_CONTACT_EFFORT_BYTES;
    contact.payload[0]=contact.payload[4]=contact.payload[10]=contact.payload[18]=1;
    contact.payload[8]=ARM_USB_CONTROL_EFFORT;
    contact.payload[38]=0x38; contact.payload[39]=0xff;
    ArmUsbControl_t decoded;
    assert(ArmUsbMessages_DecodeControl(&contact,&decoded) && fabsf(decoded.cart[7]+1.f)<1.e-5f);
    contact.length=ARM_USB_EFFORT_BYTES;
    assert(ArmUsbMessages_DecodeControl(&contact,&decoded) && decoded.cart[7]==0.f);
    contact.length=ARM_USB_CONTACT_EFFORT_BYTES-1;
    assert(!ArmUsbMessages_DecodeControl(&contact,&decoded));
    test_wired_effort_state();
    BoardLinkFrame_t hello = {.type=ARM_USB_MESSAGE_CONTROL,.length=ARM_USB_CONTROL_BYTES,
        .sequence=1U,.payload={41,0,0,0,1,0,0,0,ARM_USB_CONTROL_STOP}};
    arm_usb_dispatch_frame(&hello);
    assert(g_arm_usb.session.id == 41U);
    hello.payload[0]=42U; hello.payload[41]=0U;
    arm_usb_dispatch_frame(&hello);
    assert(g_arm_usb.session.id == 42U);
    memset(&g_arm_usb,0,sizeof(g_arm_usb));
    test_compact_trajectory();
    test_codecs();
    test_structured_fault_frame();
    memset(&g_arm_usb, 0, sizeof(g_arm_usb));
    test_cdc.TxState = 0U;
    test_transport();
    test_owner();
    test_formal_control();
    test_minimal_feedback();
    test_tx_fifo();
    test_opening_validity_is_separate_from_raw_feedback();
    puts("USB: golden vectors, bad commands, persistent TX, fragmentation, CRC recovery, reset and overflow passed");
    test_usb_task_notifications();
    return 0;
}
