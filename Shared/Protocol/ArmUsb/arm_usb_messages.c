/** @file arm_usb_messages.c @brief 八轴目标解码和实际反馈的逐字段序列化。 */
#include "arm_usb_messages.h"

#include <float.h>
#include <limits.h>
#include <math.h>
#include <string.h>

/* C99 编译期约束；帧中每个 float 必须准确占用四个字节。 */
typedef char ArmUsbFloatFormatCheck[
    (CHAR_BIT == 8 && sizeof(float) == 4U && FLT_RADIX == 2 &&
     FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128) ? 1 : -1];

/** @brief 读取未对齐的小端浮点，不违反有效类型规则。 */
static float arm_usb_read_float(const uint8_t *bytes)
{
    uint32_t bits = (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8U) |
                    ((uint32_t)bytes[2] << 16U) | ((uint32_t)bytes[3] << 24U);
    float value;

    memcpy(&value, &bits, sizeof(value));
    return value;
}

/** @brief 浮点对象表示经 memcpy 搬运，再显式按小端排列。 */
static void arm_usb_write_float(uint8_t *bytes, float value)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));
    bytes[0] = (uint8_t)bits;
    bytes[1] = (uint8_t)(bits >> 8U);
    bytes[2] = (uint8_t)(bits >> 16U);
    bytes[3] = (uint8_t)(bits >> 24U);
}

bool ArmUsbMessages_DecodeCommand(const BoardLinkFrame_t *frame, ArmUsbCommand_t *command)
{
    ArmUsbCommand_t decoded;
    uint32_t joint;

    if ((frame == NULL) || (command == NULL) ||
        (frame->type != ARM_USB_MESSAGE_COMMAND) || (frame->length != ARM_USB_COMMAND_BYTES))
    {
        return false;
    }
    for (joint = 0U; joint < ARM_USB_JOINT_COUNT; ++joint)
    {
        decoded.target_angle_rad[joint] = arm_usb_read_float(&frame->payload[joint * 4U]);
        if (!isfinite(decoded.target_angle_rad[joint]))
        {
            return false;
        }
    }
    *command = decoded;
    return true;
}

size_t ArmUsbMessages_EncodeFeedback(const ArmUsbFeedback_t *feedback,
                                      uint16_t command_sequence,
                                      uint8_t *output, size_t capacity)
{
    uint8_t payload[ARM_USB_FEEDBACK_BYTES];
    uint32_t joint;

    if ((feedback == NULL) || (output == NULL) || (capacity < ARM_USB_FEEDBACK_FRAME_BYTES))
    {
        return 0U;
    }
    for (joint = 0U; joint < ARM_USB_JOINT_COUNT; ++joint)
    {
        if (((feedback->load_valid_mask & (uint8_t)(1U << joint)) != 0U) &&
            !isfinite(feedback->load_torque_nm[joint]))
        {
            return 0U;
        }
        arm_usb_write_float(&payload[joint * 4U], feedback->angle_rad[joint]);
        arm_usb_write_float(&payload[32U + joint * 4U], feedback->velocity_rad_s[joint]);
        arm_usb_write_float(&payload[64U + joint * 4U], feedback->load_torque_nm[joint]);
    }
    payload[96] = feedback->load_valid_mask;
    return BoardLinkProtocol_Encode(ARM_USB_MESSAGE_FEEDBACK, command_sequence,
                                    payload, ARM_USB_FEEDBACK_BYTES, output, capacity);
}

/** @brief 线协议整数显式小端读写，支持未对齐字段。 */
static uint32_t arm_usb_read_u32(const uint8_t *bytes)
{
    return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8U) |
           ((uint32_t)bytes[2] << 16U) | ((uint32_t)bytes[3] << 24U);
}

static void arm_usb_write_u32(uint8_t *bytes, uint32_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8U);
    bytes[2] = (uint8_t)(value >> 16U);
    bytes[3] = (uint8_t)(value >> 24U);
}

bool ArmUsbMessages_DecodePoint(const BoardLinkFrame_t *frame, const uint8_t *base, ArmUsbPoint_t *point)
{
    ArmUsbPoint_t decoded;
    if (frame == NULL || point == NULL || frame->length < ARM_USB_STREAM_PREFIX) { return false; }
    const uint8_t *data = frame->payload + ARM_USB_STREAM_PREFIX;
    size_t length = (size_t)frame->length - ARM_USB_STREAM_PREFIX;
    decoded.session = arm_usb_read_u32(frame->payload);
    decoded.segment = arm_usb_read_u32(frame->payload + 4);
    decoded.index = arm_usb_read_u32(frame->payload + 8);
    decoded.time_ms = arm_usb_read_u32(frame->payload + 12);
    if (!decoded.session || !decoded.segment || decoded.index > UINT32_MAX - decoded.segment ||
        (decoded.index == 0U) != (decoded.time_ms == 0U)) { return false; }
    if (frame->type == ARM_USB_MESSAGE_POINT && length == ARM_USB_STREAM_VALUES)
    {
        memcpy(decoded.values, data, sizeof(decoded.values));
    }
    else if (frame->type == ARM_USB_MESSAGE_DELTA && base != NULL && length >= 2U &&
             length < ARM_USB_STREAM_VALUES && decoded.index % ARM_USB_STREAM_BLOCK != 0U)
    {
        unsigned fields = (unsigned)data[0] | ((unsigned)data[1] << 8);
        if ((fields >> 14) != 0U) { return false; }
        unsigned changed = 0;
        for (unsigned bits = fields; bits; bits >>= 1) { changed += bits & 1U; }
        size_t cursor = 2U + (changed + 1U) / 2U;
        if (cursor > length) { return false; }
        memcpy(decoded.values, base, sizeof(decoded.values));
        unsigned n = 0;
        for (unsigned field = 0; field < 14U; field++)
        {
            if (!(fields & (1U << field))) { continue; }
            unsigned mask = ((unsigned)data[2U + n / 2U] >> (4U * (n % 2U))) & 15U;
            n++;
            if (!mask) { return false; }
            for (unsigned k = 0; k < 4U; k++)
            {
                if (!(mask & (1U << k))) { continue; }
                if (cursor >= length) { return false; }
                decoded.values[4U * field + k] ^= data[cursor++];
            }
        }
        if (cursor != length) { return false; }
    }
    else { return false; }
    for (unsigned i = 0; i < 14U; i++)
    {
        if (!isfinite(arm_usb_read_float(decoded.values + i * 4U))) { return false; }
    }
    *point = decoded;
    return true;
}

void ArmUsbMessages_PointControl(const ArmUsbPoint_t *point, ArmUsbControl_t *control)
{
    *control = (ArmUsbControl_t){.session=point->session, .request_id=point->segment + point->index,
        .trajectory_time_ms=point->time_ms, .action=ARM_USB_CONTROL_TIMED_REFERENCE, .target_mask=127U};
    for (unsigned i = 0; i < 7U; i++)
    {
        control->joint_rad[i] = arm_usb_read_float(point->values + i * 4U);
        control->joint_velocity_rad_s[i] = arm_usb_read_float(point->values + (7U+i) * 4U);
    }
}

size_t ArmUsbMessages_EncodeProgress(uint32_t session, uint32_t segment, uint32_t received,
    uint32_t applied, ArmUsbStreamPhase_e phase, uint32_t fault, uint16_t sequence, uint8_t *output, size_t capacity)
{
    uint8_t body[21];
    arm_usb_write_u32(body, session);
    arm_usb_write_u32(body + 4, segment);
    arm_usb_write_u32(body + 8, received);
    arm_usb_write_u32(body + 12, applied);
    body[16] = (uint8_t)phase;
    arm_usb_write_u32(body + 17, fault);
    return BoardLinkProtocol_Encode(ARM_USB_MESSAGE_PROGRESS, sequence, body, sizeof(body), output, capacity);
}

bool ArmUsbMessages_DecodeControl(const BoardLinkFrame_t *frame, ArmUsbControl_t *control)
{
    ArmUsbControl_t decoded = {0};
    uint32_t joint;
    const bool contact = frame && frame->length == ARM_USB_CONTACT_EFFORT_BYTES;
    if (frame == NULL || control == NULL || frame->type != ARM_USB_MESSAGE_CONTROL ||
        (!contact && frame->length != ARM_USB_CONTROL_BYTES && frame->length != ARM_USB_HOME_CONTROL_BYTES &&
         frame->length != ARM_USB_TIMED_CONTROL_BYTES && frame->length != ARM_USB_CARTESIAN_BYTES && frame->length != ARM_USB_EFFORT_BYTES)) { return false; }
    decoded.session = arm_usb_read_u32(&frame->payload[0]);
    decoded.request_id = arm_usb_read_u32(&frame->payload[4]);
    decoded.action = frame->payload[8];
    decoded.target_mask = frame->payload[9];
    if (decoded.action == ARM_USB_CONTROL_EFFORT || decoded.action == ARM_USB_CONTROL_HOST_LOAD ||
        frame->length == ARM_USB_EFFORT_BYTES || contact) {
        if (!decoded.session || !decoded.request_id ||
            (decoded.action != ARM_USB_CONTROL_EFFORT && decoded.action != ARM_USB_CONTROL_HOST_LOAD) ||
            decoded.target_mask || (!contact && frame->length != ARM_USB_EFFORT_BYTES) ||
            (contact && decoded.action == ARM_USB_CONTROL_HOST_LOAD)) { return false; }
        decoded.cart_epoch = arm_usb_read_u32(frame->payload + 10);
        decoded.cart_stamp = arm_usb_read_u32(frame->payload + 14);
        decoded.cart_revision = arm_usb_read_u32(frame->payload + 18);
        if (!decoded.cart_epoch || !decoded.cart_revision) { return false; }
        for (unsigned i=0; i<7; ++i) {
            const uint8_t *p = frame->payload + 22 + 2*i;
            int32_t code = p[0] | ((int32_t)p[1]<<8);
            decoded.cart[i] = (float)(code >= 32768 ? code-65536 : code)*0.005f;
        }
        if (contact) {
            for (unsigned i=0; i<7; ++i) {
                const uint8_t *p = frame->payload + ARM_USB_EFFORT_BYTES + i*2;
                int32_t code = p[0] | ((int32_t)p[1]<<8);
                decoded.cart[7+i] = (float)(code >= 32768 ? code-65536 : code)*0.005f;
            }
        }
        unsigned jaw = frame->payload[36] | ((unsigned)frame->payload[37]<<8);
        if (jaw > 10000U && jaw != 65535U) { return false; }
        decoded.value = jaw == 65535U ? -1.0f : (float)jaw*0.0001f;
        *control = decoded;
        return true;
    }
    if (decoded.action == ARM_USB_CONTROL_CARTESIAN || frame->length == ARM_USB_CARTESIAN_BYTES)
    {
        if (!decoded.session || !decoded.request_id || decoded.action != ARM_USB_CONTROL_CARTESIAN ||
            decoded.target_mask || frame->length != ARM_USB_CARTESIAN_BYTES) { return false; }
        decoded.cart_epoch = arm_usb_read_u32(frame->payload + 10);
        decoded.cart_stamp = arm_usb_read_u32(frame->payload + 14);
        decoded.cart_revision = arm_usb_read_u32(frame->payload + 18);
        for (unsigned i = 0; i < 27; ++i) {
            decoded.cart[i] = arm_usb_read_float(frame->payload + 22 + 4*i);
            if (!isfinite(decoded.cart[i])) { return false; }
        }
        if (!decoded.cart_epoch || !decoded.cart_revision || decoded.cart[26] < 0 || decoded.cart[26] > 1)
        { return false; }
        *control = decoded;
        return true;
    }
    if (decoded.session == 0U || decoded.request_id == 0U || decoded.action > ARM_USB_CONTROL_TORQUE_MODE ||
        decoded.action == ARM_USB_CONTROL_CAPTURE_OPEN) { return false; }
    for (joint = 0U; joint < 7U; ++joint)
    {
        decoded.joint_rad[joint] = arm_usb_read_float(&frame->payload[10U + joint * 4U]);
        if (!isfinite(decoded.joint_rad[joint])) { return false; }
    }
    decoded.value = arm_usb_read_float(&frame->payload[38]);
    if (!isfinite(decoded.value)) { return false; }
    if (frame->length == ARM_USB_HOME_CONTROL_BYTES)
    {
        if (decoded.action != ARM_USB_CONTROL_HOME) { return false; }
        for (joint = 0U; joint < 7U; ++joint)
        {
            decoded.home_parameters[joint] = arm_usb_read_float(&frame->payload[42U + joint * 4U]);
            if (!isfinite(decoded.home_parameters[joint])) { return false; }
        }
        decoded.home_contact_duration_ms = arm_usb_read_u32(&frame->payload[70]);
        decoded.home_timeout_ms = arm_usb_read_u32(&frame->payload[74]);
        decoded.home_parameters_present = true;
    }
    if (decoded.action == ARM_USB_CONTROL_TIMED_REFERENCE)
    {
        if (frame->length != ARM_USB_TIMED_CONTROL_BYTES || decoded.target_mask != 0x7FU)
        { return false; }
        decoded.trajectory_time_ms = arm_usb_read_u32(&frame->payload[42]);
        for (joint = 0U; joint < 7U; ++joint)
        {
            decoded.joint_velocity_rad_s[joint] = arm_usb_read_float(&frame->payload[46U + joint * 4U]);
            if (!isfinite(decoded.joint_velocity_rad_s[joint])) { return false; }
        }
    }
    else if (frame->length == ARM_USB_TIMED_CONTROL_BYTES) { return false; }
    else if (decoded.action == ARM_USB_CONTROL_TARGET)
    {
        if (decoded.target_mask == 0U || ((decoded.target_mask & 0x80U) != 0U &&
            (decoded.value < 0.0f || decoded.value > 1.0f))) { return false; }
    }
    else if (decoded.action == ARM_USB_CONTROL_DRIVE_TARGET)
    {
        /* 驱动角目标使用独立动作，不能把任意rad临时塞进0~1开度字段。 */
        if ((decoded.target_mask & 0x80U) == 0U) { return false; }
    }
    else if (decoded.action == ARM_USB_CONTROL_MOTOR_TARGET)
    {
        if (decoded.target_mask == 0U ||
            (decoded.target_mask & (uint8_t)(decoded.target_mask - 1U)) != 0U) { return false; }
    }
    else if (decoded.action == ARM_USB_CONTROL_SET_ZERO)
    {
        /* 逐电机标零，与既有 DebugLink set_zero 共用 owner 动作。 */
        if (decoded.target_mask == 0U ||
            (decoded.target_mask & (uint8_t)(decoded.target_mask - 1U)) != 0U) { return false; }
    }
    else if (decoded.target_mask != 0U) { return false; }
    if (decoded.action == ARM_USB_CONTROL_TORQUE_MODE &&
        decoded.value != 0.0f && decoded.value != 1.0f && decoded.value != 2.0f &&
        !(decoded.value >= 16.0f && decoded.value <= 31.0f && decoded.value == (float)(uint8_t)decoded.value)) { return false; }
    *control = decoded;
    return true;
}

/** Compact, independent state sample. Invalid measurements clear the validity mask. */
static size_t arm_usb_fill_effort_state(uint32_t stamp, uint32_t session, uint32_t epoch,
    uint8_t phase, uint8_t valid, const float position[7], const float velocity[7],
    float opening, uint8_t *body)
{
    size_t offset = 14U;
    arm_usb_write_u32(body,stamp); arm_usb_write_u32(body+4,session); arm_usb_write_u32(body+8,epoch);
    body[12] = phase;
    for (unsigned i=0; i<14; ++i) {
        float scaled = i<7 ? position[i]*5000.0f : velocity[i-7]*1000.0f;
        if (i == 6U) {
            /* Float32 represents 2^31 exactly. Check before the signed conversion. */
            if (!(scaled >= -2147483648.0f && scaled < 2147483648.0f)) {
                valid &= (uint8_t)~(1U << i);
                scaled = 0.0f;
            }
            arm_usb_write_u32(body + offset, (uint32_t)(int32_t)roundf(scaled));
            offset += 4U;
            continue;
        }
        if (!(fabsf(scaled)<=32767.0f)) { valid &= (uint8_t)~(1U<<(i%7)); scaled=0; }
        uint16_t code = (uint16_t)(int16_t)roundf(scaled);
        body[offset++]=(uint8_t)code; body[offset++]=(uint8_t)(code>>8);
    }
    if (!(fabsf(opening)<=3.2767f)) { valid &= 0x7FU; opening=0; }
    uint16_t jaw=(uint16_t)(int16_t)roundf(opening*10000.0f);
    body[13]=valid; body[offset++]=(uint8_t)jaw; body[offset++]=(uint8_t)(jaw>>8);
    return offset;
}

size_t ArmUsbMessages_EncodeHostLoadState(uint32_t stamp, uint32_t session, uint32_t epoch, uint32_t receipt,
    uint8_t valid, uint8_t limited, const float applied[7], const float base[8],
    uint16_t sequence, uint8_t *out, size_t capacity)
{
    uint8_t body[ARM_USB_HOST_LOAD_STATE_BYTES];
    arm_usb_write_u32(body, stamp);
    arm_usb_write_u32(body + 4, session);
    arm_usb_write_u32(body + 8, epoch);
    arm_usb_write_u32(body + 12, receipt);
    body[16] = valid;
    body[17] = limited;
    for (unsigned i = 0; i < 7; ++i) { arm_usb_write_float(body + 18 + 4*i, applied[i]); }
    for (unsigned i = 0; i < 8; ++i) { arm_usb_write_float(body + 46 + 4*i, base[i]); }
    return BoardLinkProtocol_Encode(ARM_USB_MESSAGE_HOST_LOAD_STATE, sequence, body, sizeof(body), out, capacity);
}

size_t ArmUsbMessages_EncodeWiredState(uint32_t stamp, uint32_t session, uint32_t epoch,
    uint8_t phase, uint8_t valid, const float position[7], const float velocity[7], float opening,
    const float torque[8], uint32_t motor_clock_ms, const uint32_t received_ms[8], const uint8_t tx_source_age[8],
    const uint8_t tx_completion_ms[8], uint16_t sequence, uint8_t *out, size_t capacity)
{
    uint8_t body[ARM_USB_WIRED_STATE_BYTES];
    size_t offset = arm_usb_fill_effort_state(stamp, session, epoch, phase, valid, position, velocity, opening, body);
    for (unsigned i = 0; i < 8U; ++i) {
        float scaled = torque[i] * 200.0f;
        uint32_t age = motor_clock_ms - received_ms[i];
        /* Unavailable torque only invalidates its observation, never the joint position. */
        bool usable = (valid & (1U << i)) != 0U && fabsf(scaled) <= 32767.0f && age < 255U;
        uint16_t code = usable ? (uint16_t)(int16_t)roundf(scaled) : 0U;
        body[offset + 2U*i] = (uint8_t)code;
        body[offset + 2U*i + 1U] = (uint8_t)(code >> 8);
        body[offset + 16U + i] = usable ? (uint8_t)age : 255U;
    }
    memcpy(body + offset + 24U, tx_source_age, 8U);
    memcpy(body + offset + 32U, tx_completion_ms, 8U);
    return BoardLinkProtocol_Encode(ARM_USB_MESSAGE_WIRED_STATE, sequence, body, sizeof(body), out, capacity);
}

size_t ArmUsbMessages_EncodeMotionTrip(uint32_t stamp, uint32_t session, uint32_t epoch,
    uint32_t event_stamp, uint8_t axis, uint8_t kind, float measured, float boundary,
    uint16_t sequence, uint8_t *out, size_t capacity)
{
    uint8_t body[ARM_USB_MOTION_TRIP_BYTES];
    arm_usb_write_u32(body,stamp);
    arm_usb_write_u32(body+4,session);
    arm_usb_write_u32(body+8,epoch);
    arm_usb_write_u32(body+12,event_stamp);
    body[16]=axis; body[17]=kind;
    arm_usb_write_float(body+18,measured);
    arm_usb_write_float(body+22,boundary);
    return BoardLinkProtocol_Encode(ARM_USB_MESSAGE_MOTION_TRIP,sequence,body,sizeof(body),out,capacity);
}

size_t ArmUsbMessages_EncodeCartesian(uint32_t stamp, uint32_t session, uint32_t epoch,
    uint32_t accepted, uint32_t revision, const uint8_t flags[4], const float sent[8],
    const float caps[8], uint16_t seq, uint8_t *out, size_t capacity)
{
    uint8_t body[ARM_USB_CARTESIAN_STATE_BYTES];
    const uint32_t header[] = {stamp, session, epoch, accepted, revision};
    for (unsigned i=0; i<5; ++i) { arm_usb_write_u32(body+4*i,header[i]); }
    memcpy(body+20,flags,4);
    for (unsigned i=0; i<8; ++i) {
        arm_usb_write_float(body+24+4*i,sent[i]);
        arm_usb_write_float(body+56+4*i,caps[i]);
    }
    return BoardLinkProtocol_Encode(ARM_USB_MESSAGE_CARTESIAN,seq,body,sizeof(body),out,capacity);
}

size_t ArmUsbMessages_EncodeDiagnostics(const ArmUsbDiagnostics_t *feedback, uint16_t sequence,
                                        uint8_t *output, size_t capacity)
{
    uint8_t payload[ARM_USB_DIAGNOSTICS_BYTES];
    uint32_t joint;
    if (feedback == NULL || output == NULL || capacity < ARM_USB_DIAGNOSTICS_FRAME_BYTES ||
        feedback->remote_source > 2U) { return 0U; }
    arm_usb_write_u32(&payload[0], feedback->time_ms);
    arm_usb_write_u32(&payload[4], feedback->session);
    arm_usb_write_u32(&payload[8], feedback->applied_request_id);
    payload[12] = feedback->phase;
    payload[13] = feedback->flags;
    payload[14] = feedback->valid_mask;
    for (joint = 0U; joint < ARM_USB_JOINT_COUNT; ++joint)
    {
        arm_usb_write_float(&payload[15U + joint * 4U], feedback->position[joint]);
        arm_usb_write_float(&payload[47U + joint * 4U], feedback->applied_target[joint]);
        payload[91U + joint] = feedback->motor_link[joint];
        bool valid = (feedback->motion_feedback_mask & (uint8_t)(1U << joint)) != 0U;
        if (valid && (!isfinite(feedback->velocity_rad_s[joint]) ||
                      !isfinite(feedback->feedback_torque_nm[joint]))) { return 0U; }
        arm_usb_write_float(&payload[128U + joint * 4U], valid ? feedback->velocity_rad_s[joint] : NAN);
        arm_usb_write_float(&payload[160U + joint * 4U], valid ? feedback->feedback_torque_nm[joint] : NAN);
    }
    arm_usb_write_float(&payload[79], feedback->grip_drive_rad);
    arm_usb_write_float(&payload[83], feedback->grip_drive_target_rad);
    arm_usb_write_float(&payload[87], feedback->closed_coordinate_rad);
    payload[99] = feedback->motor_fault_mask;
    arm_usb_write_u32(&payload[100], feedback->remote_generation);
    payload[104] = feedback->remote_source;
    payload[105] = feedback->physical_live ? 1U : 0U;
    payload[106] = feedback->web_live ? 1U : 0U;
    payload[107] = feedback->rearm_required ? 1U : 0U;
    /* 临时归零诊断扩展；接触判断故障定位后移除。 */
    arm_usb_write_float(&payload[108], feedback->home_closing_torque_nm);
    arm_usb_write_float(&payload[112], feedback->home_relative_speed_rad_s);
    arm_usb_write_u32(&payload[116], feedback->home_contact_elapsed_ms);
    arm_usb_write_u32(&payload[120], feedback->home_contact_flags | ARM_USB_TIMED_REFERENCE_CAPABILITY | ARM_USB_STREAM_CAPABILITY);
    arm_usb_write_u32(&payload[124], 3U);
    payload[192] = feedback->motion_feedback_mask;
    return BoardLinkProtocol_Encode(ARM_USB_MESSAGE_DIAGNOSTICS, sequence,
        payload, ARM_USB_DIAGNOSTICS_BYTES, output, capacity);
}

size_t ArmUsbMessages_EncodeTorque(uint32_t stamp, uint32_t session, uint8_t mode, uint8_t valid,
                                  const float gravity[8], const float closed[8], const float total[8],
                                  uint16_t sequence, uint8_t *output, size_t capacity)
{
    uint8_t payload[ARM_USB_TORQUE_BYTES];
    if (session == 0U || (mode > 2U && (mode < 16U || mode > 31U)) || gravity == NULL || closed == NULL || total == NULL) { return 0U; }
    arm_usb_write_u32(&payload[0], stamp);
    arm_usb_write_u32(&payload[4], session);
    payload[8] = mode;
    payload[9] = valid;
    for (uint32_t joint = 0U; joint < ARM_USB_JOINT_COUNT; ++joint)
    {
        bool available = (valid & (uint8_t)(1U << joint)) != 0U;
        if (available && (!isfinite(gravity[joint]) || !isfinite(closed[joint]) || !isfinite(total[joint])))
        { return 0U; }
        arm_usb_write_float(&payload[10U + joint * 4U], available ? gravity[joint] : NAN);
        arm_usb_write_float(&payload[42U + joint * 4U], available ? closed[joint] : NAN);
        arm_usb_write_float(&payload[74U + joint * 4U], available ? total[joint] : NAN);
    }
    return BoardLinkProtocol_Encode(mode <= 2U ? ARM_USB_MESSAGE_TORQUE : ARM_USB_MESSAGE_SELECTED_TORQUE, sequence, payload, sizeof(payload), output, capacity);
}

size_t ArmUsbMessages_EncodeDynamics(uint32_t stamp, uint32_t session, uint8_t valid,
                                     const float friction[8], const float inertia[8], uint16_t sequence,
                                     uint8_t *output, size_t capacity)
{
    uint8_t payload[ARM_USB_DYNAMICS_BYTES];
    if (session == 0U || friction == NULL || inertia == NULL) { return 0U; }
    arm_usb_write_u32(payload, stamp);
    arm_usb_write_u32(payload + 4U, session);
    payload[8] = valid;
    for (uint32_t i = 0U; i < ARM_USB_JOINT_COUNT; ++i)
    {
        bool available = (valid & (uint8_t)(1U << i)) != 0U;
        if (available && (!isfinite(friction[i]) || !isfinite(inertia[i]))) { return 0U; }
        arm_usb_write_float(payload + 9U + i * 4U, available ? friction[i] : NAN);
        arm_usb_write_float(payload + 41U + i * 4U, available ? inertia[i] : NAN);
    }
    return BoardLinkProtocol_Encode(ARM_USB_MESSAGE_DYNAMICS, sequence, payload, sizeof(payload), output, capacity);
}

size_t ArmUsbMessages_EncodeFault(uint32_t session, uint32_t request_id, uint32_t event_id,
                                  FaultCode_t code, uint16_t sequence, uint8_t *output, size_t capacity)
{
    uint8_t payload[ARM_USB_FAULT_BYTES];
    if (session == 0U || event_id == 0U || code == FAULT_NONE) { return 0U; }
    arm_usb_write_u32(&payload[0], session);
    arm_usb_write_u32(&payload[4], request_id);
    arm_usb_write_u32(&payload[8], event_id);
    arm_usb_write_u32(&payload[12], code);
    return BoardLinkProtocol_Encode(ARM_USB_MESSAGE_FAULT, sequence,
        payload, sizeof(payload), output, capacity);
}

bool ArmUsbMessages_DecodeRemote(const BoardLinkFrame_t *frame, ArmUsbRemote_t *remote)
{
    ArmUsbRemote_t decoded;
    if (frame == NULL || remote == NULL || frame->type != ARM_USB_MESSAGE_REMOTE ||
        frame->length != ARM_USB_REMOTE_BYTES || frame->payload[12] > 1U) { return false; }
    decoded.session = arm_usb_read_u32(&frame->payload[0]);
    decoded.controller = arm_usb_read_u32(&frame->payload[4]);
    decoded.sequence = arm_usb_read_u32(&frame->payload[8]);
    if (decoded.session == 0U || decoded.controller == 0U || decoded.sequence == 0U) { return false; }
    decoded.active = frame->payload[12] != 0U;
    memcpy(decoded.dbus, &frame->payload[13], sizeof(decoded.dbus));
    *remote = decoded;
    return true;
}

