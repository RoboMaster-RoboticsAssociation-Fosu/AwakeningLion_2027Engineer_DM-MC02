/**
 * @file test_rc_feedback_time.c
 * @brief Host regression for the actual RC offline check and edge-reset bodies.
 * @note run_rc_time_tests.py includes the production bodies verbatim; UART/DMA
 *       startup is built by the native firmware compiler, not emulated here.
 */
#include "rc_system.h"
#include "arm_fault_system.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dwt.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static RcSystem_t g_rc_system;
static uint32_t test_time_ms;
static uint32_t critical_depth;
static bool next_ms_interrupt_pending;

/* BEGIN host-only time/interrupt boundary. Deliver one valid frame immediately
 * before the outermost critical section; never link this boundary into firmware.
 * Remove it together with these regression tests if they are retired.
 */
uint32_t DWT_GetTimeMs(void)
{
    return test_time_ms;
}

void vPortEnterCritical(void)
{
    if ((critical_depth == 0U) && next_ms_interrupt_pending)
    {
        next_ms_interrupt_pending = false;
        ++test_time_ms;
        g_rc_system.receive.last_valid_time_ms = test_time_ms;
        g_rc_system.receive.has_valid_frame = 1U;
        g_rc_system.receive.ready = 1U;
        remote_ctrl.rc.ch[0] = 150;
        remote_ctrl.rc_lost = false;
        g_rc_system.sources.physical = remote_ctrl;
    }
    ++critical_depth;
}

void vPortExitCritical(void)
{
    assert(critical_depth != 0U);
    --critical_depth;
}
/* END host-only time/interrupt boundary. */

#undef __DMB
#define __DMB() ((void)0)
static void RC_ResetEdgeState(void);
#include "rc_time_production.inc"

/** @brief Give each test an already valid, idle receiver and a known input snapshot. */
static void reset_fixture(uint32_t now_ms, uint32_t received_ms)
{
    memset(&g_rc_system, 0, sizeof(g_rc_system));
    memset(&remote_ctrl, 0, sizeof(remote_ctrl));
    test_time_ms = now_ms;
    critical_depth = 0U;
    next_ms_interrupt_pending = false;
    g_rc_system.receive.has_valid_frame = 1U;
    g_rc_system.receive.ready = 1U;
    g_rc_system.receive.last_valid_time_ms = received_ms;
    g_rc_system.edge.valid = 1U;
    remote_ctrl.rc.ch[0] = 150;
    g_rc_system.sources.physical = remote_ctrl;
    g_rc_system.sources.active = RC_SOURCE_PHYSICAL;
    g_rc_system.sources.rearm_required = false;
    Remote_Edge_Reset();
}

/** @brief The ISR may publish at now+1 before the task enters its critical section. */
static void test_interrupt_after_task_time(void)
{
    reset_fixture(100U, 100U);
    next_ms_interrupt_pending = true;
    const uint32_t checked_time_ms = RC_UpdateOfflineState();
    assert(!next_ms_interrupt_pending);
    assert(checked_time_ms == 101U);
    assert(!remote_ctrl.rc_lost);
    assert(remote_ctrl.rc.ch[0] == 150);
    assert(g_rc_system.receive.ready == 1U);
    assert(g_rc_system.edge.valid == 1U);
    assert(critical_depth == 0U);

    /* Reproduce the same ordering at the initial 0 -> 1 ms boundary. */
    reset_fixture(0U, 0U);
    g_rc_system.receive.has_valid_frame = 0U;
    next_ms_interrupt_pending = true;
    (void)RC_UpdateOfflineState();
    assert(!remote_ctrl.rc_lost && g_rc_system.receive.ready == 1U);
}

/** @brief Preserve the real offline threshold and initial no-frame behavior. */
static void test_offline_boundary(void)
{
    reset_fixture(300U, 100U);
    (void)RC_UpdateOfflineState();
    assert(!remote_ctrl.rc_lost);
    assert(remote_ctrl.rc.ch[0] == 150);
    test_time_ms = 301U;
    (void)RC_UpdateOfflineState();
    assert(remote_ctrl.rc_lost);
    assert(remote_ctrl.rc.ch[0] == 0);
    assert(g_rc_system.receive.ready == 0U && g_rc_system.edge.valid == 0U);
    assert(critical_depth == 0U);

    reset_fixture(0U, 0U);
    g_rc_system.receive.has_valid_frame = 0U;
    (void)RC_UpdateOfflineState();
    assert(remote_ctrl.rc_lost && g_rc_system.receive.ready == 0U);
}

/** @brief Unsigned subtraction still measures elapsed time across uint32 rollover. */
static void test_counter_wrap(void)
{
    reset_fixture(20U, UINT32_MAX - 10U);
    (void)RC_UpdateOfflineState();
    assert(!remote_ctrl.rc_lost); /* 31 ms elapsed. */
    test_time_ms = 201U;
    (void)RC_UpdateOfflineState();
    assert(remote_ctrl.rc_lost); /* 212 ms elapsed. */
}

/** @brief Build real DBUS channel/switch bytes independently of the production decoder. */
static void remote_frame(uint8_t frame[18], uint8_t sw2)
{
    const uint64_t channels = 1024ULL | (1024ULL << 11U) | (1024ULL << 22U) | (1024ULL << 33U);
    unsigned index;
    memset(frame, 0, 18U);
    for (index=0U; index<6U; ++index) { frame[index] = (uint8_t)(channels >> (index*8U)); }
    frame[5] |= (uint8_t)((RC_SW_MID << 6U) | (sw2 << 4U));
    frame[16]=0U;frame[17]=4U;
}

/** @brief Exercise actual source arbitration/DBUS/edge logic; only time is synthetic. */
static void test_web_source(void)
{
    uint8_t frame[18];
    RcSystemSourceStatus_t status;
    RC_EdgeCursor_t cursor;
    uint32_t generation;
    reset_fixture(1000U,0U);
    remote_frame(frame,RC_SW_UP);
    assert(RcSystem_OnWebRemote(frame,10U,1U,true));
    (void)RC_UpdateOfflineState();
    RcSystem_ReadSourceStatus(&status);
    assert(status.source==RC_SOURCE_WEB && status.rearm_required && remote_ctrl.rc.s[1]==RC_SW_DOWN);
    generation=status.generation;
    assert(!RcSystem_OnWebRemote(frame,10U,1U,true)); /* Duplicate cannot refresh the lease. */
    remote_frame(frame,RC_SW_DOWN);
    assert(RcSystem_OnWebRemote(frame,10U,2U,true));(void)RC_UpdateOfflineState();
    Remote_EdgeCursor_Init(&cursor);
    remote_frame(frame,RC_SW_UP);
    assert(RcSystem_OnWebRemote(frame,10U,3U,true));(void)RC_UpdateOfflineState();
    Remote_EdgeCursor_Poll(&cursor);
    assert(RC_SWITCH_MOVED_TO_UP(cursor.switch_edges[1]));
    RcSystem_ReadSourceStatus(&status);assert(!status.rearm_required);
    /* Physical input wins, even while fresh web packets continue to arrive. */
    RC_ProcessDmaFrame(frame);(void)RC_UpdateOfflineState();
    RcSystem_ReadSourceStatus(&status);
    assert(status.source==RC_SOURCE_PHYSICAL && status.generation>generation && status.rearm_required);
    assert(remote_ctrl.rc.s[1]==RC_SW_DOWN);
    test_time_ms+=201U;(void)RC_UpdateOfflineState();
    assert(remote_ctrl.rc_lost);
    remote_frame(frame,RC_SW_UP);
    assert(RcSystem_OnWebRemote(frame,20U,1U,true));(void)RC_UpdateOfflineState();
    RcSystem_ReadSourceStatus(&status);assert(status.rearm_required && status.source==RC_SOURCE_WEB);
    assert(RcSystem_OnWebRemote(frame,20U,2U,false));(void)RC_UpdateOfflineState();
    assert(remote_ctrl.rc_lost);
    RcSystem_ClearWebRemote();
    frame[5]=0U;
    assert(!RcSystem_OnWebRemote(frame,30U,1U,true));
}

int main(void)
{
    test_interrupt_after_task_time();
    test_offline_boundary();
    test_counter_wrap();
    test_web_source();
    puts("PASS: RC next-ms ISR, startup, true timeout, threshold and uint32 wrap");
    return 0;
}
