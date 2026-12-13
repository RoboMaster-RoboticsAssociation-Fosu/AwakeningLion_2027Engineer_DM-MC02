/**
 ******************************************************************************
 * @file    ins_task.c
 * @version V1.0.0
 * @date    2026.03.04
 * @brief   姿态解算任务功能实现
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * *
 ******************************************************************************
 */

/* Includes ---------------------------------------------------------------- */
#include "ins_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dwt.h"
#include "mahony_filter.h"
#include "BMI088driver.h"
#include "BMI088Middleware.h"
#include "BMI088reg.h"
#include "cmsis_os2.h"

/* Defines ----------------------------------------------------------------- */
/* 1 ms Tick 下每轮计划间隔为 2 Tick，实现目标频率 500 Hz。 */
#define INS_TASK_FREQUENCY_HZ 500U
#define INS_TASK_PERIOD_S (1.0F / INS_TASK_FREQUENCY_HZ)
#define INS_WARMUP_TIME_MS 5000U
#define INS_BMI088_SPI_TIMEOUT_MS 2U
#define INS_BMI088_RETRY_DELAY_MS 10U

/** @brief 本地传感器数组的轴索引，不向公共头文件暴露通用 X/Y/Z 宏。 */
enum
{
    INS_AXIS_X = 0,
    INS_AXIS_Y,
    INS_AXIS_Z
};

/* Global variable --------------------------------------------------------- */
INS_t INS; // 姿态信息结构体变量

struct MAHONY_FILTER_t mahony;    // Mahony滤波器结构体
Axis3f Gyro, Accel;               // 陀螺仪和加速度计数据
float gravity[3] = {0, 0, 9.81f}; // 重力加速度向量

uint32_t INS_DWT_Count = 0;          // DWT计数器
float ins_dt = 0.0f;                 // 姿态解算时间间隔
static uint32_t ins_warmup_start_ms; // 姿态滤波预热起始时刻

/* Static Fun -------------------------------------------------------------- */

/* 沿用共享驱动的量程和初始化后校准参数。 */
extern float BMI088_ACCEL_SEN;
extern float BMI088_GYRO_SEN;

static HAL_StatusTypeDef ins_bmi088_transfer(
    bool gyro, const uint8_t *tx, uint8_t *rx, uint16_t size)
{
    HAL_StatusTypeDef status;

    if (gyro)
    {
        BMI088_GYRO_NS_L();
    }
    else
    {
        BMI088_ACCEL_NS_L();
    }

    status = HAL_SPI_TransmitReceive(BMI088_SPI, tx, rx, size,
        INS_BMI088_SPI_TIMEOUT_MS);

    if (gyro)
    {
        BMI088_GYRO_NS_H();
    }
    else
    {
        BMI088_ACCEL_NS_H();
    }

    return status;
}

static bool ins_bmi088_read_sample(IMU_Data_t *bmi088)
{
    /* 与原逐字节路径的字节流一致；加速度/温度的第二字节为 dummy。 */
    static const uint8_t accel_tx[8] = {
        BMI088_ACCEL_XOUT_L | 0x80U, BMI088_ACCEL_XOUT_L | 0x80U,
        0x55U, 0x55U, 0x55U, 0x55U, 0x55U, 0x55U};
    static const uint8_t gyro_tx[9] = {
        BMI088_GYRO_CHIP_ID | 0x80U,
        0x55U, 0x55U, 0x55U, 0x55U, 0x55U, 0x55U, 0x55U, 0x55U};
    static const uint8_t temp_tx[4] = {
        BMI088_TEMP_M | 0x80U, BMI088_TEMP_M | 0x80U, 0x55U, 0x55U};
    uint8_t accel_rx[8];
    uint8_t gyro_rx[9];
    uint8_t temp_rx[4];
    uint32_t axis;
    int16_t raw;

    if (ins_bmi088_transfer(false, accel_tx, accel_rx, sizeof(accel_rx)) != HAL_OK)
    {
        return false;
    }
    if (ins_bmi088_transfer(true, gyro_tx, gyro_rx, sizeof(gyro_rx)) != HAL_OK)
    {
        return false;
    }
    if (gyro_rx[1] != BMI088_GYRO_CHIP_ID_VALUE)
    {
        return false;
    }
    if (ins_bmi088_transfer(false, temp_tx, temp_rx, sizeof(temp_rx)) != HAL_OK)
    {
        return false;
    }

    /*
     * 全部传输成功后再更新；共享驱动的 caliOffset 固定为 1，
     * 因此沿用其校准分支，Z 轴仍不扣 AccelOffset。
     */
    for (axis = 0U; axis < 3U; ++axis)
    {
        const uint32_t offset = 2U + 2U * axis;
        raw = (int16_t)(((uint16_t)accel_rx[offset + 1U] << 8U) |
            (uint16_t)accel_rx[offset]);
        if (axis < 2U)
        {
            bmi088->Accel[axis] = raw * BMI088_ACCEL_SEN * bmi088->AccelScale -
                bmi088->AccelOffset[axis];
        }
        else
        {
            bmi088->Accel[axis] = raw * BMI088_ACCEL_SEN * bmi088->AccelScale;
        }
    }
    for (axis = 0U; axis < 3U; ++axis)
    {
        const uint32_t offset = 3U + 2U * axis;
        raw = (int16_t)(((uint16_t)gyro_rx[offset + 1U] << 8U) |
            (uint16_t)gyro_rx[offset]);
        bmi088->Gyro[axis] = raw * BMI088_GYRO_SEN - bmi088->GyroOffset[axis];
    }

    raw = (int16_t)(((uint16_t)temp_rx[2] << 3U) |
        ((uint16_t)temp_rx[3] >> 5U));
    if (raw > 1023)
    {
        raw -= 2048;
    }
    bmi088->Temperature = raw * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
    return true;
}

/* Functions --------------------------------------------------------------- */
/**
  * @brief  姿态解算任务初始化
  * @param  无
  * @return 无
  * @note   无
  */
void InsTask_Init(void)
{
    mahony_init(&mahony, 1.0f, 0.0f, INS_TASK_PERIOD_S);
    INS.AccelLPF = 0.0089f;
    INS.ins_flag = 0U;
    ins_warmup_start_ms = DWT_GetTimeMs();
    /* 建立任务自己的时间基准，避免首次 dt 包含上电后的启动等待时间。 */
    (void)DWT_GetDeltaT(&INS_DWT_Count);
}

/**
  * @brief  姿态解算任务主函数
  * @param  无
  * @return 无
  * @note   此函数在操作系统任务中循环调用
  */
void InsTask_Run(void)
{
    const TickType_t retry_ticks = pdMS_TO_TICKS(INS_BMI088_RETRY_DELAY_MS);
    TickType_t wake_time;
    uint32_t period_remainder = 0U;
    bool recovering = false;

    configASSERT((INS_TASK_FREQUENCY_HZ > 0U) &&
        (INS_TASK_FREQUENCY_HZ <= (uint32_t)configTICK_RATE_HZ));
    configASSERT(retry_ticks > 0U);
    InsTask_Init();
    wake_time = xTaskGetTickCount();

    INS_t updated = INS;
    while (1)
    {
        uint32_t now_ms;
        bool sensor_ready;
        float update_dt;

        ins_dt = DWT_GetDeltaT(&INS_DWT_Count);

        sensor_ready = ins_bmi088_read_sample(&BMI088);
        if (!sensor_ready)
        {
            recovering = true;
            /* 不解算、不发布、不推进更新时间；阻塞后重建计划，避免错误忙重试。 */
            vTaskDelay(retry_ticks);
            wake_time = xTaskGetTickCount();
            period_remainder = 0U;
            continue;
        }
        /* ins_dt 仍观察实际周期；恢复首帧不对缺失区间进行姿态和位移外推。 */
        update_dt = recovering ? INS_TASK_PERIOD_S : ins_dt;
        mahony.dt = update_dt;

        updated.Accel[INS_AXIS_X] = BMI088.Accel[INS_AXIS_X];
        updated.Accel[INS_AXIS_Y] = BMI088.Accel[INS_AXIS_Y];
        updated.Accel[INS_AXIS_Z] = BMI088.Accel[INS_AXIS_Z];
        Accel.x = BMI088.Accel[0];
        Accel.y = BMI088.Accel[1];
        Accel.z = BMI088.Accel[2];
        updated.Gyro[INS_AXIS_X] = BMI088.Gyro[INS_AXIS_X];
        updated.Gyro[INS_AXIS_Y] = BMI088.Gyro[INS_AXIS_Y];
        updated.Gyro[INS_AXIS_Z] = BMI088.Gyro[INS_AXIS_Z];
        Gyro.x = BMI088.Gyro[0];
        Gyro.y = BMI088.Gyro[1];
        Gyro.z = BMI088.Gyro[2];

        mahony_input(&mahony, Gyro, Accel);
        mahony_update(&mahony);
        mahony_output(&mahony);

        updated.q[0] = mahony.q0;
        updated.q[1] = mahony.q1;
        updated.q[2] = mahony.q2;
        updated.q[3] = mahony.q3;

        /* 预热期也持续发布姿态，但由 ins_flag 阻止控制任务提前使用。 */
        updated.Roll = mahony.pitch;
        updated.Pitch = mahony.roll;
        updated.Yaw = mahony.yaw;

        // 将重力从大地坐标系n转换到机体坐标系b，用于从加速度计数据中减去重力加速度，得到运动加速度
        float gravity_b[3];
        EarthFrameToBodyFrame(gravity, gravity_b, updated.q);
        for (uint8_t i = 0; i < 3; i++)
        { // 同时对三个轴进行低通滤波
            updated.MotionAccel_b[i] = (updated.Accel[i] - gravity_b[i]) * update_dt / (updated.AccelLPF + update_dt) + updated.MotionAccel_b[i] * updated.AccelLPF / (updated.AccelLPF + update_dt);
            //        updated.MotionAccel_b[i] = (updated.Accel[i] ) * dt / (updated.AccelLPF + dt)
            //                                      + updated.MotionAccel_b[i] * updated.AccelLPF / (updated.AccelLPF + dt);
        }
        BodyFrameToEarthFrame(updated.MotionAccel_b, updated.MotionAccel_n, updated.q); // 转换回大地坐标系n

        //零点漂移
        if (fabsf(updated.MotionAccel_n[0]) < 0.02f)
        {
            updated.MotionAccel_n[0] = 0.0f; //x轴
        }
        if (fabsf(updated.MotionAccel_n[1]) < 0.02f)
        {
            updated.MotionAccel_n[1] = 0.0f; //y轴
        }
        if (fabsf(updated.MotionAccel_n[2]) < 0.04f)
        {
            updated.MotionAccel_n[2] = 0.0f; //z轴
        }

        now_ms = DWT_GetTimeMs();
        if (recovering && (updated.ins_flag == 0U))
        {
            /* 预热从恢复的有效采样重新计时，故障等待不充当滤波收敛时间。 */
            ins_warmup_start_ms = now_ms;
        }
        if ((uint32_t)(now_ms - ins_warmup_start_ms) >= INS_WARMUP_TIME_MS)
        {
            updated.v_n = updated.v_n + updated.MotionAccel_n[1] * update_dt;
            updated.x_n = updated.x_n + updated.v_n * update_dt;

            if (updated.ins_flag == 0U)
            {
                /* 预热结束时从当前偏航角开始计圈，忽略收敛过程中的跨界。 */
                updated.YawRoundCount = 0.0f;
                updated.YawAngleLast = updated.Yaw;
                updated.YawTotalAngle = updated.Yaw;
                updated.ins_flag = 1U;
            }
            else if (updated.Yaw - updated.YawAngleLast > 3.1415926f)
            {
                updated.YawRoundCount--;
            }
            else if (updated.Yaw - updated.YawAngleLast < -3.1415926f)
            {
                updated.YawRoundCount++;
            }
            updated.YawTotalAngle = 6.283f * updated.YawRoundCount + updated.Yaw;
            updated.YawAngleLast = updated.Yaw;
        }
        updated.last_update_time_ms = now_ms;
        taskENTER_CRITICAL();
        /* 只发布完成的一整周期，防止高优先级转发任务读取半更新姿态。 */
        INS = updated;
        taskEXIT_CRITICAL();
        recovering = false;

        /* 按目标频率累积 Tick；500 Hz 在当前 1 ms Tick 下对应 2 Tick。 */
        period_remainder += (uint32_t)configTICK_RATE_HZ;
        const TickType_t period_ticks =
            (TickType_t)(period_remainder / INS_TASK_FREQUENCY_HZ);
        period_remainder %= INS_TASK_FREQUENCY_HZ;
        if (xTaskDelayUntil(&wake_time, period_ticks) == pdFALSE)
        {
            /* 超期时阻塞让出 CPU 并重建基准，避免连续补采样占满任务层。 */
            vTaskDelay(1U);
            wake_time = xTaskGetTickCount();
            period_remainder = 0U;
        }
    }
}

/* Private functions ------------------------------------------------------- */
/**
 * @brief  将三维向量从机体坐标系转换到大地坐标系
 * @param  *vecBF: 机体坐标系下的向量
 * @param  *vecEF: 大地坐标系下的向量
 * @param  *q: 四元数
 * @return 无
 * @note   无
 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q)
{
    vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] + (q[1] * q[2] - q[0] * q[3]) * vecBF[1] + (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);

    vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] + (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] + (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);

    vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] + (q[2] * q[3] + q[0] * q[1]) * vecBF[1] + (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
}

/**
 * @brief  将三维向量从大地坐标系转换到机体坐标系
 * @param  *vecEF: 大地坐标系下的向量
 * @param  *vecBF: 机体坐标系下的向量
 * @param  *q: 四元数
 * @return 无
 * @note   无
 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q)
{
    vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] + (q[1] * q[2] + q[0] * q[3]) * vecEF[1] + (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);

    vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] + (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] + (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);

    vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] + (q[2] * q[3] - q[0] * q[1]) * vecEF[1] + (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
}

/* Interrupt functions ----------------------------------------------------- */

/* ------------------------------------------------------------------------- */
