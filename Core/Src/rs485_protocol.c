
#include "rs485_protocol.h"
#include "robot_config.h"
#include "motor.h"
#include "usart.h"
#include "imu_attitude.h"
#include <string.h>

/* ================= RX BUFFER ================= */

static uint8_t rx_byte = 0;

static volatile uint8_t rx_ring[UART_RX_RING_SIZE];

static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;

static uint8_t parse[UART_FRAME_PID_SIZE + 1U];
static uint8_t parse_count = 0;

static uint8_t velocity_received = 0;
static uint8_t pid_feedback_pending = 0;

/* 1: reply with CRC-16 frames (last valid command used CRC-16). */
static uint8_t tx_use_crc16 = 0;

volatile uint32_t debug_uart_rx_crc16_ok = 0;
/* Legacy XOR frames dropped after the CRC-16 latch was set. */
volatile uint32_t debug_uart_xor_after_latch = 0;
/* Set by the first valid CRC-16 frame; cleared only by RS485_Init (reset).
 * Noise can turn a CRC-16 frame into something that passes the 8-bit XOR
 * check (seen on the floor: replies fell back to XOR for ~11 s), so once a
 * CRC-16 host has spoken, XOR frames are no longer trusted. */
static uint8_t crc16_latched = 0;

static uint32_t last_command_time = 0;

/* ================= DEBUG ================= */

volatile uint32_t debug_uart_rx_count = 0;

volatile uint32_t debug_uart_parse_ok = 0;
volatile uint32_t debug_uart_parse_fail = 0;

volatile uint32_t debug_uart_crc_fail = 0;
volatile uint32_t debug_uart_error_count = 0;

volatile uint32_t debug_uart_tx_ok = 0;
volatile uint32_t debug_uart_tx_fail = 0;
volatile uint32_t debug_uart_overflow = 0;

volatile uint8_t debug_uart_watchdog = 1;

/* PID DEBUG */

volatile uint32_t debug_pid_rx_ok = 0;
volatile uint32_t debug_pid_tx_ok = 0;
volatile uint32_t debug_pid_tx_fail = 0;

volatile float uart_target_m1 = 0.0f;
volatile float uart_target_m2 = 0.0f;
volatile float uart_target_m3 = 0.0f;
volatile float uart_target_m4 = 0.0f;

/* ================= CRC ================= */

static uint8_t CalculateCRC(
    const uint8_t *data,
    uint8_t length
)
{
    uint8_t crc = 0;

    for (uint8_t i = 0; i < length; i++)
    {
        crc ^= data[i];
    }

    return crc;
}

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection. */
static uint16_t CalculateCRC16(
    const uint8_t *data,
    uint8_t length
)
{
    uint16_t crc = 0xFFFFU;

    for (uint8_t i = 0; i < length; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);

        for (uint8_t b = 0; b < 8U; b++)
        {
            if ((crc & 0x8000U) != 0U)
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            else
                crc = (uint16_t)(crc << 1);
        }
    }

    return crc;
}

/*
 * Finish and send a feedback frame. frame[0..payload_len-1] holds the
 * header and payload; the checksum is appended in the active format.
 * The buffer must have room for payload_len + 2 bytes.
 */
static HAL_StatusTypeDef SendFrame(
    uint8_t *frame,
    uint8_t payload_len
)
{
    uint8_t total;

    if (tx_use_crc16 != 0U)
    {
        frame[1] = UART_HEADER_2_CRC16;
        uint16_t crc = CalculateCRC16(frame, payload_len);
        frame[payload_len] = (uint8_t)(crc >> 8);
        frame[payload_len + 1U] = (uint8_t)(crc & 0xFFU);
        total = (uint8_t)(payload_len + 2U);
    }
    else
    {
        frame[1] = UART_HEADER_2;
        frame[payload_len] = CalculateCRC(frame, payload_len);
        total = (uint8_t)(payload_len + 1U);
    }

    return HAL_UART_Transmit(
        &huart1,
        frame,
        total,
        UART_TX_TIMEOUT_MS
    );
}

/* ================= CONVERSION ================= */

static int16_t ReadInt16BE(const uint8_t *data)
{
    uint16_t raw =
        ((uint16_t)data[0] << 8) |
        (uint16_t)data[1];

    return (int16_t)raw;
}

static void WriteInt16BE(
    uint8_t *data,
    int16_t value
)
{
    uint16_t raw = (uint16_t)value;

    data[0] = (uint8_t)(raw >> 8);
    data[1] = (uint8_t)(raw & 0xFF);
}

static int16_t SaturateInt16(float value)
{
    if (value > 32767.0f)
        return 32767;

    if (value < -32768.0f)
        return -32768;

    return (int16_t)value;
}

/* ================= PARSER HELPERS ================= */

static void ShiftOne(void)
{
    if (parse_count > 1)
    {
        memmove(
            parse,
            parse + 1,
            --parse_count
        );
    }
    else
    {
        parse_count = 0;
    }
}

/* ================= DECODE COMMAND ================= */

static void DecodeCommand(
    const uint8_t *frame,
    uint8_t length
)
{
    /* ---------- VELOCITY COMMAND ---------- */

    if (frame[2] == UART_CMD_VELOCITY &&
        length == UART_FRAME_VELOCITY_SIZE)
    {
        float vx =
            (float)ReadInt16BE(&frame[3]) / 1000.0f;

        float vy =
            (float)ReadInt16BE(&frame[5]) / 1000.0f;

        float wz =
            (float)ReadInt16BE(&frame[7]) / 1000.0f;

        /* Mecanum inverse kinematics */

        float k =
            MECANUM_BASE_X_M +
            MECANUM_BASE_Y_M;

        float v1 = vx - vy - k * wz;
        float v2 = vx + vy + k * wz;
        float v3 = vx + vy - k * wz;
        float v4 = vx - vy + k * wz;

        Motors_SetTargetSpeeds(
            v1,
            v2,
            v3,
            v4
        );

        uart_target_m1 =
            motors[0].target_speed_mps;

        uart_target_m2 =
            motors[1].target_speed_mps;

        uart_target_m3 =
            motors[2].target_speed_mps;

        uart_target_m4 =
            motors[3].target_speed_mps;

        last_command_time = HAL_GetTick();

        velocity_received = 1;

        debug_uart_watchdog = 0;
        debug_uart_parse_ok++;

        return;
    }

    /* ---------- PID COMMAND ---------- */

    if (frame[2] == UART_CMD_PID &&
        length == UART_FRAME_PID_SIZE)
    {
        /* Validate all four wheels first */

        for (int i = 0; i < MOTOR_COUNT; i++)
        {
            float kp =
                (float)ReadInt16BE(&frame[3 + i * 6])
                / 1000.0f;

            float ki =
                (float)ReadInt16BE(&frame[5 + i * 6])
                / 1000.0f;

            float kd =
                (float)ReadInt16BE(&frame[7 + i * 6])
                / 1000.0f;

            if (kp < 0.0f ||
                ki < 0.0f ||
                kd < 0.0f)
            {
                debug_uart_parse_fail++;
                return;
            }
        }

        /* Apply PID for all four wheels */

        for (int i = 0; i < MOTOR_COUNT; i++)
        {
            motors[i].pid.kp =
                (float)ReadInt16BE(&frame[3 + i * 6])
                / 1000.0f;

            motors[i].pid.ki =
                (float)ReadInt16BE(&frame[5 + i * 6])
                / 1000.0f;

            motors[i].pid.kd =
                (float)ReadInt16BE(&frame[7 + i * 6])
                / 1000.0f;

            PID_Reset(&motors[i].pid);
        }

        /* Request PID feedback */

        pid_feedback_pending = 1;

        /* PID DEBUG */

        debug_pid_rx_ok++;

        debug_uart_parse_ok++;

        return;

    }

    debug_uart_parse_fail++;
}

/* ================= BYTE PARSER ================= */

static void ParseByte(uint8_t byte)
{
    if (parse_count == 0 &&
        byte != UART_HEADER_1)
    {
        return;
    }

    if (parse_count == 1 &&
        byte != UART_HEADER_2 &&
        byte != UART_HEADER_2_CRC16)
    {
        parse_count = 0;

        if (byte == UART_HEADER_1)
        {
            parse[parse_count++] = byte;
        }

        return;
    }

    if (parse_count >= (uint8_t)sizeof(parse))
    {
        debug_uart_parse_fail++;
        parse_count = 0;
        return;
    }

    parse[parse_count++] = byte;

    if (parse_count < 3)
        return;

    uint8_t frame_length = 0;

    if (parse[2] == UART_CMD_VELOCITY)
    {
        frame_length = UART_FRAME_VELOCITY_SIZE;
    }
    else if (parse[2] == UART_CMD_PID)
    {
        frame_length = UART_FRAME_PID_SIZE;
    }
    else
    {
        debug_uart_parse_fail++;
        ShiftOne();
        return;
    }

    /* frame_length is the legacy (XOR) size; CRC-16 adds one byte. */
    const uint8_t is_crc16 = (parse[1] == UART_HEADER_2_CRC16) ? 1U : 0U;
    const uint8_t wire_length = (uint8_t)(frame_length + is_crc16);

    if (parse_count < wire_length)
        return;

    if ((crc16_latched != 0U) && (is_crc16 == 0U))
    {
        debug_uart_xor_after_latch++;
        ShiftOne();
        return;
    }

    uint8_t valid;

    if (is_crc16 != 0U)
    {
        uint16_t rx_crc =
            (uint16_t)(((uint16_t)parse[frame_length - 1U] << 8) |
                       (uint16_t)parse[frame_length]);

        valid = (CalculateCRC16(parse, frame_length - 1U) == rx_crc) ? 1U : 0U;
    }
    else
    {
        valid = (CalculateCRC(parse, frame_length - 1U) ==
                 parse[frame_length - 1U]) ? 1U : 0U;
    }

    if (valid != 0U)
    {
        /* DecodeCommand checks the legacy length; the checksum is done. */
        tx_use_crc16 = is_crc16;

        if (is_crc16 != 0U)
        {
            debug_uart_rx_crc16_ok++;
            crc16_latched = 1U;
        }

        DecodeCommand(parse, frame_length);
    }
    else
    {
        debug_uart_crc_fail++;
    }

    parse_count = 0;
}

/* ================= INITIALIZATION ================= */

void RS485_Init(void)
{
    rx_head = 0;
    rx_tail = 0;

    parse_count = 0;
    tx_use_crc16 = 0;
    crc16_latched = 0;

    velocity_received = 0;
    pid_feedback_pending = 0;

    last_command_time = HAL_GetTick();

    debug_uart_watchdog = 1;

    if (HAL_UART_Receive_IT(
        &huart1,
        &rx_byte,
        1
    ) != HAL_OK)
    {
        debug_uart_error_count++;
    }
}

/* ================= WATCHDOG ================= */

uint32_t RS485_GetLastCommandTime(void)
{
    return last_command_time;
}

uint8_t RS485_HasVelocityCommand(void)
{
    return velocity_received;
}

/* ================= PROCESS RX ================= */

void RS485_Process(void)
{
    while (rx_tail != rx_head)
    {
        uint8_t byte = rx_ring[rx_tail];

        rx_tail =
            (uint16_t)((rx_tail + 1U) %
            UART_RX_RING_SIZE);

        ParseByte(byte);
    }

    if (pid_feedback_pending)
    {
        pid_feedback_pending = 0;

        RS485_SendPidFeedback();
    }
}

/* ================= UART CALLBACK ================= */

void HAL_UART_RxCpltCallback(
    UART_HandleTypeDef *huart
)
{
    if (huart->Instance != USART1)
        return;

    debug_uart_rx_count++;

    uint16_t next =
        (uint16_t)((rx_head + 1U) %
        UART_RX_RING_SIZE);

    if (next != rx_tail)
    {
        rx_ring[rx_head] = rx_byte;
        rx_head = next;
    }
    else
    {
        debug_uart_overflow++;
    }

    if (HAL_UART_Receive_IT(
        &huart1,
        &rx_byte,
        1
    ) != HAL_OK)
    {
        debug_uart_error_count++;
    }
}

void HAL_UART_ErrorCallback(
    UART_HandleTypeDef *huart
)
{
    if (huart->Instance != USART1)
        return;

    debug_uart_error_count++;

    HAL_UART_AbortReceive(huart);

    if (HAL_UART_Receive_IT(
        &huart1,
        &rx_byte,
        1
    ) != HAL_OK)
    {
        debug_uart_error_count++;
    }
}

/* ================= VELOCITY FEEDBACK ================= */

void RS485_SendFeedback(void)
{
    uint8_t frame[UART_FEEDBACK_VELOCITY_SIZE + 1U] =
    {
        UART_HEADER_1,
        UART_HEADER_2,
        UART_FEEDBACK_VELOCITY
    };

    for (int i = 0; i < MOTOR_COUNT; i++)
    {
        /* Wheel speed: m/s -> RPM */

        float rpm =
            motors[i].speed_mps *
            60.0f /
            WHEEL_CIRCUMFERENCE_M;

        /* UART Feedback V2: RPM x 10 */
        int16_t rpm_int =
            SaturateInt16(rpm * 10.0f);

        WriteInt16BE(
            &frame[3 + i * 2],
            rpm_int
        );
    }

    HAL_StatusTypeDef result =
        SendFrame(frame, UART_FEEDBACK_VELOCITY_SIZE - 1U);

    if (result == HAL_OK)
    {
        debug_uart_tx_ok++;
    }
    else
    {
        debug_uart_tx_fail++;
    }
}
void RS485_SendImuFeedback(void)
{
    static uint32_t last_attempt_ms;
    static uint32_t last_sent_timestamp_ms;
    static uint8_t has_sent_sample;

    const uint32_t now = HAL_GetTick();
    if (now - last_attempt_ms < 40U)
    {
        return;
    }

    uint32_t timestamp_ms;
    float gyro_z_rad_s;

    if (IMU_GetLatestGyroZ(&timestamp_ms, &gyro_z_rad_s) == 0U)
    {
        return;
    }

    if (now - timestamp_ms > 50U ||
        (has_sent_sample != 0U && timestamp_ms == last_sent_timestamp_ms))
    {
        return;
    }

    /* Send the mean over the window, not the latest single sample. */
    if (IMU_TakeGyroZMean(&gyro_z_rad_s) == 0U)
    {
        return;
    }

    uint8_t frame[UART_FEEDBACK_IMU_SIZE + 1U] = {
        UART_HEADER_1,
        UART_HEADER_2,
        UART_FEEDBACK_IMU
    };

    frame[3] = (uint8_t)(timestamp_ms >> 24);
    frame[4] = (uint8_t)(timestamp_ms >> 16);
    frame[5] = (uint8_t)(timestamp_ms >> 8);
    frame[6] = (uint8_t)timestamp_ms;

    WriteInt16BE(&frame[7], SaturateInt16(gyro_z_rad_s * 1000.0f));
    last_attempt_ms = now;
    if (SendFrame(frame, UART_FEEDBACK_IMU_SIZE - 1U) == HAL_OK)
    {
        last_sent_timestamp_ms = timestamp_ms;
        has_sent_sample = 1U;
    }
}
/* ================= PID FEEDBACK ================= */

void RS485_SendPidFeedback(void)
{
    /*
     * CMD 0x03
     * Header: 0xAA 0x55
     * Feedback: wheel 1 (index 0)
     * Kp, Ki, Kd
     * Frame size: 10 bytes
     */

    uint8_t frame[UART_FEEDBACK_PID_SIZE + 1U] =
    {
        UART_HEADER_1,
        UART_HEADER_2,
        UART_FEEDBACK_PID
    };

    WriteInt16BE(
        &frame[3],
        SaturateInt16(
            motors[0].pid.kp * 1000.0f
        )
    );

    WriteInt16BE(
        &frame[5],
        SaturateInt16(
            motors[0].pid.ki * 1000.0f
        )
    );

    WriteInt16BE(
        &frame[7],
        SaturateInt16(
            motors[0].pid.kd * 1000.0f
        )
    );

    HAL_StatusTypeDef result =
        SendFrame(frame, UART_FEEDBACK_PID_SIZE - 1U);

    /* ---------- PID TX DEBUG ---------- */

    if (result == HAL_OK)
    {
        debug_uart_tx_ok++;
        debug_pid_tx_ok++;
    }
    else
    {
        debug_uart_tx_fail++;
        debug_pid_tx_fail++;
    }
}
