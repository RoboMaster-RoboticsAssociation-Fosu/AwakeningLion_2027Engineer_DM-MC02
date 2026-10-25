/** @file debug_link_protocol.c @brief 有界命名数据编码、固定 set schema 解析及 LF 组帧。 */
#include "debug_link_protocol.h"

#include <errno.h>
#include <float.h>
#include <inttypes.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DEBUG_LINK_ENCODED_NUMBER_CAPACITY 24U
#define DEBUG_LINK_INPUT_NUMBER_CAPACITY 48U

/* 9 位有效数字的往返语义以工程的 IEEE-754 binary32 为前提。 */
typedef char DebugLinkFloatFormatCheck[
    (CHAR_BIT == 8 && sizeof(float) == 4U && FLT_RADIX == 2 &&
     FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128) ? 1 : -1];

/** @brief 只持有当前有界 JSON 行的位置，不读取 NUL 之外的隐含存储。 */
typedef struct
{
    const char *position;
    const char *end;
} DebugLinkJsonReader_t;

/** @brief 校验不含串口分隔符的 ASCII 名称，并返回其实际长度。 */
static bool debug_link_name_length(const char *name, size_t *length)
{
    size_t index;

    if (name == NULL)
    {
        return false;
    }
    for (index = 0U; index < DEBUG_LINK_NAME_CAPACITY; ++index)
    {
        char byte = name[index];
        bool letter = ((byte >= 'A') && (byte <= 'Z')) ||
                      ((byte >= 'a') && (byte <= 'z')) || (byte == '_');

        if (byte == '\0')
        {
            if (index == 0U)
            {
                return false;
            }
            *length = index;
            return true;
        }
        if (!letter && ((index == 0U) ||
            !(((byte >= '0') && (byte <= '9')) || (byte == '.'))))
        {
            return false;
        }
    }
    return false;
}

/** @brief 扫描严格 JSON number 语法，不接受十六进制、前导加号或前导零。 */
static const char *debug_link_number_end(const char *position, const char *end)
{
    if ((position < end) && (*position == '-'))
    {
        ++position;
    }
    if (position == end)
    {
        return NULL;
    }
    if (*position == '0')
    {
        ++position;
        if ((position < end) && (*position >= '0') && (*position <= '9'))
        {
            return NULL;
        }
    }
    else
    {
        if ((*position < '1') || (*position > '9'))
        {
            return NULL;
        }
        do
        {
            ++position;
        } while ((position < end) && (*position >= '0') && (*position <= '9'));
    }
    if ((position < end) && (*position == '.'))
    {
        ++position;
        if ((position == end) || (*position < '0') || (*position > '9'))
        {
            return NULL;
        }
        do
        {
            ++position;
        } while ((position < end) && (*position >= '0') && (*position <= '9'));
    }
    if ((position < end) && ((*position == 'e') || (*position == 'E')))
    {
        ++position;
        if ((position < end) && ((*position == '+') || (*position == '-')))
        {
            ++position;
        }
        if ((position == end) || (*position < '0') || (*position > '9'))
        {
            return NULL;
        }
        do
        {
            ++position;
        } while ((position < end) && (*position >= '0') && (*position <= '9'));
    }
    return position;
}

size_t DebugLinkProtocol_EncodeData(const DebugLinkValue_t *values, size_t count,
                                  uint32_t time_ms, char *output, size_t capacity)
{
    char timestamp[16];
    char numbers[DEBUG_LINK_MAX_VALUES][DEBUG_LINK_ENCODED_NUMBER_CAPACITY];
    size_t name_lengths[DEBUG_LINK_MAX_VALUES];
    size_t number_lengths[DEBUG_LINK_MAX_VALUES];
    size_t total;
    size_t timestamp_length;
    size_t offset;
    size_t index;
    int written;

    if ((values == NULL) || (output == NULL) || (count == 0U) ||
        (count > DEBUG_LINK_MAX_VALUES))
    {
        return 0U;
    }
    /* 以整数拆成秒和毫秒，避免 float 时间戳在长时间运行后丢失毫秒精度。 */
    written = snprintf(timestamp, sizeof(timestamp), "%" PRIu32 ".%03" PRIu32,
                       time_ms / 1000U, time_ms % 1000U);
    if ((written < 0) || ((size_t)written >= sizeof(timestamp)))
    {
        return 0U;
    }
    timestamp_length = (size_t)written;
    total = 0U;
    for (index = 0U; index < count; ++index)
    {
        size_t previous;

        if (!debug_link_name_length(values[index].name, &name_lengths[index]) ||
            !isfinite(values[index].value))
        {
            return 0U;
        }
        for (previous = 0U; previous < index; ++previous)
        {
            if (strcmp(values[previous].name, values[index].name) == 0)
            {
                return 0U;
            }
        }
        written = snprintf(numbers[index], sizeof(numbers[index]), "%.9g",
                           (double)values[index].value);
        if ((written < 0) || ((size_t)written >= sizeof(numbers[index])))
        {
            return 0U;
        }
        number_lengths[index] = (size_t)written;
        /* locale 改变小数点时拒绝编码，避免逗号小数破坏 COMTool 的字段分隔。 */
        if (debug_link_number_end(numbers[index], numbers[index] + written) !=
            numbers[index] + written)
        {
            return 0U;
        }
        /* 每项独占一行：$name,time_seconds,value LF；四个字节为 $、两逗号、LF。 */
        total += name_lengths[index] + timestamp_length + number_lengths[index] + 4U;
    }
    if (capacity <= total)
    {
        return 0U;
    }

    /* 校验和格式化全部完成后才写调用方缓冲区，失败不会留下半帧。 */
    offset = 0U;
    for (index = 0U; index < count; ++index)
    {
        output[offset++] = '$';
        memcpy(&output[offset], values[index].name, name_lengths[index]);
        offset += name_lengths[index];
        output[offset++] = ',';
        memcpy(&output[offset], timestamp, timestamp_length);
        offset += timestamp_length;
        output[offset++] = ',';
        memcpy(&output[offset], numbers[index], number_lengths[index]);
        offset += number_lengths[index];
        output[offset++] = '\n';
    }
    output[offset] = '\0';
    return total;
}

/** @brief 跳过行内 JSON 空白；LF 专用于外层分帧，不在对象内部接受。 */
static void debug_link_skip_space(DebugLinkJsonReader_t *reader)
{
    while ((reader->position < reader->end) &&
           ((*reader->position == ' ') || (*reader->position == '\t') ||
            (*reader->position == '\r')))
    {
        ++reader->position;
    }
}

/** @brief 读取有界、不带转义的 ASCII 字符串，输出只写局部解析对象。 */
static bool debug_link_read_string(DebugLinkJsonReader_t *reader,
                                   char *output, size_t capacity)
{
    size_t length = 0U;

    if ((reader->position == reader->end) || (*reader->position != '"'))
    {
        return false;
    }
    ++reader->position;
    while (reader->position < reader->end)
    {
        unsigned char byte = (unsigned char)*reader->position++;

        if (byte == (unsigned char)'"')
        {
            output[length] = '\0';
            return true;
        }
        if ((byte < 0x20U) || (byte > 0x7EU) || (byte == (unsigned char)'\\') ||
            (length + 1U >= capacity))
        {
            return false;
        }
        output[length++] = (char)byte;
    }
    return false;
}

/** @brief 先校验 JSON 数字语法，再检查有限值及 float 可表示范围。 */
static bool debug_link_read_number(DebugLinkJsonReader_t *reader, float *value)
{
    const char *end = debug_link_number_end(reader->position, reader->end);
    char number[DEBUG_LINK_INPUT_NUMBER_CAPACITY];
    char *converted_end;
    size_t length;
    float converted;

    if (end == NULL)
    {
        return false;
    }
    length = (size_t)(end - reader->position);
    if (length >= sizeof(number))
    {
        return false;
    }
    memcpy(number, reader->position, length);
    number[length] = '\0';
    errno = 0;
    converted = strtof(number, &converted_end);
    if ((converted_end != number + length) || !isfinite(converted))
    {
        return false;
    }
    /* 非零非正规数可用；下溢成零或溢出后饱和到最大值均拒绝。 */
    if ((errno == ERANGE) &&
        ((converted == 0.0f) || (fabsf(converted) == FLT_MAX)))
    {
        return false;
    }
    *value = converted;
    reader->position = end;
    return true;
}

bool DebugLinkProtocol_DecodeCommand(const char *line, size_t length,
                                     DebugLinkCommand_t *command)
{
    DebugLinkJsonReader_t reader;
    DebugLinkCommand_t decoded = {{0}, 0.0f};
    unsigned int seen = 0U;

    if ((line == NULL) || (command == NULL) || (length == 0U) ||
        (length > DEBUG_LINK_COMMAND_MAX_BYTES))
    {
        return false;
    }
    reader.position = line;
    reader.end = line + length;
    debug_link_skip_space(&reader);
    if ((reader.position == reader.end) || (*reader.position++ != '{'))
    {
        return false;
    }
    for (;;)
    {
        char key[6];
        unsigned int field;

        debug_link_skip_space(&reader);
        if (!debug_link_read_string(&reader, key, sizeof(key)))
        {
            return false;
        }
        debug_link_skip_space(&reader);
        if ((reader.position == reader.end) || (*reader.position++ != ':'))
        {
            return false;
        }
        debug_link_skip_space(&reader);
        if (strcmp(key, "type") == 0)
        {
            char type[4];

            field = 1U;
            if (!debug_link_read_string(&reader, type, sizeof(type)) ||
                (strcmp(type, "set") != 0))
            {
                return false;
            }
        }
        else if (strcmp(key, "name") == 0)
        {
            size_t name_length;

            field = 2U;
            if (!debug_link_read_string(&reader, decoded.name, sizeof(decoded.name)) ||
                !debug_link_name_length(decoded.name, &name_length))
            {
                return false;
            }
        }
        else if (strcmp(key, "value") == 0)
        {
            field = 4U;
            if (!debug_link_read_number(&reader, &decoded.value))
            {
                return false;
            }
        }
        else
        {
            return false;
        }
        if ((seen & field) != 0U)
        {
            return false;
        }
        seen |= field;
        debug_link_skip_space(&reader);
        if (reader.position == reader.end)
        {
            return false;
        }
        if (*reader.position == '}')
        {
            ++reader.position;
            break;
        }
        if (*reader.position++ != ',')
        {
            return false;
        }
    }
    debug_link_skip_space(&reader);
    if ((seen != 7U) || (reader.position != reader.end))
    {
        return false;
    }
    *command = decoded;
    return true;
}

bool DebugLinkProtocol_PushByte(DebugLinkParser_t *parser, uint8_t byte,
                                DebugLinkCommand_t *command)
{
    if ((parser == NULL) || (command == NULL))
    {
        return false;
    }
    if (byte == (uint8_t)'\n')
    {
        bool accepted = !parser->discarding &&
            DebugLinkProtocol_DecodeCommand(parser->bytes, parser->used, command);

        parser->used = 0U;
        parser->discarding = false;
        return accepted;
    }
    if (parser->discarding)
    {
        return false;
    }
    if ((parser->used >= sizeof(parser->bytes)) || (byte == 0U) || (byte > 0x7FU))
    {
        /* 必须丢弃整行，不能把同一坏帧的后缀重新解释成设置命令。 */
        parser->used = 0U;
        parser->discarding = true;
        return false;
    }
    parser->bytes[parser->used++] = (char)byte;
    return false;
}
