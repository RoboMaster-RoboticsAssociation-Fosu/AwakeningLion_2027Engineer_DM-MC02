/** @file test_debug_link.c @brief 真实 DebugLink 编解码的黄金向量、边界和流恢复测试。 */
#include "debug_link_protocol.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned int checks;

/* 断言只用于主机测试；失败立即退出，禁止继续运行后续互操作步骤。 */
#define CHECK(condition) do { \
    ++checks; \
    if (!(condition)) { \
        fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #condition); \
        exit(EXIT_FAILURE); \
    } \
} while (0)

/** @brief 确认拒绝帧不会覆盖已有命令的任何有效字段。 */
static void expect_bad_command(const char *line, size_t length)
{
    DebugLinkCommand_t command = {{0}, -12.5f};
    char saved_name[DEBUG_LINK_NAME_CAPACITY];

    memset(command.name, 'Q', sizeof(command.name));
    command.name[sizeof(command.name) - 1U] = '\0';
    memcpy(saved_name, command.name, sizeof(saved_name));
    CHECK(!DebugLinkProtocol_DecodeCommand(line, length, &command));
    CHECK(memcmp(command.name, saved_name, sizeof(saved_name)) == 0);
    CHECK(command.value == -12.5f);
}

/** @brief 编码失败时整个输出缓冲区保持不变，包含超出返回长度的区域。 */
static void expect_bad_data(const DebugLinkValue_t *values, size_t count, size_t capacity)
{
    char output[DEBUG_LINK_DATA_CAPACITY];
    char saved[DEBUG_LINK_DATA_CAPACITY];

    memset(output, 0x5A, sizeof(output));
    memcpy(saved, output, sizeof(saved));
    CHECK(DebugLinkProtocol_EncodeData(values, count, 0U, output, capacity) == 0U);
    CHECK(memcmp(output, saved, sizeof(saved)) == 0);
}

/** @brief 固定文本向量和精确容量边界，独立于编码实现的字段拼装。 */
static void test_encode(void)
{
    const DebugLinkValue_t values[] = {
        {"arm.yaw.feedback_rad", 0.125f},
        {"arm.yaw.target_rad", 0.25f},
        {"wheel.speed_rpm", -2.0f}
    };
    const char expected[] = "$arm.yaw.feedback_rad,0.123,0.125\n"
        "$arm.yaw.target_rad,0.123,0.25\n$wheel.speed_rpm,0.123,-2\n";
    const char max_time[] = "$arm.yaw.feedback_rad,4294967.295,0.125\n";
    char output[DEBUG_LINK_DATA_CAPACITY];
    size_t length = DebugLinkProtocol_EncodeData(values, 3U, 123U, output, sizeof(output));

    CHECK(length == sizeof(expected) - 1U);
    CHECK(strcmp(output, expected) == 0);
    CHECK(output[length] == '\0');
    CHECK(DebugLinkProtocol_EncodeData(values, 3U, 123U, output, sizeof(expected)) == length);
    CHECK(strcmp(output, expected) == 0);
    /* 小于精确长度 + NUL 的缓冲区必须保持原值。 */
    expect_bad_data(values, 3U, length);
    expect_bad_data(values, 3U, 0U);
    expect_bad_data(values, 0U, sizeof(output));
    expect_bad_data(values, DEBUG_LINK_MAX_VALUES + 1U, sizeof(output));
    expect_bad_data(NULL, 1U, sizeof(output));
    CHECK(DebugLinkProtocol_EncodeData(values, 1U, 0U, NULL, sizeof(output)) == 0U);
    CHECK(DebugLinkProtocol_EncodeData(values, 1U, UINT32_MAX, output, sizeof(output)) ==
          sizeof(max_time) - 1U);
    CHECK(strcmp(output, max_time) == 0);
}

/** @brief 名称语法、去重、非有限值及允许的最大通道/名称长度。 */
static void test_data_validation(void)
{
    const char *bad_names[] = {NULL, "", "1yaw", "yaw speed", "yaw:value", "yaw/value",
                              "yaw,value", "yaw\"value", "yaw\\value", "yaw\nvalue"};
    DebugLinkValue_t values[DEBUG_LINK_MAX_VALUES];
    char names[DEBUG_LINK_MAX_VALUES][DEBUG_LINK_NAME_CAPACITY];
    char too_long[DEBUG_LINK_NAME_CAPACITY + 1U];
    char output[DEBUG_LINK_DATA_CAPACITY];
    DebugLinkValue_t value = {"valid", 1.0f};
    size_t index;

    for (index = 0U; index < sizeof(bad_names) / sizeof(bad_names[0]); ++index)
    {
        value.name = bad_names[index];
        expect_bad_data(&value, 1U, sizeof(output));
    }
    memset(too_long, 'x', sizeof(too_long));
    too_long[sizeof(too_long) - 1U] = '\0';
    value.name = too_long;
    expect_bad_data(&value, 1U, sizeof(output));
    value.name = "valid";
    value.value = NAN;
    expect_bad_data(&value, 1U, sizeof(output));
    value.value = INFINITY;
    expect_bad_data(&value, 1U, sizeof(output));
    value.value = -INFINITY;
    expect_bad_data(&value, 1U, sizeof(output));

    for (index = 0U; index < DEBUG_LINK_MAX_VALUES; ++index)
    {
        memset(names[index], 'x', sizeof(names[index]));
        names[index][DEBUG_LINK_NAME_CAPACITY - 2U] = (char)('A' + (int)index);
        names[index][DEBUG_LINK_NAME_CAPACITY - 1U] = '\0';
        values[index].name = names[index];
        values[index].value = (index % 2U == 0U) ? FLT_MAX : -FLT_MAX;
    }
    CHECK(DebugLinkProtocol_EncodeData(values, DEBUG_LINK_MAX_VALUES, UINT32_MAX,
                                       output, sizeof(output)) > 0U);
    values[DEBUG_LINK_MAX_VALUES - 1U].name = values[0].name;
    expect_bad_data(values, DEBUG_LINK_MAX_VALUES, sizeof(output));
    values[DEBUG_LINK_MAX_VALUES - 1U].name = "bad name";
    expect_bad_data(values, DEBUG_LINK_MAX_VALUES, sizeof(output));
}

/** @brief 字段六种排列、行内空白，以及解码输入无需 NUL 结尾。 */
static void test_decode(void)
{
    const char *valid[] = {
        "{\"type\":\"set\",\"name\":\"arm.yaw.target_rad\",\"value\":0.25}",
        "{\"type\":\"set\",\"value\":0.25,\"name\":\"arm.yaw.target_rad\"}",
        "{\"name\":\"arm.yaw.target_rad\",\"type\":\"set\",\"value\":0.25}",
        "{\"name\":\"arm.yaw.target_rad\",\"value\":0.25,\"type\":\"set\"}",
        "{\"value\":0.25,\"type\":\"set\",\"name\":\"arm.yaw.target_rad\"}",
        "{\"value\":0.25,\"name\":\"arm.yaw.target_rad\",\"type\":\"set\"}",
        " \t{ \"value\" : 2.5e-1 , \"name\" : \"arm.yaw.target_rad\" , \"type\" : \"set\" }\r\t "
    };
    DebugLinkCommand_t command;
    char padded[DEBUG_LINK_COMMAND_MAX_BYTES + 1U];
    char long_name[DEBUG_LINK_NAME_CAPACITY + 1U];
    char name_command[DEBUG_LINK_COMMAND_MAX_BYTES];
    char number[49];
    size_t index;
    int written;

    for (index = 0U; index < sizeof(valid) / sizeof(valid[0]); ++index)
    {
        CHECK(DebugLinkProtocol_DecodeCommand(valid[index], strlen(valid[index]), &command));
        CHECK(strcmp(command.name, "arm.yaw.target_rad") == 0);
        CHECK(command.value == 0.25f);
    }
    memset(padded, ' ', sizeof(padded));
    memcpy(padded, valid[0], strlen(valid[0]));
    CHECK(DebugLinkProtocol_DecodeCommand(padded, DEBUG_LINK_COMMAND_MAX_BYTES, &command));
    expect_bad_command(padded, sizeof(padded));
    memset(long_name, 'x', sizeof(long_name));
    long_name[DEBUG_LINK_NAME_CAPACITY - 1U] = '\0';
    written = snprintf(name_command, sizeof(name_command),
                       "{\"type\":\"set\",\"name\":\"%s\",\"value\":0}", long_name);
    CHECK(written > 0);
    CHECK(DebugLinkProtocol_DecodeCommand(name_command, (size_t)written, &command));
    CHECK(strlen(command.name) == DEBUG_LINK_NAME_CAPACITY - 1U);
    long_name[DEBUG_LINK_NAME_CAPACITY - 1U] = 'x';
    long_name[DEBUG_LINK_NAME_CAPACITY] = '\0';
    written = snprintf(name_command, sizeof(name_command),
                       "{\"type\":\"set\",\"name\":\"%s\",\"value\":0}", long_name);
    CHECK(written > 0);
    expect_bad_command(name_command, (size_t)written);
    /* 数值 token 的 47/48 字符边界独立于整行容量。 */
    memset(number, '0', sizeof(number));
    number[1] = '.';
    number[47] = '\0';
    written = snprintf(name_command, sizeof(name_command),
                       "{\"type\":\"set\",\"name\":\"x\",\"value\":%s}", number);
    CHECK(written > 0);
    CHECK(DebugLinkProtocol_DecodeCommand(name_command, (size_t)written, &command));
    CHECK(command.value == 0.0f);
    number[47] = '0';
    number[48] = '\0';
    written = snprintf(name_command, sizeof(name_command),
                       "{\"type\":\"set\",\"name\":\"x\",\"value\":%s}", number);
    CHECK(written > 0);
    expect_bad_command(name_command, (size_t)written);
    for (index = 0U; index < strlen(valid[0]); ++index)
    {
        expect_bad_command(valid[0], index);
    }
    expect_bad_command(NULL, 1U);
    CHECK(!DebugLinkProtocol_DecodeCommand(valid[0], strlen(valid[0]), NULL));
}

/** @brief 非法 JSON/schema/数值，尤其拒绝可被宽松 C 数值解析器接受的语法。 */
static void test_bad_commands(void)
{
    const char *bad[] = {
        "", "{}", "[]", "null", "garbage",
        "{\"type\":\"data\",\"name\":\"x\",\"value\":1}",
        "{\"name\":\"x\",\"value\":1}",
        "{\"type\":\"set\",\"value\":1}",
        "{\"type\":\"set\",\"name\":\"x\"}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1,\"extra\":2}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1,\"value\":2}",
        "{\"type\":\"set\",\"name\":\"x\",\"name\":\"y\",\"value\":1}",
        "{\"type\":\"set\",\"type\":\"set\",\"name\":\"x\",\"value\":1}",
        "{\"type\":\"set\",\"name\":\"\",\"value\":1}",
        "{\"type\":\"set\",\"name\":\"1x\",\"value\":1}",
        "{\"type\":\"set\",\"name\":\"x y\",\"value\":1}",
        "{\"type\":\"set\",\"name\":\"x\\u002ey\",\"value\":1}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":\"1\"}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":null}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":true}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":[1]}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":{}}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":NaN}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":Infinity}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":+1}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":01}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":-01}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":.5}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1.}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1e}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1e+}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":0x10}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1e999}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1e-999}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1e-50}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":3.5e38}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1,}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1}{}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1}\n",
        "{\"type\":\"set\",\n\"name\":\"x\",\"value\":1}",
        "{\"type\":\"set\",\"name\":\"x\",\"value\":1/*comment*/}"
    };
    size_t index;

    for (index = 0U; index < sizeof(bad) / sizeof(bad[0]); ++index)
    {
        expect_bad_command(bad[index], strlen(bad[index]));
    }
}

/** @brief binary32 极值、非正规数、负零及确定性位模式往返，精确比较有效位。 */
static void test_numeric_roundtrip(void)
{
    const uint32_t boundaries[] = {
        0x00000000U, 0x80000000U, 0x00000001U, 0x80000001U, 0x007FFFFFU,
        0x00800000U, 0x7F7FFFFFU, 0xFF7FFFFFU, 0x3DCCCCCDU, 0xBDCCCCCDU
    };
    uint32_t state = 0x12345678U;
    size_t index;

    for (index = 0U; index < 522U; ++index)
    {
        uint32_t bits;
        uint32_t received;
        DebugLinkValue_t value = {"sample", 0.0f};
        DebugLinkCommand_t command;
        char output[DEBUG_LINK_DATA_CAPACITY];
        char line[DEBUG_LINK_COMMAND_MAX_BYTES];
        const char *number;
        const char *end;
        int written;

        if (index < sizeof(boundaries) / sizeof(boundaries[0]))
        {
            bits = boundaries[index];
        }
        else
        {
            state ^= state << 13U;
            state ^= state >> 17U;
            state ^= state << 5U;
            bits = state;
        }
        memcpy(&value.value, &bits, sizeof(bits));
        if (!isfinite(value.value))
        {
            continue;
        }
        CHECK(DebugLinkProtocol_EncodeData(&value, 1U, 0U, output, sizeof(output)) > 0U);
        number = strrchr(output, ',');
        CHECK(number != NULL);
        ++number;
        end = strchr(number, '\n');
        CHECK(end != NULL);
        written = snprintf(line, sizeof(line),
                           "{\"type\":\"set\",\"name\":\"sample\",\"value\":%.*s}",
                           (int)(end - number), number);
        CHECK((written > 0) && ((size_t)written < sizeof(line)));
        CHECK(DebugLinkProtocol_DecodeCommand(line, (size_t)written, &command));
        memcpy(&received, &command.value, sizeof(received));
        CHECK(received == bits);
    }
}

/** @brief 将有界测试字节流分片推入真实组帧器，计数完整有效命令。 */
static unsigned int feed_bytes(DebugLinkParser_t *parser, const char *bytes, size_t length,
                                DebugLinkCommand_t *command)
{
    unsigned int frames = 0U;
    size_t index;

    for (index = 0U; index < length; ++index)
    {
        if (DebugLinkProtocol_PushByte(parser, (uint8_t)(unsigned char)bytes[index], command))
        {
            ++frames;
        }
    }
    return frames;
}

/** @brief 分片、连续帧、超长行及 NUL/高位字节后的整行丢弃和恢复。 */
static void test_stream(void)
{
    const char line[] = "{\"type\":\"set\",\"name\":\"target\",\"value\":-1.5}";
    const char multiple[] = "garbage\n{\"type\":\"set\",\"name\":\"one\",\"value\":1}\n"
                            "{\"value\":2,\"type\":\"set\",\"name\":\"two\"}\r\n";
    DebugLinkParser_t parser = {{0}, 0U, false};
    DebugLinkCommand_t command = {"untouched", 123.0f};
    size_t index;

    CHECK(feed_bytes(&parser, line, 8U, &command) == 0U);
    CHECK(feed_bytes(&parser, line + 8U, strlen(line) - 8U, &command) == 0U);
    CHECK(strcmp(command.name, "untouched") == 0);
    CHECK(command.value == 123.0f);
    CHECK(DebugLinkProtocol_PushByte(&parser, (uint8_t)'\n', &command));
    CHECK(strcmp(command.name, "target") == 0);
    CHECK(command.value == -1.5f);
    CHECK(feed_bytes(&parser, multiple, strlen(multiple), &command) == 2U);
    CHECK(strcmp(command.name, "two") == 0);
    CHECK(command.value == 2.0f);
    CHECK(!DebugLinkProtocol_PushByte(&parser, (uint8_t)'\n', &command));

    /* 最大合法行可以填满缓冲区；LF 不占行内存储。 */
    CHECK(feed_bytes(&parser, line, strlen(line), &command) == 0U);
    for (index = strlen(line); index < DEBUG_LINK_COMMAND_MAX_BYTES; ++index)
    {
        CHECK(!DebugLinkProtocol_PushByte(&parser, (uint8_t)' ', &command));
    }
    CHECK(DebugLinkProtocol_PushByte(&parser, (uint8_t)'\n', &command));
    CHECK(strcmp(command.name, "target") == 0);
    CHECK(feed_bytes(&parser, multiple, strlen(multiple), &command) == 2U);

    for (index = 0U; index <= DEBUG_LINK_COMMAND_MAX_BYTES; ++index)
    {
        CHECK(!DebugLinkProtocol_PushByte(&parser, (uint8_t)' ', &command));
    }
    CHECK(parser.discarding);
    CHECK(feed_bytes(&parser, line, strlen(line), &command) == 0U);
    CHECK(!DebugLinkProtocol_PushByte(&parser, (uint8_t)'\n', &command));
    CHECK(strcmp(command.name, "two") == 0);
    CHECK(!parser.discarding && (parser.used == 0U));

    CHECK(!DebugLinkProtocol_PushByte(&parser, 0U, &command));
    CHECK(feed_bytes(&parser, line, strlen(line), &command) == 0U);
    CHECK(!DebugLinkProtocol_PushByte(&parser, (uint8_t)'\n', &command));
    CHECK(!DebugLinkProtocol_PushByte(&parser, 0xFFU, &command));
    CHECK(feed_bytes(&parser, line, strlen(line), &command) == 0U);
    CHECK(!DebugLinkProtocol_PushByte(&parser, (uint8_t)'\n', &command));
    CHECK(feed_bytes(&parser, line, strlen(line), &command) == 0U);
    CHECK(!DebugLinkProtocol_PushByte(&parser, (uint8_t)'\r', &command));
    CHECK(DebugLinkProtocol_PushByte(&parser, (uint8_t)'\n', &command));
    CHECK(strcmp(command.name, "target") == 0);
    CHECK(!DebugLinkProtocol_PushByte(NULL, 0U, &command));
    CHECK(!DebugLinkProtocol_PushByte(&parser, (uint8_t)'x', NULL));
    CHECK(parser.used == 0U);
}

/** @brief 输出真实编码结果，供 Node.js JSON.parse 做独立互操作校验。 */
static int emit_data(void)
{
    const DebugLinkValue_t values[] = {{"arm.yaw.feedback_rad", 0.125f},
                                      {"arm.yaw.target_rad", 0.25f}};
    char output[DEBUG_LINK_DATA_CAPACITY];

    if (DebugLinkProtocol_EncodeData(values, 2U, 123U, output, sizeof(output)) == 0U)
    {
        return EXIT_FAILURE;
    }
    fputs(output, stdout);
    return EXIT_SUCCESS;
}

/** @brief 从 stdin 接收真实 JS 编码的命令，并输出已解码结果。 */
static int decode_stdin(void)
{
    DebugLinkParser_t parser = {{0}, 0U, false};
    DebugLinkCommand_t command;
    unsigned int count = 0U;
    int byte;

    while ((byte = getchar()) != EOF)
    {
        if (DebugLinkProtocol_PushByte(&parser, (uint8_t)byte, &command))
        {
            printf("{\"name\":\"%s\",\"value\":%.9g}\n", command.name, (double)command.value);
            ++count;
        }
    }
    return (count != 0U) ? EXIT_SUCCESS : EXIT_FAILURE;
}

/** @brief 默认运行全部断言；额外模式用于 C/JavaScript 的实际双向数据交换。 */
int main(int argc, char **argv)
{
    if ((argc == 2) && (strcmp(argv[1], "--emit-data") == 0))
    {
        return emit_data();
    }
    if ((argc == 2) && (strcmp(argv[1], "--decode-stdin") == 0))
    {
        return decode_stdin();
    }
    test_encode();
    test_data_validation();
    test_decode();
    test_bad_commands();
    test_numeric_roundtrip();
    test_stream();
    printf("DebugLink: %u checks passed\n", checks);
    return EXIT_SUCCESS;
}
