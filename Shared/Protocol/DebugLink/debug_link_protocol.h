/**
 * @file debug_link_protocol.h
 * @brief 按变量名交换数值：COMTool 原生曲线上传、JSON set 下发；不依赖 HAL/RTOS。
 * @note 上传为 $name,time_seconds,value LF，下发为单个 set 对象加 LF。
 *       数值采用有限的 binary32；名称为 ASCII 标识路径，单位写入名称。
 */
#ifndef DEBUG_LINK_PROTOCOL_H
#define DEBUG_LINK_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DEBUG_LINK_MAX_VALUES 16U
#define DEBUG_LINK_NAME_CAPACITY 64U
#define DEBUG_LINK_COMMAND_MAX_BYTES 192U

/* 包含最长上传帧及末尾 NUL；调用方可在自己的静态发送缓冲区中分配。 */
#define DEBUG_LINK_DATA_CAPACITY \
    (DEBUG_LINK_MAX_VALUES * (DEBUG_LINK_NAME_CAPACITY + 24U + 12U + 4U) + 1U)

/** @brief 一次上传的命名快照；name/value 在编码期间必须保持稳定。 */
typedef struct
{
    const char *name;
    float value;
} DebugLinkValue_t;

/** @brief 仅表示收到的设置请求；应用层仍须校验名称、权限及业务范围。 */
typedef struct
{
    char name[DEBUG_LINK_NAME_CAPACITY];
    float value;
} DebugLinkCommand_t;

/**
 * @brief 接收 owner 独占的逐行组帧状态；零初始化即可使用。
 * @note 超长行/非 ASCII 字节后丢弃至 LF；断线时由 owner 整体清零。
 */
typedef struct
{
    char bytes[DEBUG_LINK_COMMAND_MAX_BYTES];
    size_t used;
    bool discarding;
} DebugLinkParser_t;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 编码 COMTool 原生 ASCII 曲线帧，每项一行，全部结束后追加 NUL。
 * @param values 1..DEBUG_LINK_MAX_VALUES 个数值；名称不得重复。
 * @param count 实际数值数量。
 * @param time_ms 采样时间，编码成精确三位小数的秒；回绕由应用层处理。
 * @param output 发送缓冲区，不得与 values 或任何 name 存储区重叠。
 * @param capacity output 的字节容量，必须容纳 LF 和 NUL。
 * @return 发送字节数，包含各行 LF、不含 NUL；任何错误返回 0，output 保持不变。
 * @note 名称为 [A-Za-z_][A-Za-z0-9_.]*，最多 63 字符。
 *       float 按 9 位有效数字编码；不接受 NaN/Inf，不进行业务限幅。
 *       使用 snprintf 浮点格式化，应在任务上下文调用，避免在临界区内编码。
 */
size_t DebugLinkProtocol_EncodeData(const DebugLinkValue_t *values, size_t count,
                                  uint32_t time_ms, char *output, size_t capacity);

/**
 * @brief 解码一条 {"type":"set","name":"...","value":number} 命令。
 * @param line JSON 对象，不含 LF 分隔符；无需 NUL 结尾，可带空格、TAB、CR。
 * @param length 实际字节数，最大 DEBUG_LINK_COMMAND_MAX_BYTES。
 * @param command 成功时一次提交的命令；不得与 line 重叠。
 * @return 完整且合法时为 true；否则为 false，command 保持不变。
 * @note 字段顺序不限；拒绝重复/未知/缺失字段、转义字符串、非有限值、
 *       超出 float 范围及非零数下溢成零。数值 token 最多 47 字符。
 *       仅支持此固定 JSON schema，不是通用 JSON 解析器。
 */
bool DebugLinkProtocol_DecodeCommand(const char *line, size_t length,
                                     DebugLinkCommand_t *command);

/**
 * @brief 输入一个字节；LF 到达且命令合法时返回 true 并提交 command。
 * @note 支持半帧、连续帧、LF/CRLF 和超长行恢复；其余情况保持 command 不变。
 *       parser 与 command 不得重叠；解析和命令执行均应放在任务上下文。
 */
bool DebugLinkProtocol_PushByte(DebugLinkParser_t *parser, uint8_t byte,
                                DebugLinkCommand_t *command);

#ifdef __cplusplus
}
#endif
#endif /* DEBUG_LINK_PROTOCOL_H */
