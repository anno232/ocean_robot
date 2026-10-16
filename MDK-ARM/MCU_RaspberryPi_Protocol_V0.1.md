# MCU-Raspberry Pi 通信协议 V0.1

## 帧格式

```text
A5 5A | CMD | LEN | DATA[LEN] | CRC_L CRC_H
```

固定帧头为 `A5 5A`。`LEN` 为 DATA 字节数，范围为 0~255。多字节整数使用小端序。CRC 使用 CRC-16/CCITT-FALSE，只计算 `CMD + LEN + DATA`，参数为 Poly `0x1021`、Init `0xFFFF`、RefIn/RefOut 为 false、XorOut `0x0000`，发送低字节在前。测试向量：`123456789 -> 0x29B1`。

## CMD

| CMD | 含义 | 请求 DATA | MCU 响应 |
| --- | --- | --- | --- |
| `0x01` | 预留 | - | 不支持时返回 ACK |
| `0x02` | 预留 | - | 不支持时返回 ACK |
| `0x10` | 全部电机速度设为 `1.0f` | 0 字节 | ACK |
| `0x11` | 全部电机速度设为 `0.0f` | 0 字节 | ACK |
| `0x13` | 请求反馈数据 | 0 字节 | 返回反馈帧 |
| `0x7F` | ACK | 由 MCU 发送 | - |

`0x12`、`0x14~0x6F`、`0x70~0x7E` 和 `0x80~0xFF` 暂作预留。

## ACK

```text
A5 5A 7F 02 原CMD 结果码 CRC_L CRC_H
```

结果码：`0x00` 成功，`0x01` CMD 不支持，`0x02` LEN/DATA 错误。CRC 仍计算 `7F 02 原CMD 结果码`。

## 反馈响应 0x13

```text
A5 5A 13 24 DATA[36] CRC_L CRC_H
```

DATA 为 17 个 `int16_t` 力矩和一个 `uint16_t` 激光距离，全部小端序：

```text
DATA[0..33]  Motor1~Motor17 torque，单位 0.01 N·m
DATA[34..35] 激光距离，单位 mm
```

例如 `DATA` 中的力矩值 `125` 表示 `1.25 N·m`。

## 接收规则

接收端按帧头寻找起点，按 LEN 判断完整帧，支持半包和粘包。CRC 错误或帧格式错误直接丢弃，不执行命令。未知 CMD 在 CRC 正确且 LEN 合法时返回结果码 `0x01`。
