# Pi 与真实下位机串口通信协议

日期：2026-10-26。现有实现：`mcu-v0.1`。本次新增动作与反馈定义：`mcu-v0.2` 联调草案。

本协议沿用 Pi 当前的帧头、长度字段、小端序和 CRC16，保留 `mcu-v0.1` 查询及遥测格式。新增命令使用独立命令码。动作含义与《下位机动作与上传信息》一致：腕部按角度控制，抓部按下位机力矩参数组执行夹紧、保持和释放。

## 1. 串口连接

| 项目 | 定义 |
| --- | --- |
| 数据位、校验、停止位 | 8N1：8 数据位、无奇偶校验、1 停止位 |
| 流控 | 无 |
| 波特率 | 写入双方一致的连接配置；联调登记表记录实际值 |
| 信号电平、接口、接线 | 联调登记表记录实际值、TX/RX/GND 对应关系 |
| 多字节整数 | 小端序 |
| 有符号整数 | 二进制补码 |
| 字符串 | UTF-8，不附加结尾零字节 |
| 位置 | 线上以整数微米传输；上位机换算为米 |
| 角度 | 线上以整数微弧度传输；上位机换算为弧度 |
| 时间 | 下位机本次启动后的单调递增纳秒数，`uint64` |

`uint8/uint16/uint32/uint64` 分别占 1/2/4/8 字节；`int32/int64` 分别是 4/8 字节有符号整数。本文偏移均从 DATA 第一个字节开始，以字节计数。表中字段按列出顺序连续排列，无结构体填充字节。

## 2. 完整帧

| 帧偏移 | 字段 | 长度 | 内容 |
| ---: | --- | ---: | --- |
| 0 | 帧头 | 2 | `A5 5A` |
| 2 | CMD | 1 | 命令码 |
| 3 | LEN | 1 | DATA 字节数，0–255 |
| 4 | DATA | LEN | 对应命令的数据 |
| 4+LEN | CRC | 2 | 低字节在前 |

完整帧长度为 `LEN+6`。CRC16/CCITT-FALSE：多项式 `0x1021`，初值 `0xFFFF`，输入和输出均不反射，最终异或值 `0x0000`。计算范围为 `CMD | LEN | DATA`，不含帧头与 CRC。数据中的 `A5 5A` 按普通数据处理，不进行转义。

串口按字节流接收，接收端依据帧头、CMD、LEN 和 CRC 取得完整帧。一次串口读取可包含半帧、一帧或多帧。接收端只向上层交付完整且 CRC 正确的帧；不完整帧等待到连接配置中的 `partial_timeout_ms` 后结束本次组帧。该时间从帧头第一个字节到达时起计。

## 3. 命令码总表

方向“Pi→MCU”表示 Pi 发送，“MCU→Pi”表示下位机发送。

| CMD | 方向 | 名称 | DATA |
| --- | --- | --- | --- |
| `0x13` | 双向 | 现有原始遥测查询 | 请求 0 字节；回复保持现有 36 字节 |
| `0x7F` | MCU→Pi | 现有 ACK | 保持现有 2 字节 |
| `0x20` | Pi→MCU | 获取设备说明 `describe` | 请求公共头 |
| `0x21` | MCU→Pi | 设备说明分片 | 第 5 节 |
| `0x22` | Pi→MCU | 查询完整快照 `query` | 请求公共头 |
| `0x23` | Pi→MCU | 设置遥测上传周期 | 请求公共头 + `period_us:uint32` |
| `0x24` | Pi→MCU | 通信心跳 | 请求公共头 |
| `0x30` | Pi→MCU | 夹爪组分阶段动作 `station_stage` | 第 6 节 |
| `0x31` | Pi→MCU | 机身水平移动 `body_translate` | 第 6 节 |
| `0x32` | Pi→MCU | 机身升降 `set_base_lift_target` | 第 6 节 |
| `0x33` | Pi→MCU | 减速停止 `motion_stop` | 第 6 节 |
| `0x34` | Pi→MCU | 单轴回零 `home` | 第 6 节 |
| `0x35` | Pi→MCU | 单轴调试 `axis_target` | 第 6 节 |
| `0x36` | Pi→MCU | 单轴使能设置 `axis_enable` | 第 6 节 |
| `0x37` | Pi→MCU | 查询动作结果 `action_query` | 第 6 节 |
| `0x60` | MCU→Pi | 实际关节采样 | 第 8 节 |
| `0x61` | MCU→Pi | 三组抓牢采样 | 第 8 节 |
| `0x62` | MCU→Pi | 四路激光采样 | 第 8 节 |
| `0x63` | MCU→Pi | 机身与夹爪组位置采样 | 第 8 节 |
| `0x64` | MCU→Pi | 运行状态采样 | 第 8 节 |
| `0x65` | MCU→Pi | 运动状态采样 | 第 8 节 |
| `0x66` | MCU→Pi | 停车事件 | 第 8 节 |
| `0x6F` | MCU→Pi | 本次快照发送结束 | 第 8 节 |
| `0x70` | MCU→Pi | 动作回执 | 第 7 节 |
| `0x71` | MCU→Pi | 非动作请求结果 | 第 7 节 |

`0x20–0x71` 中列出的新增命令 DATA 首字节均为版本号 `0x02`。`0x13`、`0x7F` 不增加版本字节。新增命令不用 `0x7F` 表示动作完成。

### 3.1 现有 `mcu-v0.1`

`0x13` 请求无 DATA。回复 DATA 前 34 字节为 17 个 `int16` 力矩原始计数，最后 2 字节为 `uint16` 原始激光毫米值。力矩换算为 `原始计数×0.01 Nm`。现有 `0x7F` DATA 为 `原命令:uint8 + 结果码:uint8`。

现有遥测和新增遥测由 CMD 区分。新增动作模式中，位置、抓牢状态、采样时间与动作结果通过本协议新增命令上传；现有力矩通道的物理对应关系仍按设备说明登记。

## 4. 请求公共头与编号

所有 Pi→MCU 新增命令均以下列 29 字节公共头开始。

| DATA 偏移 | 字段 | 类型 | 定义 |
| ---: | --- | --- | --- |
| 0 | `version` | uint8 | 固定 2 |
| 1 | `request_id` | uint32 | 一次请求编号，同一次连接依次递增 |
| 5 | `host_session_id` | uint64 | Pi 控制会话编号，0 不使用 |
| 13 | `boot_id` | uint64 | 目标下位机本次启动编号 |
| 21 | `command_id` | uint64 | 动作编号；非动作请求填 0 |

Pi 为一次控制会话分配非零 `host_session_id`，重连同一个下位机启动时继续使用原编号。下位机每次启动生成不同的非零 `boot_id`，启动期间保持不变。动作由 `(boot_id, host_session_id, command_id)` 三个编号共同确定。

首次 `describe` 的 `boot_id=0`、`command_id=0`；下位机回复实际 `boot_id`。后续请求带该实际编号。`request_id` 达到最大值后从 1 继续；请求未完成时不复用其编号。动作编号从 1 递增，在同一个控制会话内不重复分配。

上位机应用将两个 64 位身份编号表示为 16 位小写十六进制字符串，保留前导零。二进制 `command_id` 与上位机动作名称的对应表由 Pi 保存，例如应用动作 `g003-close-001` 对应线上动作编号 1。设备启动变化时，上位机重新读取设备说明、位置参考、抓牢状态及活动动作。

## 5. 设备说明与启动连接

### 5.1 设备说明分片 `0x21`

DATA 前 29 字节使用请求公共头格式，回填请求编号、控制会话编号及实际启动编号，`command_id=0`。随后为：

| 偏移 | 字段 | 类型 | 定义 |
| ---: | --- | --- | --- |
| 29 | `total_bytes` | uint32 | 完整设备说明 UTF-8 字节数，最大 65,535 |
| 33 | `offset` | uint32 | 本分片在完整设备说明中的起始字节偏移 |
| 37 | `chunk_bytes` | uint8 | 本分片字节数，1–217 |
| 38 | `chunk` | byte 数组 | `chunk_bytes` 个连续字节 |

每帧 `LEN=38+chunk_bytes`。分片按 `offset` 递增连续发送。接收端收齐 `total_bytes` 字节后，统一按 UTF-8 解码为一个 JSON 对象；UTF-8 多字节字符可以跨分片。每次 `describe` 都发送完整设备说明。

### 5.2 设备说明字段

| 字段 | 类型与必填内容 |
| --- | --- |
| `protocol` | 字符串 `mcu-v0.2` |
| `device_id`、`firmware_version` | 设备编号、固件版本字符串 |
| `boot_id` | 本次启动编号的 16 位十六进制字符串，与分片头一致 |
| `time_unit` | 字符串 `ns` |
| `axes` | 11 条关节记录；每条含 `axis_id`、`joint_name`、`motor_id`、`kind`、`positive_direction`、`zero_reference`、`minimum`、`maximum`、`position_tolerance`、`maximum_speed`、`position_source`、`homing_supported` |
| `gripper_profiles` | 每组夹爪的参数组；每条含 `station_id`、`profile_code`、`profile_id`、`purpose`；purpose 为 `hold` 或 `release` |
| `grip_detector` | 判定来源、检测周期、确认时间、检测有效性含义；分别对应 `source`、`sample_period_us`、`confirmation_time_us`、`valid_meaning` |
| `scan_wrist_angles_rad` | 三组扫描腕角；每组包含 `left`、`right` 两个弧度值，对应 lift 阶段的实际目标 |
| `lasers` | 4 条通道记录；含 `channel_id`、`channel`、`mount_frame`、`origin_m`、`direction`、`minimum_range_m`、`maximum_range_m`、`calibration_id` |
| `telemetry` | 含 `minimum_period_us`、`maximum_period_us`、`default_period_us`、`maximum_sample_skew_ns`、`request_timeout_ms`、`partial_timeout_ms`、`heartbeat_period_us` |
| `disconnect_policy` | 心跳超时后各移动轴、抓部的实际处理规则及 `timeout_us` |
| `motion_profile` | 运动速度、停止判断及停车资料，采用主接口文档定义的实测或已确认固件参数 |
| `position_derivation` | 每个换算坐标采用的实际关节、已抓牢参考点和换算公式 |
| `result_retention` | `minimum_terminal_records=64`、`minimum_retention_s=600` |
| `active_action` | 无活动动作时为 null；有动作时含控制会话编号、动作编号、命令码、阶段和状态 |

`kind` 为 `linear` 或 `angular`。设备说明中的线性值使用米，角度值使用弧度，速度分别使用米/秒和弧度/秒；设备说明为 JSON，不采用遥测中的整数缩放。`position_source` 写明编码器、回零后计数或机构换算的具体来源。激光存在质量读数时，在该通道附加 `quality_meaning` 与 `quality_scale`，说明数值含义和刻度。尚未测量的校准参数写 null；已经确认的参数填写实际值和资料编号。

### 5.3 连接顺序

1. Pi 按登记配置打开串口，发送 `describe`。
2. 下位机发送设备说明，Pi 核对关节、夹爪组、激光通道和实际固件版本。
3. Pi 发送 `query`，读取完整快照及当前活动动作。
4. Pi 用 `0x23` 设置周期，启动心跳；下位机回复实际采用的周期。
5. Pi 按动作编号发送动作，并按回执及对应实际反馈推进下一阶段。

`period_us=0` 表示关闭周期上传，查询快照仍可使用。非零周期必须在设备说明给出的范围内。`0x24` 心跳只更新通信存活时间，不生成动作、不改变运动目标。失联后的移动轴和抓部处理按设备说明执行，重连先读取实际状态和原动作结果。

## 6. 动作编码

以下表格中的 DATA 都从公共头后，即偏移 29 开始。除另有说明，动作请求的 `command_id` 非零；参数均为绝对目标。

### 6.1 夹爪组、关节与阶段编号

夹爪组编号：`1=G001`、`2=G002`、`3=G003`；`0` 表示不对应单组。

| axis_id | 上位机关节名 | 坐标类型 |
| ---: | --- | --- |
| 1 | `slide001_joint` | G001 升降，线性 |
| 2 | `slide002x` | G002 水平导轨，线性 |
| 3 | `slide002z` | G002 升降，线性 |
| 4 | `slide003x_joint` | G003 水平导轨，线性 |
| 5 | `slide003z` | G003 升降，线性 |
| 6 | `slide001lwrist_joint` | G001 左腕，角度 |
| 7 | `slide001rwrist_joint` | G001 右腕，角度 |
| 8 | `slide002lwrist_joint` | G002 左腕，角度 |
| 9 | `slide002rwrist_joint` | G002 右腕，角度 |
| 10 | `slide003lwrist_joint` | G003 左腕，角度 |
| 11 | `slide003rwrist_joint` | G003 右腕，角度 |

G001 水平移动通过机身 X 与 G002/G003 导轨补偿完成，不另设虚构水平关节。机身升降由已有升降轴协调完成，不另设未安装电机。`axis_id` 到实际驱动器的 `motor_id` 映射由设备说明给出。

| phase_code | 阶段 | 完成条件 |
| ---: | --- | --- |
| 1 | `open` | 指定组实际释放完成，另外两组保持夹持 |
| 2 | `lift` | 升降到目标、左右腕到约定扫描角度 |
| 3 | `translate` | G002/G003 到指定地图 X |
| 4 | `align` | 左右腕分别到目标角度 |
| 5 | `lower` | 升降到目标，腕部保持实际角度；可上升或下降 |
| 6 | `close` | 检测有效且确认本次动作已抓牢，随后保持 |
| 7 | `body_translate` | 机身 X 到目标，G002/G003 落座位置保持 |
| 8 | `base_lift` | 机身 Z 到目标，三组落座位置保持 |
| 9 | `stop` | 被停止轴实际停稳 |
| 10 | `home` | 指定轴建立实际零点参考 |
| 11 | `axis_target` | 指定轴到目标 |
| 12 | `axis_enable` | 指定轴实际使能状态等于请求 |

### 6.2 `0x30` 分阶段动作

公共头之后先写 `station_id:uint8`、`phase_code:uint8`，随后按阶段写参数。其余阶段通过相应独立 CMD 发送。

| 阶段 | 附加参数顺序 | DATA 总长度 |
| --- | --- | ---: |
| open，1 | `profile_code:uint16` | 33 |
| lift，2 | `position_um:int32` | 35 |
| translate，3 | `position_um:int32`，G002/G003 地图 X | 35 |
| align，4 | `left_urad:int32`、`right_urad:int32` | 39 |
| lower，5 | `position_um:int32`，升降关节坐标 | 35 |
| close，6 | `profile_code:uint16` | 33 |

`profile_code` 通过设备说明映射到 `profile_id`，编号 0 不使用。同一夹爪组使用该组公布的参数组。抓部不接收角度目标。`lift` 的扫描腕角由固件配置并在设备说明中给出；`lower` 不联动改腕角。

### 6.3 其他动作与结果查询

| CMD | 公共头后参数顺序 | DATA 总长度 |
| --- | --- | ---: |
| `0x31` | `position_um:int32`，机身地图 X | 33 |
| `0x32` | `position_um:int32`，机身地图 Z | 33 |
| `0x33` | `target_host_session_id:uint64`、`target_command_id:uint64` | 45 |
| `0x34` | `axis_id:uint8` | 30 |
| `0x35` | `axis_id:uint8`、`position_scaled:int32` | 34 |
| `0x36` | `axis_id:uint8`、`enabled:uint8`，0 关闭、1 开启 | 31 |
| `0x37` | `target_host_session_id:uint64`、`target_command_id:uint64`；公共头 `command_id=0` | 45 |

`position_scaled` 在线性轴上为微米，在腕轴上为微弧度。所有运动采用设备说明中已确认的运动参数；上位机不在每条动作中重复指定速度、加速度或停车距离。

`motion_stop` 有自己的动作编号，目标为同一个 `boot_id` 下的指定动作。停止时夹爪组继续保持，待实际停稳后，停车动作返回 `succeeded`，原动作返回 `cancelled`。若原动作已终止，返回原动作结果及本次停车处理结果。上位机停止探索后，按已经执行过的位置和腕角返回最后确认抓牢位置；下位机逐段执行请求。

## 7. 回执、查询与动作记录

### 7.1 动作回执 `0x70`

DATA 前 29 字节与公共头相同，`boot_id` 为实际启动编号，`host_session_id`、`command_id` 指向被报告动作。直接回复的 `request_id` 对应当前请求；主动状态变化时 `request_id=0`。结果查询返回的回执使用查询请求的 `request_id`，动作身份仍为被查询动作。

| 偏移 | 字段 | 类型 | 定义 |
| ---: | --- | --- | --- |
| 29 | `event_time_ns` | uint64 | 实际状态变化时间 |
| 37 | `action_cmd` | uint8 | 原动作 CMD |
| 38 | `phase_code` | uint8 | 第 6 节阶段编号 |
| 39 | `state` | uint8 | 1 accepted、2 executing、3 succeeded、4 failed、5 cancelled |
| 40 | `reason_code` | uint16 | 0 表示无失败原因 |
| 42 | `execution_started` | uint8 | 0 尚未执行、1 已开始执行 |

`LEN=43`。`accepted` 表示下位机已接收并建立动作记录；`executing` 表示实际执行；后三种为最终结果。夹紧处于检测等待时仍是 `executing`，抓部阶段为 `closing`；只有有效的本次抓牢判定才进入 `succeeded` 与 `holding`。

若新动作 B 因动作 A 正在执行而未开始，B 返回 `failed/execution_started=0/reason_code=3`；A 的活动状态和回执继续按 A 的编号保存。几何接触、力矩目标与实际抓牢判定各自记录，不互相替代。

### 7.2 非动作请求结果 `0x71`

DATA 前 29 字节与公共头相同，`command_id=0`，后续为 `request_cmd:uint8`、`reason_code:uint16`、`value:uint32`，`LEN=36`。`value` 在设置上传周期时填写实际 `period_us`，其余请求填 0。`describe` 和 `query` 正常时以设备说明分片和快照结束帧回复；无法完成时返回 `0x71` 及原因。

| reason_code | 含义 |
| ---: | --- |
| 0 | 正常 |
| 1 | 命令不支持 |
| 2 | 参数、字段长度或编号不符合定义 |
| 3 | 另一个动作正在执行 |
| 4 | 轴未建立零点参考 |
| 5 | 轴未使能 |
| 6 | 目标超过实际行程 |
| 7 | 驱动器或传感器报告故障 |
| 8 | 抓牢检测无效 |
| 9 | 抓牢确认时间用尽，仍未确认 |
| 10 | 保持期间失去抓牢 |
| 11 | 请求的启动编号与当前启动不一致 |
| 12 | 动作记录已超过保存范围 |
| 13 | 相同动作编号的参数与原请求不同 |
| 14 | 未找到被查询或被停止动作 |
| 15 | 原动作被指定停车动作取消 |
| 16 | 请求周期超出设备公布范围 |

### 7.3 保存与重连

下位机保存全部活动动作，以及至少最近 64 条且至少 600 秒的最终结果；两项保存条件同时满足后才能移除最终结果。当前启动内，同一控制会话的动作编号最高值继续保留。

同一动作身份和相同参数再次到达时，返回已保存状态，不再次执行。相同动作身份但参数不同，返回原因 13。动作编号低于或等于已记录最高值、但结果已移除时，返回原因 12，不作为新动作执行。新控制会话仅在无活动动作时建立；重连查询与指定停车可读取、停止已报告的原会话动作。

Pi 通信超时后记录该动作“结果未知”，重连后使用 `action_query` 查明结果；不把回复丢失解释为动作未执行。请求接收、执行开始、最终结果、停车事件分别保留实际时间。

## 8. 遥测编码

### 8.1 遥测公共头

`0x60–0x65` 均使用以下 25 字节公共头。

| 偏移 | 字段 | 类型 | 定义 |
| ---: | --- | --- | --- |
| 0 | `version` | uint8 | 2 |
| 1 | `boot_id` | uint64 | 实际启动编号 |
| 9 | `sample_sequence` | uint64 | 本次完整快照编号，每次递增 |
| 17 | `sample_time_ns` | uint64 | 本次快照参考时间 |

同一次快照的全部采样帧使用相同 `boot_id`、`sample_sequence` 和参考时间。各传感器实际采样时间单独传输；参考时间不覆盖它们。周期上传和主动查询共用一条递增快照编号序列。上位机接收时间另用 Pi 自己的单调时钟记录。

### 8.2 实际关节 `0x60`

公共头后为 `count:uint8`，再连续排列 count 条 28 字节记录；`LEN=26+28×count`，每帧 count 为 1–8。11 轴分两帧上传，保持同一快照编号。每条记录为：

`axis_id:uint8 | flags:uint8 | position_scaled:int32 | velocity_scaled:int32 | encoder_count:int64 | acquired_ns:uint64 | error_code:uint16`

flags 位：bit0 位置有效、bit1 已回零、bit2 已使能、bit3 负限位触发、bit4 正限位触发、bit5 速度有效、bit6 原始编码器有效、bit7 保留为 0。无效数据对应数值字节填 0，上位机依据有效位转换为 null。

位置单位在线性轴上为微米、腕轴上为微弧度；速度对应每秒单位。`acquired_ns` 是实际位置采样时间。原始编码器有效时，编码器、位置与有效速度属于该采样时刻。错误码 0 表示该轴当前无错误，非零值及含义由固件版本对应的错误表给出。限位触发与轴错误分别记录。

### 8.3 三组抓牢 `0x61`

公共头后为 `count:uint8`，固定为 3，再排列 3 条 30 字节记录，`LEN=116`。每条为：

`station_id:uint8 | flags:uint8 | grip_phase:uint8 | detector_code:uint8 | profile_code:uint16 | action_host_session_id:uint64 | action_command_id:uint64 | acquired_ns:uint64`

flags 位：bit0 判定有效、bit1 已抓牢、bit2 释放完成；其余位为 0。`grip_phase`：1 closing、2 holding、3 releasing、4 released。`detector_code`：0 正常、1 检测等待、2 检测无效、3 确认时间用尽、4 保持期间失去抓牢。下位机按实际检测过程填写，检测等待不写成释放完成。

动作身份指向最近建立当前抓部程序的动作，不因查询或停车改成查询、停车编号。启动后尚未执行抓部程序时，两项动作身份编号均为 0，抓牢判定仍按实际检测上传。`acquired_ns` 属于实际抓牢检测，不使用消息编码时间。抓部角度、力矩或电流不是本帧必填信息；固件已有的原始力矩仍可用 `0x13` 读取。

### 8.4 四路激光 `0x62`

公共头后为 `count:uint8`，固定为 4，再排列 4 条 26 字节记录，`LEN=130`。每条为：

`channel_id:uint8 | status:uint8 | sensor_sequence:uint64 | acquired_ns:uint64 | distance_um:uint32 | quality:uint16 | quality_valid:uint8 | reserved:uint8`

通道编号：1 front_down、2 front_horizontal、3 rear_down、4 rear_horizontal。status：1 HIT、2 NO_RETURN、3 DROPOUT、4 NEAR_FIELD、5 SENSOR_ERROR。HIT 的 `distance_um` 为有效测距；其余状态填 0，并由上位机转换为 null。`quality_valid=0` 时 quality 填 0，上位机转换为 null；有质量字段时，其刻度由设备说明给出。reserved 固定 0。

每条通道独立维护采样编号和实际采样时间；DROPOUT 不产生虚构新样本，保留该通道最近实际编号与时间，并用状态表示本次缺样。NO_RETURN 是一次正常完成的无回波采样，编号和时间正常更新。

### 8.5 机身与夹爪组位置 `0x63`

公共头后为 `count:uint8`，固定为 4，分别是机身和三组夹爪，每条 20 字节，`LEN=106`。

`entity_id:uint8 | flags:uint8 | x_um:int32 | z_um:int32 | acquired_ns:uint64 | source:uint8 | reserved:uint8`

`entity_id=0` 为机身，1/2/3 为 G001/G002/G003。flags bit0 X 有效、bit1 Z 有效，其余为 0。source：1 直接编码器测量、2 根据实际编码器和已抓牢位置换算；reserved 为 0。换算使用的关节、参考点和公式由设备说明的 `position_derivation` 给出。无效坐标填 0，上位机转换为 null。

### 8.6 运行状态 `0x64`

公共头后依次为 `run_state:uint8 | emergency_stop:uint8 | communication_state:uint8 | fault_count:uint8`，再跟随 fault_count 条 5 字节故障记录：`source_type:uint8 | source_id:uint8 | code:uint16 | active:uint8`。`LEN=29+5×fault_count`，fault_count 最大 45。

run_state：1 idle、2 executing、3 stopping、4 fault。emergency_stop：0 未触发、1 已触发。communication_state：1 正常心跳、2 心跳超时。source_type：1 轴、2 抓部、3 激光、4 控制器；source_id 对应该类编号，控制器为 0。active=1 表示当前故障，0 表示已解除事件。无当前故障且无解除事件时 fault_count=0。

### 8.7 运动状态 `0x65`

公共头后依次为：

`action_host_session_id:uint64 | action_command_id:uint64 | station_id:uint8 | phase_code:uint8 | coordinate:uint8 | flags:uint8 | velocity_scaled:int32 | conditions_id:uint32`

`LEN=53`。coordinate：1 机身地图 X、2 升降关节、3 机身地图 Z、4 左腕角度、5 右腕角度、6 单轴关节；coordinate=6 时再追加 `axis_id:uint8`，LEN=54。flags bit0 正在停车、bit1 已停止、bit2 速度有效，其余为 0。速度按坐标类型使用微米/秒或微弧度/秒。`conditions_id` 对应设备说明中的负载和姿态工况；尚未登记时为 0。

无活动动作时两项动作身份编号为 0，station_id=0、phase_code=0、coordinate=1；停止位与速度根据实际状态填写。复合动作的统一速度字段表示主运动坐标速度，各联动轴速度继续由关节采样分别上传。

### 8.8 停车事件 `0x66`

停车事件 DATA 前 29 字节使用请求公共头，指向停车动作，直接回复使用停车请求编号。后续为：

`target_host_session_id:uint64 | target_command_id:uint64 | event_kind:uint8 | station_id:uint8 | phase_code:uint8 | coordinate:uint8 | axis_id:uint8 | event_time_ns:uint64 | position_scaled:int32`

`LEN=62`。`event_kind=1` 表示下位机收到停车指令，2 表示实际停稳。坐标枚举同运动状态；不对应单轴时 axis_id=0。两次事件使用同一实际下位机时钟；线性位置为微米，腕角为微弧度。多轴停车按每个实际运动坐标分别上传两种事件，保留同一停车与原动作身份。

### 8.9 快照结束 `0x6F`

DATA 使用请求公共头，再附 `sample_sequence:uint64 | sample_time_ns:uint64 | frame_count:uint16 | present_mask:uint16`，`LEN=49`。主动上传时 request_id=0、host_session_id=0、command_id=0；查询回复带原 request_id 和控制会话编号。

present_mask 的 bit0–bit5 分别对应 `0x60–0x65`；其余为 0。完整快照必须包含这六类，mask=`0x003F`。frame_count 为本次快照 `0x60–0x65` 的实际帧数，标准 11 轴配置为 7。接收端依据快照编号、类型、各条记录编号与结束帧组成一次完整快照；缺失部分保留为未收到，不用上一快照补写为当前采样。

## 9. 上传周期与串口带宽

标准完整快照：两帧关节采样各 250/110 字节 DATA，抓牢 116、激光 130、位置 106、运行状态无故障时 29、运动状态 53、结束帧 49 字节 DATA。共 8 个完整帧，合计 891 字节；单轴运动状态额外 1 字节，故障记录每条额外 5 字节。

8N1 每字节占 10 个串口位。仅完整快照的占用为 `891×上传频率×10 bit/s`。例如 20 Hz 为 178,200 bit/s，40 Hz 为 356,400 bit/s；动作回执、心跳回复、设备说明和故障另计。联调登记表填写实际波特率、采样周期、上传周期及按该配置计算的占用。传感器采样周期与上传周期分别登记。

## 10. 抓牢、停车与时间规则

夹紧过程依次报告 closing/检测等待、有效抓牢确认、holding；释放过程依次报告 releasing、released。检测有效且未抓牢、检测无效、检测等待分别保留原状态。保持期间失去抓牢时，下位机上传实际判定及原因 10，并按设备说明执行对应轴与抓部处理。

动作 succeeded、failed、cancelled 均对应实际执行结果。Pi 按动作身份核对结果，并同时检查该动作的实际位置或抓牢判定。停车完成结合停止回执与连续实际位置确认。下位机采样时钟与 Pi 接收时钟各自记录，不相减作为设备执行时间。

停车校准记录包括：固件版本、工况编号、动作与方向、停止指令接收时间/位置、实际停稳时间/位置、连续关节位置与采样时间。由这些记录计算收到停车指令后的停车距离与停车时间；从最近有效采样到指令接收的位移另行计算。编码器分辨率、机械间隙和激光误差均登记对应原始记录编号。

## 11. 联调登记表

| 项目 | 填写内容 | 本次状态 |
| --- | --- | --- |
| 串口硬件 | 电平、接口、接线、设备节点、波特率 | 待填写实机值 |
| 固件 | 固件版本、设备编号、启动编号生成方式 | 待固件填写 |
| 命令码 | 本文 `0x20–0x71` 新增命令对应表 | 本文已给出联调定义 |
| 轴映射 | 11 个 axis_id 对应 motor_id、零点、正方向、行程、误差 | 待固件与机械填写 |
| 力矩参数组 | 三组的释放/夹紧 profile_code、profile_id | 待固件填写 |
| 抓牢检测 | 判定来源、周期、确认时间、失效含义 | 待固件填写 |
| 激光 | 四路物理通道、安装参数、量程、质量刻度、校准编号 | 待实测填写 |
| 时间 | 采样周期、通道时差、上传周期、心跳周期及超时 | 待联调填写 |
| 失联处理 | 各移动轴和抓部的实际动作 | 待固件填写 |
| 停车与误差 | 工况、连续测量记录、停车距离、位置误差、激光误差 | 待实测填写 |

## 12. 完整报文示例

本节报文由配套正常报文编码脚本生成，含完整 CRC。示例使用控制会话编号 1、启动编号 7、动作编号 1；夹紧参数组编号 2 仅用于展示已登记参数组的编码位置。生成结果保存在同目录 `MCU_SERIAL_EXAMPLES_20261026.json`，每条同时列出 DATA 字段和完整十六进制帧。

正常联调顺序为：设备说明、完整快照、G003 夹紧、accepted、executing、有效抓牢采样、succeeded、结果查询。停车联调保存原动作与停车动作的独立回执，并核对接收停车、实际停稳两次事件及终态快照。

### 12.1 编码示例

以下各条是独立的编码示例，展示字段和 CRC，不表示已经在设备上执行的记录。

**现有原始遥测查询**：CMD=0x13，LEN=0，完整帧 6 字节。

```text
A5 5A 13 00 2F 4B
```

**G003 夹紧**：CMD=0x30，LEN=33，完整帧 39 字节。

```text
A5 5A 30 21 02 2A 00 00 00 01 00 00 00 00 00 00 00 07 00 00 00 00 00 00 00 01 00 00 00 00 00 00 00 03 06 02 00 84 B8
```

**夹紧已接受**：CMD=0x70，LEN=43，完整帧 49 字节。

```text
A5 5A 70 2B 02 2A 00 00 00 01 00 00 00 00 00 00 00 07 00 00 00 00 00 00 00 01 00 00 00 00 00 00 00 00 BA 1D D2 05 00 00 00 30 06 01 00 00 00 D2 99
```

**停止指定动作**：CMD=0x33，LEN=45，完整帧 51 字节。

```text
A5 5A 33 2D 02 2B 00 00 00 01 00 00 00 00 00 00 00 07 00 00 00 00 00 00 00 02 00 00 00 00 00 00 00 01 00 00 00 00 00 00 00 01 00 00 00 00 00 00 00 22 DB
```

G003 夹紧示例的 DATA 为：版本 2，请求编号 42，控制会话编号 1，启动编号 7，动作编号 1，夹爪组编号 3，阶段编号 6，力矩参数组编号 2。停止示例使用请求编号 43、停车动作编号 2，目标为控制会话编号 1、原动作编号 1。

### 12.2 编码复核

配套脚本为 `tools/generate_mcu_serial_examples.py`，生成 34 条正常编码示例，逐条核对定义长度；最大 DATA 为 250 字节，处于单帧 255 字节范围内。CRC 标准校验向量为 ASCII `123456789`，结果 `0x29B1`。实际串口帧样例以 `MCU_SERIAL_EXAMPLES_20261026.json` 为准。34 条示例已使用 Pi 正式安装环境的 `robotics-runtime 0.5.0` 中 CRC 函数逐条复核，现有查询帧也与 Pi 编码器输出一致；结果保存于 `MCU_SERIAL_EXAMPLES_VERIFICATION_20261026.json`。
