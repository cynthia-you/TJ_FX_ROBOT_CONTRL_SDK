# DCSS 通讯数据结构说明

`DCSS` 是控制器与上位机之间 **UDP 实时通讯的数据结构体**，承载“状态回传 + 参数读写应答”。
本文同时给出 C/C++ 原始结构体、Python `ctypes` 映射以及 `subscribe()` 返回的嵌套字典结构。

> 权威定义：`contrlSDK100343/FxRtCSDef.h`
> C++ 示例副本：`DEMO_C++/FxRtCSDef.h`（仅注释同步，未改动字段）
> Python 定义：`SDK_PYTHON/fx_robot.py` 中的 `class StateCtr / RT_IN / RT_OUT / DCSS(Structure)`

---

## 一、总体说明

| 项目 | 说明 |
|---|---|
| 方向 | 控制器 → 上位机（状态回传） |
| 传输 | UDP 数据报 = 2 字节帧头 `'F'` `'X'` + `sizeof(DCSS)` 字节数据 |
| 大小 | `sizeof(DCSS) = 1428` 字节，单帧 **1430** 字节（已用 g++ 与 ctypes 实测一致） |
| 周期 | 控制器 1 ms 控制周期更新，`m_Out[i].m_OutFrameSerial` 每周期累加 |
| 对齐 | `#pragma pack(push, 4)`；结构体成员对齐均 ≤ 4 字节，ctypes 默认布局与 C 布局一致 |
| 读取方式 | C++：`OnGetBuf(&dcss)`；Python：`subscribe(DCSS())` |
| 手臂索引 | `[0]` = A 臂（左），`[1]` = B 臂（右） |

SDK 收到 UDP 帧后会把整帧数据拷贝到内部 `m_DCSS`；`OnGetBuf()` 再加锁拷贝一份给调用方，
因此每次 `subscribe()` 得到的都是一份**只读快照**，不能通过修改它来下发指令。

---

## 二、内存布局（1428 字节）

| 偏移 | 大小 | 成员 | C 类型 | 说明 |
|---:|---:|---|---|---|
| 0 | 24 | `m_State[2]` | `StateCtr[2]` | 每个 12 字节；`[0]`=A，`[1]`=B |
| 24 | 736 | `m_In[2]` | `RT_IN[2]` | 每个 368 字节；控制器回显的最近输入 |
| 760 | 624 | `m_Out[2]` | `RT_OUT[2]` | 每个 312 字节；实时反馈数据 |
| 1384 | 30 | `m_ParaName` | `FX_CHAR[30]` | 参数名，`section_name.param_name` |
| 1414 | 1 | `m_ParaType` | `FX_UCHAR` | 0=INT32，1=DOUBLE，2=STRING |
| 1415 | 1 | `m_ParaIns` | `FX_UCHAR` | 操作码 `DCSSCfgOperationType` |
| 1416 | — | *1 字节填充* | — | 为 `m_ParaValueI` 做 4 字节对齐 |
| 1416 | 4 | `m_ParaValueI` | `FX_INT32` | 整型参数值 |
| 1420 | 4 | `m_ParaValueF` | `FX_FLOAT` | 浮点参数值 |
| 1424 | 2 | `m_ParaCmdSerial` | `FX_INT16` | 上位机下发的命令序号（1~98） |
| 1426 | 2 | `m_ParaRetSerial` | `FX_INT16` | 控制器返回的应答序号 |
| **1428** | | | | **结构体总大小** |

嵌套结构体大小：`StateCtr = 12`、`RT_IN = 368`、`RT_OUT = 312`。

---

## 三、原始 C 结构体

以下定义与 `contrlSDK100343/FxRtCSDef.h` 保持一致（注释为 100343 版本语义）。

```c
typedef enum
{
	ARM_STATE_IDLE = 0,					///* 下伺服 *///
	ARM_STATE_POSITION = 1, 			///* 位置跟随 *///
	ARM_STATE_PVT = 2,					///* PVT *///
	ARM_STATE_TORQ = 3,					///* 扭矩 *///
	ARM_STATE_RELEASE = 4,				///* 释放 *///

	ARM_STATE_ERROR = 100,			   	///* 错误，需清错 *///
	ARM_STATE_TRANS_TO_POSITION = 101, 	///* 正常，切换过程,但是如果一直是这个值就是切换失败 *///
	ARM_STATE_TRANS_TO_PVT = 102,	   	///* 正常，切换过程,但是如果一直是这个值就是切换失败 *///
	ARM_STATE_TRANS_TO_TORQ = 103,	   	///* 正常，切换过程,但是如果一直是这个值就是切换失败 *///
	ARM_STATE_TRANS_TO_RELEASE = 104,  	///* 正常，切换过程,但是如果一直是这个值就是切换失败 *///
	ARM_STATE_TRANS_TO_IDLE = 109,	   	///* 正常，切换过程,但是如果一直是这个值就是切换失败 *///
} ArmState; ///* 实时通讯数据：手臂状态数据 */

typedef struct
{
	FX_INT32 m_CurState; ///* 当前状态 *///
	FX_INT32 m_CmdState; ///* 指令状态 *///
	FX_INT32 m_ERRCode;	 ///* 手臂的错误码 *///
} StateCtr; ///* 实时通讯数据：状态数据 *///

typedef struct
{
	FX_INT32 m_OutFrameSerial;		  ///* 输出帧序号   0 -  1000000 取模（控制器1ms周期累加）*///
	FX_FLOAT m_FB_Joint_Pos[7];		  ///* 反馈关节位置 *///
	FX_FLOAT m_FB_Joint_Vel[7];		  ///* 反馈关节速度 *///
	FX_FLOAT m_FB_Joint_PosE[7];	  ///* 反馈关节位置(外编) *///						20-26
	FX_FLOAT m_FB_Joint_Cmd[7];		  ///* 位置关节指令 *///							30-36
	FX_FLOAT m_FB_Joint_CToq[7];	  ///* 反馈关节电流 *///						40-46
	FX_FLOAT m_FB_Joint_SToq[7];	  ///* 反馈关节扭矩 *///							50-56
	FX_FLOAT m_FB_Joint_Them[7];	  ///* 反馈关节温度 *///
	FX_FLOAT m_EST_Joint_Firc[7];	  ///* 反馈指定公有数据（OnSetUserSpcfData*接口指定类型）（原为关节摩檫力估计值） *///						60-66
	FX_FLOAT m_EST_Joint_Firc_Dot[7]; ///* 反馈指定手臂数据（OnSetUserSpcfData*接口指定类型）（原为关节力扰动估计值微分） *///			70-76
	FX_FLOAT m_EST_Joint_Force[7];	  ///* 关节力扰动估计值（轴外力） *///					80-86
	FX_FLOAT m_EST_Cart_FN[6];		  ///* 反馈内部的状态（0~2：IMU的数据，3：PDO状态）（原为末端扰动估计值）*///							90-95
	FX_UCHAR m_TipDI;				  ///* 末端拖动按钮是否按下 1：按下， 0：未按 *///
	FX_UCHAR m_LowSpdFlag;			  ///* 机器人停止运动标志， 可用于判断是否运动到位 *///
	FX_CHAR m_pad[1];                 ///* 反馈接口OnSetSendWaitResponse返回值的检查结果 *///
	FX_UCHAR m_TrajState; 			  ///* 规划状态： 0:无规划任务; 1: 正在接收规划轨迹数据包; 2: 所有轨迹数据包接收完毕; >=3: 正在运行规划轨迹*/
} RT_OUT; ///* 实时通讯数据：控制器返回的数据  *///

typedef struct
{
	FX_INT32 m_RtInSwitch;			///* 已弃用（原为实时输入开关 用户实时数据 进行开关设置 0 -  close rt_in ;1- open rt_in） *///
	FX_INT32 m_ImpType;				///* 阻抗类型: 1关节阻抗 2迪卡尔阻抗 3力控 *///
	FX_INT32 m_InFrameSerial;		///* 已弃用（原为输入帧序号   0 -  1000000 取模） *///
	FX_INT16 m_FrameMissCnt;		///* 已弃用（原为丢帧计数） *///
	FX_INT16 m_MaxFrameMissCnt; 	///* 已弃用（原为开启后最大丢帧计数 ）*///

	FX_INT32 m_SysCyc;			 	///* 已弃用（原为0 - 1000000）*///
	FX_INT16 m_SysCycMissCnt;	 	///* 已弃用（原为实时性Miss计数）*///
	FX_INT16 m_MaxSysCycMissCnt; 	///* 已弃用（原为开启后最大实时性Miss计数）*///

	FX_FLOAT m_ToolKine[6]; 		///* 工具运动学参数 *///
	FX_FLOAT m_ToolDyn[10]; 		///* 工具动力学参数 *///

	FX_FLOAT m_Joint_CMD_Pos[7]; 	///* 关节位置指令 *///
	FX_INT16 m_Joint_Vel_Ratio;	 	///* 关节速度限制百分比 *///
	FX_INT16 m_Joint_Acc_Ratio;	 	///* 关节加速度限制百分比 *///

	FX_FLOAT m_Joint_K[7]; 			///* 关节阻抗刚度K指令 *///
	FX_FLOAT m_Joint_D[7]; 			///* 关节阻抗阻尼D指令 *///

	FX_INT32 m_DragSpType;	  		///* 拖动类型 *///
	FX_FLOAT m_DragSpPara[6]; 		///* 拖动参数类型 *///

	FX_INT32 m_Cart_KD_Type; 		///* 坐标阻抗类型 *///
	FX_FLOAT m_Cart_K[6];	 		///* 坐标阻抗刚度K指令 *///
	FX_FLOAT m_Cart_D[6];	 		///* 坐标阻抗阻尼D指令 *///
	FX_FLOAT m_Cart_KN;		 		///* 坐标阻抗零空间刚度K指令 *///
	FX_FLOAT m_Cart_DN;		 		///* 坐标阻抗零空间阻尼D指令 *///

	FX_INT32 m_Force_FB_Type; 		///* 力控反馈源类型 *///
	FX_INT32 m_Force_Type;	  		///* 力控类型 *///
	FX_FLOAT m_Force_Dir[6];  		///* 力控方向6维空间方向 *///
	FX_FLOAT m_Force_PIDUL[7];		///* 力控pid *///
	FX_FLOAT m_Force_AdjLmt;  		///* 允许调节最大范围 *///

	FX_FLOAT m_Force_Cmd; 			///* 力控指令 *///

	FX_UCHAR m_SET_Tags[16];		///* 设置记录 *///
	FX_UCHAR m_Update_Tags[16]; 	///* 更新记录 *///

	FX_UCHAR m_PvtID;       		///* 准备运行的PVT文件ID号 *///
	FX_UCHAR m_PvtID_Update; 		///* 更新PVT运行文件ID *///
	FX_UCHAR m_Pvt_RunID;	 		///* 正在运行的PVT文件ID号 *///
	FX_UCHAR m_Pvt_RunState; 		///* PVT运行状态： 0: idle，1: 正在加载，2: 运行中，3: 报错 *///

} RT_IN; ///* 实时通讯数据：用户输入的数据 *///

typedef struct
{
	StateCtr m_State[2];  ///* 实时通讯数据：双臂状态数据 *///
	RT_IN m_In[2];		  ///* 实时通讯数据：用户输入的数据 *///
	RT_OUT m_Out[2];      ///* 实时通讯数据：控制器返回的数据 *///

	FX_CHAR m_ParaName[30];	  ///* 参数名空间 *///
	FX_UCHAR m_ParaType;	  ///* 参数类型 0: FX_INT32; 1: FX_DOUBLE; 2: FX_STRING *///
	FX_UCHAR m_ParaIns;		  ///* 参数指令值 *///
	FX_INT32 m_ParaValueI;	  ///* FX_INT32 值 *///
	FX_FLOAT m_ParaValueF;	  ///* FX_FLOAT 值 *///
	FX_INT16 m_ParaCmdSerial; ///* 参数指令序列号 *///
	FX_INT16 m_ParaRetSerial; ///* 反馈校验值 *///
} DCSS; ///* UDP通讯数据结构体  *///
```

---

## 四、C 字段 → Python ctypes → 字典键

### 4.1 `StateCtr` → `states[i]`

| C 字段 | ctypes 类型 | 字典键 | 含义 |
|---|---|---|---|
| `m_CurState` | `c_int` | `cur_state` | 当前状态，见 `ArmState` |
| `m_CmdState` | `c_int` | `cmd_state` | 最近指令码，见 `DCSSCmdType` |
| `m_ERRCode` | `c_int` | `err_code` | 手臂错误码，见 `ArmError`（0 = 无错） |

### 4.2 `RT_OUT` → `outputs[i]`

| C 字段 | ctypes 类型 | 字典键 | 单位 / 说明 |
|---|---|---|---|
| `m_OutFrameSerial` | `c_int` | `frame_serial` | 输出帧序号，0~999999 循环；用于判断数据是否刷新 |
| `m_FB_Joint_Pos[7]` | `c_float * 7` | `fb_joint_pos` | deg |
| `m_FB_Joint_Vel[7]` | `c_float * 7` | `fb_joint_vel` | deg/s |
| `m_FB_Joint_PosE[7]` | `c_float * 7` | `fb_joint_posE` | deg（外编） |
| `m_FB_Joint_Cmd[7]` | `c_float * 7` | `fb_joint_cmd` | deg |
| `m_FB_Joint_CToq[7]` | `c_float * 7` | `fb_joint_cToq` | 电流，千分比 |
| `m_FB_Joint_SToq[7]` | `c_float * 7` | `fb_joint_sToq` | N·m |
| `m_FB_Joint_Them[7]` | `c_float * 7` | `fb_joint_them` | 以控制器定义为准 |
| `m_EST_Joint_Firc[7]` | `c_float * 7` | `est_joint_firc` | 自定义数据类别编码（见 6.4）；原为关节摩擦力估计值 |
| `m_EST_Joint_Firc_Dot[7]` | `c_float * 7` | `est_joint_firc_dot` | 自定义数据 116~120 / 216~220 的数值；原为关节力扰动估计值微分 |
| `m_EST_Joint_Force[7]` | `c_float * 7` | `est_joint_force` | N·m，关节轴外力估计 |
| `m_EST_Cart_FN[6]` | `c_float * 6` | `est_cart_fn` | 索引 0~2：IMU 数据；索引 3：PDO 状态；300~302 陀螺仪数据写在这里 |
| `m_TipDI` | `c_char` | `tip_di` | `b'\x01'` 按下 / `b'\x00'` 未按（**bytes**） |
| `m_LowSpdFlag` | `c_char` | `low_speed_flag` | 各关节速度 < 0.5 °/s 时为 1（**bytes**） |
| `m_pad[1]` | `c_char` | `pad` | SDK 内部使用：`OnSetSendWaitResponse` 的应答检查结果（**bytes**） |
| `m_TrajState` | `c_char` | `traj_state` | 0 无规划 / 1 接收中 / 2 接收完毕 / ≥3 运行中（**bytes**） |

### 4.3 `RT_IN` → `inputs[i]`

| C 字段 | ctypes 类型 | 字典键 | 说明 |
|---|---|---|---|
| `m_RtInSwitch` | `c_int` | `rt_in_switch` | 已弃用 |
| `m_ImpType` | `c_int` | `imp_type` | `1` 关节阻抗 / `2` 笛卡尔阻抗 / `3` 力控 |
| `m_InFrameSerial` | `c_int` | `in_frame_serial` | 已弃用 |
| `m_FrameMissCnt` | `c_short` | `frame_miss_cnt` | 已弃用 |
| `m_MaxFrameMissCnt` | `c_short` | `max_frame_miss_cnt` | 已弃用 |
| `m_SysCyc` | `c_int` | `sys_cyc` | 已弃用 |
| `m_SysCycMissCnt` | `c_short` | `sys_cyc_miss_cnt` | 已弃用 |
| `m_MaxSysCycMissCnt` | `c_short` | `max_sys_cyc_miss_cnt` | 已弃用 |
| `m_ToolKine[6]` | `c_float * 6` | `tool_kine` | 工具运动学参数 |
| `m_ToolDyn[10]` | `c_float * 10` | `tool_dyn` | 工具动力学参数 |
| `m_Joint_CMD_Pos[7]` | `c_float * 7` | `joint_cmd_pos` | deg |
| `m_Joint_Vel_Ratio` | `c_short` | `joint_vel_ratio` | %（0~100） |
| `m_Joint_Acc_Ratio` | `c_short` | `joint_acc_ratio` | %（0~100） |
| `m_Joint_K[7]` | `c_float * 7` | `joint_k` | 关节阻抗刚度 K |
| `m_Joint_D[7]` | `c_float * 7` | `joint_d` | 关节阻抗阻尼 D |
| `m_DragSpType` | `c_int` | `drag_sp_type` | 拖动 / 零空间类型 |
| `m_DragSpPara[6]` | `c_float * 6` | `drag_sp_para` | 拖动 / 零空间参数 |
| `m_Cart_KD_Type` | `c_int` | `cart_kd_type` | 坐标阻抗类型 |
| `m_Cart_K[6]` | `c_float * 6` | `cart_k` | 坐标阻抗刚度 K |
| `m_Cart_D[6]` | `c_float * 6` | `cart_d` | 坐标阻抗阻尼 D |
| `m_Cart_KN` | `c_float` | `cart_kn` | 零空间刚度 |
| `m_Cart_DN` | `c_float` | `cart_dn` | 零空间阻尼 |
| `m_Force_FB_Type` | `c_int` | `force_fb_type` | 力控反馈源类型 |
| `m_Force_Type` | `c_int` | `force_type` | 力控类型 |
| `m_Force_Dir[6]` | `c_float * 6` | `force_dir` | 力控 6 维方向 |
| `m_Force_PIDUL[7]` | `c_float * 7` | `force_pidul` | 力控 PID 参数 |
| `m_Force_AdjLmt` | `c_float` | `force_adj_lmt` | 允许调节最大范围，mm |
| `m_Force_Cmd` | `c_float` | `force_cmd` | 力控指令 |
| `m_SET_Tags[16]` | `c_ubyte * 16` | `set_tags` | 设置记录 |
| `m_Update_Tags[16]` | `c_ubyte * 16` | `update_tags` | 更新记录 |
| `m_PvtID` | `c_ubyte` | `pvt_id` | 准备运行的 PVT 文件 ID |
| `m_PvtID_Update` | `c_ubyte` | `pvt_id_update` | PVT 文件 ID 更新标记 |
| `m_Pvt_RunID` | `c_ubyte` | `pvt_run_id` | 正在运行的 PVT 文件 ID |
| `m_Pvt_RunState` | `c_ubyte` | `pvt_run_state` | 0 idle / 1 loading / 2 running / 3 error |

### 4.4 `DCSS` 参数区 → 顶层键

| C 字段 | ctypes 类型 | 字典键 | 说明 |
|---|---|---|---|
| `m_ParaName[30]` | `c_char * 30` | `ParaName` | `[[82, 46, 65, ...]]`，按首个 `\0` 截断的字节值（int）列表；空字符串为 `[[]]` |
| `m_ParaType` | `c_ubyte` | `ParaType` | `[int]` |
| `m_ParaIns` | `c_ubyte` | `ParaIns` | `[int]`，`DCSSCfgOperationType` |
| `m_ParaValueI` | `c_int` | `ParaValueI` | `[int]` |
| `m_ParaValueF` | `c_float` | `ParaValueF` | `[float]` |
| `m_ParaCmdSerial` | `c_short` | `ParaCmdSerial` | `[int]` |
| `m_ParaRetSerial` | `c_short` | `ParaRetSerial` | `[int]` |

> 注意：`ParaName` 等顶层键的值仍是“列表包一层列表”，这是 `structure2dict()` 的现有实现，不是笔误。

---

## 五、Python 字典结构（`subscribe()` 返回值）

`subscribe()` 的实际流程是：`OnGetBuf(byref(dcss))` → `structure2dict(dcss)`。
`states` / `outputs` / `inputs` 都是长度为 2 的列表，**索引 0 = A 臂（左），索引 1 = B 臂（右）**。
浮点列表在转换时统一保留 4 位小数；`c_char` 字段返回 `bytes`。

```python
{
    'para_name': ['Marvin_sub_data'],          # 固定字符串，不随设备变化
    'states': [
        {'cur_state': 0, 'cmd_state': 0, 'err_code': 0},   # A 臂
        {'cur_state': 0, 'cmd_state': 0, 'err_code': 0},   # B 臂
    ],
    'outputs': [
        {
            'frame_serial': 0,
            'pad': b'\x00',                    # bytes
            'traj_state': b'\x00',             # bytes
            'tip_di': b'\x00',                 # bytes
            'low_speed_flag': b'\x00',         # bytes
            'fb_joint_pos':       [0.0] * 7,
            'fb_joint_vel':       [0.0] * 7,
            'fb_joint_posE':      [0.0] * 7,
            'fb_joint_cmd':       [0.0] * 7,
            'fb_joint_cToq':      [0.0] * 7,
            'fb_joint_sToq':      [0.0] * 7,
            'fb_joint_them':      [0.0] * 7,
            'est_joint_firc':     [0.0] * 7,
            'est_joint_firc_dot': [0.0] * 7,
            'est_joint_force':    [0.0] * 7,
            'est_cart_fn':        [0.0] * 6,
        },
        { ... },                               # B 臂，键完全相同
    ],
    'inputs': [
        {
            'rt_in_switch': 0,                 # 已弃用
            'imp_type': 0,
            'in_frame_serial': 0,              # 已弃用
            'frame_miss_cnt': 0,               # 已弃用
            'max_frame_miss_cnt': 0,           # 已弃用
            'sys_cyc': 0,                      # 已弃用
            'sys_cyc_miss_cnt': 0,             # 已弃用
            'max_sys_cyc_miss_cnt': 0,         # 已弃用
            'tool_kine':      [0.0] * 6,
            'tool_dyn':       [0.0] * 10,
            'joint_cmd_pos':  [0.0] * 7,
            'joint_vel_ratio': 0,
            'joint_acc_ratio': 0,
            'joint_k':        [0.0] * 7,
            'joint_d':        [0.0] * 7,
            'drag_sp_type': 0,
            'drag_sp_para':  [0.0] * 6,
            'cart_kd_type': 0,
            'cart_k':        [0.0] * 6,
            'cart_d':        [0.0] * 6,
            'cart_kn': 0.0,
            'cart_dn': 0.0,
            'force_fb_type': 0,
            'force_type': 0,
            'force_dir':     [0.0] * 6,
            'force_pidul':   [0.0] * 7,
            'force_adj_lmt': 0.0,
            'force_cmd': 0.0,
            'set_tags':      [0] * 16,
            'update_tags':   [0] * 16,
            'pvt_id': 0,
            'pvt_id_update': 0,
            'pvt_run_id': 0,
            'pvt_run_state': 0,
        },
        { ... },                               # B 臂，键完全相同
    ],
    'ParaName':      [[]],
    'ParaType':      [0],
    'ParaIns':       [0],
    'ParaValueI':    [0],
    'ParaValueF':    [0.0],
    'ParaCmdSerial': [0],
    'ParaRetSerial': [0],
}
```

> `fx_robot.py` 中 `structure2dict()` 出现了两次定义，模块导入时后一次生效（包含 `pad` 与 `traj_state`）。
> 以上结构按生效版本给出。

---

## 六、字段取值说明

### 6.1 `cur_state`（`ArmState`）

| 值 | 枚举 | 含义 |
|---:|---|---|
| 0 | `ARM_STATE_IDLE` | 下伺服 |
| 1 | `ARM_STATE_POSITION` | 位置跟随 |
| 2 | `ARM_STATE_PVT` | PVT |
| 3 | `ARM_STATE_TORQ` | 扭矩（阻抗 / 力控） |
| 4 | `ARM_STATE_RELEASE` | 释放 |
| 100 | `ARM_STATE_ERROR` | 错误，需要清错 |
| 101 / 102 / 103 / 104 / 109 | `ARM_STATE_TRANS_TO_*` | 正常切换瞬间；**长时间停在该值 = 切换失败** |

### 6.2 `err_code`（`ArmError`）

| 值 | 含义 | 值 | 含义 |
|---:|---|---:|---|
| 1 | 总线拓扑异常 | 9 | 上伺服失败 |
| 2 | 伺服故障 | 10 | 请求下伺服失败 |
| 3 | PVT 异常 | 11 | 下伺服失败 |
| 4 | 请求进位置失败 | 12 | 内部错 |
| 5 | 进位置失败 | 13 | 急停 |
| 6 | 请求进扭矩失败 | 14 | 浮动基座选项与 UMI 配置不一致 |
| 7 | 进扭矩失败 | 15 | PDO 数据异常 |
| 8 | 请求上伺服失败 | 16 | 手臂为虚拟轴 |

### 6.3 到位判断

1. `outputs[i]['low_speed_flag'] == b'\x01'`（最常用）；
2. `outputs[i]['fb_joint_pos']` 与目标逐关节比较，差值 < 0.1°；
3. 规划轨迹场景下 `outputs[i]['traj_state'] == b'\x00'`。

`traj_state`、`tip_di`、`low_speed_flag`、`pad` 在 Python 中是 **`bytes`**，不要与整数 `0` 直接比较。

### 6.4 `est_joint_firc` / `est_joint_firc_dot` / `est_cart_fn`（自定义数据）

100343 版本把这三个字段复用为自定义数据通道，原物理含义仍保留在注释中：

| 字段 | 当前用途 |
|---|---|
| `m_EST_Joint_Firc[0]` | 该臂（A/B，`CHANNEL0`/`CHANNEL1`）最近一次下发的数据类别编码 |
| `m_EST_Joint_Firc[1]` | 双臂通道（`AB`，`CHANNELC`）最近一次下发的数据类别编码 |
| `m_EST_Joint_Firc_Dot` | 类别 `116~120` / `216~220` 的实际数据（每臂 7 个） |
| `m_EST_Cart_FN` | 类别 `300~302` 的陀螺仪数据（前 3 个有效） |

- 通过 `set_user_specified_data(arm, category)` → `OnSetUserSpcfData_A/B/OnSetUserSpcfData` 切换类别。
- 同一通道重复下发相同类别时 `m_EST_Joint_Firc` 不刷新；需要确认“最新类别”时先切到别的类别再切回。
- 类别表见 `DEMO_PYTHON/showcase_validate_get_dcss_data_from_user_inputCMD.py`。

### 6.5 参数区握手（`Para*`）

控制器通过 `m_ParaRetSerial` 应答配置参数读写：

```text
ret = m_ParaRetSerial
serial  = ret % 100   # 对应 m_ParaCmdSerial
ret_val = ret / 100   # 0 = 成功，非 0 = 失败（当前约定失败为 1）
m_ParaRetSerial == 0  # 控制器仍在处理
```

- 读参数成功时，结果在 `m_ParaValueI`（整型）或 `m_ParaValueF`（浮点）。
- `m_ParaCmdSerial` 由 SDK 自动分配（1~98 循环），调用方通常不需要直接操作。
- `m_ParaIns` 取值见 `DCSSCfgOperationType`：101 SET_INT32、102 SET_DOUBLE、103 GET_INT32、104 GET_DOUBLE、105 SAVE。

---

## 七、读取示例

### 7.1 C++

```cpp
#include "MarvinSDK.h"

DCSS dcss;
if (OnLinkTo(192, 168, 1, 190)) {
    OnGetBuf(&dcss);                       // 取一帧快照
    int   stateA  = dcss.m_State[0].m_CurState;   // A 臂状态
    float joint0  = dcss.m_Out[0].m_FB_Joint_Pos[0];
    unsigned char lowSpd = dcss.m_Out[0].m_LowSpdFlag;
    OnRelease();                           // 不再控制时释放
}
```

完整示例见 `DEMO_C++/showcase_validate_get_dcss_data_from_user_inputCMD.cpp`、`DEMO_C++/showcase_new_control_sdk_usage.cpp`。

### 7.2 Python

```python
from SDK_PYTHON.fx_robot import Marvin_Robot, DCSS

robot = Marvin_Robot()
robot.connect('192.168.1.190')
dcss = DCSS()
sub = robot.subscribe(dcss)

state_a     = sub['states'][0]['cur_state']
joints_a    = sub['outputs'][0]['fb_joint_pos']     # A 臂
joints_b    = sub['outputs'][1]['fb_joint_pos']     # B 臂
arrived     = sub['outputs'][0]['low_speed_flag'] == b'\x01'
cmd_joints  = sub['inputs'][0]['joint_cmd_pos']
```

---

## 八、注意事项

1. **索引**：`[0]` = A（左），`[1]` = B（右），与 Python 的 `'A'/'B'`、计算的 `arm_type/RobotSerial = 0/1` 对应。
2. **只读**：`DCSS` 是状态回传结构，修改它不会控制机器人；指令请使用 `OnClearSet/OnSet*/OnSetSend` 或对应 Python 方法。
3. **不要改字段顺序或 `#pragma pack`**：上位机与控制器按固定字节布局通信，改动会直接破坏协议。
4. **已弃用字段**：`RT_IN` 中标注“已弃用”的成员是旧版协议遗留，仍保留相同大小以兼容布局，不要再使用。
5. **刷新判断**：用 `frame_serial` 变化确认新帧；不要假设两次 `subscribe()` 之间数据一定变化。
6. **m_pad 不要使用**：该字节由 SDK 内部用于 `OnSetSendWaitResponse` 的应答校验。
7. **版本**：以上语义对应控制器 100343 及以上；旧版 `contrlSDK/` 的字段含义不同。

---

## 相关文档

- `AI_GUIDE.md` 第 5 节：订阅数据、`outputs[i]` 字段与单位
- `python_doc_contrl.md`：`subscribe()` 返回字典示例
- `c++_doc_contrl.md`：`DCSS` / `RT_IN` / `RT_OUT` 结构体摘录
- `contrlSDK100343/readme.md`：控制 SDK 说明
