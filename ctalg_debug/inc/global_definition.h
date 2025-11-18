/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file: 	global_definition.h
 * @author: 陈晓颖
 * @date: 	2013-1-10
 * @brief: 	本头文件包含所有AE8000项目中使用的全部数值定义
 */

#ifndef GLOBAL_DEFINITION_H_
#define GLOBAL_DEFINITION_H_

#include <string.h>

//#include "syslink/app_common.h"

#define AE8100_NCC_CT_VERSION "3.0.0_191120" //NCC-CT软件版本号

#define CHK_REG(X,Y)   (X&(0x01<<Y))    //PLC寄存器分通道取值    gonghao  20180320
#define GET_REG(X,Y)    (CHK_REG(X,Y)?1:0)    //获取指定通道寄存器的值   gonghao 20180321
#define CHN_CHK_REG(X) CHK_REG(X, m_channel_index)   //gonghao 20180322
#define CHN_GET_REG(X) GET_REG(X, m_channel_index)     //gonghao 20180322
#define SET_REG(X,Y)    (X|=0x01<<Y)    //将寄存器第Ybit置位为1   gonghao 20180328
#define RST_REG(X,Y)    (X&=~(0x01<<Y))    //将寄存器第Ybit重置为0   gonghao 20180328
#define CHN_SET_REG(X,Y)  (Y==0?RST_REG(X, m_channel_index):SET_REG(X, m_channel_index))      //gonghao 20180328
#define CHN_SET_REG_ALL(X,Y)  (Y==0?X=0x00:X=0xff)     //gonghao 20180328

const int CUTTER_ZERO_POS = 3;
const int MAX_CHANNEL_NUM = 12;      //系统支持最大通道数量   gonghao 20170816
const int MAX_AXIS_NUM = 64;						//系统支持最大轴数，包括主轴
const int SPINDLE_INDEX_AM = 4;					//主轴序号，仅非总线使用
const int MAX_GEOMETRY_AXIS_NUMBER = 6; 		//每个通道支持的几何轴数量
const int MAX_FPGA_CONFIG_FILE_LENGTH = 0xE1000; // FPGA_CONFIG文件大小,1M  //20171010 改为900K

const int MAX_FILE_NAME_LEN = 256;

const int DATA_PACKAGE_SIZE = 16384;		 	//数据包最大长度
const int NCC_DATA_PACKAGE_HEADER_SIZE = 8;	  	//NCCCmd数据包头大小
const int IPC_CMD_DATA_LEN = 12;				//NCC-SM与NCC-CT之间交互命令数据长度
const int SYSLINK_PERIOD = 2;					//Syslink通信周期  单位:ms
const int CHANNEL_CONTROL_PERIOD = 2;			//通道控制循环周期 单位:ms
const int PLC_CONTROL_PERIOD = 8;				//PLC控制循环周期  单位:ms
const int RETURN_REF_POS_PERIOD = 5;			//回参考点线程循环周期  单位:ms
const int PLC_PERIOD = 8;						//PLC周期   单位:ms
const int PLC_TIMEOUT = 8;						//PLC的周期timeout设置   单位:ms
const int PLC_STACK_SIZE = 1000;
const int CHANNEL_CONTROL_STACK_SIZE = 512;
const int SYSLINK_STACK_SIZE = 512;
const int PLC_TASK_PRIORITY = 12;				//PLC任务线程的优先级，用来处理二级程序
const int CHANNEL_CONTROL_PRIORITY = 13;		//下位机通道控制任务线程的优先级
const int SYSLINK_PRIORITY = 13;				//Syslink通信任务线程优先级，与通道控制优先级相同
const int CLOCK_PRIORITY = 15;					//时钟线程优先级，所有时钟线程共用一个优先级
const double ZERO = 1.0E-8;	 				//判断double类型数据是否为零的标准，如果其绝对值小于此值，则视为零
const int TRACE_TYPE_LEN = 128;			      	//调试模块信息输出使能所占空间大小，单位Byte
const int DSP_LOG_TRACE_LEN	= 50;
const int MAX_IO_CHANGE_NUM = 50;				//需要更新状态的IO数量
const int MAX_M_CODE_PROCESS_NUM = 50;			//需要处理的M代码个数
//const int EMERGENCY_STOP_PERIOD = 0;			//首次上机床时将急停等待时间设置为0
//const int RAPID_STOP_PERIOD = CHANNEL_CONTROL_PERIOD;				//快速停止等待时间
const int MAX_MESSAGE_LENGTH = 38;
const double PI = 3.1415926535897932384626433832795;
const double TWO_PI = 6.2831853071795864769252867665590;
const int INTERPOLATION_BUF_SIZE = 100;			//插补器缓冲区长度
//错误信息列表中错误信息最大数量
const int MAX_ERROR_INFO_NUMBER = 50;

//发送给NCC-SM的命令缓存最大数量
const int MAX_CMD_NUMBER = 200;

//攻丝最大误差
const double MAX_TAPPING_DELAY = 0.01;			//最大攻丝延时，10mm

// 螺距误差表最大长度
const int SCREW_COMP_TABLE_MAX_LEN = 1000;
// 最大补偿倍率
const int MAX_SCREW_COMP_RATE = 10;
// 设置最大螺距误差补偿量为100um，乘倍率后为1mm
const int MAX_SCREW_COMP_VALUE = 100;
// 螺距误差补偿数据的单位转换
const int DIV_SCREW_COMP_UNIT_TRANS	= 1000000;

//反向间隙最多在20ms/20000us内补完
const double MAX_BACKLASH_COMP_TIME = 20000;
//反向间隙500us时最大补偿步长为5mm(原来是0.02mm)
const double MAX_BACKLASH_COMP_STEP = 0.005;

const int INTERPOLATE_TIMER_ID = 2;

//通道引擎索引号
const uint8_t CHANNEL_ENGINE_INDEX = 255;    //gonghao 20170809

//刀库相关
const int MAX_TOOL_NUM = 100;					//最大刀具数
const int MAX_POT_NUM = 100;					//最大刀套数
const int MAX_D_NUM = 100;						//最大D代码数
const int MAX_H_NUM = 100;						//最大H代码数
//g代码组个数
const int G_CODE_GROUP_NUM = 32;

const int RESET_VALID_NUM = 20;
const int PAUSE_VALID_NUM = 20;
//PLC相关参数
const int PLC_X_VAR_NUM = 64;    	// 输入缓存区地址 X0.0 ~ X7.7 2014.01.09 改成最大支持数量64
const int PLC_Y_VAR_NUM = 48;    	// 输出缓存区地址 Y0.0 ~ Y5.7 2014.01.09 改成最大支持数量48
const int PLC_T_VAR_NUM = 128;    	// 用户定时器地址 T0 ~ T127
const int PLC_T_S_VAR_NUM = 10;		// 计时时间单位为S的定时器个数（位于最后，这里10表示118～127号定时器单位为S）
const int PLC_DT_VAR_NUM = 128;    	// 用户定时器预置值地址 DT0 ~ DT127
const int PLC_C_VAR_NUM = 128;    	// 用户计数器地址 C0 ~ C127
const int PLC_R_VAR_NUM = 512;    	// 内部继电器地址 R0.0 ~ R511.7
const int PLC_P_VAR_NUM = 100;    	// 子程序地址 P0 ~ P99
const int PLC_L_VAR_NUM = 100;    	// 跳转标号地址 L0 ~ L99
const int PLC_A_VAR_NUM = 32;		// 报警地址 A0 ~ A31
const int PLC_D_VAR_NUM = 256;    	// 数据表地址 D0 ~ D255
const int PLC_K_VAR_NUM = 64;		// 保持型继电器地址 K0 ~ K63
const int PLC_CAL_STACK_NUM = 16;	// 程序运算栈大小
const int PLC_SP_STACK_NUM = 40;	// 支持子程序最大调用20层
const int PLC_DL_VAR_NUM = 256;		// 支持的上升沿下降沿地址 DL0 ~ DL255
const int PLC_F_VAR_NUM = 256;  //64->256		// F寄存器 F0.0 ~ F63.7
const int PLC_G_VAR_NUM = 512;	  //64->256  	// G寄存器 G0.0 ~ G63.7
const int PLC_CODE_LENGTH = 200;
const int PLC_FATAL_ERROR_INDEX = 19;//PLC严重告警最大序号
const int PLC_SPINDLE_ORITATION_START_ADDR = 13;//PLC开始主轴定向的IO地址


const int MAX_MCP_BUTTON_NUM = 256;		 	//MCP按键最大个数


#define ZERO_DOUBLE (1.0E-8)        //#define ZERO_DOUBLE 0.00000001
#define SQUARE_ZERO_DOUBLE (1.0E-16)
#define IS_ZERO(num) (std::fabs(num)<1E-8) // 判断数据是否为0

#define INVALID_CHANNEL_INDEX (0xFF)    //非法通道号  gonghao 20180511
#define INVALID_AXIS_INDEX            (0xFF)    //非法轴号    gonghao 20180511

//FPGA时钟频率，单位MHz
const int FPGA_CLK_FREQ = 10;

//GPIO数量
const int MAX_GPIO_NUM = 128;

//speed of returing to ref pos after reached hard limit
const double RET_REF_POS_SPEED = 120.0 / 60.0 / 1000.0; //120mm/min

//获取结构体变量的偏移地址
#define offset(s, m) (size_t)&(((s*)0)->m)

//软件版本长度
const int VERSION_LEN = 128;

//心跳机制时间
const int HEARTBEAT_SEND_INTERVAL = 1E6;		//心跳发送时间间隔，1秒，单位：us
const int HEARTBEAT_CHECK_INTERVAL = 5E6;		//心跳检测时间间隔，5秒，单位：us

const int UPDATE_RT_STATE_INTERVAL = 1E4;		//更新实时状态时间间隔，10ms->100ms
const int UPDATE_PLC_INTERVAL = 2E4;			//更新PLC状态时间间隔，20ms
const int SEND_DEBUG_DATA_INTERVAL = 1E4;		//是否发送调试数据检测时间间隔，10ms

//手轮脉冲检测间隔
const int HW_PROCESS_TIME = 5E4;
//手轮脉冲移动时间
const int HW_RUN_TIME = HW_PROCESS_TIME + 5E4;//比间隔时间长50ms
//手轮速度滤波个数
const int HW_SPEED_FILTER_NUM = 8;

//系统保存IO状态个数
const int IO_NUM = 64;

//主轴速度误差
const double SPINDLE_SPEED_BIAS_LIMIT = 1.0;	//60rpm
const int SPINDLE_MONITOR_INTERVAL_COUNT = 10;
const int SPINDLE_SPEED_FILTER_NUM = 2e5 / UPDATE_RT_STATE_INTERVAL;

const int SPINDLE_ORIENT_SPEED_DETECT_TIME = 2E6 / SPINDLE_MONITOR_INTERVAL_COUNT;	//主轴定位开始检测速度时间
const int SPINDLE_ORIENT_TIMEOUT_TIME = 1E7 / SPINDLE_MONITOR_INTERVAL_COUNT;		//主轴定位超时时间

//系统最大位置值
const double MAX_POSITIVE_POS = 100.0;
const double MAX_NEGATIVE_POS = -100.0;

//主轴上刀的刀套号
const int SPINDLE_TOOL_POT = 9999;

const int DEBUG_DATA_LEN = SHARED_REGION_LEN_FOR_DEBUG_DATA - 4;

//芯片频率
const int DM8148_MAIN_FREQ = 20000000;
const int DM8168_MAIN_FREQ = 27000000;

const int PULSE_SEND_RESERVED_TIME = 0; //发送脉冲预留时间，10us

const double ROTARY_AXIS_DIS_PER_R = 0.36; //旋转轴每转距离，单位：kdeg 0.36->1

//刚性攻丝到位等待时间，微秒
const double TAPPING_WAIT_TIME = 100000;
//刚性攻丝到位允许误差
const double TAPPING_POS_REACHED_ERR = 1E-5;

//NCC_CT与NCC—CI之间的命令，使用相同的起始位和结束位
const uint16_t GPMC_CMD_FRAME_HEAD = 0xAAAA;
const uint16_t GPMC_CMD_FRAME_END = 0x5555;
//8148与FPGA发送FIFO命令的定时器。定时器内未接收到FPGA中断信号，则发送失败
const int GPMC_CMD_SEND_TIMER = 10;
const int GPMC_CMD_RECEIVE_TIMER = 10;
//NCC-CI与NCC-CT之间交互命令数据长度
const int GPMC_CMD_DATA_LEN = 12;
//待发送的命令buffer长度
const int GPMC_CMD_BUFF_LEN = 1000;
const int GPMC_CMD_MAX_REPEAT = 3;
const int GPMC_CMD_RECV_REPEAT = 3;
const int GPMC_CMD_SEND_PERIOD = 5;
const int GPMC_CMD_RECEIVE_PERIOD = 2;
//待发送的轴位置数据buffer长度
const int GPMC_AXIS_DATA_BUFF_LEN = 512;

//FPGA FIFO允许缓存个数
const int FPGA_FIFO_NUM = 4;
//刚攻时FPGA FIFO允许缓存个数
const int FPGA_TAPPING_FIFO_NUM = 2;

//缓存日志/调试信息个数
const int LOG_TRACE_INFO_NUM = 100;
const int LOG_TRACE_STACK_SIZE = 0x1000;
const int LOG_TRACE_TASK_PRIORITY = 12;

const int ALARM_STACK_SIZE = 0x1000;
const int ALARM_TASK_PRIORITY = 15;
//无限距离
const double INV_DISTANCE = 1E10;	//无穷远的距离

//MCP倍率档位个数
const int MCP_RATIO_LEVEL_NUM = 24;
//平面信息
enum ProcessPlane {
	XY = 0, ZX, YZ, THREE_DIMENSION_PLANE
};

//硬件版本号
enum HardwareVersion {
	INVALID_HW_VERSION = 0,	//无效硬件版本
	AE8100_AM_P2_3 = 1,		//AE8100-AM-NCB-P2.3
	AE8100_AM_P2_4,			//AE8100-AM-NCB-P2.4
	AE8100_AM_R1_0,			//AE8100-AM-NCB-R1.0
	AE8100_AM_R1_1,			//AE8100-AM-NCB-R1.1
	AE8100_AM_R1_2,			//AE8100-AM-NCB-R1.2
	AE8100_CM_P1_0 = 100,	//AE8100-CM-NCB-P1.0
	AE8100_CM_P1_1,			//AE8100-CM-NCB-P1.1
	AE8100_CM_P1_2,			//AE8100-CM-NCB-P1.2
	AE8100_CM_P1_3			//AE8100-CM-NCB-P1.3
};

//const int SERVO_TOOL_MAGAZINE_AXIS = 3;
const float SERVO_CUTTER_SPEED = 0.001;  //千度/秒
//插补附加信息
enum ExtraDataType {
	EX_I = 0,	//I
	EX_J,	//J
	EX_K,	//K
	EX_I1,	//I1
	EX_J1,	//J1
	EX_K1,	//K1
	EX_R,	//R
	EX_AR,	//AR张角
	EX_Q,	//半径增减量
	EX_L,	//循环次数
	EX_RP,	//RP极径
	EX_AP	//AP极角
};

/*********************LogTrace 类打印信息枚举变量 Begin************************/
//TraceLevel数据结构用于设置调试信息打印级别
enum TraceLevel {
	TRACE_NONE = 0, //不记录调试信息
	TRACE_FATAL, //异常退出或结束
	TRACE_ERROR, //严重错误Error
	TRACE_WARNING, //警告Warning，例如内存分配失败
	TRACE_INFO, //函数调用和退出，Entry-Exit
	TRACE_PROCESS, //详细调用过程，包括中间步骤
	TRACE_DETAIL
//详细调用过程，每一个步骤
};

//TraceModule数据结构为调试信息类型，表示该模块的控制位在1024bit中的位置
enum TraceModule {
	//NCC-SM
	MAIN_ENTRANCE_SM = 0, //上位机main入口
	DATA_COMMUNICATION, //数据通信模块
	COMMAND_TRANSFER, //命令转发
	CHANNEL_ENGINE_SM,    //上位机通道引擎    //gonghao 20170818
	CHANNEL_CONTROL_SM, //上位机通道控制
	ERROR_PROCESS_SM, //上位机错误处理
	STATE_MONITOR_SM, //上位机状态监控
	ALARM_DIAGNOSIS_SM, //上位机系统告警与诊断
	SYSTEM_CONFIG, //系统配置
	MCP_PROCESS, //MCP处理
	CIRCULAR_BUFFER, //循环缓冲区
	TOOL_COMPENSATION, //刀补
	COORD_TRANSFER, //坐标变换Buffer
	PROTECTION_ZONE_LIMIT, //安全区域限制模块
	INTERRUPT_PROCESS, //中断处理
	MATRIX_CALCULATION, //矩阵运算
	SYSLINK_COMMUNICATION_SM, //上位机syslink通信
	NCC_SM_CT_COMMUNICATOR_SM,
	PARAMETER_NORMALIZE, //参数标准化
	//NCC-CT
	MAIN_ENTRANCE_CT = 500, //下位机main入口
	AXIS_CONTROL, //轴控制
	SPINDLE_CONTROL, //主轴控制
	AXIS_MONITOR, //轴监控
	HANDWHEEL_CONTROL, //手轮控制
	FAST_IO, //快速IO
	SAFE_CONTROL, //安全控制
	PLC_CONTROL, //PLC控制
	CHANNEL_ENGINE_CT,    //下位机通道引擎    //gonghao 20170818
	CHANNEL_CONTROL_CT, //下位机通道控制
	ERROR_PROCESS_CT, //下位机错误处理
	STATE_MONITOR_CT, //下位机状态监控
	ALARM_DIAGNOSIS_CT, //下位机系统告警与诊断
	PRE_PROCESS, //预处理
	COMPILER, //编译器
	LOOKAHEAD, //前瞻
	INTERPOLATION, //插补器
	COMPENSATION, //补偿器
	MULTI_AXIS_PROCESS, //多轴处理器
	RUN_HOME, //回参考点
	PARA_CONFIG, //参数配置
	SYSLINK_COMMUNICATION_CT, //下位机syslink通信
	NCC_SM_CT_COMMUNICATOR_CT,
	DRIVER_COMMUNICATION, //驱动通信
	FPGA_COMMUNICATION, //FPGA通讯
	TOOL_MANAGEMENT, //刀库管理
	SPINDLE_ORIENT_MODULE,	//主轴定向
	PLC_PROCESS,		//PLC处理模块
	TOOL_PROCESS,		//刀具处理模块
	DEBUG_DATA_PROCESS,	//调试数据处理模块
	MODULE_NUMBER //模块数量
};

//错误类型，用于告警显示
enum ErrorType {
	ERROR_NONE = 0,
	//系统告警
	ERR_EMERGENCY_STOP = 1,			//紧急停止
	PLC_ALARM_ERR,					//PLC告警
	BOARD_TEMPERATURE_EXCEED_ERR,	//主板温度过高
	INTERPOLATION_HEARTBEAT_LOST,	//插补心跳丢失
	MCP_DISCONNECT,					//MCP与NC通信丢失
	DRIVE_NOT_READY,				//驱动器尚未就绪
	NCC_CT_NOT_READY,				//NCC-CT未准备好
	HMI_NOT_READY,					//HMI未准备好
	HMI_NOT_ALIVE,					//HMI工作不正常
	NCC_SM_NOT_ALIVE,				//NCC-SM工作不正常
	NCC_CT_NOT_ALIVE,				//NCC-CT工作不正常
	PLC_NOT_ALIVE,					//PLC工作不正常
	EXT_24V_DOWN,					//外部24V掉电
	TEMP_SENSOR_ALARM,				//温度传感器告警
	SYSTEM_POWER_DOWN_ERR,			//系统电压严重波动
	INTP_CYCLE_TOO_SHORT,			//插补周期设置过短
	PULSE_SEND_ERR,					//脉冲发送错误
	BATTERY_DETECT_FAILED,			//电池电量检测失败
	BATTERY_LOW_CAPACITY,			//主板电池电量不足
	AUTENTICATE_FAIL_ALERT,			//鉴权失败告警
	COMMUNICATION_ERR,				//数据通信异常
	HW_VERSION_INVALID,				//硬件版本号无效
	NCC_CI_NOT_ALIVE,				//NCC-CI工作不正常
	NCC_CI_NOT_READY,				//NCC-CI未准备好

	SAFE_DOOR_OPENED = 300,			//安全门已开启
	SAFE_DOOR_CAN_NOT_OPEN,			//加工过程中安全门禁止开启
	RESET_REQUIRED,					//操作前请复位
	CLEAR_ALARM_REQUIRED,			//操作前清先清除告警
	MCP_RATIO_INVALID,				//MCP倍率档位值无效

	//加工告警
	HAS_NOT_RETURNED_TO_REF_POINT = 1000,  //未回参考点
	RETURN_REF_POS_ERR,				//回参考点失败
	RETURN_REF_POS_DIR_ERR,			//手动回参考点方向错误
	OTHER_AXIS_RETRING_REF_POS,		//其他轴正在回参考点，请等待
	AUTO_RATIO_ZERO,				//自动倍率为0
	MANUAL_RATIO_ZERO,				//手动倍率为0
	RAPID_RATIO_ZERO,				//快速倍率为0
	RETURN_REF_POS_IN_WRONG_MODE,	//该模式下不允许回参考点
	RETURN_REF_POS_WHILE_MACHINE_LOCKED,//机床锁开启，无法回参考点

	OPEN_NC_FILE_ERR = 1100,		//打开NC文件出错
	OPEN_FILE_ERR,					//打开文件出错
	PLC_RUNNING_CHANGE_FILE_ERR,	//plc正在运行，替换PLC文件失败
	AUTO_MDA_EXCHANGE_ERR,			//运行过程中AUTO和MDA切换，此时需要复位后才可以切换
	SIMULATING_MACHINING_START_ERR,	//仿真或开始加工无效，请复位
	CHANGE_MODE_WHEN_RUNNING,		//尚未停止时无法切换模式
	CYCLE_PAUSE_FAILED,				//暂停加工失败
	NC_FILE_NOT_READY,				//加工文件无效
	TAPPING_ERROR,					//攻丝延时过大
	ROTATE_TO_OPPOSITE_DIR_ERR,		//手动模式下主轴直接向反方向旋转
	SPINDLE_CONTROL_IN_AUTO_MODE,	//自动模式下禁止控制主轴
	MACHINE_AUXILIARY_LOCKED,		//辅助锁开启，此操作禁止
	TSM_SETTING_ERR,				//TSM设置有误
	RESTART_LINE_NO_INVALID,		//加工复位行号无效
	MACHINE_LOCKED,					//机床锁开启，此操作禁止
	LADDER_NOT_MATCH,				//梯形图文件匹配失败
	TOOL_BROKEN = 1115,				//发生断刀，加工停止
	TOOL_BROKEN_DETECT_NOT_SETTED,	//断刀检测未设置
	CHANGE_TOOL_WHILE_SPINDLE_ROTATING,//主轴旋转中，无法换刀
	WAIT_FOR_RESETTING,				//复位中，请稍候
	WAIT_FOR_UPDATING_PARA,			//更新参数中，请稍候
	RESET_FAILED,					//复位失败，请重新操作
	TOOL_MAGA_ZERO_WHILE_S_ROTATING,//主轴旋转中，无法刀库回零
	Z_STOP_WHILE_SPINDLE_ROTATING,  //主轴旋转中，Z轴不能移动
	RETURN_REF_INVALID,				//当前状态下不允许回参考点
	AXIS_CONTROL_IN_CUR_MODE,		//该模式下禁止控制各轴
	CHANGE_MODE_WHEN_SIMULATING,	//仿真或轨迹预览时无法切换模式
	WAIT_FOR_CHANGING_TOOL,			//换刀中，请稍候
	SOME_AXIS_NOT_ENABLED,			//部分轴未使能
	MACHINING_ERR,					//加工异常
	AUTO_CHECK_INSTRUMENT_NOT_INSTALLED,//对刀仪未安装或设置错误
	AUTO_TOOL_MEASURE_FORBIDDEN,		//非就绪状态下禁止自动对刀
	TOOL_DETECT_WHILE_SPINDLE_ROTATING,//主轴旋转中，无法执行断刀检测
	OP_FORBIDDEN_WHILE_SPINDLE_ROTATING,//主轴旋转中，此操作禁止
	CHANNEL_AXIS_INTERFERENCE_ERROR,      //通道轴干涉错误    gonghao 20180208
	NO_AXIS_PERMIT,    //未获得轴控制权   gonghao 20180521
	NOT_SHARED_AXIS,   //非共享轴     gonghao 20180524
	TOOL_ARM_NOT_READY,   //刀臂轴不在零位   gonghao 20180528

	//轴告警
	SOFT_LIMIT_EXCEED_PLUS = 2000,  //软限位超限+
	SOFT_LIMIT_EXCEED_MINUS,     	//软限位超限-
	HARD_LIMIT_EXCEED_PLUS,       	//硬件限位超限+
	HARD_LIMIT_EXCEED_MINUS,        //硬件限位超限-
	AXIS_NOT_VALID,					//轴未使能
	DRIVE_ALARM,					//驱动器告警
	AXIS_SPEED_EXCEED,				//轴速度超限
	REF_POS_CHECK_FAILED,			//回参考点检查失败

	//主轴告警
	SPINDLE_SPEED_ABNORMAL = 2300,	//主轴速度异常
	SPINDLE_ORIENT_SPEED_ABNORMAL,	//主轴定位速度异常
	SPINDLE_ORIENT_TIMEOUT,			//主轴定位超时
	SPINDLE_OIL_COOLER_ERR,			//油冷机报警，无法控制主轴
	SPINDLE_SPEED_EXCEED,			//主轴速度超限
	SPINDLE_CHANGE_TOOL_POS_TURN,   //主轴禁止旋转
	SPINDLE_VIBRATION_EXCEED,		//主轴振动过大
	SPINDLE_NOT_EXIST,				//主轴无效

	//刀库告警
	INVALID_TOOL_NO = 2500,			//无效刀具号
	POT_CONFLICT,					//刀套号冲突
	NO_EMPTY_POT,					//无空刀位
	PLC_CUR_POT_ERR,				//PLC当前刀套号错误
	TOOL_NO_CHANGE_ERR,				//刀具号修改错误
	RESET_WHILE_CHANGING_TOOL,		//换刀时复位，请检查刀库参数
	TOOL_LEN_EXCEED,				//刀具过长，无法自动换刀
	TOOL_R_EXCEED,					//刀具半径过大，无法自动换刀
	TOOL_MAGAZINE_MANUAL_ERROR,     //刀库运行中禁止进行其他手动操作
	TOOL_MAGAZINE_AXIS_MOVE_FORBIDDEN,//刀库轴不允许转动
	INVALID_H_CODE,					//无效H补偿号
	INVALID_D_CODE,					//无效D补偿号
	CHANGE_TOOL_WITH_TOOL_COMPENSATION,//换刀前请取消刀补
	CHANGE_TOOL_FAILED,     //换刀失败    gonghao 20180126
	//初始化告警
	NC_INIT_ERR = 2700,				//NC初始化失败
	NC_CLEAR_ERR,					//NC退出失败
	SYSTEM_CONFIG_INIT_ERR,			//初始化系统配置出错
	FPGA_CONFIG_ERR,				//FPGA文件传输错误
	PCC_INIT_ERR, 					//PCC初始化出错
	KB_FIRMWARE_INIT_ERR,			//键盘面板初始化出错

	//远程更新告警
	CNC_UPDATE_SVR_ERR,				//连接更新服务器出错
	GET_UPDATE_VER_ERR,				//获取更新程序版本出错
	CURR_VER_LATEST,			    //当前版本即为最新
	GET_UPDATE_FILE_ERR,			//获取更新程序文件出错
	DTC_UPDATE_SVR_FAIL,			//扫描远程更新服务器失败
	GET_IP_ADDR_FAIL,				//本地IP地址获取失败
	GET_CURR_VER_FAIL,				//本地程序版本号获取失败

	//配置参数错误告警
	SYSTEM_CONFIG_ERR = 3200,		//系统参数设置错误
	MAX_ACC_SET_ERR,				//系统/轴加速度不匹配
	SOFT_LIMIT_SET_ERR,				//软件限位设置错误
	HMI_SAVE_CONFIG_FAILED,			//HMI保存参数失败
	NC_UPDATE_CONFIG_FAILED,		//NC更新参数失败
	POT_SETTING_ERR,				//刀套号设置有误
	DATABASE_UPDATE_NEEDED,			//请更新配置参数数据库
	READ_CONFIG_DATA_FAILED,		//读取配置参数失败
	HOME_POS_ERR,					//参考点位置设置冲突
	RESET_HOME_REQUIRED,				//复位并回参考点后才可生效
	CHANNEL_AXIS_CFG_ERR,           //通道轴配置错误
	CHANNEL_SYNC_PARA_CFG_ERR,   //通道同步参数设置错误      gonghao 20180207
	CHANNEL_AXIS_SYNC_PARA_CFG_ERR,   //通道轴同步参数配置错误    gonghao 20180207

	//插补,数值范围是400~500,添加：陈晓颖，2012-5-17
	INTERPOLATION_DATA_ERROR = 4000,	//插补计算错误
	DATA_PROCESS_ERROR,					//数据处理错误

	//螺距/反向间隙补偿模块，2014-7-18，陈晓颖
	BACKLASH_INVALID = 4100,			//反向间隙补偿值无效
	BACKLASH_STEP_CONFLICT,				//反向间隙补偿步长大于补偿值
	BACKLASH_STEP_INVALID,				//反向间隙补偿步长值无效
	BACKLASH_STEP_TOO_LARGE,			//反向间隙补偿步长过大
	BACKLASH_STEP_TOO_SMALL,			//反向间隙补偿步长值过小
	SCREW_COMP_VALUE_EXCEED,			//螺距补偿值过大
	SCREW_COMP_OF_ROTARY_AXIS_INVALID,	//旋转轴的螺距补偿值无效

	//编译器错误，编译器错误中error_info为行号
	CHARACTER_ERR = 4300,			//字符错误
	SYNTAX_ERR,						//语法错误
	SEMANTIC_ERR,					//语义错误
	FILE_OPEN_ERR,					//文件打开错误

	//语义分析错误类型
	TOOL_NUMBER_ERR = 4600,			//刀具号错误
	TOOL_NUMBER_EXCEED,             //刀具号超过范围
	DEST_POS_INVALID,				//终点位置超出软限位
	MULTI_M_CODE,					//M代码冲突
	S_SPEED_EXCEED,					//S值超过主轴最大速度， error_info为程序行号
	F_SPEED_EXCEED,					//F值超过系统最大速度，error_info为程序行号
	AXIS_NOT_ENABLED,               //轴未被使能
	AXIS_NAME_ERROR,                //轴名称错误
	SPINDLE_SHOULD_STOP_BEFORE_TAPPING,//攻丝前应停止主轴
	S_VALUE_ERROR,                  //S赋值错误
	F_VALUE_ERROR,                  //F赋值错误
	L_VALUE_ERROR,                  //L赋值错误
	D_VALUE_ERROR,                  //D赋值错误
	H_VALUE_ERROR,                  //H赋值错误
	M_VALUE_ERROR,                  //M代码数值错误
	M_CODE_REPEAT,                  //M代码重复
	M_CODE_EXCEED,                  //M代码数量过多
	M02_M30_ERR,                    //M02/M30不能在子程序使用
	SUB_LEVEL_EXCEED,               //子程序调用级数过多
	SUB_LOOP_EXCEED,                //子程序循环次数过多
	G22_DATA_INVALID,               //安全区域指定的数据无效
	G23_USAGE_ERROR,                //G23使用错误
	CYCLE_PARA_TYP_ERR,             //固定循环参数错误
	G04_DATA_TYP_ERR,               //G04数据格式错误
	MULTI_HOMO_GROUP_CMD,           //同组G指令冲突
	G53_DATA_INVALID,               //G53数值无效
	AXIS_DATA_REPEAT,               //轴重复赋值
	EXTRA_DATA_REPEAT,              //附加轴重复赋值
	G92_DATA_INVALID,               //G92数值无效
	MACRO_PARA_REPEAT,              //宏程序传参重复
	MACRO_PARA_TYP_ERR,             //固定循环参数类型错误
	MACRO_PARA_EXCEED,              //宏程序参数个数超出范围
	G50_USAGE_ERR,                  //G50使用错误
	MULTI_COORD_TRANSFORM,          //坐标变换指令冲突
	WORKPIECE_COOR_NEEDED,          //请先指定工件坐标系
	G51_DATA_INVALID,               //G51数值无效
	COOR_TRANS_NUM_EXCEED,          //坐标变换次数超出限制
	COOR_TRANS_SHUT_FAIL,           //需要先关闭另一个坐标变换
	G50_1_USAGE_ERR,                //G50.1使用错误
	G51_1_DATA_INVALID,             //G51.1数值无效
	G69_USAGE_ERR,                  //G69使用错误
	G68_DATA_INVALID,               //G68数值无效
	G00_G01_DATA_INVALID,           //直线插补数值无效
	G02_G03_DATA_INVALID,           //圆弧/螺旋插补数值无效
	L_COMPENS_DATA_INVALID,         //长度补偿数值无效
	AXIS_DATA_TYP_ERR,              //轴数据类型错误
	EXTRA_DATA_TYP_ERR,             //附加轴数据类型错误
	ASSIGN_DATA_TYP_ERR,            //左右两侧类型不匹配，不能赋值
	IDEN_UPDATE_FAIL,               //变量更新失败
	IDEN_NAME_INVALID,              //变量名无效
	IDEN_VALUE_TYP_ERR,             //变量类型错误
	ELSE_MATCH_ERROR,               //else语句匹配错误
	IF_MATCH_ERROR,               	//if语句匹配错误
	WHILE_MATCH_ERROR,              //while语句匹配错误
	GOTOF_LINE_ERROR,               //GOTOF要跳转的行号不存在
	GOTOB_LINE_ERROR,               //GOTOB要跳转的行号不存在
	F_DATA_MISSING, 				//进给率设置错误
	ZERO_DIVISOR_ERROR,				//0不能做除数
	FUNC_CALC_FAIL,					//函数计算出错
	FUNC_ARGUMENT_NUM_ERROR,		//函数参数个数错误
	FUNC_ARGUMENT_TYP_ERROR,		//函数参数类型错误
	RIGHT_VALUE_ASSIGN_ERR,			//右值不能做赋值运算
	RIGHT_VALUE_INC_DEC_ERR,		//右值不能做++或--运算
	SELF_INC_FAIL,					//不能做自增运算
	SELF_DEC_FAIL,					//不能做自减运算
	S_VALUE_NOT_SET,				//需要指定主轴速度
	SPINDLE_SHOULD_STOP_BEFORE_CHANGING_TOOL,//换刀前应停止主轴
	SPINDLE_SHOULD_STOP_BEFORE_ORIENTATION,//主轴定向前应停止主轴
	P_VALUE_ERROR,                  //P赋值错误
	COMMENT_TERMINATE_MISSING,      //注释符不完整
	CYCLE_RETEAT_ERROR,             //固定循环返回到错误平面
	END_WITHOUT_M30,				//主程序未以M02/M30结束
	GET_SYS_VAR_ERR,                //变量不存在
	G52_DATA_INVALID,               //G52数值无效
	ABSOLUTE_MODE_NEEDED,           //使用绝对坐标建立工件坐标系/局部坐标系
	MULTI_WCS_RESIGN,               //工件坐标系指令冲突
	PARA_ENTRY_ERR,                 //可编程的参数输入出错
	PARA_ENTRY_REPEAT,              //可编程的参数输入赋值重复
	M98_JUMP_ERROR,                 //M98指定的顺序号不存在
	M99_JUMP_ERROR,                 //M99指定的顺序号不存在
	Q_VALUE_ERROR,                  //Q赋值错误
	S_SPEED_EXCEED_TOOL,			//S值超过刀具最大转速， error_info为程序行号
	F_SPEED_EXCEED_TOOL,			//F值超过刀具最大进给速度，error_info为程序行号
	G02_4_DATA_INVALID,             //G02.4数值错误
	G29_USAGE_ERROR,                //使用G29前需要指定中间点
	SERVO_TOOL_MAGAZINE_AXIS_ERR,   //不能使用刀库伺服轴做插补轴
	G04_SINGLE_BLOCK_ERR,           //G04必须在单独程序段内
	TAPPING_SPINDLE_SPEED_EXCEED,	//攻丝转速超过主轴或刀具最大转速
	TAPPING_FEED_EXCEED,			//攻丝进给速度超过系统或刀具最大速度
	SPINDLE_SHOULD_STOP_BEFORE_CH_MODE,	//切换模式前应停止主轴
	RESTART_LINE_NOT_ALLOWED,		//不可从该行加工复位
	G10_G11_INVALID_WHEN_RESTARTING,    //加工复位中G10无法生效

	//参数归一化模块报警，陈晓颖，2013-7-15
	PARAM_RADIUS_INVALID = 5000,	//圆弧半径指定的值错误
	PARAM_ARC_CENTER_INVALID,		//圆心指定错误
	PARAM_SPIRAL_PARAM_ERROR,		//圆锥或螺线给定参数指定错误
	PARAM_ERR_FOR_3D_ARC,			//三维圆弧参数指定错误

	//刀补模块错误报警，陈晓颖，2013-7-26
	CANCEL_R_COMP_WITHOUT_MOVE_ERROR = 5200,	//取消刀具半径补偿时没有轴移动
	NO_MOVE_DATA_EXCEED_ERROR,					//刀具半径补偿非加工数据超限
	C_LENGTH_COMP_AXIS_EXCEED,					//C类刀具长度补偿轴个数超限
	TOOL_RADIUS_EXCEED,							//刀具半径过大
	CHANGE_R_COMP_SURFACE_ERROR,				//刀具半径补偿过程中不可改变加工平面
	CHANGE_R_COMP_STAT_CMD_ERROR,				//建立或取消刀具半径补偿指令错误
	END_WITHOUT_CANCEL_LENGTH_COMP,				//程序结束时没有取消刀具长度补偿
	R_COMP_ERR_UNDER_MACHINE_COORD,				//在机床坐标系下不能使用刀具半径补偿
	WRONG_MOV_CMD_FOR_L_COMP_CHANGE,			//刀具长度补偿变化时指定插补指令错误
	RADIUS_COMP_NOT_SUPPORTED_FOR_CURVE_TYPE,	//不支持指定曲线类型的刀具半径补偿
	R_COMP_CHANGE_AFTER_ESTABLISH,				//刀具半径补偿不能在建立后立即改变
	R_COMP_ERR_UNDER_FIXED_CYCLE,  //固定循环中不能使用刀具半径补偿

	//安全区域模块错误报警，陈晓颖，2013-8-26
	PROTECT_ZONE_PARAM_ERROR = 5400,		//安全区域参数设置错误
	EXCEED_PROTECT_ZONE_WARNING,			//程序段超过安全区域报警

	//PCC告警
	PCC_LOAD_CODE_ERR = 6000, 		//PLC读取代码失败
	PCC_NCC_CMD_TYPE_ERROR, 		//NCC-PCC的命令字类型错误
	PCC_LOAD_CODE_ERROR, 			//PCC读取用户代码错误
	PCC_READ_NCC_CMD_BUFFER_ERROR, 	//PCC读取命令缓冲区错误
	PCC_WRITE_NCC_CMD_BUFFER_ERROR, //PCC写NCC-PCC BUFFER错误
	PCC_CMD_TYPE_ERROR, 			//PCC指令类型错误
	PCC_SP_STACK_FULL_ERROR, 		//PCC子程序任务堆栈满错误
	PCC_SP_STACK_EMPTY_ERROR, 		//PCC子程序任务堆栈达到栈底错误
	PCC_CODE_ERROR, 				//PCC CODE有错误
	PCC_STATUS_ERROR, 				//PCC程序状态错误
	PCC_CMD_ADDR_ERROR, 			//PCC指令的地址错误
	PCC_AIXS_CONTROL_PARA_ERROR,   //PLC轴控制参数错误,

	RTEX_COMMUNICATION_TIMEOUT_ERROR = 6500, 			//RTEX通讯丢失告警
	RTEX_AXIS_UNABLE,//RTEX通讯丢失轴不允许移动
	RTEX_SLAVE_NODE_ERROR,  //RTEX从站数目不对
	RTEX_SLAVE_ID_ERROR,  //RTEX伺服从站ID不对
	ETHERCAT_SLAVE_NODE_ERROR,  //ETHERCAT从站数目不对
	ETHERCAT_COMMUNICATION_ERROR,//ETHERCAT通讯异常,检查网线
	ETHERCAT_CLEAR_SERVO_ALARM_ERROR,//ETHERCAT主站清除驱动告警失败
	ETHERCAT_TASK_ERROR,//ETHERCAT主站启动失败
	ETHERCAT_SERVO_ON_ERROR,//ETHERCAT主站上使能失败
	ETHERCAT_SERVER_NOT_READY,//ETHERCAT驱动器未准备好
	//内部测试用报警
	TEST_TOOL_MAGAZINE_ROT_ERROR = 9000,//刀盘旋转错误

	//函数返回值错误类型
	INVALID_PARA = 9300, 				//函数输入参数无效
	HW_DATA_NOT_PROCESSED,				//手轮数据未处理

	//10000-11000为PLC具体报警号
	PLC_ALARM_START_NUM = 10000,	//PLC报警起始号
	ERROR_TOTAL_NUM
};


//错误级别
enum ErrorLevel {
	FATAL_LEVEL = 0, 	//严重错误
	ERROR_LEVEL, 		//错误
	WARNING_LEVEL, 		//警告
	INFO_LEVEL			//提示信息
};

//错误信息
enum ErrorInfoId {

};

/*
 * @brief 告警清除类别
 */
enum ErrorClearType {
	CLEAR_BY_RESET_POWER = 0, 	//重启电源后清除
	CLEAR_BY_MCP_RESET,			//MCP面板reset按键清除
	CLEAR_BY_CLEAR_BUTTON,		//清除告警按键清除
	CLEAR_BY_NC_START			//开始加工命令后清除
};

enum LogLevel {
	TRACE_INFORMATION, WARNNING_INFORMATION, ERROR_INFORMATION
};

/*
 * @brief NCC内部各模块之间的通信命令字，0x0001~0xFFFE(1~65534)有效
 * 1-1000：PDE，HMI 交互命令
 * 1001-2000：HMI，NCC-SM 交互命令
 * 2001-3000：NCC-SM，NCC-CT 交互命令
 * 3001-5000：NCC-SM 内部命令
 * 5001-7000：NCC-CT 内部命令
 * 7001-7500：NCC-CT，PCC 交互命令
 */
enum NCCCmdNumber {
	//HMI，NCC-SM 交互命令
	IS_HMI_READY_FROM_NCC_SM = 1001,//NCC-SM查询HMI是否准备好
	HMI_IS_READY_TO_NCC_SM,			//HMI告知NCC-SM已准备好
	IS_NCC_SM_READY_FROM_HMI,		//HMI查询NCC-SM是否准备好
	NCC_SM_IS_READY_TO_HMI,			//NCC-SM告知HMI已准备好
	UPDATE_NCC_SM_CONFIG = 1030,	//更新NCC-SM配置参数，HMI发送给NCC-SM
	RESET_CONFIG,					//恢复出厂设置
	UPDATE_NCC_SM_STATE,			//更新NCC-SM状态，NCC-SM发送给HMI
	NEW_ALARM_FROM_NCC_SM,			//NCC-SM通知HMI有新的告警
	CLEAR_ALARM_HISTORY,			//HMI通知NCC-SM清除告警历史
	CLEAR_CUR_ALARM,				//HMI通知NCC-SM清除当前告警
	UPDATE_PLC_STATE,				//NCC-SM通知HMI PLC状态有更新
	ACTIVATE_CONFIG_MODIFICATION,	//激活参数修改
	CYCLE_START_FROM_HMI = 1040,	//HMI发送给NCC-SM开始加工
	CYCLE_PAUSE_FROM_HMI,			//HMI发送给NCC-SM暂停加工
	CYCLE_RESTART_FROM_HMI,			//HMI发送给NCC-SM加工复位,cmd_extension=行号
	SIMULATE_FROM_HMI,				//HMI发送给NCC-SM加工仿真
	SIMULATE_PAUSE_FROM_HMI,		//HMI发送给NCC-SM仿真暂停
	SIMULATE_RESTART_FROM_HMI,		//HMI发送给NCC-SM从第N行开始仿真,cmd_extension=行号
	TOOL_TRACE_CHECK_FROM_HMI,		//HMI发送给NCC-SM刀路检查
	RETURN_TO_REF_POS_FROM_HMI,		//HMI发送给NCC-SM回参考点
	NC_FILE_READY,					//HMI发送给NCC-SM加工文件已准备好
	PLC_FILE_READY,					//HMI发送给NCC-SM的plc程序已准备好
	PLC_STOP,						//PLC扫描暂停
	PLC_READ_REG,					//HMI读取PLC状态
	PLC_SET_REG,					//HMI设置PLC状态
	PLC_REG_DATA,					//PLC发送状态给HMI
	REQUEST_FOR_CYCLE_START,		//NCC-SM向HMI请求开始加工，AUTO和MDA共用此命令
	SEND_TSM_SETTING,				//HMI发送TSM设置给NCC-SM
	INVALID_OPERATION,				//NCC-SM发送给HMI的非法操作提示，cmd_extension=非法操作类型
	HMI_MENU_OPERATION,				//HMI菜单操作，data为菜单名字符串
	SYSTEM_POWER_DOWN,				//系统断电，HMI收到此命令后需要执行保存参数等动作
	HEARTBEAT_HMI,					//HMI心跳信号
	HEARTBEAT_NCC_SM,				//NCC-SM心跳信号
	CONFIG_UPDATED_BY_NCC,			//配置信息被NCC修改，cmd_extension=参数的数组内下标，data[0:3]=id，[4:11]=value
	SET_CUR_POS_AS_CS,				//设置当前位置为坐标系原点，cmd_extension=cs id，1：G54...6:G59
	RESET_SYMBOL_UPDATE,			//通知更新复位起效的系统变量
	HW_AXIS_SELECT,					//手轮轴选，cmd_extension=轴序号
	HMI_MODIFY_PARA_FAILED,			//HMI修改参数失败，cmd_extension=参数ID
	MCP_BUTTON_PRESSED,				//MCP按键状态改变
	CLEAR_SYS_RUN_INFO,				//清除系统运行信息
	MODIFY_PART_COUNT,				//修改加工计件，cmd_extension = 要修改的计件数
	REBOOT_SYSTEM,					//系统重启
	NC_CONFIG_SAVED,				//NC参数保存完毕
	DELETE_TOOL,					//删除刀具，cmd_extension = 删除的刀具号
	AUTHENTICATE_FAIL, 				//鉴权失败
	AUTHENTICATE_TRIAL_VERSION,		//当前为试用版本
	AUTHENTICATE_TRIAL_EXPIRED,		//试用版本过期
	UPDATE_REQEST, 					//HMI请求NCCSM，扫描远程更新服务器地址
	UPDATE_PROCESS, 				//HMI请求NCCSM，运行更新操作
	GET_HOST_IP_FAIL,				//本机未获得IP地址，未能接入IP网络
	DETECT_SERV_FAIL, 				//扫描远程更新服务器失败，无任何服务器响应
	DETECT_SERV_SUCCESS, 			//扫描远程更新服务器成功，扫描到的服务器地址将发送给HMI
	CONNECT_SERVER_FAIL, 			//连接更新服务器失败
	UPDATE_REJECT, 					//无权更新，拒绝申请
	GET_CURRENT_VERSION_FAIL,		//获取本地程序版本号失败
	RECEIVE_VERSION_FAIL,			//接收更新文件版本号失败
	LATEST_VERSION, 				//最新版本，无须更新
	UPDATE_FAIL, 					//更新文件下载失败
	UPDATE_SUCCESS, 				//更新文件下载成功
	TOOL_MAGAZINE_ZERO_POINT_ALARM, //伺服刀库零点丢失报警
	TRACE_PREVIEW_START_FROM_HMI,	//开始轨迹预览
	TRACE_PREVIEW_PAUSE_FROM_HMI,	//轨迹预览暂停
	TRACE_PREVIEW_RESTART_FROM_HMI,	//轨迹预览复位
	TRACE_DATA_WRITE_COMPLETE,		//轨迹数据更新完毕，cmd_extension=0,1，pingpong buffer index
	TRACE_DATA_READ_COMPLETE,		//轨迹数据读取完毕，cmd_extension=0,1，pingpong buffer index
	PLC_FILE_MATCH_FAIL,			//PLC文件匹配失败
	AUTO_TOOL_MEASURE,				//自动测量刀具长度，
	AUTO_TOOL_MEASURE_COMPLETE,		//自动测量刀具结束，cmd_extension:是否测量成功
	BACKUP_3354,                           //HMI请求NCCSM,备份3354 cmd_extension:指定备份文件 0x01:NCC-CI 0x02:MCP固件 0x04:其它...
	BACKUP_3354_SUCCESS,                   //HMI接受NCCSM指令，备份3354成功
	BACKUP_3354_FAIL,                      //HMI接受NCCSM指令，备份3354失败
	UPDATE_3354,                           //HMI请求NCCSM,升级3354 cmd_extension:指定备份文件 0x01:NCC-CI 0x02:MCP固件 0x04:其它...
	UPDATE_3354_SUCCESS,                   //HMI接受NCCSM指令，升级3354成功
	UPDATE_3354_FAIL,                      //HMI接受NCCSM指令，升级3354失败
	NETLINK_UP,                            //HMI通知NCCSM检测到网线插入
	NETLINK_DOWN,                          //HMI通知NCCSM检测到网线拔出
	CUR_CHANNEL_CHANGED,       //HMI通知NCCSM当前通道改变     gonghao 20171024
	HMI_MCP_CMD,                           //HMI通过移动设备模拟MCP按键
	SET_MACHINE_ZERO,         //HMI设置机械原点
	SET_MACHINE_ZERO_SUCCESS,         //HMI设置机械原点成功
	SET_MACHINE_ZERO_FAILED,         //HMI设置机械原点失败
	LOAD_NC_FILE,                //SM通知HMI加载NC文件
	CT_UPDATE_MACRO_VAR  = 1113,
	HMI_MODIFY_STATIC_IP,            //LSG HMI修改动态IP
	//NCC-SM，NCC-CT 交互命令
	IS_NCC_SM_READY_FROM_NCC_CT = 2001,//NCC-CT查询NCC-SM是否准备好
	NCC_SM_IS_READY_TO_NCC_CT,		//NCC-SM告知NCC-CT已准备好
	IS_NCC_CT_READY_FROM_NCC_SM,	//NCC-SM查询NCC-CT是否准备好
	NCC_CT_IS_READY_TO_NCC_SM,		//NCC-CT告知NCC-SM已准备好
	STOP_NCC_CT,
	REQUEST_CONTINUE_FROM_NCC_SM,	//NCC-SM向NCC-CT请求开始加工
	REQUEST_PAUSE_FROM_NCC_SM,		//NCC-SM向NCC-CT请求暂停加工
	REQUEST_RESET_FROM_NCC_SM,		//NCC-SM向NCC-CT请求复位
	REQUEST_RESET_FEEDBACK,			//请求复位命令反馈，cmd_extension:0:失败，1：成功
	GPIO_CONFIGED,					//NCC-CT通知NCC-SM GPIO已配置
	REQUEST_FOR_CHANGE_MODE,		//NCC-SM向NCC-CT请求切换模式
	FEEDBACK_FOR_CHANGE_MODE,		//请求切换模式反馈，cmd_extension:0:失败，1：成功
	REQUEST_FOR_RETURN_REF,         //NCC-SM向NCC-CT请求回参考点, cmd_extension:0:取消回参考点，1：开始回参考点
	FEEDBACK_FOR_RETURN_REF,        //请求回参考点反馈，cmd_extension:0:失败，1：成功
	SEND_NCC_CT_VERSION,			//发送NCC-CT版本号
	SEND_IP_ADDR,					            //发送IP地址
	SEND_STATIC_IP_ADDR,
	PLC_KEY_CMD,//PLC控制的各通道运行/暂停
	PLC_RET_REF_CMD,//PLC控制回参考点/原点请求指令
	SEND_CT_ALG_VERSION,
	SEND_SM_ALG_VERSION,

	UPDATE_NCC_CT_CONFIG = 2027,	//更新NCC-CT单个配置参数，NCC-SM发送给NCC-CT，cmd_extension=index, data[0:3]=id, data[4:11]=value
	SEND_NCC_CT_CONFIG,				//发送NCC-CT配置参数，cmd_extension=参数类型，data[0]=index
	RECEIVE_NCC_CT_CONFIG,			//接收NCC-CT配置参数单次完成
	SEND_NCC_CT_CONFIG_COMPLETE,	//发送NCC-CT配置参数完成
	NEW_ALARM_FROM_NCC_CT,			//NCC-CT通知NCC-SM有新的告警
	UPDATE_SPINDLE_RATIO,			//更新主轴倍率,cmd_extension=倍率值
	UPDATE_AUTO_RATIO,				//更新自动倍率,cmd_extension=倍率值
	UPDATE_RAPID_RATIO,				//更新快速倍率,cmd_extension=倍率值
	UPDATE_MANUAL_RATIO,			//更新手动倍率,cmd_extension=倍率值
	UPDATE_MANUAL_STEP,				//更新手动步长,cmd_extension=步长类型
	CHANGE_CHANNEL_MODE,			//切换通道模式
	INTERPOLATION_PAUSE,			//插补器暂停
	INTERPOLATION_CONTINUE,			//插补器继续
	PLC_PROGRAM_READY,				//plc代码已更新至共享缓冲区
	PLC_HAS_STOPPED,				//plc扫描已暂停
	SEND_LINE_DATA,					//发送程序编译后数据给NCC-CT
	MACHINING_FINISHED,				//加工结束
	UPDATE_LINE_DATA_QUEUE_STATE,  	//更新LineData队列的状态, cmd_extension :是否处于满的状态
	INTERPOLATION_PAUSED,			//插补暂停到位
	SAVE_CONFIG, 					//保存配置参数，NCC-CT发送给NCC-SM，更新后的数据放入共享缓冲区
	SET_SIMULATING_MODE,			//设置仿真模式，cmd_extension=0:正常加工，1：加工仿真
	MACHINING_RESET,				//加工数据清零，用于开始加工时
	RETURN_TO_REF_POS,				//回参考点
	REF_POS_REACHED,				//参考点到位，cmd_extension:轴号
	RESET,							//复位
	MACHINE_LOCK,					//机床锁住,cmd_extension:是否开启
	MACHINE_AUXILIARY_LOCK,			//机床辅助功能锁住,cmd_extension:是否开启
	M_CODE_PROCESSED,				//NCC-CT发送M代码已执行命令给NCC-SM，cmd_extension=M代码
	IO_STATE_ON,					//IO开关,cmd_extension = 是否开启
	EMERGENCY_STOP,					//急停，cmd_extension=急停状态，0：急停松开；1：急停按下
	PLC_EMERGENCY_STOP,				//PLC急停
	SYSTEM_ALARM_STATE,				//系统告警状态，cmd_extension=0:无告警，1：有error级别以上告警，2：有warning或提示信息
	SEND_LIGHT_STATE,				//发送按键灯状态给PLC
	SEND_FPGA_FILE,					//NCC-SM通知NCC-CT发送FPGA数据包,cmd_extension=0:发送中间数据包，1：发送最后一个数据包
	FPGA_FILE_RECEIVED,				//NCC-CT通知NCC-SM已接收FPGA数据包
	PROGRAM_LOCK,					//程序锁
	PLC_IS_ALARM,						//PLC告警
	LIGHT_STATE,					//灯状态
	SEND_FPGA_VERSION,				//发送FPGA版本号
	SEND_PLC_VERSION,				//发送PLC版本号
	RECONFIG_FPGA_REQUEST,			//重新配置FPGA请求
	HEARTBEAT_NCC_CT,				//NCC-CT心跳信号
	CYCLE_START_FEEDBACK,			//开始加工命令反馈，cmd_extension:0:失败，1：成功
	CYCLE_PAUSE_FEEDBACK,			//暂停加工命令反馈，cmd_extension:0:失败，1：成功
	CUR_MACHINING_INFO,				//提示给用户的当前加工信息，cmd_extension:提示信息ID
	CLOSE_CUR_MACHINING_INFO,		//关闭当前提示的加工信息，cmd_extension:提示信息ID
	IS_CONFIG_ERR,					//参数配置是否有误，cmd_extension:0:无误；1：有误
	PLC_HAS_RUN,					//plc扫描已开始
	TRANSFER_DEBUG_DATA,			//传输调试数据，cmd_extension:数据缓冲区序号
	SET_NCC_SM_CONFIG,				//CT通知SM修改配置参数，extension:参数id
	MACHINING_RESET_COMPLETE,		//加工数据清零完成
	HW_TRACE,						//手轮跟踪，cmd_extension:0:关闭；1：开启
	SAFE_DOOR_STATE,				//安全门状态
	SERVO_TOOL_MAGAZINE,			//是否为伺服刀库
	CLEAR_SPECIFIC_ALARM,			//清除特定告警
	LINE_PROCESSED_BY_CT,			//该行在CT已经运行
	TSM_COMPLETE,					//NCC-CT通知NCC-SM TSM设置完成
	RESET_REF_STATE,				//复位回参考点状态
	SET_RESTART_LINE_NO,			//NCC-SM通知NCC-CT加工复位行号
	MCP_KEY_VALUE,					//MCP键值
	NC_MCP_COMMAND,					//发送给NC的MCP模块的命令
	SEND_FILE_TO_NCC_SM,    //3354给8148发送文件
	SYNC_WAIT_FINISHED,     //同步等待完成
	G31_PROCESS_SUCCESS,   //G31跳转成功检测到IO信号
	G31_PROCESS_FAILED,    //G31跳转未检测到IO信号
	G31_PROCESS_POS,       //发送G31跳转坐标
	SYNC_GET_AXIS_SUCCESS,   //GONGHAO 20180824  成功获取共享轴控制权，通知SM继续编译
	M82_PROCESS_DONE,//M82wupeng    CT修改4
	M82_PROCESS_START,//M82wupeng 
	SET_NCC_SM_MACRO,		//LSG CT通知SM修改宏参数
	PLC_AXIS_CONTROL,     //PLC控制轴指令
	PLC_CANCEL_AXIS_CONTROL, //PLC取消轴控制
	PLC_AXIS_CONTROL_REPLY, //PLC控制轴指令回复
	M999_DONE,
	DRY_RUN_REPLY,
	CUR_CHANNEL_CHANGED_REPLY,


	//NCC-SM 内部命令
	NEW_ALARM_FROM_MONITOR = 3001,			//状态监控发现新的告警
	MCP_KEY_INFO,					//MCP按键信息
	MCP_LIGHT_STATE,				//MCP按键灯状态
	CYCLE_START,					//MCP按键开始加工
	CYCLE_PAUSE,					//MCP按键暂停加工
	MANUAL_RAPID_MOVE,				//手动快速移动
	MANUAL_MOVE_POSITIVE,			//手动正向移动
	MANUAL_MOVE_NEGATIVE,			//手动负向移动
	MANUAL_MOVE_STOP,				//手动移动停止
	SINGLE_BLOCK_MODE,				//单段模式开关
	OPT_STOP_MODE,					//选停模式开关
	BLOCK_SKIP_MODE,				//跳段模式开关
	DRY_RUN_MODE,					//空运行模式开关
	UPDATE_REALTIME_STATE,			//更新通道实时状态到共享缓冲区
	GET_NCC_CT_STATE,				//获取NCC-CT状态
	GET_NCC_CT_RT_STATE,			//获取NCC-CT实时状态
	IS_MSG_QUE_FULL,				//消息队列是否满
	G00_RATIO_ADJUST,				//G00倍率按键是否按下，cmd_extension=是否开启
	UPDATE_SYSTEM_INFO,				//更新系统信息（版本号），供HMI读取
	UPDATE_MCP_VERSION,				//更新MCP版本号
	RECONFIG,						//重新配置
	RESET_SYMBOL_UPDATE_COMPLETE,	//更新复位起效的系统变量完成
	SEND_TRACE_PREVIEW_DATA,		//发送轨迹预览数据
    GET_DEBUG_REALTIME,         	//获取宏变量#5021～#5024，当前各轴位置
    PAUSE_MCP,						//暂停MCP扫描

	//NCC-CT内部命令
	SEND_LOG_TRACE = 5000,			//发送日志给NCC-SM
	SEND_ALARM_INFO,				//发送告警信息给NCC-SM
	GET_LINE_DATA,					//获取编译数据
	SEND_TARGET_POS,				//发送目标位置给轴控制
	UPDATE_REALTIME_STATE_CT,		//NCC-CT更新实时状态
	PRE_SEL_TOOL,					//预选刀，data中存放2个uint16_t值，分别为还刀刀套号和送刀刀套号
	CHANGE_TOOL,					//换刀
	HARD_LIMIT_REACHED,				//硬限位到达
	HANDWHEEL_START,				//手轮开始
	HANDWHEEL_STOP,					//手轮停止
	HW_MOVE_POSITIVE,				//手轮正向移动
	HW_MOVE_NEGATIVE,				//手轮负向移动
	HW_MOVE_STOP,					//手轮移动停止
	PROCESS_AXIS_EXCEED_LIMIT,		// 处理轴位置超程
	HEARTBEAT_PLC,					//PLC心跳信号
	RESET_RET_REF_STATE,			//重置回参考点状态
	AXIS_RESET_ALARM,				//清除报警
	HW_TRACE_RATIO,					//手轮跟踪倍率
	RESET_PLC_ALARM,				//清除PLC告警
	RAPID_STOP_REQUEST,				//请求快速停止
	CHECK_SOFT_LIMIT,				//检查软件限位

	SPINDLE_SPEED_OUT = 5500,       //主轴速度输出
	SPINDLE_POS_OUT,				//主轴位置输出
	AIXS_DRIVE_OUT,					//进给轴驱动输出
	SPINDLE_DIRECTION,				//主轴方向（0：正转，1：反转）
	SPINDLE_ALARM_CLEAR,  			//主轴报警清除
	SPINDLE_POS_CONTROL,			//主轴位置控制使能，1：位置控制；0：速度控制
	AXIS_ENABLE,					//进给轴使能
	DRIVE_ALARM_CLEAR,				//驱动器报警清除
	MONITOR_DRIVE_ALARM,			//检测驱动器告警
	SPINDLE_ORIENT,					//主轴定位
	RESTORE_SPINDLE_STATE,			//恢复主轴定向前状态
	SET_MOTOR_CUR_POS,				//设置电机当前位置
	CHECK_GPIO,						//检查GPIO是否需要设置

	//与NCC-CI交互命令
	IS_NCC_CT_READY_FROM_NCC_CI = 7501, //NCC-CI查询NCC-CT是否准备好
	NCC_CI_IS_READY, //NCC-CI告知NC已准备好
	STOP_NCC_CI,
	HEARTBEAT_NCC_CI, //NCC-CI心跳信号
	SET_NCC_CI_CONFIG, //CI通知CI修改配置参数，extension:参数id
	GET_MCP_VERSION,
	GET_BIO_VERSION,
	SEND_RTEX_VERSION,
	SEND_MCP_VERSION,
	SEND_BIO_VERSION,
	SYSTEM_REBOOT, //系统重启
	UPDATE_NCC_CI_CONFIG, //更新NCC-CI配置参数
	SEND_FILE_TO_NCC_CI, //发送文件给NCC-CI
	SEND_TRACE_TO_NCC, //发送TRACE到NCC
	SEND_LOG_TO_NCC, //发送LOG到NCC
	SEND_ALARM_TO_NCC, //发送ALARM到NCC
	SEND_PLC_DATA_TO_NCC, //发送PLC数据到NCC
	SEND_NCC_CI_VERSION, //发送NCC-CI版本号

    SEND_AXIS_POS_FLAG_TO_CT=7550,    //发送获取轴位置状态给CT
	//CI与RTEX交互
	HEARTBEAT_RTEX = 8000,
	AXIS_DISABLE,
	AXIS_RUN_HOME,					//伺服轴自动回零点，cmd_extension:轴号
	AXIS_HOMED,						//伺服轴回零点结束，cmd_extension:轴号
	CLEAR_HOMED_LOCK,				//伺服轴回零点清除, cmd_extension:轴号
	CANCEL_RETURN_HOME,				//伺服轴取消回零点，cmd_extension:轴号
	READ_ALARM,						//读取报警
	RESET_RTEX,						//复位RTEX
	SERVO_ON ,						//打开伺服
	SERVO_OFF,						//关闭伺服
	CLEAR_ALARM,					//清除报警
	PARAM_READ,						//参数读取
	PARAM_WRITE,					//参数写入
	HOME,							//回起始点
	NORMAL,
	SYSTEM_ID,						//系统参数
	MONITOR,						//监测
	HEART_BEAT,
	RTEX_SPINDLE_ORIENT,                 //主轴定向
	RTEX_SPINDLE_ORIENT_CANCEL,          //主轴定向取消
	RTEX_SPINDLE_ORIENT_FINISHED,        //主轴定向完成
	GET_RTEX_CONNECT_STATUS,        //获取RTEX连接状况
	RTEX_SPINDLE_START_SPIN,//BUS主轴旋转 wupeng20181017
	RTEX_SPINDLE_STOP_SPIN,//BUS主轴停转 wupeng20181017
	GET_ETHERCAT_CONNECT_STATUS,        //获取ETHERCAT连接状况
	RESET_ETHERCAT,						//复位ETHERCAT

	//CI内部命令
	HEARTBEAT_MCP = 8501,			//MCP心跳
	HERATBEAT_BIO,
	NCC_MAX_CMD                    //命令字最大值+1，代码中对命令字进行判断，若大于等于HMI_MAX_CMD，则无效
};

/*
 * @brief NCC-SM/NCC-CT共享内存区域ID
 */
enum NCCCTSRType {
	SR_NCC_CT_CONFIG = 0, //NCC-CT配置
	SR_NCC_CT_REALTIME_STATE, //NCC-CT实时状态
	SR_NCC_CT_STATE, //NCC-CT状态
	SR_PLC_PROG //PLC程序
};

/*
 * @brief 加工状态
 */
enum MachiningState {
	READY = 0, //准备好（空闲）状态
	RUNNING, //运行状态
	SIMULATING, //仿真中
	TOOL_TRACE_CHECKING, //刀路检查中
	PAUSING, //暂停过程中
	PAUSE, //暂停状态
	REF_POINT_RETURNING, //参考点返回中
	WARNING	//系统告警
};

//插补速度规划模式。
enum AccelerationType {
	T_SHAPE_ACCELERATION = 0, S_SHAPE_ACCELERATION
};
//倍率类型
enum RatioType {
	SPINDLE_RATIO = 0, //主轴倍率
	AUTO_FEED_RATIO, //自动进给倍率
	//TODO：手动进给倍率在插补模块中不再使用，是否在其他模块中也不使用？需要删除吗？陈晓颖，2013-4-23
	MANUAL_FEED_RATIO, //手动进给倍率
	G00_RATIO //G00进给倍率
//快速进给倍率
};
//通道模式
enum ChannelMode {
	INVALID_MODE = 0,
	EDIT_MODE, //编辑模式
	MANUAL_MODE, //手动
	MDA_MODE, //MDA
	AUTO_MODE, //自动
	MPG_MODE, //手轮
	RETURN_REF_MODE //自动回参考点模式
};
/*
 * @brief G code
 */
enum GCode {
	G00 = 0, G01 = 10, G02 = 20, G03 = 30, G02_4 = 24, G02_5 = 25,//三维螺旋/圆锥插补类型，（潘丽英，添加于20120806）
	G02_6 = 26,		//二维椭圆类型，（潘丽英，添加于20120806）
	G02_7 = 27,		//三维椭圆类型，（潘丽英，添加于20120806）
	G05_1 = 51,	//平滑插补指令，LKN,170110
	G05_2 = 52,
	G05_1_1 = 55, //Bezier type
	G09 = 90,
	G10 = 100,	//坐标平移
	G11 = 110,	//坐标平移取消
	G17 = 170,	//坐标平面
	G18 = 180,
	G19 = 190,
	G20 = 200,
	G21 = 210,
	G27 = 270,	//参考点检查
	G28 = 280,	//回参考点
	G29 = 290,	//从参考点返回
	G30 = 300,	//第2，3，4参考点返回
	G30_1 = 301,	//可变参考点返回
	G33 = 330,		//车螺纹
	G33_1 = 331,		//刚性攻丝
	G33_2 = 332,		//刚性攻丝（回程）
	G34 = 340,
	G35 = 350,
	G40 = 400,
	G41 = 410,
	G42 = 420,
	G43 = 430,
	G44 = 440,
	G49 = 490,
	G50 = 500,	//取消比例缩放
	G50_1 = 510,	//取消镜像
	G51 = 510,	//比例缩放
	G51_1 = 511,//镜像
	G52 = 520,
	G53 = 530,
	G54 = 540,
	G55 = 550,
	G56 = 560,
	G57 = 570,
	G58 = 580,
	G59 = 590,
	G64_1 = 641,
	G68 = 680,
	G69 = 690,
	G73 = 730,
	G74 = 740,
	G76 = 760,
	G80 = 800, //取消固定循环
	G81 = 810,
	G82 = 820,
	G83 = 830, //钻孔循环
	G84 = 840, //攻丝循环
	G85 = 850,
	G86 = 860,
	G87 = 870,
	G88 = 880,
	G89 = 890, //镗孔循环
	G90 = 900,
	G91 = 910,
	G92 = 920,
	G92_1 = 921,
	G93 = 930,
	G94 = 940,
	G95 = 950,
	G98 = 980,
	G99 = 990, //退刀平面选择
	G5401 = 54010,
	G5402 = 54020,
	G5403 = 54030,
	G5404 = 54040,
	G5405 = 54050,
	G5406 = 54060,
	G5407 = 54070,
	G5408 = 54080,
	G5409 = 54090,
	G5410 = 54100,
	G5411 = 54110,
	G5412 = 54120,
	G5413 = 54130,
	G5414 = 54140,
	G5415 = 54150,
	G5416 = 54160,
	G5417 = 54170,
	G5418 = 54180,
	G5419 = 54190,
	G5420 = 54200,
	G5421 = 54210,
	G5422 = 54220,
	G5423 = 54230,
	G5424 = 54240,
	G5425 = 54250,
	G5426 = 54260,
	G5427 = 54270,
	G5428 = 54280,
	G5429 = 54290,
	G5430 = 54300,
	G5431 = 54310,
	G5432 = 54320,
	G5433 = 54330,
	G5434 = 54340,
	G5435 = 54350,
	G5436 = 54360,
	G5437 = 54370,
	G5438 = 54380,
	G5439 = 54390,
	G5440 = 54400,
	G5441 = 54410,
	G5442 = 54420,
	G5443 = 54430,
	G5444 = 54440,
	G5445 = 54450,
	G5446 = 54460,
	G5447 = 54470,
	G5448 = 54480,
	G5449 = 54490,
	G5450 = 54500
};

/*
 * @brief 系统参数输入指令的类型
 */
enum ParaEntryType {//系统参数输入指令的类型20140306庞
    L0 = 0,
    L2 = 2,//工件坐标系原点偏置
    L3,//刀具
    L10 = 10,//H形状补偿
    L11,//H磨损补偿
    L12,//D形状补偿
    L13,//D磨损补偿
    L20 = 20,//附加工件坐标系原点偏置
    L52 = 52, //参数输入,
    MACRO_VAR_DATA = 100		//宏参数
};

/*
 * @brief M代码
 */
enum MCode {
	M00 = 0, 	//程序暂停
	M01, 		//选停
	M02, 		//程序停止，停留在最后一行
	M03, 		//主轴正转
	M04, 		//主轴反转
	M05, 		//主轴停转
	M06, 		//换刀
	M07,        //开冷却气
	M08 = 8, 	//开冷却水
	M09, 		//关冷却气和冷却水
	M10, 		//主轴夹头夹紧
	M11, 		//主轴夹头松开
	M18 = 18, 	//取消主轴定向
	M19, 		//主轴定向
	M22 = 22, 	//机械手动作
	M23, 		//刀套倒下
	M24, 		//刀套提起
	M29 = 29, 	//刚性攻丝
	M30,		//程序停止，返回程序第一行
	M32 = 32,	//开润滑
	M33,		//关润滑
	M80 = 80,	//断刀检测设置
	M81,		//断刀检测
	M82,      //对刀仪对刀
	M83,      //刀臂回零
	M99 = 99,	//子程序结束
	M100,       //固定循环内的单段标记，20140418pang
	M203 = 203,	//主轴位置控制正转
	M204,		//主轴位置控制反转
	M205,		//主轴位置控制停转
	M206,		//主轴切换成速度模式
	M207,		//主轴切换成位置模式
	M500 = 500, //固定循环开始
	M501, 		//固定循环结束
	M502,		//攻丝循环开始
	M503,		//攻丝循环结束
	M600 = 600,	//X轴未回参考点
	M601,		//Y轴未回参考点
	M602,		//Z轴未回参考点
	M603,		//4轴未回参考点
	M999 = 999,
	M_CUSTOM_START,
	M_CUSTOM_END = 1199,
	MAX_M_NUM = 1200
};

//快速移动模式，直线型和非直线型
enum QuickMoveMode {
	NON_LINEAR_QUICK_MOVE = 0, LINEAR_QUICK_MOVE
};
/**
 * @brief 速度规划类型，添加：陈晓颖，2013-3-8
 */
enum SpeedProfileType {
	T_SPEED_PROFILE, S_SPEED_PROFILE
};
/**
 * @brief 速度规划类型，添加：陈晓颖，2013-3-15
 */
enum QuickMoveType {
	LINE_MOVE, //直线快速移动
	POLYLINE_MOVE //折线快速移动
};

/*
 * @brief PLC寄存器地址类型
 */
enum PLCAddress {
	NULL_Addr = 0,
	X_Addr,
	Y_Addr,
	R_Addr,
	K_Addr,
	D_Addr,
	A_Addr,
	T_Addr,
	C_Addr,
	F_Addr,
	G_Addr,
	DC_Addr,
	DT_Addr,
	L_Addr,
	P_Addr,
	DL_Addr
};

/*
 * @brief 手动单步步长
 */
enum ManualMoveStep {
	STEP_INVALID = 0, STEP_X1, STEP_X10, STEP_X100, STEP_X1000
};

/*
 * @brief 轴超程类型
 */
enum AxisExceedLimitType {
	NO_EXCEED_LIMID,
	SOFTWARE_LIMIT_SWITCH_PLUS,
	SOFTWARE_LIMIT_SWITCH_MINUS,
	HARDWARE_LIMIT_SWITCH_PLUS,
	HARDWARE_LIMIT_SWITCH_MINUS,
	WORKING_AREA_LIMITATION
};

/*
 * @brief 轴类型
 */
enum AxisType {
	LINEAR_AXIS = 0, //直线轴
	ROTARY_AXIS, //旋转轴
	SPINDLE_AXIS,//主轴
	TOOL_MAGAZINE_AXIS,//刀库轴
	TOOL_ARM_AXIS,  //刀臂轴    gonghao20171205
	INVALID_AXIS //轴无效
};

/*
 * @brief 手轮模式
 */
enum HwMode {
	HW_POS_MODE = 0, //位置模式
	HW_SPEED_MODE //速度模式
};

/*
 * @brief 换刀阶段
 */
enum ChangeToolStage {
	CHANGE_TOOL_STAGE_0 = 0,
	CHANGE_TOOL_STAGE_1,
	CHANGE_TOOL_STAGE_2,
	CHANGE_TOOL_STAGE_3,
	CHANGE_TOOL_STAGE_4,
	CHANGE_TOOL_STAGE_5,
	CHANGE_TOOL_STAGE_6,
	CHANGE_TOOL_STAGE_7,
	CHANGE_TOOL_STAGE_8,
	CHANGE_TOOL_STAGE_9,
	CHANGE_TOOL_STAGE_10,
	CHANGE_TOOL_DONE,
	CHANGE_TOOL_CANCELLED
};

/*
 * @brief 处理阶段
 */
enum ProcessStage {
	NOT_STARTED = 0,
	STARTED,
	PROCESSING_STATE_0,
	PROCESSING_STATE_1,
	PROCESSING_STATE_2,
	PROCESSING_STATE_3,
	PROCESSING_STATE_4,
	PROCESSING_STATE_5,
	PROCESSING_STATE_6,
	PROCESSING_STATE_7,
	PROCESSING_STATE_8,
	PROCESSING_STATE_9,
	PROCESSING_STATE_10,
	PROCESSING_STATE_11,
	PROCESSING_STATE_12,
	PROCESSING_STATE_13,
	PROCESSING_STATE_14,
	PROCESSING_STATE_15,
	PROCESSING_STATE_16,
	PROCESSING_STATE_17,
	PROCESSING_STATE_18,
	PROCESSING_STATE_19,
	PROCESSING_STATE_20,
	PAUSED,
	DONE,
	CANCELLED
};

/*
 * @brief IO状态列表
 */
enum IOStateIndex {
	IO_COOL_WATER = 0,	//冷却液
	IO_WORK_LIGHT,		//工作灯
	IO_SAFE_DOOR,		//安全门
	IO_SPINDLE_POSITIVE,//主轴正转
	IO_SPINDLE_NEGATIVE,//主轴反转
	IO_SPINDLE_STOP,	//主轴停转
	IO_SPINDLE_CLAMP,	//主轴夹头
	IO_POT_CONTROL,		//刀套控制
	IO_LUBRICANT_OIL,	//润滑油
	IO_CHIP_REMOVE,		//排屑
	IO_TOOL_MAGAZINE_POSITIVE,	//刀库正转
	IO_TOOL_MAGAZINE_NEGATIVE,	//刀库反转
	IO_TOOL_MAGAZINE_RESET,		//刀库回零
	IO_K1 = 50,		//自定义按键，支持64个
	IO_K2,
	IO_K3,
	IO_K4,
	IO_K5,
	IO_K6
};

/*
 * @brief 坐标变换类型
 */
enum UserCoordType {
	NO_COORD_TYPE = 0,
	SCALE_ON,
	MIRROR_ON,
	ROTATE_ON,
	TRANS_ON,
	SCALE_OFF,
	MIRROR_OFF,
	ROTATE_OFF,
	TRANS_OFF,
	ALL_COORD_OFF
};

/*
 * @brief MCP按键
 */
enum MCPButton {
	MCP_CYCLE_STOP = 0x71,     		//循环停止/进给保持
	MCP_CYCLE_START,    			//循环启动
	MCP_G00_RAPID = 0x77,			//G00快速倍率按键
	MCP_RESET,          			//复位
	MCP_MPG = 0x7d,        			//手轮模式
	MCP_JOG,            			//手动模式
	MCP_RETURN_REF,					//回参考点
	MCP_HW_TRACE,					//手轮跟踪
	MCP_AUTO = 0x84,       			//自动模式
	MCP_SINGLE_BLOCK,   			//单段
	MCP_MDA,            			//mda模式
	MCP_DRY_RUN = 0x8c,    			//空运行
	MCP_OPT_STOP,		       		//选停
	MCP_BLOCK_SKIP,					//跳段
	MCP_PROGRAM_LOCK,       		//程序锁
	MCP_SAFE_DOOR = 0x92,			//安全门
	MCP_WORK_LIGHT,					//工作灯
	MCP_COOL_WATER,					//冷却液
	MCP_TOOL_MAGAZINE_POSITIVE,		//刀库正转
	MCP_TOOL_MAGAZINE_NEGATIVE,		//刀库反转
	MCP_TOOL_MAGAZINE_RESET,		//刀库回零
	MCP_LUBRICANT_OIL,				//润滑
	MCP_CHIP_REMOVE,				//排屑
	MCP_K1 = 0xb0,					//自定义按键1
	MCP_K2,							//自定义按键2
	MCP_K3,							//自定义按键3
	MCP_K4,							//自定义按键4
	MCP_K5,							//自定义按键5
	MCP_K6,							//自定义按键6
	MCP_RAPID_RATIO_LEVEL_0 = 0xba,	//快速倍率0
	MCP_RAPID_RATIO_LEVEL_25,		//快速倍率25
	MCP_RAPID_RATIO_LEVEL_50,		//快速倍率50
	MCP_RAPID_RATIO_LEVEL_100,		//快速倍率100
	MCP_X_POSITIVE = 0xc1,      	//X轴正向移动
	MCP_X_NEGATIVE,         		//X轴负向移动
	MCP_Y_POSITIVE,         		//Y轴正向移动
	MCP_Y_NEGATIVE,         		//Y轴负向移动
	MCP_Z_POSITIVE,         		//Z轴正向移动
	MCP_Z_NEGATIVE,         		//Z轴负向移动
	MCP_4_POSITIVE,         		//第4轴正向移动
	MCP_4_NEGATIVE,         		//第4轴负向移动
	MCP_5_POSITIVE,         		//第5轴正向移动
	MCP_5_NEGATIVE,         		//第5轴负向移动
	MCP_SPINDLE_STOP_ROT = 0xd1,	//主轴停转
	MCP_SPINDLE_NEGATIVE_ROT,		//主轴反转
	MCP_SPINDLE_POSITIVE_ROT,		//主轴正转
	MCP_SPINDLE_ORIENTATION,			//主轴定向
	MCP_SPINDLE_RATIO_DOWN = 0xd8,	//主轴倍率减
	MCP_SPINDLE_RATIO_100,			//主轴倍率100%
	MCP_SPINDLE_RATIO_UP,			//主轴倍率增
	MCP_X1 = 0xe0,		            //手动单步步长1
	MCP_X10,            			//手动单步步长10
	MCP_X100,           			//手动单步步长100
	MCP_X1000,           			//手动单步步长1000
	MCP_AUTO_FEED_RATIO = 0xf0,		//自动进给倍率
	MCP_EMERGENCY_STOP,				//急停
	MCP_RAPID,		  				//快速移动
	MCP_VERSION = 0X100				//MCP版本信息
};

/*
 * @brief MCP按键灯bit位定义
 */
enum MCPLightDef {
	MCP_LIGHT_CYCLE_STOP = 0,     		//循环停止/进给保持*
	MCP_LIGHT_CYCLE_START,    			//循环启动*
	MCP_LIGHT_G00_RAPID = 4,			//G00快速倍率按键
	MCP_LIGHT_RESET,          			//复位*
	MCP_LIGHT_MPG = 8,        			//手轮模式*
	MCP_LIGHT_JOG,            			//手动模式*
	MCP_LIGHT_RETURN_REF,				//回参考点*
	MCP_LIGHT_HW_TRACE,					//手轮跟踪*
	MCP_LIGHT_AUTO = 13,       			//自动模式*
	MCP_LIGHT_SINGLE_BLOCK,   			//单段*
	MCP_LIGHT_MDA,            			//mda模式*
	MCP_LIGHT_DRY_RUN = 19,    			//空运行*
	MCP_LIGHT_OPT_STOP,		       		//选停*
	MCP_LIGHT_BLOCK_SKIP,				//跳段*
	MCP_LIGHT_PROGRAM_LOCK,       		//程序锁*
	MCP_LIGHT_SAFE_DOOR = 24,			//安全门
	MCP_LIGHT_WORK_LIGHT,				//工作灯
	MCP_LIGHT_COOL_WATER,				//冷却液
	MCP_LIGHT_TOOL_MAGAZINE_POSITIVE,	//刀库正转
	MCP_LIGHT_TOOL_MAGAZINE_NEGATIVE,	//刀库反转
	MCP_LIGHT_TOOL_MAGAZINE_RESET,		//刀库回零
	MCP_LIGHT_K1 = 30,					//自定义按键1
	MCP_LIGHT_K2,						//自定义按键2
	MCP_LIGHT_K3,						//自定义按键3
	MCP_LIGHT_K4,						//自定义按键4
	MCP_LIGHT_K5,						//自定义按键5
	MCP_LIGHT_K6,						//自定义按键6
	MCP_LIGHT_LUBRICANT_OIL = 39,		//润滑
	MCP_LIGHT_CHIP_REMOVE,				//排屑
	MCP_LIGHT_RAPID_RATIO_LEVEL_0 = 41,	//快速倍率0
	MCP_LIGHT_RAPID_RATIO_LEVEL_25,		//快速倍率25
	MCP_LIGHT_RAPID_RATIO_LEVEL_50,		//快速倍率50
	MCP_LIGHT_RAPID_RATIO_LEVEL_100,	//快速倍率100
	MCP_LIGHT_SPINDLE_STOP_ROT = 48,	//主轴停转*
	MCP_LIGHT_SPINDLE_NEGATIVE_ROT,		//主轴反转*
	MCP_LIGHT_SPINDLE_POSITIVE_ROT,		//主轴正转*
	MCP_LIGHT_SPINDLE_RATIO_100 = 54,	//主轴倍率100%
	MCP_LIGHT_X1 = 58,		            //手动单步步长1*
	MCP_LIGHT_X10,            			//手动单步步长10*
	MCP_LIGHT_X100,           			//手动单步步长100*
	MCP_LIGHT_X1000,           			//手动单步步长1000*
	MCP_KEY_ERROR = 63					//按键数据包错误
};

/*
 * @brief 按键按下或弹起
 */
enum KeyPressType {
	KEY_DOWN = 0, KEY_UP
};

/*
 * @brief 速度控制方式
 */
enum {
	CUTTING_MODE = 0,		//切削方式
	TAPPING_MODE,			//G63攻丝方式
	ACCURATE_STOP_MODE,		//G61(G09)准确停止
	AUTO_TURN_RATIO			//G62自动拐角倍率
};

/*
 * @brief 加工提示信息ID
 */
enum MachiningInfo {
	PRE_SELECTING_TOOL = 1,	//预选刀进行中
	CHANGING_TOOL,			//换刀进行中
	TOOL_MAGAZINE_ROTATING,	//刀库旋转中
	TOOL_MAGAZINE_RESETTING,//刀库回零中
	MANIPULATOR_MOVING,		//机械手动作中
	SPINDLE_ORIENTATING,	//主轴定向中
	WAITING_FOR_SPINDLE_SPEED,//等待主轴速度到位
	RESTART_MACHINING,		//加工复位中
	RESETTING,				//复位中
	TSM_PROCESSING,			//TSM处理中
	AUTO_TOOL_MEASURING		//自动刀具测量中
//	TOOL_ARM_RESETTING//刀臂回零中
};


/*
 * @brief 主轴监测阶段
 */
enum SpindleMonitorStage {
	 NO_MONITORING = 0,		//不监测
	 PREPARE_MONITORING,	//准备监测，执行M03，M04，M05
	 WAIT_FOR_STABLE,		//等待速度稳定
	 START_MONITORING		//开始监测，速度已到达，开始监测
};

/*
 * @brief 主轴定位类型
 */
enum SpindleOrientType {
	NORMAL_SPINDLE_ORIENT = 0, //普通主轴定位
	BORING_SPINDLE_ORIENT //镗孔主轴定位
};

/*
 * @brief 刀库回零阶段
 */
enum ReturnZeroPosStage {
	RETURN_ZERO_POS_STAGE_0 = 0,
	RETURN_ZERO_POS_STAGE_1,
	RETURN_ZERO_POS_STAGE_2,
	RETURN_ZERO_POS_STAGE_3,
	RETURN_ZERO_POS_STAGE_4,
	RETURN_ZERO_POS_STAGE_5,
	RETURN_ZERO_POS_STAGE_6,
	RETURN_ZERO_POS_STAGE_7,
	RETURN_ZERO_POS_STAGE_8,
	RETURN_ZERO_POS_STAGE_9,
	RETURN_ZERO_POS_STAGE_10,
	RETURN_ZERO_POS_CANCELLED
};

/*
 * @brief 刀库类型
 */
enum ToolMagazineType {
	BAMBOO_HAT_MAGAZINE = 0, 	//0:斗笠式
	KNIFE_ARM_MAGAZINE,			//1：刀臂式
	CLIP_ARM_MAGAZINE,			//2：夹臂式
	NULL_MAGAZINE=255 		//	255 : 测试用,无刀库,换刀指令自动跳过
};

/*
 * @brief 复位是否有效数组顺序定义
 */
enum ResetValidIndex {
	TAPPING_RESET = 0, 			//攻丝
	AUTO_TOOL_MEASURE_RESET,	//自动测量刀具
	SPINDLE_ORIENT_RESET		//主轴定向
};

/*
 * @brief 进给保持是否有效数组顺序定义
 */
enum PauseValidIndex {
	TAPPING_PAUSE = 0 			//攻丝
};

/*
 * @brief 回参考点类型
 */
enum RetRefPosType {
	HAS_CHECK_POINT = 0, 			//有基准
	HAS_NO_CHECK_POINT,				//无基准
	NO_NEED_RET						//禁止
};

/*
 * @brief 发送NCC-CT配置数据阶段
 */
enum SendConfigStage {
	SEND_GENERAL_CONFIG = 0,
	SEND_CHANNEL_CONFIG,
	SEND_AXIS_CONFIG,
	SEND_PLC_CONFIG,
	SEND_CONFIG_COMPLETE
};

/*
 * @brief 产品型号定义
 */
enum ProductType {
	P_AE8100 = 0,	//AE8100
	P_AE8100_CM,		//AE8100总线型
	P_AE8100_DM
};

/*
 * @brief 枚举代表通道中使用了第几根非总线主轴
 */
enum CMAxisType {
	BUS_AXIS,
	FPGA_SPINDLE_1,
	FPGA_SPINDLE_2
};

/*
 * @brief 轴位置数据的模式
 */
enum AxisPosMode {
	POS_CTRL_MODE,		//位置模式的轴位置数据，数值为位置
	SPEED_CTRL_MODE    //速度模式的轴位置数据，数值为转速
};

/*
 * @brief 枚举代表发送给NC处理的MCP命令种类
 */
enum NCMCPCmdType {
	NC_SET_MCP_EMS_TYPE,			//设置MCP相关变量信息
	NC_REQ_MCP_EMS_AND_RATIO,	//请求发送急停和倍率信息
	NC_SET_MCP_LIGHT  			//请求NC的MCP处理模块设置MCP按键灯
};

/*
 * @brief 同步指令类型
 */
enum SyncCmdType{
	NO_SYNC_CMD = 0,                   //无同步指令
	WAIT_SYNC_CMD,                      //等待
	GET_AXIS_SYNC_CMD,              //获取共享轴
	RELEASE_AXIS_SYNC_CMD     //释放共享轴
};

//Motion Communication模块的报警码
typedef enum _McAlarmCode{
	NO_ALARM = 0,
	SERVO_COMMU_ERROR = 1,				//如果是这个错误，那么请提示，将网线插好。
	SERVO_ALARM = 2,
	HEART_BEAT_ERROR = 4,
	PLC_COMMU_ALARM = 8
};

//PLC控制轴命令类型
enum PlcAxisControl {
	G01_LINE= 0, 		//直线插补（G01）
	G00_LINE ,//G00直线定位
	RETURN_ZERO, 		//回原点
	RETURN_REF, 		//回参考点
	PLC_CONTROL_DELAY,			//延时
	PLC_AXIS_ROTATE, 		//轴旋转控制	
	CIRCLE_INTERP 		//圆弧插补（G03.G02）
};

#endif /* GLOBAL_DEFINITION_H_ */
