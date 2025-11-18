/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file global_include.h
 * @author 龚丽辉
 * @date 2012-1-3
 * @brief 本头文件将AE8100项目中共用的头文件集中起来管理，其他文件中如果需要include这些
 *头文件，只需要include此头文件即可。
 */

#ifndef AE8100_INCLUDE_GLOBAL_INCLUDE_H_
#define AE8100_INCLUDE_GLOBAL_INCLUDE_H_


//using namespace std;

#include <stdio.h>
#include <stddef.h>
#include <assert.h>
#include <unistd.h>
#include <vector>
#include <map>
#include <stack>
#include <stdarg.h>
#include <pthread.h>
#include <sys/time.h>
#include <math.h>
#include <set>
#include <iostream>
#include <sstream>
#include <fstream>
#include <iomanip>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <stdint.h>     //uint_32等头文件
#include <stdarg.h>     //可变长度参数头文件
#include <errno.h>
#include <wchar.h>
#include <stddef.h>
#include <time.h>
#include <sys/types.h>
#include <sys/stat.h>
//#include <sys/ioctl.h>
#include <fcntl.h>
#include <signal.h>
//#include <sys/mman.h>
//#include <ioctl.h>
//using namespace std;

////syslink相关头文件
///* package header files */
//#include <ti/syslink/Std.h>     /* must be first */
//#include <ti/syslink/IpcHost.h>
//#include <ti/syslink/SysLink.h>
//#include <ti/ipc/MultiProc.h>
//#include <ti/syslink/utils/Memory.h>
//#include <ti/ipc/Notify.h>
//#include <ti/ipc/SharedRegion.h>
//#include <ti/ipc/GateMP.h>
//#include <ti/ipc/HeapBufMP.h>
//#include <ti/ipc/MessageQ.h>
//#include <semaphore.h>
///* local header files */
//#include "app_common.h"
//#include "system_cfg.h"
////静态库头文件
//#include "config_table.h"
//#include "sys_var_interface.h"
//#include "symbol_table.h"
//
////工程内其他头文件
#include "data_definition.h"
//#include "global_definition.h"
//#include "hmi_common.h"
//#include "compile_data.h"
//#include "vector.h"
//#include "global_data_structure.h"
//#include "log_trace.h"
//#include "circular_buffer.h"
//#include "network_communication.h"
//#include "state_monitor.h"
//#include "alarm_diagnosis.h"
//#include "error_process.h"
//#include "command_transfer.h"
//#include "syslink_communication.h"
//#include "system_configuration.h"
//#include "parameter_normalization.h"
//#include "compiler.h"
//#include "system_configuration.h"
//#include "mcp_process.h"
//#include "global_definition.h"
//#include "interrupt_process.h"
//#include "data_communication.h"
//#include "channel_control.h"
//#include "ncc_sm_ct_communicator.h"
//#include "authenticate.h"
//#include "ncc_update.h"
//#include "heartbeat_process.h"
//
//#ifdef AE8100_TEST
//#include "test_data.h"
//#endif
//
//class ErrorProcess;
//
////外部全局变量声明
//extern int g_save_config_flag;
//extern bool g_system_running;
//extern bool g_hmi_ready;				//HMI是否已经准备好
//extern bool g_ncc_ct_ready;			//NCC-CT是否已经准备好
//extern bool g_ncc_ci_ready;			//NCC-CI是否已经准备好
//extern bool g_plc_ready;			//PLC是否已经准备好
//extern bool g_config_err;
//extern bool g_is_updating_para;
//extern bool g_system_rebooting;
//extern bool g_gpio_configed;
//extern bool g_fpga_configed;
//extern bool g_up_fifo_ready;
//extern uint16_t g_config_err_para_id;
//extern uint64_t g_timer_count;
//extern TraceInfo* g_trace_info;
//extern ErrorProcess* g_error_process;
//extern bool g_system_ready;
//extern int g_end_flag;
//extern int g_config_file_sem_id;		//访问配置XML文件信号量
//extern uint32_t g_max_line_no;
//extern ChannelRealtimeState g_realtime_state;
//extern ChannelRealtimeState g_realtime_state_ct;
//extern ChannelRealtimeState g_realtime_state_hmi;
//extern ChannelState g_channel_state;
//extern ChannelAxisMap g_channel_axis_map;
//extern PLCState g_plc_state;	//PLC状态
//extern SysVariable g_sys_variable;	//系统参数读写类
//extern SysVariable g_sys_bkup_variable;	//系统参数读写类
//extern SysVariable g_temp_sys_variable;	//用于内存操作的系统变量
//extern ParaNameMap mapping_sys_var_name[];
//extern VarNameMap temp_var_name[];
//extern NCCCTConfig g_ncc_ct_config;	//发送给NCC-CT的配置数据
//extern ChannelCompileInfo g_compile_info;
//
////extern SymbolTable* cmp_sys_symbol_table;//编译器保存模态参数 TODO 删除
//
//extern NCCSMConfig g_ncc_sm_config;	//配置数据
//extern SystemInfo g_system_info;	//系统信息，包括版本号等
//
////命令转发模块与上位机通道控制模块之间通信使用的循环缓冲区
//extern CircularBuffer<char>* g_up_communication_buffer;	//上位机通道控制 --> 命令转发
//extern CircularBuffer<char>* g_down_communication_buffer;//命令转发 --> 上位机通道控制
//
//extern const uint32_t bit[32];
//
//extern pthread_mutex_t g_mcp_mutex;    //MCP处理互斥量
//
////全局函数
///*
// * @brief 创建错误信息包
// * @param uint16_t axis_index, 轴号
// * @param ErrorType error_type, 错误类型
// * @param ErrorLevel error_level, 错误级别
// * @param ErrorClearType clear_type, 清除级别
// * @param int32_t error_info, 错误内容
// * @return 无
// */
//extern void CreateErrorInfo(ErrorType error_type, ErrorLevel error_level,
//		ErrorClearType clear_type, uint16_t axis_index = 0xffff,int32_t error_info = 0);
//
///*
// * @brief 设置信号量
// * @param sem_id，信号量id
// * @return 是否设置成功
// */
//extern int set_semvalue(int sem_id);
//
///*
// * @brief 删除信号量
// * @param sem_id，信号量id
// * @return 无
// */
//extern void del_semvalue(int sem_id);
//
///*
// * @brief 请求信号量
// * @param sem_id，信号量id
// * @return 是否请求成功
// */
//extern int semaphore_p(int sem_id);
//
///*
// * @brief 释放信号量
// * @param sem_id，信号量id
// * @return 是否释放成功
// */
//extern int semaphore_v(int sem_id);
//
///*
// * @brief 将struct tm转换为秒
// * @param time,tm格式时间
// */
//extern uint32_t tm2sec(struct tm* time);
//
///*
// * @brief 将channelState中时间格式转换为秒
// * @param time，需要转换的时间
// */
//extern uint32_t showtime2sec(uint32_t time);
//
///*
// * @brief 秒转换为channelState中时间格式
// * @param 时间，秒
// */
//extern uint32_t sec2showtime(uint32_t time);
//
///*
// * @brief 判断所有轴是否停止
// * @return 是否所有轴停止
// */
//extern bool HasPaused();
//
///*
// * @brief 读写DM8148寄存器
// * @param addr，寄存器地址
// * @param type，读写类型，读或写
// * @param value，需要写入的值或需要读出的数引用
// */
//extern int AccessRegister(off_t addr, AccessType type, uint32_t& value);
//
///*
// * @brief 设置回参考点标记
// * @param ret_ref 是否回参考点引起的参考点标记设置；0：初始化或复位；1：回参考点
// * @return 无
// */
//extern void SetReturnRefFlag(bool ret_ref);
//
///*
// * @brief 获取内存占用率
// * @param 无
// * @return 内存占用率
// */
//extern uint8_t GetMemLoad();
//
///*
// * @brief 计算CPU占用率
// * @param last, 上一时刻CPU占用
// * @param cur，当前CPU占用
// * @return CPU占用率
// */
//extern int CalcCPULoad(CPULoad *last, CPULoad *cur);
//
///*
// * @brief 获取CPU占用率
// * @param cpust，CPU占用数据结构指针
// * @return 无
// */
//extern void GetCPULoad(CPULoad *cpust);
//
///*
// * @brief 发送命令给HMI
// * @param cmd 命令类型
// * @param cmd_extension 命令扩展
// * @param data 命令数据指针
// * @param data_length 命令数据长度
// * @return 处理结果,0--处理成功;非0--错误码
// */
//extern int SendHMICmd(uint16_t cmd, uint16_t cmd_extension = 0, char* data = NULL, uint16_t data_length = 0);
//
#endif //AE8100_INCLUDE_GLOBAL_INCLUDE_H_
