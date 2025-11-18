/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file log_trace.h
 * @author 龚丽辉
 * @date 2012-1-4
 * @brief 本头文件包含系统日志和调试信息模块的类声明，该模块主要用来记录系统日志和调试信息，
 *系统日志是提供给用户参考，调试信息提供给售后和开发人员调试使用。
 */

#ifndef AE8100_INCLUDE_LOG_TRACE_H_
#define AE8100_INCLUDE_LOG_TRACE_H_

#include "global_include.h"
class ErrorInfo;
#include <fstream>
class TraceInfo {
public:
	/*
	 * @brief 获得此类实例的唯一全局访问点
	 */
	static TraceInfo* GetInstance();

	/*
	 * @brief 日志类析构函数
	 */
	~TraceInfo();

	/*
	 * @brief 输出日志信息
	 * @param log_type 日志类型
	 * @param log_message 日志内容
	 * @return 无
	 */
	void PrintLog(uint32_t log_type, const char* log_message, ...);

	/*
	 * @brief 输出调试信息
	 * @param trace_level 调试信息等级
	 * @param trace_module 调试信息模块ID
	 * @param trace_message 调试信息内容
	 * @return 无
	 */
	void PrintTrace(TraceLevel trace_level, TraceModule trace_module,
			const char* trace_message, ...);

	/*
	 * @brief 输出告警信息
	 * @param error_info 告警内容指针
	 * @return 无
	 */
	void PrintAlarm(const ErrorInfo* error_info);

	void PrintText( double  text_message);
	void PrintText( char*  text_message ,int size);
	int write_string_to_file_append(int num, const std::string str );
	/*
	 * @brief 输出NCCCI信息
	 */
	void SetNCCCIInfo(NCCCICmd* cmd);

	//m_log_type_setting存取函数
	uint32_t log_type_setting() const {
		return m_log_type_setting;
	}
	void set_log_type_setting(uint32_t log_type_setting) {
		m_log_type_setting = log_type_setting;
	}

	//m_trace_level存取函数
	unsigned char trace_level() const {
		return m_trace_level;
	}
	void set_trace_level(unsigned char trace_level) {
		m_trace_level = trace_level;
	}

	//m_trace_type_setting存取函数
	void trace_type_setting(unsigned char* trace_type_setting) {
		memcpy((char*) trace_type_setting, (char*) m_trace_type_setting,
				TRACE_MODULE_LEN);
	}
	void set_trace_type_setting(unsigned char* trace_type_setting) {
		memcpy((char*) m_trace_type_setting, (char*) trace_type_setting,
				TRACE_MODULE_LEN);
	}
	void set_trace_type_setting(uint16_t* trace_type_setting) {
		memcpy((char*) m_trace_type_setting, (char*) trace_type_setting,
				TRACE_MODULE_LEN);
	}

	//m_trace_output_setting存取函数,1:文本，0：串口
	unsigned char trace_output_setting() const {
		return m_trace_output_setting;
	}
	void set_trace_output_setting(unsigned char trace_output_setting) {
		m_trace_output_setting = trace_output_setting;
	}

	//m_log_path_setting存取函数
	void log_path_setting(char* log_path_setting) {
		memcpy(log_path_setting, m_log_path_setting,
				sizeof(m_log_path_setting));
	}
	void set_log_path_setting(char* log_path_setting) {
		memcpy(m_log_path_setting, log_path_setting, sizeof(log_path_setting));
	}

	//m_trace_path_setting存取函数
	void trace_path_setting(char* trace_path_setting) {
		memcpy(trace_path_setting, m_trace_path_setting,
				sizeof(m_trace_path_setting));
	}
	void set_trace_path_setting(char* trace_path_setting) {
		memcpy(m_trace_path_setting, trace_path_setting,
				sizeof(trace_path_setting));
	}

	//m_serial_port_setting存取函数
	void serial_port_setting(char* serial_port_setting) {
		memcpy(serial_port_setting, m_serial_port_setting,
				sizeof(m_serial_port_setting));
	}
	void set_serial_port_setting(char* serial_port_setting) {
		memcpy(m_serial_port_setting, serial_port_setting,
				sizeof(serial_port_setting));
	}

	/*
	 * @brief 调试信息输出
	 * @param trace_message 调试信息内容
	 */
	void TraceOutput(const char* trace_message);

	/*
	 * @brief 获取当前时间
	 */
	char* GetCurrentTime(void);

	/*
	 * @brief 重新设置日志/调试/告警文件名
	 * @param type 文件类型
	 * @param name 文件名
	 */
	void ResetFileName(FileType type, char* name);

	/*
	 * @brief 同步文件到磁盘
	 */
	void SyncFile();

	//void FileAppendStr(const char*file_name, const char* str);
	//void MyPrintLog(uint32_t type, const char* msg, ...);//将trace输出到文件
private:
	/*
	 * @brief 日志类构造函数
	 */
	TraceInfo();
	static TraceInfo* m_instance;
	uint32_t m_log_type_setting;			    //日志类型配置
	unsigned char m_trace_level;			    //调试信息输出级别
	unsigned char m_trace_type_setting[TRACE_MODULE_LEN];    //调试信息功能模块配置
	unsigned char m_trace_output_setting;	    //调试信息输出形式配置
	char m_log_path_setting[MAX_PATH_LEN];      //日志文件路径配置
	char m_trace_path_setting[MAX_PATH_LEN];    //调试信息文件路径配置
	char m_alarm_path_setting[MAX_PATH_LEN];      //告警文件路径配置
	char m_log_file_using[MAX_PATH_LEN];                  //正在使用的日志文件名
	char m_trace_file_using[MAX_PATH_LEN];                //正在使用的调试信息文件名
	char m_alarm_file_using[MAX_PATH_LEN];                //正在使用的告警文件名
	char m_serial_port_setting[MAX_PATH_LEN];   //串口配置
	pthread_mutex_t m_mutex;    //读写互斥量
};

#endif //AE8100_INCLUDE_LOG_TRACE_H_
