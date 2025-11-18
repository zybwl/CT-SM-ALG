/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file log_trace.cc
 * @author 龚丽辉
 * @date 2012-1-4
 * @brief 本源文件包含系统日志和调试信息模块的类定义
 *该模块主要用来记录系统日志和调试信息，系统日志是提供给用户参考，调试信息提供给售后和开发人员调试使用。
 */

#include "global_include.h"

//m_instance初始化为NULL
TraceInfo* TraceInfo::m_instance = NULL;

TraceInfo::TraceInfo() :
		m_log_type_setting(0xFFFFFFFF), //日志类型配置默认打印
		m_trace_level(TRACE_ERROR),			    //调试信息输出级别默认0
		m_trace_output_setting(1) {     //调试信息输出默认采用文本记录
	//memset(m_trace_type_setting, 0, TRACE_TYPE_LEN);
	//m_trace_type_setting[INTERPOLATION/8] |= 1<<(INTERPOLATION%8);

	strcpy(m_log_path_setting, "/AE8100/trace/log");
	strcpy(m_trace_path_setting, "/AE8100/trace/trace");
	strcpy(m_alarm_path_setting, "/AE8100/trace/alarm");
	strcpy(m_serial_port_setting, "/dev/ttyS0");
	//设置当前文件名，包括告警/日志/trace
	strcpy(m_log_file_using, "log.1");
	strcpy(m_alarm_file_using, "alarm.1");
	strcpy(m_trace_file_using, "trace.1");

	memset(m_trace_type_setting, 0xFF, TRACE_MODULE_LEN);    //所有模块都打印调试信息
	pthread_mutex_init(&m_mutex, NULL);
}

//由于m_instance为静态变量，所以系统会自动析构
TraceInfo::~TraceInfo() {
	if (m_instance != NULL) {
		delete m_instance;
		m_instance = NULL;
	}
}

//GetInstance是获得此类实例的唯一全局访问点
TraceInfo* TraceInfo::GetInstance() {
	if (m_instance == NULL) {
		m_instance = new TraceInfo();
	}
	return m_instance;
}

//记录系统日志
void TraceInfo::PrintLog(uint32_t log_type, const char* log_message, ...) {
	pthread_mutex_lock(&m_mutex);
	int32_t log_file_des;                  //日志文件描述符
	char log_file_name[MAX_FILE_NAME_LEN] = { 0 };
	char current_time[TIME_STR_LEN] = {0};
	char log_message_buf[256] = { 0 };  //保存log_message
	uint32_t i;                             //用于循环计数
	va_list arg_ptr;                        //可变长度参数
	struct stat log_size_buf;              //获取文件大小
	if ((1 << log_type) & m_log_type_setting) {    //是否需要记录该日志信息   //直接调用成员变量
		time_t timep;
		struct tm *p;
		time(&timep);
		p = gmtime(&timep);
		sprintf(current_time, "%04d/%02d/%02d %02d:%02d:%02d ",
				1900 + p->tm_year, 1 + p->tm_mon, p->tm_mday, p->tm_hour,
				p->tm_min, p->tm_sec);
		//处理可变长度参数
		va_start(arg_ptr, log_message);
		//vsprintf(log_message_buf, log_message, arg_ptr);              //内存可能会溢出，不够安全
		vsnprintf(log_message_buf, sizeof(log_message_buf), log_message,
				arg_ptr); //限制最大长度，防止内存溢出
		va_end(arg_ptr);
		log_message_buf[strlen(log_message_buf)] = '\n';	//换行
		//写入日志文件
		//判断日志路径中的目录是否存在，不存在则创建
		strcpy(log_file_name, m_log_path_setting);                  //获取路径
		if (log_file_name[strlen(m_log_path_setting) - 1] != '/') {
			strcat(log_file_name, "/");                       //在路径最后添加字符‘/’
		}
		for (i = 1; i < strlen(log_file_name); i++) {       //注意：i=1 而不是 i=0
			if (log_file_name[i] == '/') {
				log_file_name[i] = '\0';
				if (access(log_file_name, NULL) != 0) {
					if (mkdir(log_file_name, 0755) == -1) {
						perror("Create log directory failed!");
						goto END;
					}
				}
				log_file_name[i] = '/';
			}
		}
		strcat(log_file_name, m_log_file_using);                    //添加文件名
		if (stat(log_file_name, &log_size_buf) != 0) { //判断正在使用的日志文件的大小, 成功返回0
			log_size_buf.st_size = 0;
		}
		if (log_size_buf.st_size < MAX_FILE_SIZE) { //小于文件最大值 MAX_FILE_SIZE
			log_file_des = open(log_file_name, O_WRONLY | O_CREAT | O_APPEND,
					0644);
			if (log_file_des < 0) {
				perror("Create log file failed!");
			} else {
				write(log_file_des, current_time, TIME_STR_LEN);
				write(log_file_des, log_message_buf, strlen(log_message_buf));
				close(log_file_des);
			}
		} else {                                 //大于文件最大值 MAX_FILE_SIZE
			ResetFileName(LOG_FILE, log_file_name);
			log_file_des = open(log_file_name, O_WRONLY | O_CREAT | O_APPEND,
					0644);
			if (log_file_des < 0) {
				perror("Create log file failed!");
			} else {
				//输出到日志文件
				write(log_file_des, current_time, TIME_STR_LEN);
				write(log_file_des, log_message_buf, strlen(log_message_buf));
				close(log_file_des);
			}
		}
	}
	END: pthread_mutex_unlock(&m_mutex);
}

//记录调试信息，根据调试信息设置以及输入参数，决定记录哪些调试信息
void TraceInfo::PrintTrace(TraceLevel trace_level, TraceModule trace_module,
		const char* trace_message, ...) {
	char trace_message_buf[MAX_FILE_NAME_LEN] = { 0 };       //用于保存trace_message
	va_list arg_ptr;                                    //可变长度参数
	if (trace_level <= m_trace_level) {
		if (m_trace_type_setting[trace_module / 8]
				& (1 << (trace_module % 8))) {                   //是否需要记录该调试信息
			//处理可变长度参数
			va_start(arg_ptr, trace_message);
			//vsprintf(trace_message_buf, trace_message, arg_ptr);                          //内存可能会溢出，不够安全
			vsnprintf(trace_message_buf, sizeof(trace_message_buf),
					trace_message, arg_ptr);            //限制最大长度，防止内存溢出
			va_end(arg_ptr);
			trace_message_buf[strlen(trace_message_buf)] = '\n';	//换行
			//测试用
			printf("%s", trace_message_buf);
//			printf("\n");
//			return;

			TraceOutput(trace_message_buf);
		}
	}
}

//调试信息输出函数
void TraceInfo::TraceOutput(const char* trace_message) {
	pthread_mutex_lock(&m_mutex);
	int32_t trace_file_des;                                          //调试信息文本描述符
	int32_t trace_serial_des;                                          //串口描述符
	char trace_file_name[MAX_FILE_NAME_LEN] = { 0 };                  //保存调试文件路径
	uint32_t i;                                                       //for loop
	struct stat trace_size_buf;                                       //用于获取文件大小
	char current_time[TIME_STR_LEN] = {0};
	time_t timep;
	struct tm *p;
	time(&timep);
	p = gmtime(&timep);
	sprintf(current_time, "%04d/%02d/%02d %02d:%02d:%02d ", 1900 + p->tm_year,
			1 + p->tm_mon, p->tm_mday, p->tm_hour, p->tm_min, p->tm_sec);
	if (m_trace_output_setting) {                              //1: 写入文本； 0：串口输出
		//写入调试信息文件
		//判断调试信息路径中的目录是否存在，不存在则创建
		strcpy(trace_file_name, m_trace_path_setting);              //获取路径
		if (trace_file_name[strlen(m_trace_path_setting) - 1] != '/') {
			strcat(trace_file_name, "/");                     //在路径最后添加字符‘/’
		}
		for (i = 1; i < strlen(trace_file_name); i++) {
			if (trace_file_name[i] == '/') {
				trace_file_name[i] = 0;
				if (access(trace_file_name, NULL) != 0) {
					if (mkdir(trace_file_name, 0755) == -1) {
						perror("Create trace directory failed!");
						goto END;
					}
				}
				trace_file_name[i] = '/';
			}
		}
		strcat(trace_file_name, m_trace_file_using);                //添加文件名
		if (stat(trace_file_name, &trace_size_buf) != 0) { //判断正在使用的调试信息文件大小, 成功返回0
			trace_size_buf.st_size = 0;
		}

		if (trace_size_buf.st_size < MAX_FILE_SIZE) {
			trace_file_des = open(trace_file_name,
					O_WRONLY | O_CREAT | O_APPEND, 0644);
			if (trace_file_des < 0) {
				perror("Create trace file failed!");
			} else {
				//输出到调试信息文本
				write(trace_file_des, current_time, TIME_STR_LEN);
				//write(trace_file_des, trace_module, strlen(trace_module));
				write(trace_file_des, trace_message, strlen(trace_message));
				close(trace_file_des);
			}
		} else {
			ResetFileName(TRACE_FILE, trace_file_name);
			trace_file_des = open(trace_file_name,
					O_WRONLY | O_CREAT | O_APPEND, 0644);
			if (trace_file_des < 0) {
				perror("Create trace file failed!");
			} else {
				//输出到调试信息文本
				write(trace_file_des, current_time, TIME_STR_LEN);
				//write(trace_file_des, trace_module, strlen(trace_module));
				write(trace_file_des, trace_message, strlen(trace_message));
				close(trace_file_des);
			}
		}
	} else {
		trace_serial_des = open(m_serial_port_setting, O_WRONLY);
		if (trace_serial_des == -1) {
			perror("Please check your serial port setting!");
		} else {
			//串口输出
			write(trace_serial_des, current_time, TIME_STR_LEN);
			//write(trace_serial_des, trace_module, strlen(trace_module));
			write(trace_serial_des, trace_message, strlen(trace_message));
			close(trace_serial_des);
		}
	}
	END: pthread_mutex_unlock(&m_mutex);
}

//记录告警信息
void TraceInfo::PrintAlarm(const ErrorInfo* error_info) {
	pthread_mutex_lock(&m_mutex);
	uint8_t flag;
	int32_t alarm_file_des;                  //日志文件描述符
	char alarm_file_name[MAX_FILE_NAME_LEN] = { 0 };
	uint32_t i;                             //用于循环计数
	struct stat alarm_size_buf;              //获取文件大小

	//写入文件
	//判断日志路径中的目录是否存在，不存在则创建
	strcpy(alarm_file_name, m_alarm_path_setting);                  //获取路径
	if (alarm_file_name[strlen(m_alarm_path_setting) - 1] != '/') {
		strcat(alarm_file_name, "/");                       //在路径最后添加字符‘/’
	}
	for (i = 1; i < strlen(alarm_file_name); i++) {       //注意：i=1 而不是 i=0
		if (alarm_file_name[i] == '/') {
			alarm_file_name[i] = '\0';
			if (access(alarm_file_name, NULL) != 0) {
				if (mkdir(alarm_file_name, 0755) == -1) {
					perror("Create alarm directory failed!");
					goto END;
				}
			}
			alarm_file_name[i] = '/';
		}
	}
	strcat(alarm_file_name, m_alarm_file_using);                    //添加文件名
	if (stat(alarm_file_name, &alarm_size_buf) != 0) { //判断正在使用的日志文件的大小, 成功返回0
		alarm_size_buf.st_size = 0;
	}
	if (alarm_size_buf.st_size < MAX_FILE_SIZE) { //小于文件最大值 MAX_FILE_SIZE
		alarm_file_des = open(alarm_file_name, O_WRONLY | O_CREAT | O_APPEND,
				0644);
		if (alarm_file_des < 0) {
			perror("Open alarm file failed!");
		} else {
			//告警信息起始标识
			flag = 0xcc;
			write(alarm_file_des, (char*) &flag, 1);
			write(alarm_file_des, (char*) error_info, sizeof(ErrorInfo));
			//告警信息结束标识
			flag = 0x55;
			write(alarm_file_des, (char*) &flag, 1);
			close(alarm_file_des);
		}
	} else {                                 //大于文件最大值 MAX_FILE_SIZE
		ResetFileName(ALARM_FILE, alarm_file_name);
		alarm_file_des = open(alarm_file_name, O_WRONLY | O_CREAT | O_APPEND,
				0644);
		if (alarm_file_des < 0) {
			perror("Open alarm file failed!");
		} else {
			//输出到日志文件
			//告警信息起始标识
			flag = 0xcc;
			write(alarm_file_des, (char*) &flag, 1);
			write(alarm_file_des, (char*) error_info, sizeof(ErrorInfo));
			//告警信息结束标识
			flag = 0x55;
			write(alarm_file_des, (char*) &flag, 1);
			close(alarm_file_des);
		}
	}
	END: pthread_mutex_unlock(&m_mutex);
}

void TraceInfo::PrintText( double text_message)//guoyao
{
	 ofstream fout;
	 fout.open("/AE8100/Log_Text.txt",ios::app);
	 fout <<text_message<<'\n';	
}
void TraceInfo::PrintText( char*  text_message ,int size){
	 ofstream fout;
	 fout.open("/AE8100/Log_Text.txt",ios::app);
	 for(int i=0;i<size;i++){
		 fout <<*(text_message+i);
	 }
		 fout <<'\n';
}
//获取当前时间
char* TraceInfo::GetCurrentTime(void) {
	time_t timeval;
	(void) time(&timeval);
	return ctime(&timeval);
}

//重新设置文件名
void TraceInfo::ResetFileName(FileType type, char* name) {
	char file_name[MAX_FILE_NAME_LEN] = { 0 };
	char path_name[MAX_FILE_NAME_LEN] = { 0 };
	char new_path_name[MAX_FILE_NAME_LEN] = { 0 };

	switch (type) {
	case ALARM_FILE:
		strcpy(file_name, m_alarm_file_using);
		strcpy(path_name, m_alarm_path_setting);
		if (path_name[strlen(m_alarm_path_setting) - 1] != '/') {
			strcat(path_name, "/");                       //在路径最后添加字符‘/’
		}

		break;
	case LOG_FILE:
		strcpy(file_name, m_log_file_using);
		strcpy(path_name, m_log_path_setting);
		if (path_name[strlen(m_log_path_setting) - 1] != '/') {
			strcat(path_name, "/");                       //在路径最后添加字符‘/’
		}
		break;
	case TRACE_FILE:
		strcpy(file_name, m_trace_file_using);
		strcpy(path_name, m_trace_path_setting);
		if (path_name[strlen(m_trace_path_setting) - 1] != '/') {
			strcat(path_name, "/");                       //在路径最后添加字符‘/’
		}
		break;
	default:
		goto END;
		break;
	}
	strcat(path_name, file_name);
	//如果当前已经是第2个记录文件，则修改当前文件名为第1个文件名，并删除另一个文件
	if (path_name[strlen(path_name) - 1] == '2') {
		strcpy(new_path_name, path_name);
		new_path_name[strlen(new_path_name) - 1] = '1';
		//删除另一个文件
		remove(new_path_name);
		//修改文件名
		rename(path_name, new_path_name);
	} else {
		path_name[strlen(path_name) - 1] = '2';
		file_name[strlen(file_name) - 1] = '2';
	}

	strcpy(name, path_name);
	//保存当前文件名到配置文件
	switch (type) {
	case ALARM_FILE:
		strcpy(m_alarm_file_using, file_name);
		break;
	case LOG_FILE:
		strcpy(m_log_file_using, file_name);
		break;
	case TRACE_FILE:
		strcpy(m_trace_file_using, file_name);
		break;
	default:
		goto END;
		break;
	}

	END: return;
}

//同步文件到磁盘
void TraceInfo::SyncFile() {
	pthread_mutex_lock(&m_mutex);
	int fd;
	char file_name[MAX_FILE_NAME_LEN] = { 0 };
	//同步日志文件
	strcpy(file_name, m_log_path_setting);
	memcpy(file_name + strlen(m_log_path_setting), "/log.1", 6);
	file_name[strlen(m_log_path_setting) + 6] = '\0';
	fd = open(file_name, O_WRONLY);
	if (fd != -1) {
		fsync(fd);
		close(fd);
	}
	file_name[strlen(m_log_path_setting) + 5] = '2';
	fd = open(file_name, O_WRONLY);
	if (fd != -1) {
		fsync(fd);
		close(fd);
	}

	//同步trace文件
	strcpy(file_name, m_trace_path_setting);
	memcpy(file_name + strlen(m_trace_path_setting), "/trace.1", 8);
	file_name[strlen(m_trace_path_setting) + 8] = '\0';
	fd = open(file_name, O_WRONLY);
	if (fd != -1) {
		fsync(fd);
		close(fd);
	}
	file_name[strlen(m_trace_path_setting) + 7] = '2';
	fd = open(file_name, O_WRONLY);
	if (fd != -1) {
		fsync(fd);
		close(fd);
	}

	//同步告警文件
	strcpy(file_name, m_alarm_path_setting);
	memcpy(file_name + strlen(m_alarm_path_setting), "/alarm.1", 8);
	file_name[strlen(m_alarm_path_setting) + 8] = '\0';
	fd = open(file_name, O_WRONLY);
	if (fd != -1) {
		fsync(fd);
		close(fd);
	}
	file_name[strlen(m_alarm_path_setting) + 7] = '2';
	fd = open(file_name, O_WRONLY);
	if (fd != -1) {
		fsync(fd);
		close(fd);
	}
	pthread_mutex_unlock(&m_mutex);
}
//输出NCCCI信息
void TraceInfo::SetNCCCIInfo(NCCCICmd* cmd) {
	LogTraceInfo log_trace_info;
	switch (cmd->cmd) {
	case SEND_TRACE_TO_NCC:
		memcpy(&log_trace_info, cmd->data, sizeof(LogTraceInfo));
		PrintTrace((TraceLevel) log_trace_info.trace_level,
				log_trace_info.trace_module, log_trace_info.message);
		break;
	case SEND_LOG_TO_NCC:
		memcpy(&log_trace_info, cmd->data, sizeof(LogTraceInfo));
		PrintLog(log_trace_info.trace_level, log_trace_info.message);
		break;
	default:
		break;
	}
	return;
}

int TraceInfo::write_string_to_file_append(int num, const std::string str ){
		 ofstream fout;
		 fout.open("G01.NC",ios::app);
		 fout<<str.c_str();
		 fout<<std::endl;
		 fout.close();
	   return 0;

}
