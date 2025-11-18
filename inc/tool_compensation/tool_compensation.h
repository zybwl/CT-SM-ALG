/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file tool_compensation.h
 * @author 陈晓颖
 * @date 2013-1-4
 * @brief 本源文件包含刀补模块声明。
 *
 */

#ifndef AE8000_INCLUDE_TOOLCOMPENSATION_H_
#define AE8000_INCLUDE_TOOLCOMPENSATION_H_

#include "tool_comp_common.h"
#include "joint.h"
#include "data_definition.h"
//#include "circle_transition.h"
#include "b_spline_smooth_path.h"//LKN,2017.02.13
#include "transition_process.h"
#include "protection_zone_limit.h"
#include "circular_buffer.h"
#include "interference_detection.h"
class RadiusCompensation;
//class ProtectionZoneLimit;
//class CircleTransition;

/**
 * @brief 刀具补偿类。接收并处理上一个模块传送数据，将刀补数据传递给刀具补偿算法类。
 */
class ToolCompensation {
public:
	/**
	 * @brief 刀具补偿类构造函数
	 * @param channel_index: 通道号
	 * @return 无
	 */
	ToolCompensation(ProtectionZoneLimit* protection_zone_limit,
			BSplineSmoothPath* b_spline_smooth_path, int channel_index,
			NCCSMChannelConfig* config, ChannelState* channel_state,
			ChannelRealtimeState* realtime_state);
	//LKN,2017.02.13
//	ToolCompensation(ProtectionZoneLimit* protection_zone_limit,
//			CircleTransition* circle_transition, int channel_index,
//			NCCSMChannelConfig* config, ChannelState* channel_state,
//			ChannelRealtimeState* realtime_state);

	/**
	 * @brief 刀具补偿类析构函数
	 * @param 无
	 * @return 无
	 */
	~ToolCompensation();
	/**
	 * @brief 刀具补偿复位，用来重置刀具状态，数据等
	 * @param 无
	 * @return 无
	 */
	void Reset();
	/**
	 * @brief 刀补模块入口，根据指令数据进行刀具补偿
	 * @param CompileData* data：刀具补偿数据指令包
	 * @return 处理结果错误代码
	 */
	ErrorType ToolCompensate(CompileData* data, double start_point_update[]);

	/*
	 * @brief 设置本模块的通道号
	 */
	void SetChannelIndex(int channel_index, NCCSMChannelConfig* config);

	/*
	 * @brief 设置加工复位阶段
	 */
	void SetRestartPhase(uint8_t phase);
private:
	/**
	 * @brief 初始化函数
	 * @param 无
	 * @return 无
	 */
	void InitStat();
	/**
	 * @brief 在没有半径补偿状态时的处理
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return 处理结果错误代码
	 */
	ErrorType ProcessNoRadiusComp(CompileData* data, double start_point_update[]);
	/**
	 * @brief 在等待刀补路径的第三个数据时的处理
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return 处理结果错误代码
	 */
	ErrorType ProcessWaitForThirdData(CompileData* data, double start_point_update[]);
	/**
	 * @brief 正在进行刀具半径补偿状态时的处理
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return 处理结果错误代码
	 */
	ErrorType ProcessCompensating(CompileData* data, double start_point_update[]);
	/**
	 * @brief 处理刀补相关的指令
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return 处理结果错误代码
	 */
	inline ErrorType ProcessCmd(CompileData* data);
	/**
	 * @brief 处理指令中的H代码
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return 处理结果错误代码
	 */
	ErrorType ProcessHCmd(CompileData* data);
	/**
	 * @brief 处理指令中的长度补偿指令（G49/G43/G44）
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return 处理结果错误代码
	 */
	ErrorType ProcessLCmd(CompileData* data);
	/**
	 * @brief 对长度进行补偿
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return 处理结果错误代码
	 */
	ErrorType CompensateLength(CompileData* data, double start_point_update[]);
	/**
	 * @brief 处理指令中的D代码
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return 处理结果错误代码
	 */
	ErrorType ProcessDCmd(CompileData* data);
	/**
	 * @brief 处理指令中的半径补偿指令(G40/G41/G42)
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return 处理结果错误代码
	 */
	ErrorType ProcessRCmd(CompileData* data);
	/**
	 * @brief 处理指令中的T代码
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return 处理结果错误代码
	 */
	void ProcessTCmd(CompileData* data);
	/**
	 * @brief 处理指令中的M代码
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return 无
	 */
	void ProcessMCmd(CompileData* data);
	/**
	 * @brief 判断数据包是否在刀补平面内有位移的数据
	 * @param CompileData* data：包含刀具指令的数据包
	 * @return true表示在刀补平面内有位移；false表示在刀补平面内没有位移
	 */
	bool HasMovInRSurface(CompileData* data);
	/**
	 * @brief 将刀补后的路径发送到下个模块
	 * @param 无
	 * @return 处理结果错误代码
	 */
	ErrorType SendToolPathData(CompileData* data, bool is_copy_data=true, bool is_canceled_compensation=false);
	/**
	 * @brief 将刀补后的路径中非移动数据发送到下个模块
	 * @param 无
	 * @return 处理结果错误代码
	 */
	ErrorType SendNonMoveData(const Vector& trans_vector, uint32_t compile_index_limit);
	/**
	 * @brief 刀具半径补偿失败时，将刀具补偿的第二个数据和第三个数据以及中间的非移动数据发送至下一个模块
	 * @param CompileData* data：最后一个指令数据
	 * @return 无
	 */
	void SendDataWhenFail(CompileData* data);

	/**
	 * @brief：刀具半径补偿状态
	 */
	enum RadiusStat {
		NO_RADIUS_COMP = 0,			//没有刀补状态
		WAIT_FOR_SECOND_DATA = 1,	//刀补建立前的状态，指收到G41/G42指令，没有收到下一个移动数据指令之前的状态
		WAIT_FOR_THIRD_DATA = 2,	//刀补建立状态，指收到G41/G42指令之后，又收到下一个移动数据指令时的状态
		COMPENSATING = 3,			//刀补正在运行
		CANCELING = 4				//刀补取消
	};

	//长度补偿的最大轴个数
	const static int kMaxLCompAxisNum = 3;

    uint8_t m_channel_index;	//通道序号
    NCCSMChannelConfig* m_channel_config;//通道配置参数指针，指向全局配置数据结构
	uint32_t m_next_T;	//下一个预选刀具号，在预选刀时将此刀具号存下，M06生效时换刀
	uint32_t m_cur_T;	//当前刀具号
	uint32_t m_H;		//H代码，选择刀具长度偏置号
	uint32_t m_D;		//D代码，选择刀具半径偏置号
	int m_length_cmd;	//刀具半径补偿指令值：G43/G44/G49
	int m_radius_cmd;	//刀具半径补偿指令值：G41/G42/G40
	//表示半径补偿的状态，建立，进行，取消，或者无半径补偿状态
	int m_radius_stat;
	//表示长度补偿的补偿量或者方向发生变化
	bool m_is_l_comp_changed;
	//表示是否有刀具半径补偿的半径或者方向发生变化
	bool m_is_r_comp_changed;
	//表示是否有刀具半径补偿的方向发生变化
	bool m_is_r_direc_changed;
	//表示上一段是否有刀具半径补偿的半径或者方向发生变化
	bool m_is_prev_r_comp_changed;
	//表示每个补偿轴的刀具长度补偿状态
	int m_l_comp_apply_status[kMaxLCompAxisNum];

	//长度补偿量
	double m_comp_length[kMaxLCompAxisNum];
	double m_h_code_length;			//根据H代码获取的刀具长度
	bool m_l_comp_mask[kMaxLCompAxisNum];
	int m_l_comp_axis_index;		//刀具长度补偿G43/G44指令行中指定的补偿轴
	Vector m_l_comp_vector;
	double m_tool_radius;			//当前加工段刀具补偿
	double m_prev_tool_radius;		//前一加工段刀具补偿半径
	Vector m_normal;		//刀具半径补偿平面的法向量

	//在刀具半径补偿开启时允许的非加工指令
	CompileData** m_non_move_data;	//添加刀补缓冲区后此变量不再需要 dyb 2017.11.08
	//在刀具半径补偿时需要两条路径进行加工，刀补中保存第一条路径
	CompileData* m_second_path_data;
	//在刀补之后得到的转接路径需要包装成CompileData发送至下个模块，此数据用于生成CompileData
	CompileData* m_tool_path_data;
	//C类型刀具半径补偿时记录第一个点的数据包，C类型的起刀路径应该视为第一个点刀补后的位置，而不是第二个点之后的刀补位置
	CompileData* m_establish_data1;
	int m_sent_non_mov_data_index; //已发送的非移动数据的index
	int m_non_mov_data_index;	//非移动数据的index，其值的大小表示当前处理的第几个非移动数据 (并不能表示刀补缓冲区中第几个数据)
	Path** m_tool_pathes;		//刀补后的刀具路径
	int m_tool_path_num;		//刀补后的刀具路径的数量

	bool m_is_last_l_compensated;	//上一行数据有刀具长度补偿
	//刀具半径补偿实例
	RadiusCompensation* m_radius_comp;

	ProtectionZoneLimit* m_protection_zone_limit;	//安全检测区域模块
//	CircleTransition* m_circle_transition;	//圆弧过渡模块
	//LKN,2017.02.13
	BSplineSmoothPath* m_b_spline_smooth_path;	//平滑插补模块
	int G00_line_flag; //两段G00之间强制加入线性半径补偿。0：非两段G00，不加入补偿；1：两段G00 如果有圆弧的半径补偿，强制转换为直线  2017.7.6张瑞

	CircularBuffer<CompileData>* m_interference_buffer;	//刀补多段干涉检测循环缓冲区(包括非移动),只缓存G41/G42--G40区间的路径 2017.10.16 dyb
	int m_max_buf_size;
	LinePath** m_joint_vector;	//刀补后交点矢量
	int m_joint_vector_num;	//刀补后交点矢量的数量
	int m_sent_num;	//单次调用SendToolPathData时发送的缓冲区段数
	InterferenceDetection* m_interference_detection;//干涉判断模块

	Vector m_cur_end_point;

	double m_max_G00_speed;
	ChannelState* m_channel_state;
	ChannelRealtimeState* m_realtime_state;
};

#endif //AE8100_INCLUDE_TOOLCOMPENSATION_H_
