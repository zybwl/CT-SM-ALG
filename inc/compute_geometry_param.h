/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file compute_geometry.h
 * @author 龚丽辉
 * @date 2013-1-4
 * @brief 本头文件包含参数标准化模块的类声明
 * 该模块主要功能是：将编译后数据进行处理，使其所有参数的单位统一
 */

#ifndef COMPUTER_GEOMETRY_PARAMETER_H_INCLUDED
#define COMPUTER_GEOMETRY_PARAMETER_H_INCLUDED

#include "data_definition.h"
class CoordTransfer;
class CompileData;
/**
 * @brief 圆弧插补的输入类型
 */
enum CicleInterpolateType {
	INPUT_DEST_R = 1, //已知终点和半径
	INPUT_DEST_AR, //已知终点和张角
	INPUT_DEST_C, //已知终点和圆心
	INPUT_DEST_M, //已知终点和中间点
	INPUT_C_AR, //已知圆心和张角
	INPUT_SPIRAL_CONE //螺旋/圆锥
};
/**
 * @brief 参数归一化模块实现各种参数及坐标的归一化转换
 */
class ComputeGeometryParam {
public:
	/**
	 * @brief  参数归一化的构造函数
	 * @param  channel_index:通道号
	 * @return 无
	 */
	ComputeGeometryParam(int channel_index, NCCSMChannelConfig* config,
			ChannelState* channel_state, ChannelRealtimeState* realtime_state);
	/**
	 * @brief 参数归一化的析构函数
	 * @param 无
	 * @return 无
	 */
	~ComputeGeometryParam();
	/**
	 * @brief 初始化函数
	 * @param 无
	 * @return 初始化结果，0表示没有错误
	 */
	int Init();
	/**
	 * @brief 该模块的对外接口函数,对已经做单位标准化的数据，计算其几何信息
	 * @param data 输入指令数据包
	 * @return 函数执行结果错误代码，ERROR_NONE表示执行结果正确
	 */
	int ComputeGeometry(CompileData* data, double start_point_update[]);
	/**
	 * @brief  复位函数
	 * @param  data 输入指令数据包
	 * @return 无
	 */
	void Reset();
	/**
	 * @brief  更新起点位置
	 * @param  pos 输入指令数据包
	 * @return 函数执行结果错误代码，ERROR_NONE表示执行结果正确
	 */
	int UpdateStartPoint(double* pos);
	/*
	 * @brief 设置本模块的通道号
	 */
	void SetChannelIndex(int channel_index, NCCSMChannelConfig* config);
private:
	//路径的起点坐标，机床坐标系
	double* m_start_point;
    uint8_t m_channel_index;	//通道序号
    NCCSMChannelConfig* m_channel_config;//通道配置参数指针，指向全局配置数据结构
    uint8_t m_spindle_index;
    ChannelRealtimeState* m_realtime_state;
    ChannelState* m_channel_state;
};
#endif // COMPUTER_GEOMETRY_PARAMETER_H_INCLUDED
