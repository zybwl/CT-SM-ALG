/**
 * Copyright(C) 2012 A&E. All Rights Reserved.
 * Information in this file is the intellectual property of A&E, and may
 * contains trade secrets that must be stored and viewed confidentially.
 *
 * @protection_zone_limit.h
 * @author 曹华
 * @date 2013-4-22
 * @brief 本头文件包含安全区域限制模块的接口定义。
 */

#ifndef PROTECTION_ZONE_LIMIT_H_
#define PROTECTION_ZONE_LIMIT_H_

#include "vector.h"
#include "data_definition.h"

namespace mathlib {
class Zone;
class Path;
}
using namespace mathlib;

class ProtectionZoneLimit {
public:
	/**
	 * @brief 构造函数
	 * @param channel_index:通道号
	 * @return 无
	 */
	ProtectionZoneLimit(int channel_index, NCCSMChannelConfig* config,
			ChannelState* channel_state, ChannelRealtimeState* realtime_state);
	/**
	 * @brief 析构函数
	 * @param 无
	 * @return 无
	 */
	~ProtectionZoneLimit();
	/**
	 * @brief 执行安全区域检查
	 * @param data G代码编译之后的数据包
	 * @param tool_compesation_finished 标示是否完成刀补
	 * @return 函数执行结果错误代码，ERROR_NONE表示执行结果正确
	 */
	int DoProtectionZoneLimit(CompileData* data,
			bool tool_compesation_finished);
	/**
	 * @brief 检查是否软限位超限
	 * @param data 坐标变换之后或刀补之后的ComipleData
	 * @return 函数执行结果错误代码，ERROR_NONE表示执行结果正确
	 */
	int CheckSoftLimit(CompileData* data);
	/**
	 * @brief 加工复位函数
	 * @param 无
	 * @return 无
	 */
	void Reset();
	/*
	 * @brief 设置本模块的通道号
	 */
	void SetChannelIndex(int channel_index, NCCSMChannelConfig* config);
private:
	/**
	 * @brief 从系统变量文件中读取ProtectiongZone的边界值
	 * @param 无
	 * @return 函数执行结果错误代码，ERROR_NONE表示执行结果正确
	 */
	int UpdateZoneFromConfig();
	/**
	 * @brief 从系统变量文件中读取安全区域限制功能的配置参数
	 * @param 无
	 * @return 函数执行结果错误代码，ERROR_NONE表示执行结果正确
	 */
	int ReadConfigParam();
	/**
	 * @brief 获取边界值
	 * @param data G代码编译之后的数据包
	 * @return 函数执行结果错误代码，ERROR_NONE表示执行结果正确
	 */
	int UpdateZoneFromCmd(CompileData* data);

	uint8_t m_channel_index;	//通道序号
	NCCSMChannelConfig* m_channel_config;	//通道配置参数指针，指向全局配置数据结构
	bool m_tool_compesation_flag;		//标记是否经过了刀补

	uint8_t m_protection_zone_type;			//指定区内或区外为保护区, 0:区内为保护区 1:区外为保护区
	uint8_t m_protection_zone_checkpoint;		//指定保护区的检查点，0: 检查点为刀尖点；1：检查点为控制点
	Zone* m_protect_zone;		//安全区域实例
	Zone* m_soft_limit_zone;	//检测软限位区域
	//检查路径在安全区域边界时的允许偏差，可以为正或为负，为正表示可以超出安全区域偏差值，检查较宽松；为负表示必须在安全区域偏差之内，检查较严格
	double m_deviation;

	//TEMP SOLUTION：如果某一个轴使能，检查安全区域时此轴不管在不在安全区域内，都不能报警。此变量用来对未使能的轴进行偏移，
	//如果其不在安全区域内，则将其移到安全区域的中点
	Vector m_shift_for_disabled_axis;

	//软限位几何轴的两个对角线的坐标
	Vector m_soft_limit_bottom_left;
	Vector m_soft_limit_top_right;

	//安全区域的两个对角线的坐标
	Vector m_protect_zone_bottom_left;
	Vector m_protect_zone_top_right;
	ChannelRealtimeState* m_realtime_state;
	ChannelState* m_channel_state;
};

#endif /* PROTECTION_ZONE_LIMIT_H_ */
