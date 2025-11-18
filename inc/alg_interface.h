/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file: 	alg_interface.h
 * @author:	龚丽辉
 * @date：	2016-11-15
 * @brief: 	本头文件包含数控上位机算法库接口声明
 */

#ifndef ALG_INTERFACE_SM_H_
#define ALG_INTERFACE_SM_H_			// 2017.5.3 Tan Shiyong: change the name for the convenience of TestSuite

#include "data_definition.h"
#include "protection_zone_limit.h"
#include "transition_process.h"
#include "tool_compensation.h"
#include "compute_geometry_param.h"
#include "coord_transfer.h"
#include "b_spline_smooth_path.h"

#ifdef TEST_SPACE
namespace SM {
#endif
/*
 * @brief 算法接口类
 */
class AlgInterface {
public:
	AlgInterface(int channel_index, NCCSMChannelConfig* config);
	~AlgInterface();

	/*
	 * @brief 初始化
	 */
	int Init(IdentValue (*get_sys_var)(string var_name, int channel_index),
			int (*output_data)(CompileData* data, void* arg0),
			ChannelState* channel_state, ChannelRealtimeState* realtime_state,
			void* arg1);

	/*
	 * @brief 将给定的坐标值从指定的原来坐标系转换到新的坐标系中
	 * @param point 指定坐标值
	 * @param mask 轴mask
	 * @param origin_coord_id 源坐标系id
	 * @param dest_coord_id 目的坐标系id
	 * @return 无
	 */
	void InverseTransfer(double point[MAX_AXIS_NUM], uint64_t mask,
			uint8_t origin_coord_id, uint8_t dest_coord_id);

	void Reset();

	/*
	 * @重设起点
	 * @return: 0:成功；非0：错误
	 */
	int UpdateStartPoint(double* pos);

	/*
	 * @MDA下加工复位时，需要将实时的机床坐标转化为工件坐标，经历单位转换、坐标系变化和去除刀补矢量
	 * @param data:需要获得工件坐标的数据实例
	 */
	void RealtimePosInverse2WC(CompileData* data);

	/*
	 * @brief 实现坐标变换功能
	 * @param data 变换前数据包
	 * @param dest_pos 变换后终点位置
	 * @return 处理结果：0--处理成功；非0--错误码
	 */
	int Transfer(CompileData* data, Position* dest_pos);

	/*
	 * @brief 获取指定轴当前G52偏置
	 */
	double GetCurG52Diff(int index);   //gonghao20181016

	//获取版本
	static void getVersion(char* version);
	static void getBuildDate(char* date);
private:
	int m_channel_index;
	NCCSMChannelConfig* m_channel_config;
	TransitionProcess* m_transition_process;
	ToolCompensation* m_tool_compensation;
	CoordTransfer* m_coord_transfer;
	ProtectionZoneLimit* m_protection_zone_limit;
	BSplineSmoothPath* m_b_spline_smooth_path;//LKN,2017.2.10
	NurbsSmoothPath* m_nurbs_smooth_path;//zhangrui 2018.3.20
};
#ifdef TEST_SPACE
}
#endif
#endif /* ALG_INTERFACE_H_ */
