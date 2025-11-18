/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file: 	alg_interface.cpp
 * @author:	龚丽辉
 * @date：	2016-11-15
 * @brief: 	本头文件包含数控上位机算法库接口定义
 */

#include "alg_interface.h"
#ifdef TEST_SPACE
using namespace SM;
#endif
//算法接口类
AlgInterface::AlgInterface(int channel_index, NCCSMChannelConfig* config) {
	m_channel_index = channel_index;
	m_channel_config = config;
    m_transition_process = NULL;
    m_tool_compensation = NULL;
    m_coord_transfer = NULL;
    m_protection_zone_limit = NULL;
    m_b_spline_smooth_path = NULL;//LKN,2017.2.10
    m_nurbs_smooth_path = NULL;//zhangrui 2018.3.20
}

AlgInterface::~AlgInterface() {
    if (m_transition_process) {
        delete m_transition_process;
        m_transition_process = NULL;
    }
    if (m_tool_compensation) {
        delete m_tool_compensation;
        m_tool_compensation = NULL;
    }
    if (m_coord_transfer) {
        delete m_coord_transfer;
        m_coord_transfer = NULL;
    }
    if (m_protection_zone_limit) {
        delete m_protection_zone_limit;
        m_protection_zone_limit = NULL;
    }
    if (m_b_spline_smooth_path) {
        delete m_b_spline_smooth_path;
        m_b_spline_smooth_path = NULL;
    }
    if (m_nurbs_smooth_path) {
            delete m_nurbs_smooth_path;
            m_nurbs_smooth_path = NULL;
    }
}

//初始化
int AlgInterface::Init(
		IdentValue (*get_sys_var)(string var_name, int channel_index),
		int (*output_data)(CompileData* data, void* arg0), ChannelState* channel_state,
		ChannelRealtimeState* realtime_state, void* arg1) {
	int res = ERROR_NONE;

	m_protection_zone_limit = new ProtectionZoneLimit(m_channel_index,
			m_channel_config, channel_state, realtime_state);
	if (m_protection_zone_limit == NULL) {
		return NC_INIT_ERR;
	}

	m_transition_process = new TransitionProcess(get_sys_var, m_channel_index,
			m_channel_config, channel_state, realtime_state, m_protection_zone_limit, output_data, arg1);
	if (m_transition_process == NULL) {
		return NC_INIT_ERR;
	}
	m_transition_process->Init();
	//zhangrui，2018.03.20
	//初始化平滑插补模块
	m_nurbs_smooth_path = new NurbsSmoothPath(m_channel_index,
			m_transition_process,m_channel_config,m_protection_zone_limit);
	if(m_nurbs_smooth_path == NULL){
		return NC_INIT_ERR;
	}
	m_nurbs_smooth_path->Init();

	//LKN，2017.02.10
	//初始化平滑插补模块
	m_b_spline_smooth_path = new BSplineSmoothPath(m_channel_index,m_nurbs_smooth_path,
			m_transition_process,m_channel_config,m_protection_zone_limit);
	if(m_b_spline_smooth_path == NULL){
		return NC_INIT_ERR;
	}
	m_b_spline_smooth_path->Init();

	//LKN,2017.02.13
	//将平滑插补模块放在刀具补偿和圆弧过度中间
	m_tool_compensation = new ToolCompensation(m_protection_zone_limit,
			m_b_spline_smooth_path, m_channel_index, m_channel_config,
			channel_state, realtime_state);
	if (m_tool_compensation == NULL) {
		return NC_INIT_ERR;
	}

//	m_tool_compensation = new ToolCompensation(m_protection_zone_limit,
//			m_circle_transition, m_channel_index, m_channel_config,
//			channel_state, realtime_state);
//	if (m_tool_compensation == NULL) {
//		return NC_INIT_ERR;
//	}

	m_coord_transfer = new CoordTransfer(m_tool_compensation, m_channel_index,
			m_channel_config, channel_state, realtime_state, get_sys_var);
	if (m_coord_transfer == NULL) {
		return NC_INIT_ERR;
	}
	res = m_coord_transfer->Init();
	if(res != ERROR_NONE) {
		return NC_INIT_ERR;
	}

	return res;
}

//将给定的坐标值从指定的原来坐标系转换到新的坐标系中
void AlgInterface::InverseTransfer(double point[MAX_AXIS_NUM], uint64_t mask,
		uint8_t origin_coord_id, uint8_t dest_coord_id) {
	m_coord_transfer->InverseTransfer(point, mask, origin_coord_id, dest_coord_id);
}

void AlgInterface::Reset() {
	m_coord_transfer->Reset();
}

//重设起点
int AlgInterface::UpdateStartPoint(double* pos) {
	return m_coord_transfer->UpdateStartPoint(pos);
}

//MDA下加工复位时，需要将实时的机床坐标转化为工件坐标，经历单位转换、坐标系变化和去除刀补矢量
void AlgInterface::RealtimePosInverse2WC(CompileData* data) {
	m_coord_transfer->RealtimePosInverse2WC(data);
}

//
double AlgInterface::GetCurG52Diff(int index){
	return m_coord_transfer->GetCurG52Diff(index);
}

//实现坐标变换功能
int AlgInterface::Transfer(CompileData* data, Position* dest_pos) {
	int res = ERROR_NONE;
	res = m_coord_transfer->Transfer(data, dest_pos);
	return res;
}

//获取版本
void AlgInterface::getVersion(char* version){
	strcpy(version, "1.0.1");
	return;
}
void AlgInterface::getBuildDate(char* date){
	sprintf(date, "%s %s", __DATE__, __TIME__);
}
