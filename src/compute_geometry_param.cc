/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file parameter_normalization.cc
 * @author 龚丽辉
 * @date 2012-4-24
 * @brief 用户输入数据的标准化，以便于其他模块使用这些数据
 */

#include "compute_geometry_param.h"
#include "math_common.h"
#include "data_definition.h"

ComputeGeometryParam::ComputeGeometryParam(int channel_index, NCCSMChannelConfig* config,
		ChannelState* channel_state, ChannelRealtimeState* realtime_state) {
//	g_trace_info->PrintTrace(TRACE_INFO, COMPUTE_GEOMETRY,
//			"-->ParameterNormalization::ParameterNormalization");
	SetChannelIndex(channel_index, config);
	m_channel_state = channel_state;
	m_realtime_state = realtime_state;
//	g_trace_info->PrintTrace(TRACE_INFO, COMPUTE_GEOMETRY,
//			"<--ParameterNormalization::ParameterNormalization");
}
ComputeGeometryParam::~ComputeGeometryParam() {
//	g_trace_info->PrintTrace(TRACE_INFO, COMPUTE_GEOMETRY,
//			"-->ParameterNormalization::~ParameterNormalization");
	if(m_start_point != NULL) {
		delete[] m_start_point;
		m_start_point = NULL;
	}
//	g_trace_info->PrintTrace(TRACE_INFO, COMPUTE_GEOMETRY,
//			"<--ParameterNormalization::~ParameterNormalization");
}
//初始化函数
int ComputeGeometryParam::Init() {
    m_start_point = new double[m_channel_config->axis_number];
    if (m_start_point == NULL) {
        return NC_INIT_ERR;
    }
    for (int i = 0; i < m_channel_config->axis_number; i++) {
        m_start_point[i] =
                m_channel_config->channel_axis_config[i]->axis_home_pos[0];
    }
    m_spindle_index = m_channel_config->axis_number - 1;
    return ERROR_NONE;
}
//该模块的对外接口函数,对已经做单位标准化的数据，计算其几何信息
int ComputeGeometryParam::ComputeGeometry(CompileData* data, double start_point_update[]) {
	int res = ERROR_NONE;
	int index = 0;
	//首先更新起点位置
    for(int i=0; i<m_channel_config->axis_number; i++) {
    	m_start_point[i] += start_point_update[i];
    }
	if (data->interpolation_flag != 0) {
		//圆弧的圆心不管是在绝对指令还是增量指令的情况下，都为增量模式，需要加上起点位置
		if (data->interpolation_type == G02 || data->interpolation_type == G03
				|| data->interpolation_type == G02_4) {
			//如果圆心值已经给出
			if ((data->extra_mov_data.mask & 0x07) != 0) {
				data->extra_mov_data.extra_data[EX_I] += m_start_point[0];
				data->extra_mov_data.extra_data[EX_J] += m_start_point[1];
				data->extra_mov_data.extra_data[EX_K] += m_start_point[2];
			}
		}
		//生成轨迹路径
		Vector start_point(m_start_point);
		res = data->GeneratePath(start_point);
		if (res != ERROR_NONE) {
			goto END;
		}
	}
	//2016.1.14,GLH,只有set_change_tool_pos为1，而interpolation_flag不为1时只需要保存起点位置，不需要生成path等动作
	if (data->interpolation_flag != 0 || data->set_change_tool_pos) {
		//保存当前的终点坐标，作为下一个程序段的起点
		for (index = 0; index < m_channel_config->axis_number; index++) {
			m_start_point[index] = data->axis_mov_data.dest_pos[index];
		}
	}
	END:
	return res;
}
//复位函数
void ComputeGeometryParam::Reset() {
	for (int index = 0; index < m_channel_config->axis_number - 1; index++) {
		if (m_channel_state->is_simulating) {
			m_start_point[index] = m_realtime_state->simulate_pos.pos[index]
					/ 1000.0;
		} else {
			m_start_point[index] = m_realtime_state->cur_pos.pos[index] / 1000.0;
		}
	}
	m_start_point[m_spindle_index] = 0.0;
}

/**
 * @brief  更新startpoint
 * @param  无
 * @return 无
 */
int ComputeGeometryParam::UpdateStartPoint(double* pos) {
    //保存当前的终点坐标，作为下一个程序段的起点
    for (int index = 0; index < m_channel_config->axis_number; index++) {
        m_start_point[index] = pos[index];
    }
    return 0;
}

//设置本模块的通道号
void ComputeGeometryParam::SetChannelIndex(int channel_index, NCCSMChannelConfig* config) {
	m_channel_index = channel_index;
	m_channel_config = config;
}
