/**
 * Copyright(C) 2012 A&E. All Rights Reserved.
 * Information in this file is the intellectual property of A&E, and may
 * contains trade secrets that must be stored and viewed confidentially.
 *
 * @file protection_zone_limit.cc
 * @author 曹华
 * @date 2013-4-22
 * @brief 本源文件包含安全区域限制功能的实现逻辑。
 */
#include "protection_zone_limit.h"
#include "cuboid.h"
#include "line_path.h"
#include "arc_path.h"
#include "zone.h"
#include "path.h"

ProtectionZoneLimit::ProtectionZoneLimit(int channel_index,
		NCCSMChannelConfig* config, ChannelState* channel_state,
		ChannelRealtimeState* realtime_state) :
		m_protect_zone(NULL) {
	SetChannelIndex(channel_index, config);
	m_channel_state = channel_state;
	m_realtime_state = realtime_state;
	m_tool_compesation_flag = false;
	m_protection_zone_type = 0;
	m_protection_zone_checkpoint = 0;
	//TODO,轴精度如何确定
	m_deviation = m_channel_config->channel_axis_config[0]->axis_cmd_res;
	m_protect_zone = NULL;
	m_soft_limit_zone = NULL;
	/*从系统变量文件中读取安全区域限制功能的相关参数，这些参数改变在复位时生效*/
	ReadConfigParam();
	//从系统参数配置中获取安全区域的边界
	UpdateZoneFromConfig();
}

ProtectionZoneLimit::~ProtectionZoneLimit(){
	if(m_protect_zone != NULL) {
		delete m_protect_zone;
		m_protect_zone = NULL;
	}
	if(m_soft_limit_zone != NULL) {
		delete m_soft_limit_zone;
		m_soft_limit_zone = NULL;
	}
}

void ProtectionZoneLimit::Reset(){
	/*从系统变量文件中读取安全区域限制功能的相关参数，这些参数改变在复位时生效*/
	ReadConfigParam();
	//从系统参数配置中获取安全区域的边界
	UpdateZoneFromConfig();
	//TODO:安全区域检查算法需要修改，每个轴精度均可配
	m_deviation = m_channel_config->channel_axis_config[0]->axis_cmd_res;
}

int ProtectionZoneLimit::DoProtectionZoneLimit(CompileData* data, bool tool_compesation_finished) {
//	g_trace_info->PrintTrace(TRACE_INFO, PROTECTION_ZONE_LIMIT,
//			"-->ProtectionZoneLimit::DoProtectionZoneLimit");
	int res = ERROR_NONE;
	/*如果不是插补指令，直接返回*/
	if(data->path == NULL) {
		goto END;
	}

	//如果是B样条曲线，直接返回
	if(data->path->GetId() == B_SPLINE_ID || data->path->GetId() == BEZIER_ID || data->path->GetId() == NURBS_ID)
	{
		goto END;
	}

	/*如果刀补之前已经进行检查，且判定为超程，直接返回*/
	if(data->protect_zone.protection_zone_alarm_flag & 0x01){
		goto END;
	}


	/*如果安全区域限制功能未开启或者没有返回参考点，直接返回*/
    if (data->protect_zone.protect_zone_enable == 0
            || m_channel_state->returned_to_ref_point.IsZero()) {
		goto END;
	}

	/*刀补之后，若检查点为刀尖点直接返回*/
	if(m_protection_zone_checkpoint == 0 && tool_compesation_finished == 0) {
		goto END;
	}else if(m_protection_zone_checkpoint == 1 && tool_compesation_finished == 1) {
		/*刀补之前，若检查点为控制点直接返回*/
		goto END;
	}
	//更新安全区域的边界
	if(!data->protect_zone.default_zone_flag) {
		res = UpdateZoneFromCmd(data);
		//对未使能的几何轴进行处理，如果未使能，则将其移到安全区域的中点
		for(int i=0; i<3; i++) {
			if(m_channel_config->channel_axis_config[i]->axis_type != LINEAR_AXIS) {
				m_shift_for_disabled_axis[i] = (data->protect_zone.zone_end_pos[i] + data->protect_zone.zone_start_pos[i]) * 0.5;
			}
			else {
				m_shift_for_disabled_axis[i] = 0.0;
			}
		}
		if(res != ERROR_NONE) {
			goto END;
		}
	}
	else if (m_protect_zone == NULL) {
//		CreateErrorInfo(PROTECT_ZONE_PARAM_ERROR, ERROR_LEVEL,
//				CLEAR_BY_MCP_RESET);
		res = PROTECT_ZONE_PARAM_ERROR;
		goto END;
	}
	else {
		//对未使能的几何轴进行处理，如果未使能，则将其移到安全区域的中点
		for(int i=0; i<3; i++) {
			if(m_channel_config->channel_axis_config[i]->axis_type != LINEAR_AXIS) {
				m_shift_for_disabled_axis[i] = (m_protect_zone_bottom_left[i] + m_protect_zone_top_right[i]) * 0.5;
			}
			else {
				m_shift_for_disabled_axis[i] = 0.0;
			}
		}
	}

	//TODO：目前只支持对圆弧和直线进行检测
//	if((data->path->GetId() == ARC_ID) || (data->path->GetId() == LINE_ID)) {
		data->path->Translate(m_shift_for_disabled_axis);

		//根据配置检查路径是否在安全区域内
		if(m_protection_zone_type == 1) {
			//m_protection_zone_type=1表示区域内为安全区域，区域外为禁止区域
			//TODO:安全区域检查算法需要修改，每个轴精度均可配
			if(!m_protect_zone->IsInside(data->path, m_deviation)) {
				data->protect_zone.protection_zone_alarm_flag |= 0x01;
			}
		}
		else {
			//m_protection_zone_type=0表示区域外为安全区域，区域内为禁止区域
			//TODO:安全区域检查算法需要修改，每个轴精度均可配
			if(!m_protect_zone->IsOutside(data->path, m_deviation)) {
				data->protect_zone.protection_zone_alarm_flag |= 0x01;
			}
		}

		data->path->Translate(-m_shift_for_disabled_axis);
//	}
	END:
//	g_trace_info->PrintTrace(TRACE_INFO, PROTECTION_ZONE_LIMIT,
//			"<--ProtectionZoneLimit::DoProtectionZoneLimit");
	return res;
}

int ProtectionZoneLimit::CheckSoftLimit(CompileData *data){
//	g_trace_info->PrintTrace(TRACE_INFO, PROTECTION_ZONE_LIMIT,
//			"-->ProtectionZoneLimit::CheckSoftLimit");
	int res = ERROR_NONE;
    double negative_soft_limit[m_channel_config->axis_number];	//负向软件限位
    double positive_soft_limit[m_channel_config->axis_number];	//正向软件限位

	/*如果不是插补指令，直接返回*/
	if(data->path == NULL) {
		goto END;
	}

	//如果是B样条指令，直接返回
	if(data->path->GetId() == B_SPLINE_ID || data->path->GetId() == BEZIER_ID || data->path->GetId() == NURBS_ID){
		goto END;
	}
	if (m_soft_limit_zone == NULL) {
//		CreateErrorInfo(SOFT_LIMIT_SET_ERR, ERROR_LEVEL,
//				CLEAR_BY_MCP_RESET);
		res = SOFT_LIMIT_SET_ERR;
		goto END;
	}
	//判断当前哪个软件限位生效

	for (int index = 0; index < m_channel_config->axis_number; index++) {
		if (m_realtime_state->second_soft_limit_p_valid & (0x1 << index)) {
			positive_soft_limit[index] =
					m_channel_config->channel_axis_config[index]->positive_soft_limit2;
		} else {
			positive_soft_limit[index] =
					m_channel_config->channel_axis_config[index]->positive_soft_limit1;
		}
		if (m_realtime_state->second_soft_limit_n_valid & (0x1 << index)) {
			negative_soft_limit[index] =
					m_channel_config->channel_axis_config[index]->negative_soft_limit2;
		} else {
			negative_soft_limit[index] =
					m_channel_config->channel_axis_config[index]->negative_soft_limit1;
		}
	}
	for(int i=0; i<3; i++) {
		if((m_channel_config->channel_axis_config[i]->axis_type != LINEAR_AXIS) && (m_channel_config->channel_axis_config[i]->axis_type != ROTARY_AXIS)) {
			m_shift_for_disabled_axis[i] = (m_soft_limit_bottom_left[i] + m_soft_limit_top_right[i]) * 0.5;
		}
		else {
			m_shift_for_disabled_axis[i] = 0.0;
		}
	}
//	printf("%d,%f,%f,%f\n",data->line_no,data->path->get_end_point().x(),data->path->get_end_point().y(),data->path->get_end_point().z());
	//根据配置检查路径是否在安全区域内
	//TODO：目前只有对直线和圆弧的检测，还没有对螺旋线和螺线的检测
//	if((data->path->GetId() == ARC_ID) || (data->path->GetId() == LINE_ID)) {
		data->path->Translate(m_shift_for_disabled_axis);
		//TODO:安全区域检查算法需要修改，每个轴精度均可配
		if(!m_soft_limit_zone->IsInside(data->path, m_deviation)) {
			data->protect_zone.protection_zone_alarm_flag |= 0x02;
		}
		data->path->Translate(-m_shift_for_disabled_axis);
//	}

	//检查除了X,Y,Z轴之外的其他的轴是否软限位超限
	for (int index = 3; index < m_channel_config->axis_number; index++) {
		if (m_channel_config->channel_axis_config[index]->axis_type == LINEAR_AXIS
	|| m_channel_config->channel_axis_config[index]->axis_type == ROTARY_AXIS) {   //gonghao 旋转轴也检查软限位
			if (data->axis_mov_data.dest_pos[index]
					> positive_soft_limit[index]) {
				data->protect_zone.protection_zone_alarm_flag |= 0x02;
				goto END;
			}
			if (data->axis_mov_data.dest_pos[index]
					< negative_soft_limit[index]) {
				data->protect_zone.protection_zone_alarm_flag |= 0x02;
				goto END;
			}
		}
	}

	END:
//	g_trace_info->PrintTrace(TRACE_INFO, PROTECTION_ZONE_LIMIT,
//			"<--ProtectionZoneLimit::CheckSoftLimit");
	return res;
}

int ProtectionZoneLimit::UpdateZoneFromConfig(){
	int index;
	Vector bottom_left;
	Vector top_right;

	bool is_success;
	//删除之前的安全区域
	if(m_protect_zone != NULL) {
		delete m_protect_zone;
	}
	m_protect_zone = new Cuboid(m_channel_config->protect_zone_limit0,
			m_channel_config->protect_zone_limit1, is_success);
	if (!is_success) {
		delete m_protect_zone;
		m_protect_zone = NULL;
	}

	//更新软限位安全区域
	if(m_soft_limit_zone != NULL) {
		delete m_soft_limit_zone;
	}
	//判断当前哪个软件限位生效
	double negative_soft_limit[m_channel_config->axis_number];	//负向软件限位
	double positive_soft_limit[m_channel_config->axis_number];	//正向软件限位
	for (index = 0; index < m_channel_config->axis_number; index++) {
		if (m_realtime_state->second_soft_limit_p_valid & (0x1 << index)) {
			positive_soft_limit[index] =
					m_channel_config->channel_axis_config[index]->positive_soft_limit2;
		} else {
			positive_soft_limit[index] =
					m_channel_config->channel_axis_config[index]->positive_soft_limit1;
		}
		if (m_realtime_state->second_soft_limit_n_valid & (0x1 << index)) {
			negative_soft_limit[index] =
					m_channel_config->channel_axis_config[index]->negative_soft_limit2;
		} else {
			negative_soft_limit[index] =
					m_channel_config->channel_axis_config[index]->negative_soft_limit1;
		}
	}
    for (index = 0; index < 3; index++) {
        if (m_channel_config->channel_axis_config[index]->axis_type != INVALID_AXIS) {
            bottom_left[index] = negative_soft_limit[index];
            top_right[index] = positive_soft_limit[index];
        } else {
            bottom_left[index] = -10000.0;
            top_right[index] = 10000.0;
        }
    }
	m_soft_limit_zone = new Cuboid(bottom_left, top_right, is_success);
	if(!is_success) {
		delete m_soft_limit_zone;
		m_soft_limit_zone = NULL;
//		CreateErrorInfo(SOFT_LIMIT_SET_ERR, ERROR_LEVEL,
//				CLEAR_BY_CLEAR_BUTTON);
		return SOFT_LIMIT_SET_ERR;
	}
	return ERROR_NONE;
}

int ProtectionZoneLimit::ReadConfigParam() {
	int res = ERROR_NONE;
	m_protection_zone_type = m_channel_config->protect_zone_type;
	m_protection_zone_checkpoint = m_channel_config->protect_zone_checkpoint;
	return res;
}

int ProtectionZoneLimit::UpdateZoneFromCmd(CompileData* data) {
	bool is_success;
	//删除之前的安全区域
	if(m_protect_zone != NULL) {
		delete m_protect_zone;
	}
	m_protect_zone = new Cuboid(data->protect_zone.zone_end_pos, data->protect_zone.zone_start_pos, is_success);
	if(!is_success) {
		delete m_protect_zone;
		m_protect_zone = NULL;
//		CreateErrorInfo(PROTECT_ZONE_PARAM_ERROR, ERROR_LEVEL,
//				CLEAR_BY_MCP_RESET);
		return PROTECT_ZONE_PARAM_ERROR;
	}
	return ERROR_NONE;
}

//设置本模块的通道号
void ProtectionZoneLimit::SetChannelIndex(int channel_index, NCCSMChannelConfig* config) {
	m_channel_index = channel_index;
	m_channel_config = config;
}
