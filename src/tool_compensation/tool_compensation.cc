/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 *@file tool_compensation.cc
 *@author 陈晓颖
 *@date 2013-3-6
 *@brief 本文件包含刀补模块的类定义，该模块主要用来进行刀具补偿。
 *属于通道控制模块的子模块。
 */
#include "tool_compensation.h"
#include "radius_compensation.h"
#include "path.h"
#include "arc_path.h"
#include "helix_path.h"
#include "math_common.h"
#include "data_definition.h"

ToolCompensation::ToolCompensation(ProtectionZoneLimit* protection_zone_limit,
//		CircleTransition* circle_transition, int channel_index,
		//LKN,2017.02.13
		BSplineSmoothPath* b_spline_smooth_path, int channel_index,
		NCCSMChannelConfig* config, ChannelState* channel_state,
		ChannelRealtimeState* realtime_state) {
//	m_circle_transition = circle_transition;
	//LKN,2017.02.13
	m_b_spline_smooth_path = b_spline_smooth_path;
	m_protection_zone_limit = protection_zone_limit;
	m_realtime_state = realtime_state;
	m_channel_state = channel_state;
	m_radius_comp = new RadiusCompensation();
	SetChannelIndex(channel_index, config);
	//m_non_move_data = new CompileData*[m_channel_config->max_prog_num];
	//初始化m_non_move_data
//	for (int i = 0; i < m_channel_config->max_prog_num; i++) {
//		m_non_move_data[i] = new CompileData();
//	}
	//m_second_path_data = new CompileData();
	m_tool_path_data = new CompileData();
	m_establish_data1 = new CompileData();

	m_max_buf_size = 8;
	m_interference_buffer = new CircularBuffer<CompileData>(m_max_buf_size);//初始化缓冲区
	m_interference_detection = new InterferenceDetection();

	m_tool_pathes = NULL;
	//初始化刀补状态
	InitStat();
	double axis_speed;

	//peitingbin 2017.04.14 CNCC-544 轴最大速度在使用前应将单位转化为 mm/min
	m_max_G00_speed = m_channel_config->channel_axis_config[0]->max_axis_speed * 60.0 * 1000.0;//单位转化为 mm/min
	int index = 1;
	for (; index < 3; index++) {
		axis_speed =
				m_channel_config->channel_axis_config[index]->max_axis_speed * 60.0 * 1000.0;//单位转化为 mm/min
	//peitingbin 2017.04.14
		if (axis_speed < m_max_G00_speed) {
			m_max_G00_speed = axis_speed;
		}
	}
}

ToolCompensation::~ToolCompensation() {
	if(m_radius_comp != NULL) {
		delete m_radius_comp;
		m_radius_comp = NULL;
	}
	//删除m_non_move_data
//	if(m_non_move_data != NULL) {
//		for(int i=0; i<m_channel_config->max_prog_num; i++) {
//			if(m_non_move_data[i] != NULL) {
//				delete m_non_move_data[i];
//				m_non_move_data[i] = NULL;
//			}
//		}
//		delete[] m_non_move_data;
//		m_non_move_data = NULL;
//	}

//	if(m_second_path_data != NULL) {
//		delete m_second_path_data;
//		m_second_path_data = NULL;
//	}
	if(m_tool_path_data != NULL) {
		delete m_tool_path_data;
		m_tool_path_data = NULL;
	}
	if(m_establish_data1 != NULL) {
		delete m_establish_data1;
		m_establish_data1 = NULL;
	}
	for(int i=0; i<m_tool_path_num; i++) {
		if(m_tool_pathes != NULL) {
			delete m_tool_pathes[i];
			m_tool_pathes[i] = NULL;
		}
	}

	if (m_interference_detection != NULL) {
		delete m_interference_detection;
		m_interference_detection = NULL;
	}

	for (int i = 0; i < m_interference_buffer->BufLen(); i++) {
		CompileData* compile_data = m_interference_buffer->ReadDataPtr(i);
		if (compile_data->path != NULL) {
			delete compile_data->path;
			compile_data->path = NULL;
		}
		for (int j = 0; j < 4; j++) {
			if (compile_data->tool_pathes[j] != NULL) {
				delete compile_data->tool_pathes[j];
				compile_data->tool_pathes[j] = NULL;
			}
			if (compile_data->joint_vector[j] != NULL) {
				delete compile_data->joint_vector[j];
				compile_data->joint_vector[j] = NULL;
			}
		}
		if(compile_data->establish_data1 != NULL) {
			delete compile_data->establish_data1;
			compile_data->establish_data1 = NULL;
		}
	}
}
//刀具补偿复位，用来重置刀具状态，数据等
void ToolCompensation::Reset() {
	InitStat();
	double axis_speed;

	//peitingbin 2017.04.14 CNCC-544 轴最大速度在使用前应将单位转化为 mm/min
	m_max_G00_speed = m_channel_config->channel_axis_config[0]->max_axis_speed * 60.0 * 1000.0;//单位转化为 mm/min
	int index = 1;
	for (; index < 3; index++) {
		axis_speed =
				m_channel_config->channel_axis_config[index]->max_axis_speed * 60.0 * 1000.0;//单位转化为 mm/min
	//peitingbin 2017.04.14
		if (axis_speed < m_max_G00_speed) {
			m_max_G00_speed = axis_speed;
		}
	}

	//更新D补偿和H补偿号所对应的补偿值
	if(m_H != 0) {
		int H_code = m_H;
		//H代码为99表示使用刀具默认的H代码(如果刀具默认Ｈ补偿号不为０)
		if (H_code == 99 && m_channel_config->tool_magazine.tool[m_cur_T - 1].h_code != 0) {
			H_code = m_channel_config->tool_magazine.tool[m_cur_T - 1].h_code;
		}
		//H代码不为零，更新刀具长度补偿参数
		m_h_code_length =
				m_channel_config->tool_magazine.geometry_compensation[H_code - 1]
						+ m_channel_config->tool_magazine.geometry_wear[H_code
								- 1];
		if (m_l_comp_axis_index != -1) {
			m_comp_length[m_l_comp_axis_index] = m_h_code_length;
		}
	}

	if (m_D != 0) {
		int D_code = m_D;
		//如果D代码是99，则从刀具列表中获取T刀号对应的D代码(如果刀具默认Ｄ补偿号不为０)
		if (D_code == 99 && m_channel_config->tool_magazine.tool[m_cur_T - 1].d_code != 0) {
			D_code = m_channel_config->tool_magazine.tool[m_cur_T - 1].d_code;
		}
		//更新刀具半径
		m_tool_radius =
				m_channel_config->tool_magazine.radius_compensation[D_code - 1]
						+ m_channel_config->tool_magazine.radius_wear[D_code - 1];
	}

//	m_circle_transition->Reset();
	//LKN,2017.02.13
	m_b_spline_smooth_path->Reset();

	m_protection_zone_limit->Reset();
}
//刀补模块入口，根据指令数据进行刀具补偿
ErrorType ToolCompensation::ToolCompensate(CompileData* data, double start_point_update[]) {
	ErrorType res = (ErrorType)ERROR_NONE;

	//写入刀补缓冲区,后续操作全在m_write_data上进行 dyb 2017.10.18
	if(m_interference_buffer->EmptyBufLen()<=0) {//缓冲区已满，报警
		return NO_MOVE_DATA_EXCEED_ERROR;
	}
	m_interference_buffer->WriteData(data,1);
	int len = m_interference_buffer->BufLen();
	CompileData* m_write_data = m_interference_buffer->ReadDataPtr(len-1);//
	for(int i=0; i<4; i++) {//初始化
		m_write_data->tool_pathes[i] = NULL;
		m_write_data->joint_vector[i] = NULL;
	}
	m_write_data->establish_data1 = NULL;

	//首先进行安全区域检测
	res = (ErrorType)m_protection_zone_limit->DoProtectionZoneLimit(m_write_data, false);//data-->m_write_data
	if(res != ERROR_NONE) {
		return res;
	}

	//刀补之前将终点数据存下，以便进行刀具补偿矢量的运算
	for (int i = 0; i < 3; i++) {
		m_write_data->init_dest_pos[i] = m_write_data->axis_mov_data.dest_pos[i];//data-->m_write_data
	}

	switch(m_radius_stat) {
	case NO_RADIUS_COMP:
	case WAIT_FOR_SECOND_DATA: {
		res = ProcessNoRadiusComp(m_write_data, start_point_update);//data-->m_write_data
		if (res != ERROR_NONE) {
			return res;
		}
	}
		break;
	case COMPENSATING: {
		//如果有刀具半径补偿，则刀具补偿标志位为真
		m_write_data->tool_compensation_info.has_tool_compensated = true;//data-->m_write_data
		res = ProcessCompensating(m_write_data, start_point_update);
		if (res != ERROR_NONE) {
			return res;
		}
	}
		break;
	case WAIT_FOR_THIRD_DATA: {
		//如果有刀具半径补偿，则刀具补偿标志位为真
		m_write_data->tool_compensation_info.has_tool_compensated = true;//data-->m_write_data
		res = ProcessWaitForThirdData(m_write_data, start_point_update);
		if (res != ERROR_NONE) {
			return res;
		}
	}
	break;
	default:
		break;
	}
	if(res != ERROR_NONE) {
		goto END;
	}
END:
	return res;
}
///初始化函数
void ToolCompensation::InitStat() {
	m_next_T = m_realtime_state->tool_no;
	//复位时重新获取当前刀具号
	m_cur_T = m_realtime_state->tool_no;
	m_length_cmd = G49;
	m_radius_cmd = G40;
	m_radius_stat = NO_RADIUS_COMP;
	m_is_l_comp_changed = false;
	m_is_r_comp_changed = false;
	m_is_r_direc_changed = false;
	m_is_prev_r_comp_changed = false;
	m_H = 0;
	m_D = 0;
	m_tool_radius = 0.0;
	m_prev_tool_radius = 0.0;

	for(uint16_t i=0; i<kMaxLCompAxisNum; i++) {
		m_l_comp_mask[i] = false;
		m_comp_length[i] = 0.0;
		m_l_comp_vector[i] = 0.0;
		m_l_comp_apply_status[i] = L_COMP_NOT_ENABLED;
	}
	//长度补偿轴等于-1表示没有指定长度补偿轴
	m_l_comp_axis_index = -1;

	m_sent_non_mov_data_index = 0;
	m_non_mov_data_index = 0;
	m_tool_path_num = 0;
	m_is_last_l_compensated = false;
	G00_line_flag = 0;   //2017.7.6 张瑞 初始化两段G00标志位
	m_interference_buffer->ClearBuf();//清空缓冲区
}
//在没有半径补偿状态时的处理
ErrorType ToolCompensation::ProcessNoRadiusComp(CompileData* data, double start_point_update[]) {
	//处理刀补相关的指令
	ErrorType res = ProcessCmd(data);
	if(res != ERROR_NONE) {
		if(data->path != NULL) {
			delete data->path;
			data->path = NULL;
		}
		return res;
	}

	//判断是否有刀具长度补偿，如果有，则进行刀具长度补偿
	res = CompensateLength(data, start_point_update);
	if(res != ERROR_NONE) {
		return res;
	}

	//判断开启刀具半径补偿的必要条件
	if((m_cur_T != 0) && (m_D != 0) && (m_radius_cmd != G40) && fabs(m_tool_radius) > ZERO) {
		//判断在刀具半径补偿打开时是否在机床坐标系下，如果在机床坐标系下，则需要报错
		if(data->coord_info.coord_id == MACHINE_COORD) {
//			g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：在机床坐标系下不能使用刀具半径补偿！", data->sub_line_no);
//			CreateErrorInfo(R_COMP_ERR_UNDER_MACHINE_COORD, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
			return R_COMP_ERR_UNDER_MACHINE_COORD;
		}

		//lizhe2017.1.12:判断是否有刀补平面内的移动，之前的代码如果是垂直于刀补
		//平面的移动则没有处理CNCC-506
		if(HasMovInRSurface(data)) {
//		if((data->interpolation_flag != 0) && (data->path != NULL)) {
//			//判断是否在刀具补偿平面内有位移
//			if((data->path->GetRange() > ZERO) && (!(m_normal.cross(data->path->get_start_tangent()).is_zero()))) {
				//建立刀具半径补偿时如果不是G01或者G00指令，则报警
				if((fabs(m_tool_radius) > ZERO) && (data->interpolation_type != G01) && (data->interpolation_type != G00)) {
//					g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：建立或取消刀具半径补偿指令错误！", data->sub_line_no);
//					CreateErrorInfo(CHANGE_R_COMP_STAT_CMD_ERROR, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
					return CHANGE_R_COMP_STAT_CMD_ERROR;
				}
				//还没有建立刀具半径补偿时第二个数据带来的半径补偿变化不予处理
				m_is_r_comp_changed = false;
				data->tool_compensation_info.has_tool_compensated = true;
				//如果刀具半径补偿已经开启，并且当前数据中含有移动指令，将当前数据作为刀补的第二个数据保存
				//memcpy(m_second_path_data, data, sizeof(CompileData));
				m_second_path_data = data;
				//等待第三个刀补数据
				m_radius_stat = WAIT_FOR_THIRD_DATA;
				//2016.3.22,GLH
				if (m_channel_config->tool_radius_establish_type
						== RADIUS_ESTABLISH_C) {
					//memcpy(m_establish_data1, data, sizeof(CompileData));
					data->establish_data1 = new CompileData();
					memcpy(data->establish_data1, data, sizeof(CompileData));
				}
				return (ErrorType)ERROR_NONE;
//			}
		}
		else if(m_non_mov_data_index < m_channel_config->max_prog_num) {
			//cout<<"####copy non move data:"<<data->line_no<<"complex:"<<(int)data->has_fixed_cycle_cmd<<endl;
			if(data->has_fixed_cycle_cmd == 1) {
			//		g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "QQQ%d行：在机床坐标系下不能使用刀具半径补偿！", data->sub_line_no);
			//		CreateErrorInfo(R_COMP_ERR_UNDER_MACHINE_COORD, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
					//cout<<"~~~~~~process non move data error"<<endl;
					return R_COMP_ERR_UNDER_FIXED_CYCLE;
				}
			//2016.06.07, HMC，解决TR CNCB-209  数据不能作为路径的第二点，将数据放在非移动数据中
			//memcpy(m_non_move_data[m_non_mov_data_index++], data, sizeof(CompileData));
			data->is_non_move = true;
			m_non_mov_data_index++;
			//理论上，进入这个分支时，缓冲区还未被写满，因为max_prog_num比缓冲区小
		}
		else {
			//将之前收到的数据发送至下一个模块
			SendDataWhenFail(data);
//			g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：刀具半径补偿非移动数据超限！", data->sub_line_no);
//			CreateErrorInfo(NO_MOVE_DATA_EXCEED_ERROR, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
			return NO_MOVE_DATA_EXCEED_ERROR;
		}
		m_radius_stat = WAIT_FOR_SECOND_DATA;
		//2016.3.22,GLH
		if (m_channel_config->tool_radius_establish_type == RADIUS_ESTABLISH_C) {
			//memcpy(m_establish_data1, data, sizeof(CompileData));
			data->establish_data1 = new CompileData();
			memcpy(data->establish_data1, data, sizeof(CompileData));
		}
		return res;
	}
	else {
		//刀具半径补偿没有开启
		m_radius_stat = NO_RADIUS_COMP;
	}
	if(m_channel_config->tool_radius_establish_type == RADIUS_ESTABLISH_C) {
		//memcpy(m_establish_data1, data, sizeof(CompileData));
		data->establish_data1 = new CompileData();
		memcpy(data->establish_data1, data, sizeof(CompileData));
	}
	//将数据发送至下个模块
//	res = (ErrorType)m_circle_transition->Process(data);
	//LKN,2017.02.13
	res = (ErrorType)m_b_spline_smooth_path->Process(data);
	//此时刀补并未开启，需要将缓冲区清空 理论上此时缓冲区只有1个元素 dyb 2017.11.01
	m_interference_buffer->ClearBuf();
	return res;
}
//在等待刀补路径的第三个数据时的处理
ErrorType ToolCompensation::ProcessWaitForThirdData(CompileData* data, double start_point_update[]) {
	if(m_second_path_data->coord_info.surface_flag != data->coord_info.surface_flag) {
//		g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：刀具半径补偿过程中不可改变加工平面！", data->sub_line_no);
//		CreateErrorInfo(CHANGE_R_COMP_SURFACE_ERROR, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
		return CHANGE_R_COMP_SURFACE_ERROR;
	}
	//2016.1.21,GLH，加工复位时不需要报警
	if(m_channel_state->restart_phase == NON_RESTART && (m_radius_cmd != data->tool_compensation_info.r_compensation_type
					|| m_D != data->tool_compensation_info.d_code)) {
//		g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION,
//				"%d行：刀具半径建立后不可立即取消！", data->sub_line_no);
//		CreateErrorInfo(R_COMP_CHANGE_AFTER_ESTABLISH, ERROR_LEVEL,
//				CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
		return R_COMP_CHANGE_AFTER_ESTABLISH;
	}

	//处理刀补相关的指令
	ErrorType res = ProcessCmd(data);
	if(res != ERROR_NONE) {
		SendDataWhenFail(data);
		return res;
	}

	//判断是否有刀具长度补偿，如果有，则进行刀具长度补偿
	res = CompensateLength(data, start_point_update);
	if(res != ERROR_NONE) {
		return res;
	}

	//判断在刀具半径补偿打开时是否在机床坐标系下，如果在机床坐标系下，则需要报错
	if(data->coord_info.coord_id == MACHINE_COORD) {
//		g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：在机床坐标系下不能使用刀具半径补偿！", data->sub_line_no);
//		CreateErrorInfo(R_COMP_ERR_UNDER_MACHINE_COORD, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
		return R_COMP_ERR_UNDER_MACHINE_COORD;
	}
	//20170308 Li Zhe 001: 增加报警，如果在半径补偿模态下进入固定循环模态，需要
	//报错
	if(data->has_fixed_cycle_cmd == 1) {
//		g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "QQQ%d行：在机床坐标系下不能使用刀具半径补偿！", data->sub_line_no);
//		CreateErrorInfo(R_COMP_ERR_UNDER_MACHINE_COORD, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
		return R_COMP_ERR_UNDER_FIXED_CYCLE;
	}
	//20170308 Li Zhe 001: End
	//lizhe2017.1.12:增加螺旋插补的刀补，因此这里将螺旋的报警去掉。
//	if(fabs(m_tool_radius) > ZERO && (data->path != NULL) && (data->path->GetId() == HELIX_ID ||
//			data->path->GetId() == SPIRAL_ID ||
//			data->path->GetId() == CONICAL_HELIX_ID)) {
////		g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：不支持指定曲线类型的刀具半径补偿!", data->sub_line_no);
////		CreateErrorInfo(RADIUS_COMP_NOT_SUPPORTED_FOR_CURVE_TYPE, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
//		return RADIUS_COMP_NOT_SUPPORTED_FOR_CURVE_TYPE;
//	}
	if ((fabs(m_tool_radius) > ZERO) && (data->path != NULL)) {
		if (data->path->GetId() == SPIRAL_ID ||
				data->path->GetId() == CONICAL_HELIX_ID) {
	//		g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：不支持指定曲线类型的刀具半径补偿!", data->sub_line_no);
	//		CreateErrorInfo(RADIUS_COMP_NOT_SUPPORTED_FOR_CURVE_TYPE, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
			return RADIUS_COMP_NOT_SUPPORTED_FOR_CURVE_TYPE;
		} else if (data->path->GetId() == HELIX_ID) {
			//如果是螺旋，判断螺旋轴线与刀补平面法相量是否平行，不平行则报警
			HelixPath* helixPath = (HelixPath*)data->path;
			Vector axe = helixPath->get_axe_dir();
			if(!axe.is_parallel(m_normal)) {
				return RADIUS_COMP_NOT_SUPPORTED_FOR_CURVE_TYPE;
			}
		}
	}
	//lizhe2017.1.12:end

	//判断data是否是在刀补平面内有位移的数据
	if(HasMovInRSurface(data)) {
		//接收到第三个数据，可以开始进行刀补
		ErrorType res = m_radius_comp->Establish(m_second_path_data->path, data->path, m_tool_radius,
				m_tool_pathes, m_tool_path_num, m_joint_vector, m_joint_vector_num);
		m_prev_tool_radius = m_tool_radius;
		m_is_prev_r_comp_changed = m_is_r_comp_changed;
		m_is_r_comp_changed = false;
		m_is_r_direc_changed = false;
		//dyb 2018.10.10 CNCC-1126 刀补报错后及时报警，以免后续调用m_tool_pathes出现越界
		if(res != ERROR_NONE) {
			SendDataWhenFail(data);
			return res;
		}
		//保存刀补路径、节点偏置矢量到缓冲区的CompileData
		for(int i=0; i<m_tool_path_num; i++) {
			m_second_path_data->tool_pathes[i] = m_tool_pathes[i];
		}
		for(int i=0; i<m_joint_vector_num; i++) {
			m_second_path_data->joint_vector[i] = m_joint_vector[i];
		}
		if(res == ERROR_NONE) {
			//将生成的转接路径包装成CompileData发送给下个模块
			res = SendToolPathData(data,true);
			if(m_tool_pathes != NULL) {
				delete[] m_tool_pathes;
				m_tool_pathes = NULL;
			}
			if(res != ERROR_NONE) {
				return res;
			}
			if((m_cur_T != 0) && (m_D != 0) && (m_radius_cmd != G40) && fabs(m_tool_radius) > ZERO) {
				m_radius_stat = COMPENSATING;
				return (ErrorType)ERROR_NONE;
			}
		}
		else {
			SendDataWhenFail(data);
//			g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：刀具半径补偿错误，请检查刀具半径补偿参数！", data->sub_line_no);
//			CreateErrorInfo(res, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
			return res;
		}
	}
	else if(m_non_mov_data_index < m_channel_config->max_prog_num) {
		if((m_cur_T != 0) && (m_D != 0) && (m_radius_cmd != G40) && fabs(m_tool_radius) > ZERO) {
			//数据不能作为路径的第三点，将数据放在非移动数据中
			//memcpy(m_non_move_data[m_non_mov_data_index++], data, sizeof(CompileData));
			data->is_non_move = true;
			m_non_mov_data_index++;
			//理论上，进入这个分支时，缓冲区还未被写满，因为max_prog_num比缓冲区小
			return (ErrorType)ERROR_NONE;
		}
		else {
			//如果当前指令是取消了刀具半径补偿，但是没有移动指令，则需要报警
			SendDataWhenFail(data);
//			g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：取消刀具半径补偿时没有轴移动！", data->sub_line_no);
//			CreateErrorInfo(CANCEL_R_COMP_WITHOUT_MOVE_ERROR, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
			return CANCEL_R_COMP_WITHOUT_MOVE_ERROR;
		}
	}
	else {
		//将之前收到的数据发送至下一个模块
		SendDataWhenFail(data);
//		g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：刀具半径补偿非移动数据超限！", data->sub_line_no);
//		CreateErrorInfo(NO_MOVE_DATA_EXCEED_ERROR, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
		return NO_MOVE_DATA_EXCEED_ERROR;
	}
	//下面这部分代码应该不会被执行，所有分支都提前返回(除了m_cur_T=0时)，还需与lizhe沟通一下，暂时不做修改 dyb 2017.11.01
	m_radius_stat = NO_RADIUS_COMP;
	//将非移动数据发送至下个模块
//	for(int i=0; i<m_non_mov_data_index; i++) {
//		//如果非移动数据只是在补偿平面内没有移动，在垂直于补偿平面内有移动，则同样需要将轨迹挪到刀具中心轨迹上
////		res = (ErrorType)m_circle_transition->Process(m_non_move_data[i]);
//		//LKN,2017.02.13
//		res = (ErrorType)m_b_spline_smooth_path->Process(m_non_move_data[i]);
//		if(res != ERROR_NONE) {
//			return res;
//		}
//	}
	//刀补被取消，当前数据发送到下一个模块
//	res = (ErrorType)m_circle_transition->Process(data);
	//LKN,2017.02.13
	res = (ErrorType)m_b_spline_smooth_path->Process(data);
	return res;
}
//正在进行刀具半径补偿状态时的处理
ErrorType ToolCompensation::ProcessCompensating(CompileData* data, double start_point_update[]) {
	if(m_second_path_data->coord_info.surface_flag != data->coord_info.surface_flag) {
//		g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：刀具半径补偿过程中不可改变加工平面！", data->sub_line_no);
//		CreateErrorInfo(CHANGE_R_COMP_SURFACE_ERROR, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
		return CHANGE_R_COMP_SURFACE_ERROR;
	}
	//2016.3.21,GLH，刀具半径补偿指令发生变化时必须是G01/G00指令，否则报警（加工复位时不需要报警）
	if (m_channel_state->restart_phase == NON_RESTART
			&& (m_radius_cmd != data->tool_compensation_info.r_compensation_type
					|| m_D != data->tool_compensation_info.d_code)) {
		if ((data->interpolation_type != G01)
				&& (data->interpolation_type != G00)) {
//			g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION,
//					"%d行：ProcessCompensating建立或取消刀具半径补偿指令错误！", data->sub_line_no);
//			CreateErrorInfo(CHANGE_R_COMP_STAT_CMD_ERROR, ERROR_LEVEL,
//					CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
			return CHANGE_R_COMP_STAT_CMD_ERROR;
		}
	}

	//处理刀补相关的指令
	ErrorType res = ProcessCmd(data);
	if(res != ERROR_NONE) {
		SendDataWhenFail(data);
		return res;
	}

	//判断是否有刀具长度补偿，如果有，则进行刀具长度补偿
	res = CompensateLength(data, start_point_update);
	if(res != ERROR_NONE) {
		return res;
	}
	//20170308 Li Zhe 001: 增加报警，如果在半径补偿模态下进入固定循环模态，需要
	//报错
	if(data->has_fixed_cycle_cmd == 1) {
//		g_log_trace->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：在机床坐标系下不能使用刀具半径补偿！", data->sub_line_no);
//		CreateErrorInfo(R_COMP_ERR_UNDER_MACHINE_COORD, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
		return R_COMP_ERR_UNDER_FIXED_CYCLE;
	}
	//20170308 Li Zhe 001: End
	//20170116 Li Zhe 001:增加螺旋插补的刀补，因此这里将螺旋的报警去掉。
//	if(fabs(m_tool_radius) > ZERO && (data->path != NULL) && (data->path->GetId() == HELIX_ID ||
//			data->path->GetId() == SPIRAL_ID ||
//			data->path->GetId() == CONICAL_HELIX_ID)) {
	if (fabs(m_tool_radius) > ZERO && (data->path != NULL)) {
		if (data->path->GetId() == SPIRAL_ID ||
				data->path->GetId() == CONICAL_HELIX_ID) {
			return RADIUS_COMP_NOT_SUPPORTED_FOR_CURVE_TYPE;
		} else if (data->path->GetId() == HELIX_ID) {
			//如果是螺旋，判断螺旋轴线与刀补平面法相量是否平行，不平行则报警
			HelixPath* helixPath = (HelixPath*)data->path;
			Vector axe = helixPath->get_axe_dir();
			if(!axe.is_parallel(m_normal)) {
				return RADIUS_COMP_NOT_SUPPORTED_FOR_CURVE_TYPE;
			}
		}
	}

//		g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：不支持指定曲线类型的刀具半径补偿!", data->sub_line_no);
//		CreateErrorInfo(RADIUS_COMP_NOT_SUPPORTED_FOR_CURVE_TYPE, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
//		return RADIUS_COMP_NOT_SUPPORTED_FOR_CURVE_TYPE;
//	}
	//20170116 Li Zhe 001: End

	//如果刀具半径补偿仍为开启模式
	//刀具半径发生改变，即使为0，也不算作取消，只有包含G40的加工行具有取消半径补偿的作用
	if((m_cur_T != 0) && (m_D != 0) && (m_radius_cmd != G40)) {
		//判断在刀具半径补偿打开时是否在机床坐标系下，如果在机床坐标系下，则需要报错
		if(data->coord_info.coord_id == MACHINE_COORD) {
//			g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：在机床坐标系下不能使用刀具半径补偿！", data->sub_line_no);
//			CreateErrorInfo(R_COMP_ERR_UNDER_MACHINE_COORD, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
			return R_COMP_ERR_UNDER_MACHINE_COORD;
		}
		//判断data是否是在刀补平面内有位移的数据
		if(HasMovInRSurface(data)) {
			//修改 CNCC-544 2017.7.6 两段G00之间插入直线半径补偿，不插入圆弧。 张瑞
			if ((m_second_path_data->interpolation_type == G00)
					&& (data->interpolation_type == G00)) {
				if (m_channel_config->tool_radius_turning_type
						!= LINEAR_JOINT) {
					m_channel_config->tool_radius_turning_type = LINEAR_JOINT;
					//半径补偿标志位,本来是圆弧刀补，转换成了直线刀补
					G00_line_flag = 1;
				}
			}
			//修改 CNCC-544 2017.7.6 两段G00之间插入直线半径补偿，不插入圆弧。张瑞

			//接收到第三个数据，并且没有处理刀具半径补偿的变化，则直接根据第二条编程路径进行刀具半径补偿的计算
			//接收到第三个数据，刀具半径补偿发生变化（补偿方向或者半径发生改变），则直接根据第一条编程路径进行刀具半径补偿的计算
			if(!m_is_r_comp_changed) {
				res = m_radius_comp->Compensate(m_second_path_data->path, data->path, m_tool_radius, m_tool_pathes, m_tool_path_num,
						m_joint_vector, m_joint_vector_num, m_is_prev_r_comp_changed);
			}else {
				//如果是因为G41/G42指令指定的刀补方向改变，那么上一段刀补半径的方向与当前段必然不同，因此上一段半径需要取反
				if(m_is_r_direc_changed) {
					m_prev_tool_radius = (-1) * m_prev_tool_radius;
				}
				res = m_radius_comp->Compensate(m_second_path_data->path, data->path, m_prev_tool_radius, m_tool_pathes, m_tool_path_num,
						m_joint_vector, m_joint_vector_num, m_is_prev_r_comp_changed);
			}
			//dyb 2018.10.10 CNCC-1126 刀补报错后及时报警，以免后续调用m_tool_pathes出现越界
			if(res != ERROR_NONE) {
				SendDataWhenFail(data);
				return res;
			}
			//修改 CNCC-544 重置标志位 2017.7.6 张瑞
			if ((G00_line_flag == 1)
					&& (m_channel_config->tool_radius_turning_type
							== LINEAR_JOINT)) {
				m_channel_config->tool_radius_turning_type = ROUND_JOINT;
				//半径补偿标志位,还原
				G00_line_flag = 0;
			}
			//修改 CNCC-544 重置标志位 2017.7.6 张瑞

			//保存刀补路径、节点偏置矢量到缓冲区的CompileData
			for(int i=0; i<m_tool_path_num; i++) {
				m_second_path_data->tool_pathes[i] = m_tool_pathes[i];
			}
			for(int i=0; i<m_joint_vector_num; i++) {
				m_second_path_data->joint_vector[i] = m_joint_vector[i];
			}

			m_is_prev_r_comp_changed = m_is_r_comp_changed;
			m_is_r_comp_changed = false;
			m_is_r_direc_changed = false;
			m_prev_tool_radius = m_tool_radius;
			if(res == ERROR_NONE) {
				//将生成的转接路径包装成CompileData发送给下个模块
				res = SendToolPathData(data,true);
				if(m_tool_pathes != NULL) {
					delete[] m_tool_pathes;
					m_tool_pathes = NULL;
				}
				return (ErrorType)res;
			}
			else {
				SendDataWhenFail(data);
//				g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：刀具半径补偿错误，请检查刀具半径补偿参数！", data->sub_line_no);
//				CreateErrorInfo(res, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
				return res;
			}
		}
		else if(m_non_mov_data_index < m_channel_config->max_prog_num) {
			//数据不能作为路径的第三点，将数据放在非移动数据中
			//memcpy(m_non_move_data[m_non_mov_data_index++], data, sizeof(CompileData));
			data->is_non_move = true;
			m_non_mov_data_index++;
			//如果缓冲区已满，先发送部分数据到下一个模块，不用覆盖m_second_path_data dyb 2017.11.03
			res = SendToolPathData(data, false);
			return (ErrorType)res;
			//return (ErrorType)ERROR_NONE;
		}
		else {
			//将之前收到的数据发送至下一个模块
			SendDataWhenFail(data);
//			g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：刀具半径补偿非移动数据超限！", data->sub_line_no);
//			CreateErrorInfo(NO_MOVE_DATA_EXCEED_ERROR, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
			return NO_MOVE_DATA_EXCEED_ERROR;
		}
	}
	else {
		//需要取消刀补
		if(HasMovInRSurface(data)) {
			int all_data_num;
			//接收到第三个数据，可以开始进行刀补
			//都按上一段刀补半径，开始取消刀补的流程，因为：
			//如果使用D代码指定半径为0来取消刀补，则按上一段半径进行刀补
			//如果是用G40取消刀补,由于半径值未改变，则按本段半径进行刀补，也即上一段半径
			res = m_radius_comp->Cancel(m_second_path_data->path, data->path, m_prev_tool_radius, m_tool_pathes, m_tool_path_num, all_data_num,
					m_joint_vector, m_joint_vector_num, m_is_r_comp_changed);

			//dyb 2018.10.10 CNCC-1126 刀补报错后及时报警，以免后续调用m_tool_pathes出现越界
			if(res != ERROR_NONE) {
				SendDataWhenFail(data);
				return res;
			}
			//保存刀补路径、节点偏置矢量到缓冲区的CompileData
			for(int i=0; i<m_tool_path_num; i++) {
				m_second_path_data->tool_pathes[i] = m_tool_pathes[i];
			}
			for(int i=0; i<m_joint_vector_num; i++) {
				m_second_path_data->joint_vector[i] = m_joint_vector[i];
			}
			m_is_prev_r_comp_changed = m_is_r_comp_changed;
			m_is_r_comp_changed = false;
			m_prev_tool_radius = m_tool_radius;
			m_is_r_direc_changed = false;
			if(res == ERROR_NONE) {
				//将生成的转接路径包装成CompileData发送给下个模块
				int buf_len = m_interference_buffer->BufLen();
				while (buf_len > 1) {//取消刀补时，循环发送剩余数据，最后一段数据在循环外发送
					res = SendToolPathData(data,false,true);//此处需要再加一个表示是否需要判断干涉的参数
					if (res != ERROR_NONE) {
						return res;
					}
					buf_len = m_interference_buffer->BufLen();
				}

				//将最后一段刀补后的路径发送给下个模块
				delete data->path;
				data->path = NULL;
				uint8_t insert_line_no = 0;
				//首先将当前数据赋值到第二个数据中，以免在发送时data被修改无法恢复
				memcpy(m_second_path_data, data, sizeof(CompileData));
				for(int i=m_tool_path_num; i<all_data_num; i++) {
					data->path = m_tool_pathes[i];
					data->tool_compensation_info.insert_line_no = insert_line_no;
//					res = (ErrorType)m_circle_transition->Process(data);
					//LKN,2017.02.13
					res = (ErrorType)m_b_spline_smooth_path->Process(data);
					insert_line_no += 10;
					if(res != ERROR_NONE) {
						return res;
					}
					//发送至下个模块，在此模块中将指针释放
					m_tool_pathes[i] = NULL;
					memcpy(data, m_second_path_data, sizeof(CompileData));
				}
				if(m_tool_pathes != NULL) {
					delete[] m_tool_pathes;
					m_tool_pathes = NULL;
				}
				m_radius_stat = NO_RADIUS_COMP;
				return (ErrorType)ERROR_NONE;
			}
			else {
//				CreateErrorInfo(res, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
				return res;
			}
		}
		else {
			SendDataWhenFail(data);
//			g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：取消刀具半径补偿时没有轴移动！", data->sub_line_no);
//			CreateErrorInfo(CANCEL_R_COMP_WITHOUT_MOVE_ERROR, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
			return CANCEL_R_COMP_WITHOUT_MOVE_ERROR;
		}
		return (ErrorType)ERROR_NONE;
	}
}
//处理刀补相关的指令
inline ErrorType ToolCompensation::ProcessCmd(CompileData* data) {
	//首先处理刀具长度补偿
	ErrorType res = ProcessLCmd(data);
	if(res != ERROR_NONE) {
		return res;
	}

	//然后处理H代码
	res = ProcessHCmd(data);
	if(res != ERROR_NONE) {
		return res;
	}

	//处理半径补偿指令代码（G40/G41/G42）
	res = ProcessRCmd(data);
	if(res != ERROR_NONE) {
		return res;
	}

	//处理D代码
	res = ProcessDCmd(data);
	if(res != ERROR_NONE) {
		return res;
	}

	//处理刀具号指令
	ProcessTCmd(data);

	//如果含有M02或者M30指令，则清除所有的刀补数据
	ProcessMCmd(data);
	return res;
}
//处理指令中的H代码
ErrorType ToolCompensation::ProcessHCmd(CompileData* data) {
	int res = ERROR_NONE;
	if(m_H != data->tool_compensation_info.h_code) {
		m_is_l_comp_changed = true;
		m_H = data->tool_compensation_info.h_code;
		if(m_H != 0) {
			int H_code = m_H;
			//H代码为99表示使用刀具默认的H代码
			if(H_code == 99 && m_channel_config->tool_magazine.tool[m_cur_T - 1].h_code != 0) {
				H_code = m_channel_config->tool_magazine.tool[m_cur_T - 1].h_code;
			}
			if (H_code > MAX_H_NUM
					|| H_code == 0 || !m_channel_config->h_code_mask[H_code - 1]) {
				res = INVALID_H_CODE;
//				CreateErrorInfo(INVALID_H_CODE, ERROR_LEVEL,
//						CLEAR_BY_MCP_RESET);
				goto END;
			}
			//重新读取刀具长度补偿
//			IdentValue ident_len, ident_wear;
//			ident_len = g_sys_variable.SysVarGetValue(CH_T_GEO_COMP);
//			ident_wear = g_sys_variable.SysVarGetValue(CH_T_GEO_WEAR_COMP);
//			if (ident_len.d_ptr != NULL && ident_wear.d_ptr != NULL) {
//				for (int index = 0; index < MAX_H_NUM; index++) {
//					m_channel_config->tool_magazine.geometry_compensation[index] =
//							*(ident_len.d_ptr + m_channel_index * 100 + index)
//									/ 1000;
//					m_channel_config->tool_magazine.geometry_compensation[index] =
//							*(ident_wear.d_ptr + m_channel_index * 100 + index)
//									/ 1000;
//				}
//			} else {
//				res = READ_CONFIG_DATA_FAILED;
////				CreateErrorInfo(READ_CONFIG_DATA_FAILED, ERROR_LEVEL,
////						CLEAR_BY_MCP_RESET);
//				goto END;
//			}
			//H代码不为零，更新刀具长度补偿参数
			m_h_code_length =
					m_channel_config->tool_magazine.geometry_compensation[H_code
							- 1]
							+ m_channel_config->tool_magazine.geometry_wear[H_code
									- 1];
			if (m_l_comp_axis_index != -1) {
				m_comp_length[m_l_comp_axis_index] = m_h_code_length;
			}
		}
	}
	END:
	return (ErrorType)res;
}
//处理指令中的长度补偿指令（G49/G43/G44）
ErrorType ToolCompensation::ProcessLCmd(CompileData* data) {
	if(data->tool_compensation_info.has_l_compensation) {
		m_is_l_comp_changed = true;
		m_length_cmd = data->tool_compensation_info.l_compensation_type;
		if(m_length_cmd != G49) {
			//根据长度补偿的类型判断在哪个轴上有长度补偿
			switch(m_channel_config->tool_length_comp_type) {
			case TOOL_LENGTH_COMP_A: {
				//A类刀具长度补偿只有Z轴补偿生效
				m_l_comp_mask[2] = true;
				m_l_comp_axis_index = 2;
			}
			break;
			case TOOL_LENGTH_COMP_B: {
				//B类刀具长度补偿沿指定平面的法向量平行的轴上生效
				if(data->coord_info.surface_flag == XY) {
					m_l_comp_mask[2] = true;
					m_l_comp_axis_index = 2;
				}
				else if(data->coord_info.surface_flag == ZX){
					m_l_comp_mask[1] = true;
					m_l_comp_axis_index = 1;
				}
				else {
					m_l_comp_mask[0] = true;
					m_l_comp_axis_index = 0;
				}
			}
			break;
			default: {
				uint16_t axis_num = 0;
				for(uint16_t i=0; i<3; i++) {
					if((data->axis_mov_data.mask & (1<<i)) != 0) {
						if((++axis_num) == 1) {
							m_l_comp_mask[i] = true;
							m_l_comp_axis_index = i;
						}
						else {
//							g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：刀具长度补偿C指定补偿轴数超限！", data->sub_line_no);
//							CreateErrorInfo(C_LENGTH_COMP_AXIS_EXCEED, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
							return C_LENGTH_COMP_AXIS_EXCEED;
						}
					}
				}
			}
			break;
			}
			m_comp_length[m_l_comp_axis_index] = m_h_code_length;
		}
	}
	return (ErrorType)ERROR_NONE;
}
//对长度进行补偿
ErrorType ToolCompensation::CompensateLength(CompileData* data, double start_point_update[]) {
	if((data->interpolation_flag != 0) && (data->path != NULL)) {
		m_cur_end_point = data->path->get_end_point();
		if(m_is_last_l_compensated) {
			//如果上一行有刀具长度补偿，则需要将上一行的终点数据设置成当前行的起点数据
			data->path->Translate(m_l_comp_vector);
		}
	}
	else {
		data->axis_mov_data.mask = 0;
	}

	if((m_cur_T != 0) && (m_H != 0) && (m_length_cmd != G49)) {
		//如果有刀具长度补偿，则刀具补偿标志位为真
		data->tool_compensation_info.has_tool_compensated = true;
		bool is_l_comp_to_be_applied = false;
		//判断是否有打开了长度补偿，但是因为mask为零没有补上的轴
		for(int i=0; i<kMaxLCompAxisNum; i++) {
			if((m_l_comp_apply_status[i] == L_COMP_ENABLED_BUT_NOT_APPLIED) && m_l_comp_mask[i]) {
				if(data->axis_mov_data.CheckMask(i) == 1) {
					is_l_comp_to_be_applied = true;
				}
			}
			//如果刀具长度补偿参数有改变，则轴的补偿状态设置为未补偿状态
			if(m_is_l_comp_changed) {
				m_l_comp_apply_status[i] = L_COMP_ENABLED_BUT_NOT_APPLIED;
			}
		}

		//如果长度补偿量或者长度补偿方向发生变化，则更新长度补偿方向矢量
		if(m_is_l_comp_changed || is_l_comp_to_be_applied) {
			//查看是否有长度补偿轴的移动指令出现，如有出现，则is_l_comp_to_be_applied为真，初始化为false
			is_l_comp_to_be_applied = false;
			
			//dyb 2017.08.09 CNCC-414没有轴移动指令时，使用H0/H_ 取消/建立刀具长度补偿时，更新工件坐标显示
			if (data->interpolation_flag == 0 && m_l_comp_axis_index >= 0
					&& m_l_comp_mask[m_l_comp_axis_index]) {
				//建立刀具长度补偿时，更新init_dest_pos
				if (m_length_cmd == G43) {
					data->init_dest_pos[m_l_comp_axis_index] -=	m_comp_length[m_l_comp_axis_index];
				} else {
					data->init_dest_pos[m_l_comp_axis_index] +=	m_comp_length[m_l_comp_axis_index];
				}
				//如果长度补偿量或者长度补偿方向发生变化，则需要考虑上一行补偿量的影响，此处的m_l_comp_vector[m_l_comp_axis_index]即为上一行长度补偿量
				data->init_dest_pos[m_l_comp_axis_index] +=	m_l_comp_vector[m_l_comp_axis_index];
			}

			for (int i = 0; i < kMaxLCompAxisNum; i++) {
				if (m_l_comp_mask[i]
						&& (data->axis_mov_data.CheckMask(i) == 1)) {
					//刀具长度补偿指令为G43，在正方向补偿
					if (m_length_cmd == G43) {
						m_l_comp_vector[i] = m_comp_length[i];
					} else {
						m_l_comp_vector[i] = -m_comp_length[i];
					}
					m_l_comp_apply_status[i] = L_COMP_ENABLED_AND_APPLIED;
					is_l_comp_to_be_applied = true;
				}
			}
		}
 		//将计算得到的长度补偿矢量补偿到path路径中
		if((data->interpolation_flag != 0) && (data->path != NULL)) {
			if((m_is_l_comp_changed || is_l_comp_to_be_applied) && (data->coord_info.coord_id != MACHINE_COORD)) {
				if((data->interpolation_flag != 0) &&
						((data->interpolation_type != G00) && (data->interpolation_type != G01))) {
//					g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：刀具长度补偿变化时指定插补指令错误！", data->sub_line_no);
//					CreateErrorInfo(WRONG_MOV_CMD_FOR_L_COMP_CHANGE, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
					return WRONG_MOV_CMD_FOR_L_COMP_CHANGE;
				}
				//如果长度补偿指令有变化，修改终点值之后需要重新计算其他路径信息
				data->path->SetEndPoint(m_l_comp_vector + m_cur_end_point, false);
			}
			else if(data->coord_info.coord_id == MACHINE_COORD) {
				//如果在G53坐标系下，取消mask不为零的轴的刀具长度补偿
				for(int i=0; i<kMaxLCompAxisNum; i++) {
					if((data->axis_mov_data.mask & (1<<i)) != 0) {
						m_l_comp_vector[i] = 0.0;
						m_l_comp_apply_status[i] = L_COMP_ENABLED_BUT_NOT_APPLIED;
					}
				}
				if((data->interpolation_flag != 0) &&
						((data->interpolation_type != G00) && (data->interpolation_type != G01))) {
//					g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION, "%d行：刀具长度补偿变化时指定插补指令错误！", data->sub_line_no);
//					CreateErrorInfo(WRONG_MOV_CMD_FOR_L_COMP_CHANGE, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
					return WRONG_MOV_CMD_FOR_L_COMP_CHANGE;
				}
				//如果长度补偿指令有变化，修改终点值之后需要重新计算其他路径信息
				data->path->SetEndPoint(m_l_comp_vector + m_cur_end_point, false);
			}
			m_is_last_l_compensated = true;
		} else if (data->set_change_tool_pos) {	//如果该行为换刀指令，则将刀补向量设置为0
			for (int i = 0; i < kMaxLCompAxisNum; i++) {
				m_l_comp_vector[i] = 0.0;
				m_l_comp_apply_status[i] = L_COMP_ENABLED_BUT_NOT_APPLIED;
			}
		}
	}
	else if(m_is_last_l_compensated) {
		//2016.8.31,GLH,只有m_is_l_comp_changed为true时，即该行有刀补变化时才报警
		if (m_is_l_comp_changed && (data->interpolation_flag != 0)
				&& ((data->interpolation_type != G00)
						&& (data->interpolation_type != G01))) {
//			g_trace_info->PrintTrace(TRACE_ERROR, TOOL_COMPENSATION,
//					"%d行：刀具长度补偿变化时指定插补指令错误！", data->sub_line_no);
//			CreateErrorInfo(WRONG_MOV_CMD_FOR_L_COMP_CHANGE, ERROR_LEVEL,
//					CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
			return WRONG_MOV_CMD_FOR_L_COMP_CHANGE;
		}
		if ((m_cur_T != 0) && (m_length_cmd != G49)) {
			//2016.7.6，GLH，CNCB-235，H0取消长度补偿时，为防止其他轴长度补偿类型不一致，此处将其他轴的补偿值重新计算
			for (int i = 0; i < kMaxLCompAxisNum; i++) {
				if (m_l_comp_mask[i] && data->axis_mov_data.CheckMask(i)) {
					//刀具长度补偿指令为G43，在正方向补偿
					if (m_length_cmd == G43) {
						m_l_comp_vector[i] = m_comp_length[i];
					} else {
						m_l_comp_vector[i] = -m_comp_length[i];
					}
				}
			}
			//如果轴有补偿但是没有移动指令，则只会取消补偿状态而不取消补偿值。这时其实工件坐标系指令位置发生了变化，所以需要
			//坐标变换模块修改上一行的指令位置，否则可能导致起点计算不一致；2014.12.16
			if (m_l_comp_mask[m_l_comp_axis_index]
					&& (data->axis_mov_data.CheckMask(m_l_comp_axis_index) == 0)) {
				start_point_update[m_l_comp_axis_index] =
						m_l_comp_vector[m_l_comp_axis_index];
			}
			//2016.8.2，GLH，如果当前补偿轴有移动，则将该轴补偿向量设置为0，否则设置的终点位置不正确
			if (m_l_comp_mask[m_l_comp_axis_index]
					&& (data->axis_mov_data.CheckMask(m_l_comp_axis_index) == 1)) {
				m_l_comp_vector[m_l_comp_axis_index] = 0;
			}
			//dyb 2017.08.09 CNCC-414没有轴移动指令时，使用H0/H_ 取消/建立刀具长度补偿时，更新工件坐标显示
			if (data->interpolation_flag == 0 && m_l_comp_axis_index >= 0
					&& m_l_comp_mask[m_l_comp_axis_index]) {
				//取消刀具长度补偿时，更新init_dest_pos
				if (m_length_cmd == G43) {
					data->init_dest_pos[m_l_comp_axis_index] +=	m_comp_length[m_l_comp_axis_index];
				} else {
					data->init_dest_pos[m_l_comp_axis_index] -=	m_comp_length[m_l_comp_axis_index];
				}
			}

			if (data->path != NULL) {
				//如果长度补偿指令有变化，修改终点值之后需要重新计算其他路径信息
				data->path->SetEndPoint(m_l_comp_vector + m_cur_end_point,
						false);
			}
			m_l_comp_vector[m_l_comp_axis_index] = 0.0;
			m_l_comp_apply_status[m_l_comp_axis_index] = L_COMP_NOT_ENABLED;
			m_comp_length[m_l_comp_axis_index] = 0.0;
			m_l_comp_mask[m_l_comp_axis_index] = false;
		}
		else {
			if(data->path != NULL) {
				//如果轴的mask为零，则此轴不应该移动
				for(int i=0; i<kMaxLCompAxisNum; i++) {
					Vector path_end_point(data->path->get_end_point());
					if(data->axis_mov_data.CheckMask(i) == 0) {
						//轴的mask为零，此轴应该保持之前的轴的位置，不移动
						m_cur_end_point[i] = path_end_point[i];
					}
				}
				//如果是取消刀具长度补偿，则需要重新计算路径信息
				data->path->SetEndPoint(m_cur_end_point, false);
			}

			for(int i=0; i<kMaxLCompAxisNum; i++) {
				//如果轴有补偿但是没有移动指令，则只会取消补偿状态而不取消补偿值。这时其实工件坐标系指令位置发生了变化，所以需要
				//坐标变换模块修改上一行的指令位置，否则可能导致起点计算不一致；2014.12.16
				if(m_l_comp_mask[i] && (data->axis_mov_data.CheckMask(i) == 0)) {
					start_point_update[i] = m_l_comp_vector[i];
				}
				m_l_comp_vector[i] = 0.0;
				m_l_comp_apply_status[i] = L_COMP_NOT_ENABLED;
				m_comp_length[i] = 0.0;
				m_l_comp_mask[i] = false;
			}
			//长度补偿轴等于-1表示没有指定长度补偿轴
			m_l_comp_axis_index = -1;
			m_is_last_l_compensated = false;
		}
		//2016.1.14,GLH,如果当前还有轴有刀补，则将has_tool_compensated置为true，否则HMI显示工件坐标会出错
		for (int i = 0; i < kMaxLCompAxisNum; i++) {
			if (m_l_comp_mask[i]) {
				data->tool_compensation_info.has_tool_compensated = true;
				break;
			}
		}
	}
	m_is_l_comp_changed = false;
	return (ErrorType)ERROR_NONE;
}
//处理指令中的D代码
ErrorType ToolCompensation::ProcessDCmd(CompileData* data) {
	int res = ERROR_NONE;
	//处理D代码
	if(m_D != data->tool_compensation_info.d_code) {
		m_D = data->tool_compensation_info.d_code;
		if(m_D != 0) {
			int D_code = m_D;
			//如果D代码是99，则从刀具列表中获取T刀号对应的D代码
			if (D_code == 99 && m_channel_config->tool_magazine.tool[m_cur_T - 1].d_code != 0) {
				D_code = m_channel_config->tool_magazine.tool[m_cur_T - 1].d_code;
			}
			if (D_code > MAX_D_NUM
					|| D_code == 0 || !m_channel_config->d_code_mask[D_code - 1]) {
				res = INVALID_D_CODE;
//				CreateErrorInfo(INVALID_D_CODE, ERROR_LEVEL,
//						CLEAR_BY_MCP_RESET);
				goto END;
			}
			//重新读取刀具半径补偿
//			IdentValue ident_rad, ident_wear;
//			ident_rad = g_sys_variable.SysVarGetValue(CH_T_RADIUS_COMP);
//			ident_wear = g_sys_variable.SysVarGetValue(CH_T_RADIUS_WEAR_COMP);
//			if (ident_rad.d_ptr != NULL && ident_wear.d_ptr != NULL) {
//				for (int index = 0; index < MAX_D_NUM; index++) {
//					m_channel_config->tool_magazine.radius_compensation[index] =
//							*(ident_rad.d_ptr + m_channel_index * 100 + index)
//									/ 1000;
//					m_channel_config->tool_magazine.radius_wear[index] =
//							*(ident_wear.d_ptr + m_channel_index * 100 + index)
//									/ 1000;
//				}
//			} else {
//				res = READ_CONFIG_DATA_FAILED;
////				CreateErrorInfo(READ_CONFIG_DATA_FAILED, ERROR_LEVEL,
////						CLEAR_BY_MCP_RESET);
//				goto END;
//			}
//#ifndef RUN_ON_X86
			//更新刀具半径
			m_tool_radius =
					m_channel_config->tool_magazine.radius_compensation[D_code
							- 1]
							+ m_channel_config->tool_magazine.radius_wear[D_code
									- 1];
//#endif
//#ifdef RUN_ON_X86
//			m_tool_radius = 0.002;
//			printf("222/n");
//#endif
			//改变了刀具半径的大小
			m_is_r_comp_changed = true;
		}
		else {
			//D代码等于零，表示取消刀具长度补偿
			m_radius_cmd = G40;
		}
	}
	END:
	return (ErrorType)res;
}
//处理指令中的半径补偿指令(G40/G41/G42)
ErrorType ToolCompensation::ProcessRCmd(CompileData* data) {
	//处理刀具半径补偿G40/G41/G42指令
	if(data->tool_compensation_info.has_r_compensation) {
		if(m_radius_cmd != data->tool_compensation_info.r_compensation_type) {
			m_radius_cmd = data->tool_compensation_info.r_compensation_type;

			//如果没有生成路径信息，则也没有生成加工平面信息，在此生成加工平面信息，供刀补使用
			if(data->path == NULL) {
				switch(data->coord_info.surface_flag) {
				case XY: {
					data->coord_info.surface_vector[0] = 0.0;
					data->coord_info.surface_vector[1] = 0.0;
					data->coord_info.surface_vector[2] = 1.0;
				}
				break;
				case ZX: {
					data->coord_info.surface_vector[0] = 0.0;
					data->coord_info.surface_vector[1] = 1.0;
					data->coord_info.surface_vector[2] = 0.0;
				}
				break;
				default: {
					data->coord_info.surface_vector[0] = 1.0;
					data->coord_info.surface_vector[1] = 0.0;
					data->coord_info.surface_vector[2] = 0.0;
				}
				break;
				}
			}

			//确定刀具半径补偿的平面
			m_is_r_direc_changed = false;
			if(data->tool_compensation_info.r_compensation_type == G41) {
				m_normal.set_value(data->coord_info.surface_vector[0], data->coord_info.surface_vector[1], data->coord_info.surface_vector[2]);
				m_radius_comp->SetNormalVector(m_normal);
				m_is_r_comp_changed = true;
				m_is_r_direc_changed = true;
			}
			else if(data->tool_compensation_info.r_compensation_type == G42) {
				m_normal.set_value(-data->coord_info.surface_vector[0], -data->coord_info.surface_vector[1], -data->coord_info.surface_vector[2]);
				m_radius_comp->SetNormalVector(m_normal);
				m_is_r_comp_changed = true;
				m_is_r_direc_changed = true;
			}
		}
	}
	return (ErrorType)ERROR_NONE;
}
//处理指令中的T代码
void ToolCompensation::ProcessTCmd(CompileData* data) {
	//如果刀具号是255，则说明没有指定刀具号
	if(data->tool_compensation_info.tool_no != 0xFF) {
		m_next_T = data->tool_compensation_info.tool_no;
	}
	if((m_channel_config->tool_change_mode == 1) || (data->m_commands.HasCmd(M06))) {
		//在两种情况下可以换刀：1.换刀模式不需要M06激活；2.换刀模式需要M06激活，并且出现M06指令
		m_cur_T = m_next_T;
		//如果当前刀具号为零，则取消所有的刀补数据
		if(m_cur_T == 0) {
			m_radius_cmd = G40;
			//因为M30或者M02时同样需要取消长度补偿，在此将长度补偿取消
			m_length_cmd = G49;
			m_H = 0;
			m_D = 0;
		}
	}
}
//处理指令中的M代码
void ToolCompensation::ProcessMCmd(CompileData* data) {
	if(data->m_commands.HasCmd(M30) || data->m_commands.HasCmd(M02) || (data->over_flag == 1)) {
		m_radius_cmd = G40;
		//因为M30或者M02时同样需要取消长度补偿，在此将长度补偿取消
		m_length_cmd = G49;
		m_H = 0;
		m_D = 0;
	}
}
//判断data是否在刀补平面内有位移的数据
bool ToolCompensation::HasMovInRSurface(CompileData* data) {
	if((data->interpolation_flag != 0) && (data->path != NULL)) {
		//判断是否在刀具补偿平面内有位移
		if(data->path->GetRange() > ZERO) {
			if(data->path->GetId() == LINE_ID) {
				//如果是直线，判断直线的方向向量是否与刀补平面法向量平行
				if(!(m_normal.cross(data->path->get_start_tangent()).is_zero())) {
					return true;
				}
			}
			else if(data->path->GetId() == ARC_ID) {
				//如果是圆弧，判断圆弧的法向量与平面法向量是否平行
				ArcPath* arc_path = static_cast<ArcPath*> (data->path);
				if(arc_path->get_normal().cross(m_normal).is_zero()) {
					return true;
				}
			}
			//lizhe2017.1.12:PRA版本要求增加螺旋刀补，因此将以前版本实现的螺旋
			//刀补拷贝至此。
			else if(data->path->GetId() == HELIX_ID) {
				//如果是螺旋，判断螺旋的法向量与刀补平面法向量是否平行
				HelixPath* helix_path = static_cast<HelixPath*> (data->path);
				if(helix_path->get_normal().cross(m_normal).is_zero()) {
					return true;
				}
			}
		}
	}
	return false;
}
//将刀补后的路径发送到下个模块
//ErrorType ToolCompensation::SendToolPathData(CompileData* data) {
//	ErrorType res = (ErrorType)ERROR_NONE;
//	//首先保存最后一个刀补后路径的终点位置，用来在发送非移动数据时用
//	Vector trans_vector(0, 0, 0);
//	// 2016.05.17 HMC 非移动数据的偏移量
//	Vector non_move_vector(0, 0, 0);
//	// 非移动数据最后一行的行号
//	uint32_t non_move_data_line_no = 0;
//	uint32_t non_move_data_sub_line_no = 0;
//	// 是否已插入非移动数据
//	bool is_inserted_non_move_data = false;
//	if (m_non_mov_data_index > 0) {
//		// 检测非移动数据中是否存在Z轴移动数据
//		int start_point_idx = m_non_mov_data_index;
//		int end_point_idx = 0;
//		// 2016.05.17 HMC 记录非移动数据偏移，和最后一行行号
//		for (int i = 0; i < m_non_mov_data_index; i++) {
//			//如果非移动数据只是在补偿平面内没有移动，在垂直于补偿平面内有移动，则同样需要将轨迹挪到刀具中心轨迹上
//			if((m_non_move_data[i]->interpolation_flag != 0) && (m_non_move_data[i]->path != NULL)) {
//				start_point_idx = i;
//				break;
//			}
//		}
//		if (start_point_idx < m_non_mov_data_index) {
//			// 若存在Z轴移动数据，则计算非移动数据中的Z轴移动量
//			end_point_idx = start_point_idx;
//			for (int i = m_non_mov_data_index-1; i > start_point_idx; i--) {
//				//如果非移动数据只是在补偿平面内没有移动，在垂直于补偿平面内有移动，则同样需要将轨迹挪到刀具中心轨迹上
//				if((m_non_move_data[i]->interpolation_flag != 0) && (m_non_move_data[i]->path != NULL)) {
//					end_point_idx = i;
//					break;
//				}
//			}
//			non_move_vector = m_non_move_data[end_point_idx]->path->get_end_point()
//					- m_non_move_data[start_point_idx]->path->get_start_point();
//		}
//		non_move_data_line_no = m_non_move_data[m_non_mov_data_index-1]->line_no;
//		non_move_data_sub_line_no = m_non_move_data[m_non_mov_data_index-1]->sub_line_no;
//	}
//
//	if(m_radius_stat < COMPENSATING && m_channel_config->tool_radius_establish_type == RADIUS_ESTABLISH_C) {
//		// 解决TR 209，检查是否有刀补前未发送的非移动数据
//		res = SendNonMoveData(trans_vector, m_establish_data1->compile_index);
//		memcpy(m_tool_path_data, m_establish_data1, sizeof(CompileData));
//		m_tool_path_data->tool_compensation_info.has_tool_compensated = true;
//		//下位机更新程序行信息时，根据当前行号是否变化或者有无特殊指令等标志来更新，现新增了insert_line_no
//		//类标志是否需要更新程序行信息。因为刀补之后可能有其他模块也会插入新的程序行，所以刀补每插入一行行号
//		//增加10。陈晓颖，2015.6.10
//		m_tool_path_data->tool_compensation_info.insert_line_no = 10;
//		//如果拷贝之后目标速度为零，则需要给刀具路径数据的速度赋值
//		if(m_tool_path_data->feed_info.usr_target_feed_speed < ZERO) {
//			m_tool_path_data->feed_info.usr_target_feed_speed = m_max_G00_speed;
//		}
//		m_tool_path_data->path = m_tool_pathes[0];
////		res = (ErrorType)m_circle_transition->Process(m_tool_path_data);
//		//LKN,2017.02.13
//		res = (ErrorType)m_b_spline_smooth_path->Process(m_tool_path_data);
//		if(res != ERROR_NONE) {
//			return res;
//		}
//
//		// 2016.05.17 HMC 非移动数据的偏移量为第一个线段刀补后的终点
//		if(m_tool_path_num > 1) {
//			trans_vector = m_tool_pathes[1]->get_end_point() - m_second_path_data->path->get_end_point();
//		}
//		//下位机更新程序行信息时，根据当前行号是否变化或者有无特殊指令等标志来更新，现新增了insert_line_no
//		//类标志是否需要更新程序行信息。因为刀补之后可能有其他模块也会插入新的程序行，所以刀补每插入一行行号
//		//增加10。陈晓颖，2015.6.10
//		uint8_t insert_line_no = 0;
//		//将生成的转接路径包装成CompileData发送给下个模块
//		for(int i=1; i<m_tool_path_num; i++) {
//			memcpy(m_tool_path_data, m_second_path_data, sizeof(CompileData));
//			//如果拷贝之后目标速度为零，则需要给刀具路径数据的速度赋值
//			if(m_tool_path_data->feed_info.usr_target_feed_speed < ZERO) {
//				m_tool_path_data->feed_info.usr_target_feed_speed = m_max_G00_speed;
//			}
//			m_tool_path_data->path = m_tool_pathes[i];
//			m_tool_path_data->tool_compensation_info.insert_line_no = insert_line_no;
//			if (is_inserted_non_move_data) {
//				// 2016.05.17 HMC 第一个线段刀补后的刀补段都要加上非移动数据的偏移量
//				m_tool_path_data->path->Translate(non_move_vector);
//				// 2016.05.31 HMC 各轴移动数据发送后，更新刀补插入段的各轴数据
//				m_tool_path_data->init_dest_pos[0] += non_move_vector.x();
//				m_tool_path_data->init_dest_pos[1] += non_move_vector.y();
//				m_tool_path_data->init_dest_pos[2] += non_move_vector.z();
//				m_tool_path_data->line_no = non_move_data_line_no;
//				m_tool_path_data->sub_line_no = non_move_data_sub_line_no;
//			}
////			res = (ErrorType)m_circle_transition->Process(m_tool_path_data);
//			//LKN,2017.02.13
//			res = (ErrorType)m_b_spline_smooth_path->Process(m_tool_path_data);
//			insert_line_no += 10;
//			if(res != ERROR_NONE) {
//				return res;
//			}
//			//发送至下个模块，在此模块中将指针释放
//			m_tool_pathes[i] = NULL;
//			//将刀补后的路径中非移动数据发送到下个模块
//			if (i == 1) {
//				if (m_non_mov_data_index > 0) {
//					is_inserted_non_move_data = true;
//				}
//				// 2016.05.17 HMC 第一个线段刀补后，先发送非移动数据，再发送后面的刀补数据
//				res = SendNonMoveData(trans_vector, data->compile_index);
//				if(res != ERROR_NONE) {
//					return res;
//				}
//			}
//		}
//	}
//	else {
//		// 2016.05.17 非移动数据的偏移量为第一个线段刀补后的终点
//		if(m_tool_path_num > 0) {
//			// 解决TR 209，检查是否有刀补前未发送的非移动数据
//			res = SendNonMoveData(trans_vector, m_second_path_data->compile_index);
//			trans_vector = m_tool_pathes[0]->get_end_point() - m_second_path_data->path->get_end_point();
//		}
//		uint8_t insert_line_no = 0;
//		//将生成的转接路径包装成CompileData发送给下个模块
//		for(int i=0; i<m_tool_path_num; i++) {
//			memcpy(m_tool_path_data, m_second_path_data, sizeof(CompileData));
//			//如果拷贝之后目标速度为零，则需要给刀具路径数据的速度赋值
//			if(m_tool_path_data->feed_info.usr_target_feed_speed < ZERO) {
//				m_tool_path_data->feed_info.usr_target_feed_speed = m_max_G00_speed;
//			}
//			m_tool_path_data->path = m_tool_pathes[i];
//			//下位机更新程序行信息时，根据当前行号是否变化或者有无特殊指令等标志来更新，现新增了insert_line_no
//			//类标志是否需要更新程序行信息。因为刀补之后可能有其他模块也会插入新的程序行，所以刀补每插入一行行号
//			//增加10。陈晓颖，2015.6.10
//			m_tool_path_data->tool_compensation_info.insert_line_no = insert_line_no;
//			if (is_inserted_non_move_data) {
//				// 2016.05.17 HMC 第一个线段刀补后的刀补段都要加上非移动数据的偏移量
//				m_tool_path_data->path->Translate(non_move_vector);
//				// 2016.05.31 HMC 各轴移动数据发送后，更新刀补插入段的各轴数据
//				m_tool_path_data->init_dest_pos[0] += non_move_vector.x();
//				m_tool_path_data->init_dest_pos[1] += non_move_vector.y();
//				m_tool_path_data->init_dest_pos[2] += non_move_vector.z();
//				m_tool_path_data->line_no = non_move_data_line_no;
//				m_tool_path_data->sub_line_no = non_move_data_sub_line_no;
//			}
////			res = (ErrorType)m_circle_transition->Process(m_tool_path_data);
//			//LKN,2017.02.13
//			res = (ErrorType)m_b_spline_smooth_path->Process(m_tool_path_data);
//			insert_line_no += 10;
//			if(res != ERROR_NONE) {
//				return res;
//			}
//			//发送至下个模块，在此模块中将指针释放
//			m_tool_pathes[i] = NULL;
//			//将刀补后的路径中非移动数据发送到下个模块
//			if (i == 0) {
//				// 2016.05.17 HMC 解决TR CNCB-170 第一个线段刀补后，先发送非移动数据，再发送后面的刀补数据
//				if (m_non_mov_data_index > 0) {
//					is_inserted_non_move_data = true;
//				}
//				res = SendNonMoveData(trans_vector, data->compile_index);
//				if(res != ERROR_NONE) {
//					return res;
//				}
//			}
//		}
//	}
//
//	// 若没有刀路数据，则单独发送非移动数据
//	res = SendNonMoveData(trans_vector, data->compile_index);
//	if(res != ERROR_NONE) {
//		return res;
//	}
//
//	//将第三个路径数据作为第二个路径数据，等待下一次获取第三个路径数据
//	delete m_second_path_data->path;
//	memcpy(m_second_path_data, data, sizeof(CompileData));
//	return res;
//}

//通过此函数往下一模块发送数据时，有以下三种情形 dyb 2017.11.03
//1、缓冲区已满，且最新进入的数据为刀补平面移动数据。此时只发送到缓冲区内第一段移动数据。
//2、缓冲区已满，且最新进入的数据为刀补平面非移动数据。此时也只发送到缓冲区内第一段移动数据，但m_second_path_data不会被重新赋值。
//3、刀补结束，此时将缓冲区内数据全部下发，每次也只发送到缓冲区内第一段移动数据，最后一段数据在函数外发送。
ErrorType ToolCompensation::SendToolPathData(CompileData* data, bool is_copy_data, bool is_canceled_compensation) {
	ErrorType res = (ErrorType)ERROR_NONE;
	//首先保存最后一个刀补后路径的终点位置，用来在发送非移动数据时用
	Vector trans_vector(0, 0, 0);
	// 2016.05.17 HMC 非移动数据的偏移量
	Vector non_move_vector(0, 0, 0);
	// 非移动数据最后一行的行号
	uint32_t non_move_data_line_no = 0;
	uint32_t non_move_data_sub_line_no = 0;
	// 是否已插入非移动数据
	bool is_inserted_non_move_data = false;

	//------------------------------------------------------------------------------------dyb 2017.11.03
	if(m_interference_detection->Judge(m_interference_buffer)) {
		return TOOL_RADIUS_EXCEED;
	}
	if(!is_canceled_compensation && m_interference_buffer->EmptyBufLen() > 0) {//刀补还未结束时，缓冲区在已满的情况下才发送
		//将第三个路径数据作为第二个路径数据，等待下一次获取第三个路径数据
		if (is_copy_data) {
			m_second_path_data = data;
			//delete m_second_path_data->path;
			//memcpy(m_second_path_data, data, sizeof(CompileData));
		}
		return res;
	}
	int buf_len = m_interference_buffer->BufLen();
	CompileData* compile_data;
	int start_point_idx = -1;
	int end_point_idx = -1;
	int i = 0;
	int first_data_idx = -1;//第一段刀补路径序号
	int second_data_idx = -1;//第二段刀补路径序号
	CompileData* first_compile_data = NULL;//第一段刀补路径数据
	CompileData* second_compile_data = NULL;//第二段刀补路径数据
	//检测非移动数据中是否存在Z轴移动数据 dyb 2017.11.02
	//旧版本的non_move_vector针对下述情况会出错：G41-Z移动轨迹1-XY移动轨迹1-Z移动轨迹2-XY移动轨迹2
	//旧版本的non_move_vector=Z2终点-Z1起点，正确的non_move_vector=Z2终点-Z2起点
	for(i=0; i<buf_len; i++) {
		compile_data = m_interference_buffer->ReadDataPtr(i);
		if(compile_data->is_non_move) {
			if (first_data_idx >= 0) {
				//如果非移动数据只是在补偿平面内没有移动，在垂直于补偿平面内有移动，则同样需要将轨迹挪到刀具中心轨迹上
				if ((compile_data->interpolation_flag != 0)	&& (compile_data->path != NULL)) {
					if (start_point_idx < 0) {
						start_point_idx = i;
					}
					end_point_idx = i;
				}
			}
		} else {
			if(first_data_idx < 0) {
				first_data_idx = i;
				first_compile_data = m_interference_buffer->ReadDataPtr(i);
			} else {
				second_data_idx = i;
				second_compile_data = m_interference_buffer->ReadDataPtr(i);
				break;
			}
		}
	}
	//发送数据到下一模块时，必定已缓冲两段移动路径
	if(first_compile_data == NULL || second_compile_data == NULL) {
		return NO_MOVE_DATA_EXCEED_ERROR;
	}

	//非移动数据的偏移量
	if(start_point_idx >= 0 && end_point_idx >= 0) {
		non_move_vector = m_interference_buffer->ReadDataPtr(end_point_idx)->path->get_end_point()
				- m_interference_buffer->ReadDataPtr(start_point_idx)->path->get_start_point();
		non_move_data_line_no = m_interference_buffer->ReadDataPtr(end_point_idx)->line_no;
		non_move_data_sub_line_no = m_interference_buffer->ReadDataPtr(end_point_idx)->sub_line_no;
	}

	m_tool_path_num = 0;//获取待发送数据的刀补路径段数
	if(first_compile_data != NULL) {
		for(i=0; i<4; i++) {
			if(first_compile_data->tool_pathes[i]!=NULL) {
				m_tool_path_num = i+1;
			} else {
				break;
			}
		}
	}

	m_sent_num = 0;
	if (first_compile_data->establish_data1 != NULL) {
		// 解决TR 209，检查是否有刀补前未发送的非移动数据
		res = SendNonMoveData(trans_vector, first_compile_data->establish_data1->compile_index);
		memcpy(m_tool_path_data, first_compile_data->establish_data1, sizeof(CompileData));
		m_tool_path_data->tool_compensation_info.has_tool_compensated = true;
		//下位机更新程序行信息时，根据当前行号是否变化或者有无特殊指令等标志来更新，现新增了insert_line_no
		//类标志是否需要更新程序行信息。因为刀补之后可能有其他模块也会插入新的程序行，所以刀补每插入一行行号
		//增加10。陈晓颖，2015.6.10compile_index
		m_tool_path_data->tool_compensation_info.insert_line_no = 10;
		//如果拷贝之后目标速度为零，则需要给刀具路径数据的速度赋值
		if (m_tool_path_data->feed_info.usr_target_feed_speed < ZERO) {
			m_tool_path_data->feed_info.usr_target_feed_speed = m_max_G00_speed;
		}
		m_tool_path_data->path = first_compile_data->tool_pathes[0];
		//		res = (ErrorType)m_circle_transition->Process(m_tool_path_data);
		//LKN,2017.02.13
		res = (ErrorType) m_b_spline_smooth_path->Process(m_tool_path_data);
		if (res != ERROR_NONE) {
			return res;
		}
		first_compile_data->tool_pathes[0] = NULL;

		// 2016.05.17 HMC 非移动数据的偏移量为第一个线段刀补后的终点
		if (m_tool_path_num > 1) {
			trans_vector = first_compile_data->tool_pathes[1]->get_end_point() - first_compile_data->path->get_end_point();
		}
		//下位机更新程序行信息时，根据当前行号是否变化或者有无特殊指令等标志来更新，现新增了insert_line_no
		//类标志是否需要更新程序行信息。因为刀补之后可能有其他模块也会插入新的程序行，所以刀补每插入一行行号
		//增加10。陈晓颖，2015.6.10
		uint8_t insert_line_no = 0;
		//将生成的转接路径包装成CompileData发送给下个模块
		for (int i = 1; i < m_tool_path_num; i++) {
			memcpy(m_tool_path_data, first_compile_data, sizeof(CompileData));
			//如果拷贝之后目标速度为零，则需要给刀具路径数据的速度赋值
			if (m_tool_path_data->feed_info.usr_target_feed_speed < ZERO) {
				m_tool_path_data->feed_info.usr_target_feed_speed =	m_max_G00_speed;
			}
			m_tool_path_data->path = first_compile_data->tool_pathes[i];
			m_tool_path_data->tool_compensation_info.insert_line_no = insert_line_no;
			if (is_inserted_non_move_data) {
				// 2016.05.17 HMC 第一个线段刀补后的刀补段都要加上非移动数据的偏移量
				m_tool_path_data->path->Translate(non_move_vector);
				// 2016.05.31 HMC 各轴移动数据发送后，更新刀补插入段的各轴数据
				m_tool_path_data->init_dest_pos[0] += non_move_vector.x();
				m_tool_path_data->init_dest_pos[1] += non_move_vector.y();
				m_tool_path_data->init_dest_pos[2] += non_move_vector.z();
				m_tool_path_data->line_no = non_move_data_line_no;
				m_tool_path_data->sub_line_no = non_move_data_sub_line_no;
			}
			//			res = (ErrorType)m_circle_transition->Process(m_tool_path_data);
			//LKN,2017.02.13
			res = (ErrorType) m_b_spline_smooth_path->Process(m_tool_path_data);
			insert_line_no += 10;
			if (res != ERROR_NONE) {
				return res;
			}
			//发送至下个模块，在此模块中将指针释放
			first_compile_data->tool_pathes[i] = NULL;
			//将刀补后的路径中非移动数据发送到下个模块
			if (i == 1) {
				++m_sent_num;
				//if (m_non_mov_data_index > 0) {
				if (start_point_idx > first_data_idx) {
					is_inserted_non_move_data = true;
				}
				// 2016.05.17 HMC 第一个线段刀补后，先发送非移动数据，再发送后面的刀补数据
				res = SendNonMoveData(trans_vector, second_compile_data->compile_index);
				if (res != ERROR_NONE) {
					return res;
				}
			}
		}
	} else {
		// 2016.05.17 非移动数据的偏移量为第一个线段刀补后的终点
		if (m_tool_path_num > 0) {
			// 解决TR 209，检查是否有刀补前未发送的非移动数据
			res = SendNonMoveData(trans_vector,	first_compile_data->compile_index);
			trans_vector = first_compile_data->tool_pathes[0]->get_end_point() - first_compile_data->path->get_end_point();
		}
		uint8_t insert_line_no = 0;
		//将生成的转接路径包装成CompileData发送给下个模块
		for (int i = 0; i < m_tool_path_num; i++) {
			memcpy(m_tool_path_data, first_compile_data, sizeof(CompileData));
			//如果拷贝之后目标速度为零，则需要给刀具路径数据的速度赋值
			if (m_tool_path_data->feed_info.usr_target_feed_speed < ZERO) {
				m_tool_path_data->feed_info.usr_target_feed_speed =	m_max_G00_speed;
			}
			m_tool_path_data->path = first_compile_data->tool_pathes[i];
			//下位机更新程序行信息时，根据当前行号是否变化或者有无特殊指令等标志来更新，现新增了insert_line_no
			//类标志是否需要更新程序行信息。因为刀补之后可能有其他模块也会插入新的程序行，所以刀补每插入一行行号
			//增加10。陈晓颖，2015.6.10
			m_tool_path_data->tool_compensation_info.insert_line_no = insert_line_no;
			if (is_inserted_non_move_data) {
				// 2016.05.17 HMC 第一个线段刀补后的刀补段都要加上非移动数据的偏移量
				m_tool_path_data->path->Translate(non_move_vector);
				// 2016.05.31 HMC 各轴移动数据发送后，更新刀补插入段的各轴数据
				m_tool_path_data->init_dest_pos[0] += non_move_vector.x();
				m_tool_path_data->init_dest_pos[1] += non_move_vector.y();
				m_tool_path_data->init_dest_pos[2] += non_move_vector.z();
				m_tool_path_data->line_no = non_move_data_line_no;
				m_tool_path_data->sub_line_no = non_move_data_sub_line_no;
			}
			//			res = (ErrorType)m_circle_transition->Process(m_tool_path_data);
			//LKN,2017.02.13
			res = (ErrorType) m_b_spline_smooth_path->Process(m_tool_path_data);
			insert_line_no += 10;
			if (res != ERROR_NONE) {
				return res;
			}
			//发送至下个模块，在此模块中将指针释放
			first_compile_data->tool_pathes[i] = NULL;
			//将刀补后的路径中非移动数据发送到下个模块
			if (i == 0) {
				++m_sent_num;
				// 2016.05.17 HMC 解决TR CNCB-170 第一个线段刀补后，先发送非移动数据，再发送后面的刀补数据
				//if (m_non_mov_data_index > 0) {
				if (start_point_idx > first_data_idx) {
					is_inserted_non_move_data = true;
				}
				res = SendNonMoveData(trans_vector,	second_compile_data->compile_index);
				if (res != ERROR_NONE) {
					return res;
				}
			}
		}
	}
	//------------------------------------------------------------------------------------
	/*if(m_radius_stat < COMPENSATING && m_channel_config->tool_radius_establish_type == RADIUS_ESTABLISH_C) {
		// 解决TR 209，检查是否有刀补前未发送的非移动数据
		res = SendNonMoveData(trans_vector, m_establish_data1->compile_index);
		memcpy(m_tool_path_data, m_establish_data1, sizeof(CompileData));
		m_tool_path_data->tool_compensation_info.has_tool_compensated = true;
		//下位机更新程序行信息时，根据当前行号是否变化或者有无特殊指令等标志来更新，现新增了insert_line_no
		//类标志是否需要更新程序行信息。因为刀补之后可能有其他模块也会插入新的程序行，所以刀补每插入一行行号
		//增加10。陈晓颖，2015.6.10
		m_tool_path_data->tool_compensation_info.insert_line_no = 10;
		//如果拷贝之后目标速度为零，则需要给刀具路径数据的速度赋值
		if(m_tool_path_data->feed_info.usr_target_feed_speed < ZERO) {
			m_tool_path_data->feed_info.usr_target_feed_speed = m_max_G00_speed;
		}
		m_tool_path_data->path = m_tool_pathes[0];
//		res = (ErrorType)m_circle_transition->Process(m_tool_path_data);
		//LKN,2017.02.13
		res = (ErrorType)m_b_spline_smooth_path->Process(m_tool_path_data);
		if(res != ERROR_NONE) {
			return res;
		}

		// 2016.05.17 HMC 非移动数据的偏移量为第一个线段刀补后的终点
		if(m_tool_path_num > 1) {
			trans_vector = m_tool_pathes[1]->get_end_point() - m_second_path_data->path->get_end_point();
		}
		//下位机更新程序行信息时，根据当前行号是否变化或者有无特殊指令等标志来更新，现新增了insert_line_no
		//类标志是否需要更新程序行信息。因为刀补之后可能有其他模块也会插入新的程序行，所以刀补每插入一行行号
		//增加10。陈晓颖，2015.6.10
		uint8_t insert_line_no = 0;
		//将生成的转接路径包装成CompileData发送给下个模块
		for(int i=1; i<m_tool_path_num; i++) {
			memcpy(m_tool_path_data, m_second_path_data, sizeof(CompileData));
			//如果拷贝之后目标速度为零，则需要给刀具路径数据的速度赋值
			if(m_tool_path_data->feed_info.usr_target_feed_speed < ZERO) {
				m_tool_path_data->feed_info.usr_target_feed_speed = m_max_G00_speed;
			}
			m_tool_path_data->path = m_tool_pathes[i];
			m_tool_path_data->tool_compensation_info.insert_line_no = insert_line_no;
			if (is_inserted_non_move_data) {
				// 2016.05.17 HMC 第一个线段刀补后的刀补段都要加上非移动数据的偏移量
				m_tool_path_data->path->Translate(non_move_vector);
				// 2016.05.31 HMC 各轴移动数据发送后，更新刀补插入段的各轴数据
				m_tool_path_data->init_dest_pos[0] += non_move_vector.x();
				m_tool_path_data->init_dest_pos[1] += non_move_vector.y();
				m_tool_path_data->init_dest_pos[2] += non_move_vector.z();
				m_tool_path_data->line_no = non_move_data_line_no;
				m_tool_path_data->sub_line_no = non_move_data_sub_line_no;
			}
//			res = (ErrorType)m_circle_transition->Process(m_tool_path_data);
			//LKN,2017.02.13
			res = (ErrorType)m_b_spline_smooth_path->Process(m_tool_path_data);
			insert_line_no += 10;
			if(res != ERROR_NONE) {
				return res;
			}
			//发送至下个模块，在此模块中将指针释放
			m_tool_pathes[i] = NULL;
			//将刀补后的路径中非移动数据发送到下个模块
			if (i == 1) {
				if (m_non_mov_data_index > 0) {
					is_inserted_non_move_data = true;
				}
				// 2016.05.17 HMC 第一个线段刀补后，先发送非移动数据，再发送后面的刀补数据
				res = SendNonMoveData(trans_vector, data->compile_index);
				if(res != ERROR_NONE) {
					return res;
				}
			}
		}
	}
	else {
		// 2016.05.17 非移动数据的偏移量为第一个线段刀补后的终点
		if(m_tool_path_num > 0) {
			// 解决TR 209，检查是否有刀补前未发送的非移动数据
			res = SendNonMoveData(trans_vector, m_second_path_data->compile_index);
			trans_vector = m_tool_pathes[0]->get_end_point() - m_second_path_data->path->get_end_point();
		}
		uint8_t insert_line_no = 0;
		//将生成的转接路径包装成CompileData发送给下个模块
		for(int i=0; i<m_tool_path_num; i++) {
			memcpy(m_tool_path_data, m_second_path_data, sizeof(CompileData));
			//如果拷贝之后目标速度为零，则需要给刀具路径数据的速度赋值
			if(m_tool_path_data->feed_info.usr_target_feed_speed < ZERO) {
				m_tool_path_data->feed_info.usr_target_feed_speed = m_max_G00_speed;
			}
			m_tool_path_data->path = m_tool_pathes[i];
			//下位机更新程序行信息时，根据当前行号是否变化或者有无特殊指令等标志来更新，现新增了insert_line_no
			//类标志是否需要更新程序行信息。因为刀补之后可能有其他模块也会插入新的程序行，所以刀补每插入一行行号
			//增加10。陈晓颖，2015.6.10
			m_tool_path_data->tool_compensation_info.insert_line_no = insert_line_no;
			if (is_inserted_non_move_data) {
				// 2016.05.17 HMC 第一个线段刀补后的刀补段都要加上非移动数据的偏移量
				m_tool_path_data->path->Translate(non_move_vector);
				// 2016.05.31 HMC 各轴移动数据发送后，更新刀补插入段的各轴数据
				m_tool_path_data->init_dest_pos[0] += non_move_vector.x();
				m_tool_path_data->init_dest_pos[1] += non_move_vector.y();
				m_tool_path_data->init_dest_pos[2] += non_move_vector.z();
				m_tool_path_data->line_no = non_move_data_line_no;
				m_tool_path_data->sub_line_no = non_move_data_sub_line_no;
			}
//			res = (ErrorType)m_circle_transition->Process(m_tool_path_data);
			//LKN,2017.02.13
			res = (ErrorType)m_b_spline_smooth_path->Process(m_tool_path_data);
			insert_line_no += 10;
			if(res != ERROR_NONE) {
				return res;
			}
			//发送至下个模块，在此模块中将指针释放
			m_tool_pathes[i] = NULL;
			//将刀补后的路径中非移动数据发送到下个模块
			if (i == 0) {
				// 2016.05.17 HMC 解决TR CNCB-170 第一个线段刀补后，先发送非移动数据，再发送后面的刀补数据
				if (m_non_mov_data_index > 0) {
					is_inserted_non_move_data = true;
				}
				res = SendNonMoveData(trans_vector, data->compile_index);
				if(res != ERROR_NONE) {
					return res;
				}
			}
		}
	}*/

	// 若没有刀路数据，则单独发送非移动数据
	res = SendNonMoveData(trans_vector, second_compile_data->compile_index);
	if(res != ERROR_NONE) {
		return res;
	}
	//从缓冲区中剔除已发送数据
	if(m_sent_num > 0) {
		CompileData* sent_data = new CompileData[m_sent_num];
		m_interference_buffer->ReadData(sent_data, m_sent_num);
		for(int i=0; i<m_sent_num; i++) {
			for(int j=0; j<4; j++) {
				//参考之前的写法，未删除tool_pathes
				if(sent_data[i].joint_vector[j] != NULL) {
					delete sent_data[i].joint_vector[j];
					sent_data[i].joint_vector[j] = NULL;
				}
			}
		}
		delete [] sent_data;
		m_non_mov_data_index -= (m_sent_num-1);//更新缓冲区内非移动数据段数
		m_sent_num = 0;
	}
	m_sent_non_mov_data_index = 0;//发送完清空

	//将第三个路径数据作为第二个路径数据，等待下一次获取第三个路径数据
	if(is_copy_data) {
		m_second_path_data = data;
		//delete m_second_path_data->path;
		//memcpy(m_second_path_data, data, sizeof(CompileData));
	}
	return res;
}

//将刀补后的路径中非移动数据发送到下个模块
//ErrorType ToolCompensation::SendNonMoveData(const Vector& trans_vector, uint32_t compile_index_limit) {
//	ErrorType res = (ErrorType)ERROR_NONE;
//	//将非移动数据发送至下个模块
//	for(int i=m_sent_non_mov_data_index; i<m_non_mov_data_index; i++) {
//		// 解决TR 209, 非移动数据下发要根据与刀补数据行号的先后顺序
//		if (compile_index_limit < m_non_move_data[i]->compile_index) {
//			m_sent_non_mov_data_index = i;
//			return res;
//		}
//		//如果非移动数据只是在补偿平面内没有移动，在垂直于补偿平面内有移动，则同样需要将轨迹挪到刀具中心轨迹上
//		if((m_non_move_data[i]->interpolation_flag != 0) && (m_non_move_data[i]->path != NULL)) {
//			m_non_move_data[i]->path->Translate(trans_vector);
//		}
////		m_circle_transition->Process(m_non_move_data[i]);
//		//LKN,2017.02.13
//		m_b_spline_smooth_path->Process(m_non_move_data[i]);
//		if(res != ERROR_NONE) {
//			return res;
//		}
//		m_non_move_data[i]->path = NULL;
//	}
//	m_sent_non_mov_data_index = 0;
//	//已经将全部非加工数据发送至下个模块，非加工数据的数量清零
//	m_non_mov_data_index = 0;
//	return res;
//}

//将刀补后的路径中非移动数据发送到下个模块
ErrorType ToolCompensation::SendNonMoveData(const Vector& trans_vector, uint32_t compile_index_limit) {
	ErrorType res = (ErrorType)ERROR_NONE;
	//将非移动数据发送至下个模块
	//m_sent_non_mov_data_index 还需梳理一遍
	for(int i=m_sent_non_mov_data_index; i<m_max_buf_size; i++) {
		// 解决TR 209, 非移动数据下发要根据与刀补数据行号的先后顺序
		CompileData* compile_data = m_interference_buffer->ReadDataPtr(i);
		if (compile_index_limit <= compile_data->compile_index) {
			m_sent_non_mov_data_index = i;
			return res;
		}
		if(!compile_data->is_non_move) {
			continue;
		}
		//如果非移动数据只是在补偿平面内没有移动，在垂直于补偿平面内有移动，则同样需要将轨迹挪到刀具中心轨迹上
		if((compile_data->interpolation_flag != 0) && (compile_data->path != NULL)) {
			compile_data->path->Translate(trans_vector);
		}
//		m_circle_transition->Process(m_non_move_data[i]);
		//LKN,2017.02.13
		m_b_spline_smooth_path->Process(compile_data);
		if(res != ERROR_NONE) {
			return res;
		}
		compile_data->path = NULL;
		++m_sent_num;
	}
	m_sent_non_mov_data_index = 0;
	//已经将全部非加工数据发送至下个模块，非加工数据的数量清零
	m_non_mov_data_index = 0;
	return res;
}

//刀具半径补偿失败时，将刀具补偿的第二个数据和第三个数据以及中间的非移动数据发送至下一个模块
void ToolCompensation::SendDataWhenFail(CompileData* data) {
	//将之前收到的数据发送至下一个模块
	//m_transition_process->Process(m_second_path_data);
//	if(m_second_path_data->path != NULL) {
//		delete m_second_path_data->path;
//		m_second_path_data->path = NULL;
//	}
//	for(int i=0; i<m_non_mov_data_index; i++) {
////		m_transition_process->Process(m_non_move_data[i]);
//		if(m_non_move_data[i]->path != NULL) {
//			delete m_non_move_data[i]->path;
//			m_non_move_data[i]->path = NULL;
//		}
////		m_non_move_data[i]->path = NULL;
//	}
	m_non_mov_data_index = 0;
//	m_transition_process->Process(data);
	if(data->path != NULL) {
		delete data->path;
		data->path = NULL;
	}
	for(int i=0; i<m_interference_buffer->BufLen(); i++) {
		CompileData* compile_data = m_interference_buffer->ReadDataPtr(i);
		if(compile_data->path != NULL) {
			delete compile_data->path;
			compile_data->path = NULL;
		}
		for(int j=0; j<4; j++) {
			if(compile_data->tool_pathes[j] != NULL) {
				delete compile_data->tool_pathes[j];
				compile_data->tool_pathes[j] = NULL;
			}
			if(compile_data->joint_vector[j] != NULL) {
				delete compile_data->joint_vector[j];
				compile_data->joint_vector[j] = NULL;
			}
		}
		if(compile_data->establish_data1 != NULL) {
			delete compile_data->establish_data1;
			compile_data->establish_data1 = NULL;
		}
	}
	m_interference_buffer->ClearBuf();
}

//设置本模块的通道号
void ToolCompensation::SetChannelIndex(int channel_index, NCCSMChannelConfig* config) {
	m_channel_index = channel_index;
	m_channel_config = config;
	m_radius_comp->SetChannelIndex(channel_index, config);
}
