/**Copyright(C) 2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file transition_process.h
 * @author tanshiyong
 * @date 2017.3.3
 * @brief 本头文件包含transition_process类的realization
 * this class is used to realize the process of transition.
 */

#include "transition_process.h"
#include "math_common.h"

TransitionProcess::TransitionProcess(IdentValue (*get_sys_var)(string var_name, int channel_index),
		int channel_index, NCCSMChannelConfig* config,
		ChannelState* channel_state, ChannelRealtimeState* realtime_state,
		ProtectionZoneLimit* protection_zone_limit,
		int (*output_data)(CompileData* data, void* arg0), void* arg1) {
	SetChannelIndex(channel_index, config);
	m_channel_state = channel_state;
	m_realtime_state = realtime_state;
	m_protection_zone_limit = protection_zone_limit;
	GetSysVar = get_sys_var;
	OutputData = output_data;
	m_circle_transition = new CircleTransition(m_channel_config);
	m_bezier_transition = new BezierTransition(m_channel_config);
	m_arg0 = arg1;
}

TransitionProcess::~TransitionProcess() {
	if (m_circle_transition != NULL) {
		delete m_circle_transition;
	}
	if (m_bezier_transition != NULL) {
		delete m_bezier_transition;
	}
}

void TransitionProcess::SetChannelIndex(int channel_index, NCCSMChannelConfig* config) {
	m_channel_index = channel_index;
	m_channel_config = config;
	m_data0.SetChannelIndex(m_channel_index);
	m_data1.SetChannelIndex(m_channel_index);
	m_transition_data.SetChannelIndex(m_channel_index);   //gonghao 20180104
}

void TransitionProcess::Reset() {
	m_previous_data_exist = false;
	SetTransitionType();			//Set the transition type according to system configuration
}

void TransitionProcess::Init() {
	Reset();
}

double TransitionProcess::GetAngle(Vector vector1, Vector vector2) {
	double cosa;
	cosa = vector1 * vector2 / (vector1.norm() * vector2.norm());
	if (fabs(cosa - 1) < 1e-6) {
		return 1.0e-16;
	} else {
		return my_acos(cosa);
	}
}

int TransitionProcess::Process(CompileData* data) {
	int res = ERROR_NONE;

	//dectect NULL pointer
	if (data == NULL) return -1;
	if (data->interpolation_flag == 1 && !data->m_is_nurbs && data->interpolation_type != G05_1) {  //当前有插补指令   张瑞 当前插补段，保存终点信息到样条b_end_vector中  TR:CNCC-616 单段与连续执行至同一位置程序段，运行轨迹不相同
		//注意此处不能用axis_mov_data中的数据，要用path中数据，刀补处理的path没有保存到compaildata中
		data->b_spline_mov_data.b_end_vector = data->path->get_end_point();
	}

	/*Skip transition:
	 * 1. disable transition;
	 * 2. Not AUTO_MODE
	 * 3. RESTART
	 * 4. Single line mode
	 * */
//	m_channel_config->trans_enable = 1;
//	m_channel_config->trans_type = BEZIER_TRANSITION;
	if (m_channel_config->trans_enable != 1 || m_channel_state->is_simulating
			|| m_channel_state->channel_mode != AUTO_MODE
			|| m_channel_state->restart_phase != NON_RESTART
			|| data->has_G31_cmd
			|| data->m_sync_cmd == GET_AXIS_SYNC_CMD
			|| data->m_is_nurbs){   //张瑞，Ｇ31指令，数立即发下去
			// || m_channel_state->single_line_mode) {  //张瑞 ，单段并不会影响圆弧过度模块开启，单段也会提前编译 TR:CNCC-616 单段与连续执行至同一位置程序段，运行轨迹不相同
		// Skip transition and send data that is not sent
		if (m_previous_data_exist) {
			res = SendCompileData(&m_data1); //Send the last data
			if (res != ERROR_NONE) return res;
			m_previous_data_exist =false;
		}
		res = SendCompileData(data);		//Sent the current data
		return res;
	}

	/* If not skipped, start the transition process */
	//save current data and import the path data
	memcpy(&m_data0, data, sizeof(CompileData));
	m_data0.SavePathToData();

	/* Check whether current data needs to be transit */
	if (m_data0.interpolation_flag != 1) { // if it is none-interpolated data
		if (m_previous_data_exist) {	   // send the previous unsent data if exist
			res = SendCompileData(&m_data1);
			if (res != ERROR_NONE) return res;
			m_previous_data_exist = false;
		}
		res = SendCompileData(&m_data0);	// send current data
		if (res != ERROR_NONE) return res;
		// if current data is the last data, then reset this process
		if (m_data0.over_flag == 1) Reset();
		return res;
	}

	/* Check whether to wait or to begin transition */
	if (!m_previous_data_exist) { //Wait if there is no previous data
		memcpy(&m_data1, &m_data0, sizeof(CompileData));  // move the current data to the previous one
		m_previous_data_exist = true; // set existing indicator true to begin transition next time
		return res;
	}

	/* Begin transition */
	// Meet the requirement2 to transit
	if (m_data1.feed_info.speed_ctrl_mode != ACCURATE_STOP_MODE
			&& m_channel_config->machining_mode == 0) {
		if (m_data0.interpolation_type != G01
				|| m_data1.interpolation_type != G01) {
			m_transition = m_circle_transition; // Currently Bezier transition doesn't support transition between non-line
		} else {
			SetTransitionType();	//if data are all lines, reset transition type to user designation
		}

		Vector start_tan = m_data1.path->get_end_tangent();
		Vector end_tan = m_data0.path->get_start_tangent();
		double tran_angle = GetAngle(-start_tan, end_tan);
		bool trans_complete = false;
		// 2017.5.31 Tan Shiyong 001: for CNCC-575，修正过渡角度判断条件。原来判断方法不能去除0度和180度两种极端条件
//		if (!(tran_angle < m_channel_config->arc_trans_angle_low ||
//								tran_angle > m_channel_config->arc_trans_angle_high)) {
		if (tran_angle > m_channel_config->arc_trans_angle_low + 1e-8 &&
						tran_angle < m_channel_config->arc_trans_angle_high - 1e-8) {  //check if it meets the transition angle requirement
		//2017.5.31 Tan Shiyong 001: END.
#ifndef RUN_ON_X86
			double cycle = *(GetSysVar("CH_INTERPOLATE_CYCLE",m_channel_index).d_ptr);// unit: us
			double* max_acc = GetSysVar("A_MAX_AXIS_ACC",m_channel_index).d_ptr; // unit:m/s2
#else
			double cycle = 1000; // 1ms
			double max_acc[3] = {1.5,1.5,1.5};
#endif
			m_transition->SetCycleTime(cycle); // update the interpolation cycle in the module of transition.
			m_transition->SetMaxAcc(max_acc);
			res = m_transition->Transit(&m_data1, &m_data0, &m_transition_data, trans_complete); // Do transition
			if (res != ERROR_NONE) return res;
		}
		if (trans_complete) {	// if transition succeeded and completed, send the data1 and transition data, and move data0 to data1
			m_previous_data_exist = true;
			//if (m_data1.path->GetLength() > 1e-10) { // Check whether the length of data1 after transition, 无法检测圆弧在完成转接后是否只是一个点而不是一个圆。
			//修改判断方式，之前的判断对于直线有效，对于圆弧，当前段由于过度应该是个点，却存在整圆  张瑞 2017.6.21
			double JudgeDistance = 0.0;
			Vector start_Point=m_data1.path->get_start_point();
			Vector end_Point=m_data1.path->get_end_point();
			for(int i=0; i<3; i++) {
				JudgeDistance += pow(end_Point[i] - start_Point[i], 2);
			}
			JudgeDistance = sqrt(JudgeDistance);
			////张瑞 2017.6.21
			if (JudgeDistance > 1e-10) {
				//前一段有转接,圆弧过度段有转接，设置转接标志。
				if (m_data1.b_spline_mov_data.b_spline_n != 102) {
					m_data1.b_spline_mov_data.b_spline_n = 102; //张瑞，利用样条控制点的数量来作为转接段的标记。  TR:CNCC-616 单段与连续执行至同一位置程序段，运行轨迹不相同
				}
				res = SendCompileData(&m_data1); // Send data1
				if (res != ERROR_NONE) return res;
			} else {
				delete m_data1.path;
				m_data1.path = NULL;
			}
			m_transition_data.b_spline_mov_data.b_spline_n = 101;//张瑞，利用样条控制点的数量来作为转接段的标记。 2017/8/8  TR:CNCC-616 单段与连续执行至同一位置程序段，运行轨迹不相同
			res = SendCompileData(&m_transition_data); // Send transition data
			if (res != ERROR_NONE) return res;
			m_data0.b_spline_mov_data.b_spline_n = 102; //张瑞，利用样条控制点的数量来作为转接段的标记。如果有转接，后一段过度要重新标记一下,防止最后一段长度计算错误
			memcpy(&m_data1, &m_data0, sizeof(CompileData));
			return res;
		}
	}
	res = SendCompileData(&m_data1); // if transition failed, send data1 and move data0 to data1
	if (res != ERROR_NONE) return res;
	memcpy(&m_data1, &m_data0, sizeof(CompileData));
	return res;
}

void TransitionProcess::SetTransitionType() {
	if (m_channel_config->trans_type == CIRCLE_TRANSITION) {
		m_transition = m_circle_transition;
	} else {
		m_transition = m_bezier_transition;
	}
}

int TransitionProcess::SendCompileData(CompileData* data) {
	int res = ERROR_NONE;
	res = m_protection_zone_limit->DoProtectionZoneLimit(data, true);
	if (res != ERROR_NONE) return res;

	res = m_protection_zone_limit->CheckSoftLimit(data);
	if (res != ERROR_NONE) return res;
	res = OutputData(data, m_arg0);
	return res;
}

