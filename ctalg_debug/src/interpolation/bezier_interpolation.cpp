/**Copyright(C) 2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file:	bezier_interpolation.h
 * @author: tanshiyong
 * @date: 	2017-3-9
 * @brief: 	本头文件包含Bezier插补类。继承自父类InterpolationAlgorithm。*/

#include "bezier_interpolation.h"

void BezierInterpolation::Init() {
	m_param0 = 0;
	m_param1 = 0;
	is_finished = false;
	m_trajectory_index = m_channel_config->axis_number;
}

void BezierInterpolation::ComputeGeometry() {
	m_control_points = m_geometry->end_data->b_spline_mov_data.control_point;
	if (fabs(m_param0) < 1e8) is_finished = false;
}

int32_t BezierInterpolation::PlanVelocity(double target_feed_rate, double end_feed_rate, bool is_tapping_mode) {
	// the interpolation speed is kept as the same as the last line
	m_dynamic_info[m_trajectory_index]->f = m_dynamic_info[m_trajectory_index]->last_fe;
	m_dynamic_info[m_trajectory_index]->fs = m_dynamic_info[m_trajectory_index]->f;
	m_dynamic_info[m_trajectory_index]->fe = m_dynamic_info[m_trajectory_index]->f;
	return NULL;
}

void BezierInterpolation::Interpolate(LineData* data) {
	m_dynamic_info[m_trajectory_index]->current_l = m_dynamic_info[m_trajectory_index]->f * m_channel_config->interpolation_cycle / 1e6;
	ComputePosition(m_dynamic_info[m_trajectory_index]->current_l, data);
	if (m_param1 > 1 - 1e-8) {
		is_finished = true;
		Vector point0 = Bezier(m_param0);
		Vector point1 = Bezier(1);
		m_dynamic_info[m_trajectory_index]->left_dist = (point1 - point0).Norm();
		m_dynamic_info[m_trajectory_index]->left_time = m_dynamic_info[m_trajectory_index]->left_dist
				/ m_dynamic_info[m_trajectory_index]->f;
		m_param0 = 0;
		m_param1 = 0;
	}
}

bool BezierInterpolation::IsInterpolationFinished() {
	if (is_finished) {
		return true;
	} else {
		return false;
	}
}

bool BezierInterpolation::HasReachedEnd() {
	return IsInterpolationFinished();
}

void BezierInterpolation::ComputePosition(double current_l, LineData* data) {
	if (fabs(m_param1) < 1e-8 ) { //the first point to be interpolated
		double current_l0 = current_l; // the first length to be interpolated on Bezier Curve
//		current_l0 -= m_dynamic_info[m_trajectory_index]->left_dist;
		current_l0 -= m_dynamic_info[m_trajectory_index]->left_time * m_dynamic_info[m_trajectory_index]->last_fe;
		if ( current_l0 > 1e-8) {
			// Get the param0 to next interpolation point
			GetParam(current_l0, 0, &m_param0);
		} else { // if the current_l0 is less than 0 TODO: Check why this situation happens
			m_param0 = 0;
		}
	} else {
		m_param0 = m_param1;
	}
	// Calculate the point to be interpolated in the next cycle
	Vector point_to_interpolate;
	point_to_interpolate = Bezier(m_param0);
	// Send out this point via moving it to data
	data->axis_mov_data.dest_pos[0] = point_to_interpolate.x();
	data->axis_mov_data.dest_pos[1] = point_to_interpolate.y();
	data->axis_mov_data.dest_pos[2] = point_to_interpolate.z();
	// calculate the point next to the point to be interpolated
	// this calculation is used to determined whether the next point should be interpolated or not
	GetParam(current_l, m_param0, &m_param1);
}

void BezierInterpolation::GetParam(double current_l, double param0, double* param1) {
	// get the approximate position via Taylor approximation
	double param_appr0, param_appr1;
	double step0, step1; //记录迭代步长信息，如果步长增大则说明迭代不收敛，需要二分处理
	step0 = current_l / DiffChordEquation(param0).Norm();
	param_appr0 = param0 + step0;
	double feval0, feval1;
	Vector dbezier;
	int times = 0;
//	 get the accurate position that meet tolerance specified by tol through Newton iteration.
	while(1) {
		feval0 = ChordEquation(current_l, param0, param_appr0);
		dbezier = Bezier(param_appr0) - Bezier(param0);
		step1 = feval0 / ((dbezier * DiffChordEquation(param_appr0)) /dbezier.Norm());
		if (fabs(step1) < fabs(step0)) { // 满足步长收敛，可以用牛顿迭代求解
			param_appr1 = param_appr0 + step1;
			feval1 = ChordEquation(current_l, param0, param_appr1);
			if (fabs(feval1 - feval0) < tol) {
				*param1 = param_appr1;
				break;
			}
			times ++;
			if (times > 10) {
				printf("Iteration times:%d\n",times);
				if (param_appr1 < 1 && param_appr1 > param_appr0) {
					*param1 = param_appr1;
				} else {
					Vector mid_point = Bezier(.5);
					double mid_dist = (mid_point - m_control_points[0]).Norm();
					*param1 = current_l / mid_dist * .5;  //由于牛顿迭代出现发散，取近似值代替
					if (*param1 > 1) {
						*param1 = 1;
					}
				}
				break;
			}
			param_appr0 = param_appr1;
			step0 = step1;
		} else { // 不满足步长收敛，假定无法在初值处求解，那么需要将插补长度二分
			double half_current_l = current_l / 2;
			double half_param_appr0;
			GetParam(half_current_l, param0, &half_param_appr0);
			GetParam(half_current_l, half_param_appr0, param1);
			break;
		}
	}
}

Vector BezierInterpolation::Bezier(double param) {
	double comp_param = 1 - param;
	double param_vect[6];
	double comp_param_vect[6];
	param_vect[0] = 1;
	comp_param_vect[5] = 1;
	for (int i = 4; i >= 0; i--) {
		comp_param_vect[i] = comp_param_vect[i + 1] * comp_param;
	}
	for (int i = 1; i <= 5; ++i) {
			param_vect[i] = param_vect[i - 1] * param;
	}
	return m_control_points[0] * param_vect[0] * comp_param_vect[0] * 1  +
		   m_control_points[1] * param_vect[1] * comp_param_vect[1] * 5  +
		   m_control_points[2] * param_vect[2] * comp_param_vect[2] * 10 +
		   m_control_points[3] * param_vect[3] * comp_param_vect[3] * 10 +
		   m_control_points[4] * param_vect[4] * comp_param_vect[4] * 5  +
		   m_control_points[5] * param_vect[5] * comp_param_vect[5] * 1 ;
}

double BezierInterpolation::ChordEquation(double current_l, double param0, double param1){
	Vector dBezier = Bezier(param1) - Bezier(param0);
	return current_l - dBezier.Norm();
}

Vector BezierInterpolation::DiffChordEquation(double param) {
	double comp_param = 1 - param;
	double param_vect[5];
	double comp_param_vect[5];
	Vector diff_control_points[5];
	param_vect[0] = 1;
	comp_param_vect[4] = 1;
	for (int i = 3; i >= 0; i--) {
		comp_param_vect[i] = comp_param_vect[i + 1] * comp_param;
	}
	for (int i = 1; i <= 4; ++i) {
		param_vect[i] = param_vect[i - 1] * param;
	}
	for (int i = 0; i <=4; ++i) {
		diff_control_points[i] = m_control_points[i + 1] - m_control_points[i];
	}
	Vector diff_bezier =   diff_control_points[0] * param_vect[0] * comp_param_vect[0] * 5  +
							diff_control_points[1] * param_vect[1] * comp_param_vect[1] * 20 +
							diff_control_points[2] * param_vect[2] * comp_param_vect[2] * 30 +
							diff_control_points[3] * param_vect[3] * comp_param_vect[3] * 20 +
							diff_control_points[4] * param_vect[4] * comp_param_vect[4] * 5;
	return diff_bezier;
}

//设置通道号
void BezierInterpolation::SetChannelIndex(int channel_index, NCCCTChannelConfig* channel_config) {
	m_channel_index = channel_index;
	m_channel_config = channel_config;
}
