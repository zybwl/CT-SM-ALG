/**Copyright(C) 2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file transition_process.h
 * @author tanshiyong
 * @date 2017.3.3
 * @brief 本头文件包含BezierTransition类的realization
 * this class is used to realize the process of transition.
 */

#include "bezier_transition.h"
#include <math.h>
#include "math_common.h"
#include "path.h"
#include "bezier_path.h"
using namespace mathlib;

//Construction function
BezierTransition::BezierTransition(NCCSMChannelConfig* channel_config):
		m_channel_config(channel_config) {};

int BezierTransition::Transit(CompileData* dataB, CompileData* dataC, CompileData* transition_data, bool& trans_complete) {
	trans_complete = false;
	if (dataB->interpolation_type == G01 && dataC->interpolation_type == G01) {
		return Line2LineTransition(dataB, dataC, transition_data, trans_complete);
	} else { // Currently, Bezier transition support transition between two lines only.
		return ERROR_NONE;
	}
}

int BezierTransition::Line2LineTransition(CompileData* dataB,CompileData* dataC, CompileData* transition_data, bool& trans_complete) {
	int res = ERROR_NONE;
	trans_complete = false;

	Vector pointA, pointB, pointC;
    if (fabs(dataB->path->GetLength()) < 1e-8
            || fabs(dataC->path->GetLength()) < 1e-8) {
        return res;	// if the length is 0, then cancel transition.
    }
	pointA = dataB->path->get_start_point();
	pointB = dataB->path->get_end_point();
	pointC = dataC->path->get_end_point();

	Vector* control_points; //control_points of Bezier Curve
	control_points = BezierCornering(pointA, pointB, pointC);
	m_max_bezier_speed = MaxBezierSpeed(control_points);
//	Vector mid_point = GetPoint(control_points, .5);
//	double mid_dist = (mid_point - control_points[0]).norm();
//	double interpolate_dist = min(min(dataB->feed_info.usr_target_feed_speed / 1000 /60, m_max_bezier_speed),
//			dataC->feed_info.usr_target_feed_speed / 1000 /60) * m_cycle / 1000000;
//	if (mid_dist < interpolate_dist)
//		return res; // the middle distance is less than the interpolation distance, then cancel the bezier transition.

	if (!CheckEfficiency(control_points, pointB)) {
	    return res; // if fail the efficiency check, then cancel bezier transition
	}
	// Bezier cornering completed, modify dataB and dataC according to the Bezier curve
	for (int i = 0; i < 3; i++) {
		dataB->axis_mov_data.dest_pos[i] = control_points[0][i];
	}
	// Reset path of dataB and dataC
	dataB->path->SetEndPoint(control_points[0], true);
	dataB->path->CompletePathInfo();
	dataC->path->SetStartPoint(control_points[5],true);
	dataC->path->CompletePathInfo();
	// Create transition data
	memcpy(transition_data, dataB, sizeof(CompileData));
	transition_data->interpolation_flag = 1;
	transition_data->interpolation_type = G05_1_1; 		//Bezier type
	transition_data->path = new BezierPath(control_points);
	for (int i = 0; i < 3; i++) {
		transition_data->axis_mov_data.dest_pos[i] = control_points[5][i];
	}
	for (int i = 0; i < 6; i++) {
		transition_data->b_spline_mov_data.control_point[i] = control_points[i];
	}
	transition_data->tool_compensation_info.insert_line_no++;
	transition_data->axis_mov_data.mask |= 7;  // To enable axis movement.
	transition_data->axis_mov_data.dist = 0;  // Set the distance as 0 in order to keep the transferring speed constant.
	trans_complete = true;
	return res;
}

inline double BezierTransition::min(double x, double y) {
	return (x < y) ? x : y;
}

double BezierTransition::GetAngle(Vector vector1, Vector vector2) {
	double cosa;
	cosa = vector1 * vector2 / (vector1.norm() * vector2.norm());
	if (fabs(cosa - 1) < 1e-6) {
		return 1.0e-16;
	} else {
		return my_acos(cosa);
	}
}

double BezierTransition::CalculateCurveParam(double angle) {
	return -0.0418 * pow(angle, 3) + 0.1366 * pow(angle, 2) + 0.4156 * angle + 0.0114;
}

Vector* BezierTransition::BezierCornering(Vector pointA, Vector pointB, Vector pointC) {
	Vector direct_BA, direct_BC;
	double length_BA, length_BC;
	length_BA = (pointA - pointB).norm();
	length_BC = (pointC - pointB).norm();
	direct_BA = (pointA - pointB) / length_BA;
	direct_BC = (pointC - pointB) / length_BC;

	double angleABC;
	angleABC = GetAngle(direct_BA, direct_BC);

	//Dertermine the parameter n of bezier curve according to angleABC
	double n;
	n = CalculateCurveParam(angleABC);
	//Determine the parameter d of bezier curve according to the deviation setting
	double d;
	d = 32 * m_channel_config->arc_trans_err / ((7 * n + 16) * sqrt(2 + 2 * cos(angleABC)));
	// Calculate the transition length
	double L, L_upperbound;
	L = (2 * n + 1) * d;
	L_upperbound = min(length_BA, length_BC) * trans_len_ratio;
	if (L > L_upperbound) {
		d = L_upperbound / (2 * n + 1);
	}
	// Calculate the parameter of bezier curve
	double c;
	c = n * d;
	//get all the control points of bezier curve
	Vector* control_points = new Vector[6];
	control_points[0] = pointB + direct_BA * (2 * c + d);
	control_points[5] = pointB + direct_BC * (2 * c + d);
	control_points[1] = control_points[0] - direct_BA * c;
	control_points[4] = control_points[5] - direct_BC * c;
	control_points[2] = control_points[0] - direct_BA * c * 2;
	control_points[3] = control_points[5] - direct_BC * c * 2;

	return control_points;
}

Vector BezierTransition::GetPoint(Vector* control_points, double param) {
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
	return control_points[0] * param_vect[0] * comp_param_vect[0] * 1  +
		control_points[1] * param_vect[1] * comp_param_vect[1] * 5  +
		control_points[2] * param_vect[2] * comp_param_vect[2] * 10 +
		control_points[3] * param_vect[3] * comp_param_vect[3] * 10 +
		control_points[4] * param_vect[4] * comp_param_vect[4] * 5  +
		control_points[5] * param_vect[5] * comp_param_vect[5] * 1 ;
}

bool BezierTransition::CheckEfficiency(Vector* control_points, Vector trans_point) {
	double appro_length = (GetPoint(control_points, .5) - control_points[0]).norm() * 2; //the approximate length of bezier curve
	double Bezier_trans_time = appro_length / m_max_bezier_speed; // the transition time of bezier curve
	double origin_trans_length = (trans_point - control_points[0]).norm();
	double trans_angle = GetAngle(trans_point - control_points[0], control_points[5] - trans_point);
	double max_acc = min(m_max_acc[0], min(m_max_acc[1], m_max_acc[2])) ;
	double max_origin_speed = max_acc * m_cycle / 1000000 / 2 / sin(trans_angle / 2);
	double origin_trans_time = (sqrt(2 * max_acc * origin_trans_length + pow(max_origin_speed, 2)) - max_origin_speed) / max_acc * 2;
	return !(Bezier_trans_time > origin_trans_time && trans_angle > 179 * PI / 180);  // this situation would happens when the angle is very small.
																					//TODO: check whether the 1 degree is reasonable
}

double BezierTransition::MaxBezierSpeed(Vector* control_points) {
	// get the maximum curve rate of bezier curve
	double param = .5;
	double comp_param = 1 - param;
	double param_vect[5];
	double comp_param_vect[5];
	Vector diff_control_points[5];
	Vector diff_diff_control_points[4];
	param_vect[0] = 1;
	comp_param_vect[4] = 1;
	for (int i = 3; i >= 0; i--) {
		comp_param_vect[i] = comp_param_vect[i + 1] * comp_param;
	}
	for (int i = 1; i <= 4; ++i) {
		param_vect[i] = param_vect[i - 1] * param;
	}
	for (int i = 0; i <= 4; ++i) {
		diff_control_points[i] = control_points[i + 1] - control_points[i];
	}
	for (int i = 0; i <= 3; ++i) {
		diff_diff_control_points[i] = control_points[i+2] -control_points[i+1] * 2.0 + control_points[i];
	}
	Vector diff_bezier =   diff_control_points[0] * param_vect[0] * comp_param_vect[0] * 5  +
							diff_control_points[1] * param_vect[1] * comp_param_vect[1] * 20 +
							diff_control_points[2] * param_vect[2] * comp_param_vect[2] * 30 +
							diff_control_points[3] * param_vect[3] * comp_param_vect[3] * 20 +
							diff_control_points[4] * param_vect[4] * comp_param_vect[4] * 5;
	Vector diff_diff_bezier =  diff_diff_control_points[0] * param_vect[0] * comp_param_vect[1] * 20 +
								diff_diff_control_points[1] * param_vect[1] * comp_param_vect[2] * 60 +
								diff_diff_control_points[2] * param_vect[2] * comp_param_vect[3] * 60 +
								diff_diff_control_points[3] * param_vect[3] * comp_param_vect[4] * 20;
	double max_curvature = diff_bezier.cross(diff_diff_bezier).norm() / pow(diff_bezier.norm(),3);
	return sqrt(m_channel_config->max_centripetal_acc / max_curvature);
}

