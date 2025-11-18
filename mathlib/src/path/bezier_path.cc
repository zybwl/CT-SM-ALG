/**Copyright(C) 2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file bezier_path.h
 * @author Tan Shiyong
 * @date 2017-3-2
 * @brief This source file contains the realization of BezierPath Class
 */

#include "bezier_path.h"

namespace mathlib {
//construction function of class BezierPath
BezierPath::BezierPath(Vector* control_points) {
	//m_control_points = new Vector[6];
	m_control_points = control_points;
};

//deconstruct a BezierPath
BezierPath::~BezierPath() {
	if ( m_control_points != NULL) {
		delete [] m_control_points;
	}
}

//get the control points
Vector* BezierPath::GetControlPoints() const {
	return m_control_points;
}

//Clone a bezierpath
BezierPath* BezierPath::Clone() const {
	return new BezierPath(m_control_points);
}

//Translate a bezierpath along a vector
BezierPath* BezierPath::Translate(const Vector& vector) {
	for(int i = 0; i < 6; i++) {
		m_control_points[i] += vector;
	}
	return this;
}

//Get the position of the point specified by param
Vector BezierPath::GetPosByParam(double param) const {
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

//Get Bezier ID
int BezierPath::GetId() const{
	return BEZIER_ID;
}

//Get the start point
const Vector& BezierPath::get_start_point() const{
	return m_control_points[0];
}

const Vector& BezierPath::get_end_point() const {
	return m_control_points[5];
}
}
