/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file line.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含直线类的定义
 *
 */
#include "line.h"

namespace mathlib {

Line::Line(const Vector& point, const Vector& direction) {
	m_point = point;
	m_direction = direction;
}
//将直线沿一向量平移
Line* Line::Translate(const Vector& vector) {
	m_point += vector;
	return this;
}
//指定平面法向量，将直线沿线上每一个点的切线的垂线方向平移指定的距离
Line* Line::Translate(const Vector& normal, double distance) {
	Vector trans_vector = normal.cross(m_direction);
	trans_vector *= distance;
	m_point += trans_vector;

	return this;
}
}
