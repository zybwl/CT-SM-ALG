/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file line_path.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含直线路径类的定义
 *
 */
#include <assert.h>
#include <stddef.h>
#include "line_path.h"

namespace mathlib {
LinePath::LinePath(const Vector& start_point, const Vector& end_point) {
	m_start_point = start_point;
	m_end_point = end_point;
	calc_direction();
}
LinePath::LinePath(const Vector& start_point, const Vector& direction, bool has_length, double length) {
	m_start_point = start_point;
	m_direction = direction;

	if(!has_length) {
		m_end_point = m_start_point;
		m_length = 0.0;
	}
	else {
		m_end_point = m_start_point + direction * length;
		m_length = length;
	}
	m_is_select_calc = true;
}
LinePath::LinePath(const Vector& start_point, const Vector& end_point, const Vector& direction) {
	m_start_point = start_point;
	m_end_point = end_point;
	m_direction = direction;
	m_length = 0.0;
	m_is_select_calc = false;
}
//复制一个路径实例
LinePath* LinePath::Clone() const {
	return new LinePath(m_start_point, m_end_point, m_direction);
}
//将直线沿一指定的向量平移
LinePath* LinePath::Translate(const Vector& vector) {
	m_start_point += vector;
	m_end_point += vector;

	return this;
}
//指定平面法向量，将直线上每个点沿切线垂直的方向平移指定的距离
LinePath* LinePath::Translate(const Vector& normal, double distance, int& result) {
	Vector trans_vector = normal.cross(m_direction);
	trans_vector *= distance;

	m_start_point += trans_vector;
	m_end_point += trans_vector;

	result = 0;
	return this;
}
//得到路径的长度
inline double LinePath::GetLength() {
	if(!m_is_select_calc) {
		CompletePathInfo();
		m_is_select_calc = true;
	}
	return m_length;
}
//根据的直线长度计算对应的位置坐标
Vector LinePath::GetPosByLength(double length) const {
	Vector pos(m_start_point + m_direction * length);
	return pos;
}
//计算直线的可选参数
void LinePath::CompletePathInfo() {
	//如果可选参数已经计算，直接返回
	if(m_is_select_calc) {
		return;
	}
	m_length = 0.0;
	for(int i=0; i<3; i++) {
		m_length += pow(m_end_point[i] - m_start_point[i], 2);
	}
	m_length = sqrt(m_length);
}
//将类的成员变量按照一定顺序存放到数组中
void LinePath::GetMemberData(double data[]) const {
	//0～2为直线单位方向向量数据
	m_direction.output(data);
}
//设置起点坐标
bool LinePath::SetStartPoint(const Vector& point, bool is_point_on_path) {
	m_start_point = point;
	//重新设置了起点坐标，其他的几何信息需要重新计算
	m_is_select_calc = false;
	if(!is_point_on_path) {
		//如果给定的点不在直线上，则重新计算直线斜率
		calc_direction();
	}
	return true;
}
//设置终点坐标
bool LinePath::SetEndPoint(const Vector& point, bool is_point_on_path) {
	m_end_point = point;
	//重新设置了终点坐标，其他的几何信息需要重新计算
	m_is_select_calc = false;
	if(!is_point_on_path) {
		//如果给定的点不在直线上，则重新计算直线斜率
		calc_direction();
	}
	return true;
}
//根据给定坐标计算对应的参数值，要求给定坐标必须在直线上，否则返回的结果为错误结果
double LinePath::CalcParamForPos(const Vector& pos) {
	Vector vector_to_start = pos - m_start_point;
	double param = vector_to_start * m_direction;
	return param;
}
}
