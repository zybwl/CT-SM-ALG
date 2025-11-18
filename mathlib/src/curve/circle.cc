/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file circle.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含圆的函数定义
 *
 */
#include <assert.h>
#include "circle.h"

namespace mathlib {

Circle::Circle(const Vector& center, const Vector& normal, double radius) {
	m_center = center;
	m_normal = normal;
	m_radius = radius;
}
//将圆弧沿一向量平移
Circle* Circle::Translate(const Vector& vector) {
	m_center += vector;
	return this;
}
//指定圆弧平面，将圆弧沿线上每一个点的切线的垂线方向平移指定的距离
Circle* Circle::Translate(const Vector& normal, double distance) {
	//判断指定的旋转法向量与圆弧的旋转法向量是否与圆弧旋转方向矢量相同，如果相同，圆弧往外扩张，半径变大；
	//否则，圆弧向内收缩，半径变小
	if(normal == m_normal) {
		m_radius += distance;
	}
	else if(normal.is_opposite(m_normal)) {
		//圆弧往内收缩时收缩的距离不能大于半径
		assert(m_radius > distance);
		m_radius -= distance;
	}
	else {
		assert(false);
	}
	return this;
}
}
