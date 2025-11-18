/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file cylinder.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含圆柱体区域类的实现
 *
 */
#include "cylinder.h"

namespace mathlib {
///圆柱体构造函数
Cylinder::Cylinder(Vector& center, Vector& direction, double radius, double high) {
	//如果high为负值，将圆弧轴线方向倒转
	if(high < 0.0) {
		direction = - direction;
		high = -high;
	}
	m_bottom_face = new FlatSurface(direction, center);
	m_cylinder_face = new CylinderSurface(center, direction, radius);
	center = center + direction * high;
	direction = -direction;
	m_top_face = new FlatSurface(direction, center);
}
//圆柱体析构函数
Cylinder::~Cylinder() {
	delete_pointer<FlatSurface>(m_bottom_face);
	delete_pointer<FlatSurface>(m_top_face);
	delete_pointer<CylinderSurface>(m_cylinder_face);
}
//判断点是否在区域内
bool Cylinder::IsInside(const Vector& point, double deviation) {
	return (m_top_face->IsInFront(point, deviation) &&
			m_bottom_face->IsInFront(point, deviation) &&
			m_cylinder_face->IsInFront(point, deviation));
}
////得到路径在圆柱体内部的集合
Set<double> Cylinder::GetInsidePart(Path* path, double deviation) {
	Set<double> set(m_top_face->GetFrontPart(path, deviation));
	set &= m_bottom_face->GetFrontPart(path, deviation);
	set &= m_cylinder_face->GetFrontPart(path, deviation);
	return set;
}
}
