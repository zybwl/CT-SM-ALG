/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file cuboid.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含长方体区域类的实现
 *
 */
#include "cuboid.h"
#include "flat_surface.h"
#include "line_path.h"

namespace mathlib {
//通过指定长方体的体对角线上的两个点坐标构造长方体
Cuboid::Cuboid(double x1, double y1, double z1, double x2, double y2, double z2, bool& is_sucess) {
	Vector bottom_left(x1, y1, z1);
	Vector top_right(x2, y2, z2);
	SetLimit(bottom_left, top_right, is_sucess);
}
//根据长方体对角线上的两个点坐标构造长方体
Cuboid::Cuboid(Vector& bottom_left, Vector& top_right, bool& is_sucess) {
	SetLimit(bottom_left, top_right, is_sucess);
}
//根据长方体对角线上的两个点坐标构造长方体
Cuboid::Cuboid(double bottom_left[], double top_right[], bool& is_sucess) {
	Vector v_bottom_left(bottom_left);
	Vector v_top_right(top_right);
	SetLimit(v_bottom_left, v_top_right, is_sucess);
}
//析构函数
Cuboid::~Cuboid() {
	for(int i=0; i<6; i++) {
		if(m_face[i] != NULL) {
			delete m_face[i];
			m_face[i] = NULL;
		}
	}
}
//判断点是否在区域内
bool Cuboid::IsInside(const Vector& point, double deviation) {
	for(int i=0; i<6; i++) {
		//点不在面的正向即返回点不在区域内
		if(!m_face[i]->IsInFront(point, deviation)) {
			return false;
		}
	}
	return true;
}
//得到路径在长方体内部的集合
Set<double> Cuboid::GetInsidePart(Path* path, double deviation) {
	//长方体六个平面的前方表示指向长方体内部的法向量的方向
	Set<double> set(m_face[0]->GetFrontPart(path, deviation));
	for(int i=1; i<kSurfaceNum; i++) {
		set &= m_face[i]->GetFrontPart(path, deviation);
	}
	return set;
}
//设置长方体区域的边界
inline void Cuboid::SetLimit(Vector& bottom_left, Vector& top_right, bool& is_sucess) {
	is_sucess = false;

	/************************************************************************
	 * 设长方体的八个顶点为A，B，C，D；E，F，G，H
	 * 对角线为AG
	 ************************************************************************/
	double x1 = bottom_left.x();
	double y1 = bottom_left.y();
	double z1 = bottom_left.z();
	double x2 = top_right.x();
	double y2 = top_right.y();
	double z2 = top_right.z();

	for(int i=0; i<kSurfaceNum; i++) {
		m_face[i] = NULL;
	}
	//用平行于x，y，z轴的直线构成长方体，则对角线AG不应该平行于任何一个坐标轴
	//用平行于x，y，z轴的直线构成长方体，则对角线AG不应该平行于任何一个坐标轴
	if(fabs(x1 - x2) < kZeroDouble) {
		return;
	}
	if(fabs(y1 - y2) < kZeroDouble) {
		return;
	}
	if(fabs(z1 - z2) < kZeroDouble) {
		return;
	}

	//根据两个对角线构造6个平面
	if(x2 > x1) {
		m_face[0] = new FlatSurface(bottom_left, Vector(1.0, 0.0, 0.0));
		m_face[3] = new FlatSurface(top_right, Vector(-1.0, 0.0, 0.0));
	}
	else {
		m_face[0] = new FlatSurface(bottom_left, Vector(-1.0, 0.0, 0.0));
		m_face[3] = new FlatSurface(top_right, Vector(1.0, 0.0, 0.0));
	}
	if(y2 > y1) {
		m_face[1] = new FlatSurface(bottom_left, Vector(0.0, 1.0, 0.0));
		m_face[4] = new FlatSurface(top_right, Vector(0.0, -1.0, 0.0));
	}
	else {
		m_face[1] = new FlatSurface(bottom_left, Vector(0.0, -1.0, 0.0));
		m_face[4] = new FlatSurface(top_right, Vector(0.0, 1.0, 0.0));
	}
	if(z2 > z1) {
		m_face[2] = new FlatSurface(bottom_left, Vector(0.0, 0.0, 1.0));
		m_face[5] = new FlatSurface(top_right, Vector(0.0, 0.0, -1.0));
	}
	else {
		m_face[2] = new FlatSurface(bottom_left, Vector(0.0, 0.0, -1.0));
		m_face[5] = new FlatSurface(top_right, Vector(0.0, 0.0, 1.0));
	}
	is_sucess = true;
}
}
