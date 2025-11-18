/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file b_spline_path.cc
 * @author LiKangNing
 * @date 2017-1-13
 * @brief 本头文件包含直线路径类的定义
 *
 */
#include <assert.h>
#include <stddef.h>
#include <iostream>
#include "nurbs_path.h"

namespace mathlib {

//构造函数
NurbsPath::NurbsPath(int p,int n,double* knot_vector,double* weight_vector,Vector* control_point){

	m_u = 0;
	m_p = p;
	m_n = n;
	m_length =0;
	m_weight_vector=weight_vector;
	m_knot_vector = knot_vector;
	m_control_point = control_point;
	m_start_tangent.set_value(0,0,0);
	m_end_tangent.set_value(0,0,0);
}

//析构函数
NurbsPath::~NurbsPath(){

}

//复制一个路径实例
NurbsPath* NurbsPath::Clone() const {
	return new NurbsPath(m_p,m_n,m_knot_vector,m_weight_vector,m_control_point);
}

//将B样条沿一指定的向量平移
NurbsPath* NurbsPath::Translate(const Vector& vector) {

	for(int i = 0;i<=m_n;i++){
		m_control_point[i] += vector;
	}

	return this;
}

//指定平面法向量，将B样条上每个点沿切线垂直的方向平移指定的距离
NurbsPath* NurbsPath::Translate(const Vector& normal, double distance, int& result) {
	//B样条暂不支持此功能

	result = 1;

	return this;
}
//得到路径的长度
//void NurbsPath::SetLength(double length) {
	//自适应辛普森计算曲线长
//	 m_length = length;
//}
//得到路径的长度
double NurbsPath::GetLength() {
	//自适应辛普森计算曲线长
	return 0;
}
//三次B样条曲线上点的位置
Vector NurbsPath::GetPosByParam(double param) const{
	Vector position;//坐标值
	position.set_value(0,0,0);
	return position;
}
//根据的直线长度计算对应的位置坐标
Vector NurbsPath::GetPosByLength(double length) const {
	//B样条可通过迭代得到这个长度，但求解计算量太大

	Vector pos;
	pos.set_value(0,0,0);
	return pos;
}

//设置起点坐标
bool NurbsPath::SetStartPoint(const Vector& point, bool is_point_on_path) {
	//B样条不支持该功能

	return false;
}

//设置终点坐标
bool NurbsPath::SetEndPoint(const Vector& point, bool is_point_on_path) {
	//B样条不支持该功能

	return false;
}

//计算B样条的可选参数
void NurbsPath::CompletePathInfo(){
	//B样条暂无可选参数

}

//将类的成员变量按照一定顺序存放到数组中。B样条目前不支持此功能
void NurbsPath::GetMemberData(double data[]) const{

}

//获取B样条起点切线方向
const Vector& NurbsPath::get_start_tangent() const{
	return m_start_tangent;
}

//获取B样条终点切线方向
const Vector& NurbsPath::get_end_tangent() const{
	return m_end_tangent;
}
//根据给定坐标计算对应的参数值。B样条目前不支持此功能
double NurbsPath::CalcParamForPos(const Vector& pos){

	return 0;
}


}//namespace
