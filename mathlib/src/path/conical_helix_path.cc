/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file conical_helix_path.cc
 * @author 陈晓颖
 * @date 2013-12-30
 * @brief 本头文件包含圆锥螺线类的定义
 * 圆锥螺线可以看作螺线和沿着圆锥轴运动的直线的的叠加运动
 */
#include "conical_helix_path.h"

namespace mathlib {

ConicalHelixPath::ConicalHelixPath(const Vector& start_point,
					   	   	   	   const Vector& end_point,
					   	   	   	   const Vector& center,
					   	   	   	   const Vector& arc_normal,
					   	   	   	   const Vector& axe,
					   	   	   	   double rev) : m_end_point(end_point) {
	m_spiral_path = new SpiralPath(start_point, end_point - axe, center, arc_normal, rev);

	//计算圆锥
	m_axe_length = axe.norm();
	m_axe_dir /= m_axe_length;
	if(m_spiral_path->m_angle > kZeroDouble) {
		m_line_angle_ratio = m_axe_length / m_spiral_path->m_angle;
	}
	else {
		//用-1.0代替无穷大，避免除零
		m_line_angle_ratio = -1.0;
	}
	m_length = 0.0;
	m_is_select_calc = false;
}
ConicalHelixPath::	ConicalHelixPath(const Vector& start_point,
  	     	 	 	 	 	 	 	 const Vector& end_point,
									 const Vector& center,
									 const Vector& arc_normal,
									 double radius_increment_per_rev,
									 const Vector& axe,
									 bool& is_success,
									 double spiral_error) : m_end_point(end_point) {
	is_success = false;

	//构造组成圆锥螺旋线的螺线
	m_spiral_path = new SpiralPath(start_point, end_point, center, arc_normal, radius_increment_per_rev, is_success, spiral_error);

	if(is_success) {
		//计算圆锥
		m_axe_length = axe.norm();
		m_axe_dir /= m_axe_length;
		if(m_spiral_path->m_angle > kZeroDouble) {
			m_line_angle_ratio = m_axe_length / m_spiral_path->m_angle;
		}
		else {
			//用-1.0代替无穷大，避免除零
			m_line_angle_ratio = -1.0;
		}
		m_length = 0.0;
		m_is_select_calc = false;
	}
}
ConicalHelixPath::~ConicalHelixPath() {
	if(m_spiral_path != NULL) {
		delete m_spiral_path;
	}
}
//复制一个路径实例
ConicalHelixPath* ConicalHelixPath::Clone() const {
	ConicalHelixPath* conical_helix_path = new ConicalHelixPath();
	//复制成员变量
	conical_helix_path->m_end_point = m_end_point;
	conical_helix_path->m_axe_dir = m_axe_dir;
	conical_helix_path->m_axe_length = m_axe_length;
	conical_helix_path->m_is_select_calc = m_is_select_calc;
	conical_helix_path->m_length = m_length;
	conical_helix_path->m_line_angle_ratio = m_line_angle_ratio;
	conical_helix_path->m_spiral_path = m_spiral_path->Clone();

	return conical_helix_path;
}
//将曲线沿一向量平移
ConicalHelixPath* ConicalHelixPath::Translate(const Vector& vector) {
	m_spiral_path->Translate(vector);
	m_end_point += vector;
	return this;
}
//指定平面法向量，将曲线上每个点沿切线垂直的方向平移指定的距离
ConicalHelixPath* ConicalHelixPath::Translate(const Vector& normal, double distance, int& result) {
	//TODO：函数待完善
	return this;
}
//得到路径的长度
double ConicalHelixPath::GetLength() {
	if(m_is_select_calc) {
		return m_length;
	}
	else {
		CompletePathInfo();
		m_is_select_calc = true;
		return m_length;
	}
}
//根据曲线参数（长度）获取曲线上点的位置
Vector ConicalHelixPath::GetPosByParam(double param) const {
	//TODO：待完善
	Vector pos;
	return pos;
}
//根据路径的长度计算对应的位置坐标
Vector ConicalHelixPath::GetPosByLength(double length) const {
	//首先根据圆锥螺旋线的长度计算旋转角度
	//TODO：待完善
	//如果半径和直线长度都是零，则圆锥螺旋线为一个点，直接返回终点
	Vector pos;
	return pos;
}
//获取曲线参数的取值范围的集合
Set<double> ConicalHelixPath::GetRangeSet() {
	if(m_spiral_path->m_angle > kZeroDouble) {
		return m_spiral_path->GetRangeSet();
	}
	else {
		//如果圆锥螺旋线的圆弧旋转角度为零，则直接返回直线轴的取值范围
		return Set<double>(0.0, m_axe_length);
	}
}
//将类的成员变量按照一定顺序存放到数组中
void ConicalHelixPath::GetMemberData(double data[]) const {
	//0～2为圆心数据
	m_spiral_path->m_center.output(data);
	//3~5为法向量数据
	m_spiral_path->m_normal.output(data + 3);
	//6为半径
	data[6] = m_spiral_path->m_radius;
	//7为张角
	data[7] = m_spiral_path->m_angle;
	//8为Q
	data[8] = m_spiral_path->m_radius_angle_ratio * TWO_PI;
}
//获取曲线参数的取值范围
double ConicalHelixPath::GetRange() {
	if(m_spiral_path->m_angle > kZeroDouble) {
		return m_spiral_path->m_angle;
	}
	else {
		//如果圆锥螺旋线的圆弧旋转角度为零，则直接返回直线轴的取值范围
		return m_axe_length;
	}
}
//计算路径的可选参数
void ConicalHelixPath::CompletePathInfo() {
	//如果可选参数已经计算，直接返回
	if(m_is_select_calc) {
		return;
	}
	//圆锥曲线长度l为 Q * sqrt(t^2 + a^2) / (2 * PI)的积分，其中t = theta + 2 * PI * R0 / Q， theta为旋转角度变量，
	//a = 1 + square_line_axis_length * 4 * PI^2 / ((Q * THETA)^2),THETA为旋转的总角度
	//R0为初始的半径长度。积分后得到的表达式F(t) = Q * (t * sqrt(t^2 + a^2) + a^2 * ln(t + sqrt(t^2 + a^2))) / (4 * PI)。
	//l = F(te) - F(t0)， t0 = 2 * PI * R0 / Q, te = THETA + 2 * PI * R0 / Q
	double a = 1 + 4.0 * pow(m_axe_length * PI, 2) /
			pow(m_spiral_path->m_radius_angle_ratio * m_spiral_path->m_angle / (TWO_PI) ,2);
	double Q_d_4PI = fabs(m_spiral_path->m_radius_angle_ratio) / 2.0;	//Q / (4 * PI)
	//2 * PI * R0 / Q
	double t0 = m_spiral_path->m_radius / m_spiral_path->m_radius_angle_ratio;
	double te = m_spiral_path->m_angle + t0;
	double square_a = a * a;
	double sqrt_x0 = sqrt(t0 * t0 + square_a);
	double sqrt_xe = sqrt(te * te + square_a);
	m_length = Q_d_4PI * (te * sqrt_xe - t0 * sqrt_x0  + square_a * (log(te + sqrt_xe) - log(t0 + sqrt_x0)));
	m_is_select_calc = true;
}
//设置起点坐标
bool ConicalHelixPath::SetStartPoint(const Vector& point, bool is_point_on_path) {
	//TODO：待完善
	return false;
}
//设置终点坐标
bool ConicalHelixPath::SetEndPoint(const Vector& point, bool is_point_on_path) {
	//TODO：待完善
	return false;
};
}

