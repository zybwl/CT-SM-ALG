/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file spiral.cc
 * @author 陈晓颖
 * @date 2013-12-24
 * @brief 本头文件包含螺线路径类的定义
 * 螺线是指在一个平面内，随着旋转角度的增加，半径按照比例增加或者减小的圆弧线
 * 螺线的参数与圆弧的参数相似，为旋转角度的增函数。在旋转角度0<theta<180时，u = -cos(theta) + 1
 * 当旋转角度180<theta<360时，u = cos(theta) + 3
 */
/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file helix_path.h
 * @author 陈晓颖
 * @date 2013-12-24
 * @brief 本头文件包含螺线路径类的定义
 */
#include "spiral_path.h"

namespace mathlib {
//根据起点，终点，圆心和法向量构造螺线，并返回构造是否成功的结果
SpiralPath::SpiralPath(const Vector& start_point,
					   const Vector& end_point,
					   const Vector& center,
					   const Vector& normal,
					   double rev) : m_start_point(start_point), m_end_point(end_point), m_center(center), m_normal(normal) {
	double end_radius;
	//计算圆心到起点的半径，以及圆心到起点的向量和圆心到终点的向量的夹角
	if(!CalcBasicInfo(start_point, end_point, center, normal, end_radius)) {
		return;
	}
	//将螺线旋转的圈数计入
	m_angle += (rev * TWO_PI);

	if(m_angle > kZeroDouble) {
		m_radius_angle_ratio = (end_radius - m_radius) / m_angle;
	}
	else {
		//用-1.0标志螺线没有旋转角度，退化成一个点
		m_radius_angle_ratio = -1.0;
	}

	m_length = 0.0;
	m_is_select_calc = false;
}
//根据起点，终点，圆心和法向量构造螺线，并返回构造是否成功的结果
SpiralPath::SpiralPath(const Vector& start_point,
					   const Vector& end_point,
					   const Vector& center,
					   const Vector& normal,
					   double radius_increment_per_rev,
					   bool& is_success,
					   double spiral_error) : m_start_point(start_point), m_end_point(end_point), m_center(center), m_normal(normal) {
	is_success = false;
	double end_radius;
	//计算圆心到起点的半径，以及圆心到起点的向量和圆心到终点的向量的夹角
	if(!CalcBasicInfo(start_point, end_point, center, normal, end_radius)) {
		return;
	}

	//验证每旋转一周半径的增减值是否正确
	if(fabs(radius_increment_per_rev) > kZeroDouble) {
		double theo_angle_rev = (end_radius - m_radius) / radius_increment_per_rev;
		double act_angle_rev = m_angle / TWO_PI;
		//如果计算得到的张角小于零，说明给定的Q值错误，构造路径失败
		if(theo_angle_rev < 0.0) {
			return;
		}
		//比较螺线线旋转之后的角度和起点方向与终点方向的夹角是否在同一个方向，即相差2*PI
		double rev = theo_angle_rev - act_angle_rev;
		//取两个角度在0~0.5范围内的差值
		if(rev > floor(rev) + 0.5) {
			rev = ceil(rev);
		}
		else {
			rev = floor(rev);
		}
		if (fabs(radius_increment_per_rev * (rev + act_angle_rev - theo_angle_rev)) < spiral_error) {
			m_angle += rev * TWO_PI;
			m_radius_angle_ratio = radius_increment_per_rev / TWO_PI;
			// 2016.01.22hmc，在用户设置的误差范围内调整终点坐标，消除与参数Q的冲突，防止曲线的终点不一致导致超速和电机跳动
			m_end_point = m_center + m_end_radius_dir * ((rev + act_angle_rev) * radius_increment_per_rev + m_radius);
			is_success = true;
		}
	}
	else if(fabs(end_radius - m_radius) < kZeroDouble) {
		is_success = true;
	}
	m_length = 0.0;
	m_is_select_calc = false;
}
//复制一个路径实例
SpiralPath* SpiralPath::Clone() const {
	SpiralPath* spiral_path = new SpiralPath();
	//复制成员变量
	spiral_path->m_start_point = m_start_point;
	spiral_path->m_end_point = m_end_point;

	spiral_path->m_center = m_center;
	spiral_path->m_normal = m_normal;
	spiral_path->m_radius = m_radius;
	spiral_path->m_angle = m_angle;
	spiral_path->m_start_radius_dir = m_start_radius_dir;
	spiral_path->m_end_radius_dir = m_end_radius_dir;
	spiral_path->m_start_tangent = m_start_tangent;
	spiral_path->m_end_tangent = m_end_tangent;
	spiral_path->m_radius_angle_ratio = m_radius_angle_ratio;
	spiral_path->m_length = m_length;
	spiral_path->m_is_select_calc = m_is_select_calc;
	return spiral_path;
}
//将曲线沿一向量平移
SpiralPath* SpiralPath::Translate(const Vector& vector) {
	m_start_point += vector;
	m_end_point += vector;
	m_center += vector;
	return this;
}
//指定平面法向量，将曲线上每个点沿切线垂直的方向平移指定的距离
SpiralPath* SpiralPath::Translate(const Vector& normal, double distance, int& result) {
	//TODO：函数待完善
	return this;
}
//得到路径的长度
double SpiralPath::GetLength() {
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
Vector SpiralPath::GetPosByParam(double param) const {
	double radius = m_radius + param * m_radius_angle_ratio;
	Vector pos(m_center + m_start_radius_dir * (cos(param) * radius) + m_end_radius_dir * (sin(param) * radius));
	return pos;
}
//根据路径的长度计算对应的位置坐标
Vector SpiralPath::GetPosByLength(double length) const {
	//首先根据螺线的长度计算旋转角度
	//TODO：待完善
	//如果半径和直线长度都是零，则螺线为一个点，直接返回终点
	return m_end_point;
}
//将类的成员变量按照一定顺序存放到数组中
void SpiralPath::GetMemberData(double data[]) const {
	//0～2为圆心数据
	m_center.output(data);
	//3~5为法向量数据
	m_normal.output(data + 3);
	//6为半径
	data[6] = m_radius;
	//7为张角
	data[7] = m_angle;
	//8为Q
	data[8] = m_radius_angle_ratio * TWO_PI;
}
//计算路径的可选参数
void SpiralPath::CompletePathInfo() {
	//如果已经计算了可选参数，直接返回
	if(m_is_select_calc) {
		return;
	}
	//圆锥曲线长度l为 Q * sqrt(t^2 + a^2) / (2 * PI)的积分，其中t = theta + 2 * PI * R0 / Q， theta为旋转角度变量，
	//a = 1 + square_line_axis_length * 4 * PI^2 / ((Q * THETA)^2),THETA为旋转的总角度
	//R0为初始的半径长度。积分后得到的表达式F(t) = Q * (t * sqrt(t^2 + a^2) + a^2 * ln(t + sqrt(t^2 + a^2))) / (4 * PI)。
	//l = F(te) - F(t0)， t0 = 2 * PI * R0 / Q, te = THETA + 2 * PI * R0 / Q
	//2 * PI * R0 / Q
	if(fabs(m_radius_angle_ratio) > kZeroDouble) {
		double m = fabs(m_radius_angle_ratio) / 2.0;	//Q / (4 * PI)
		double t0 = m_radius / m_radius_angle_ratio;
		double te = m_angle + t0;
		double sqrt_x0 = sqrt(t0 * t0 + 1.0);
		double sqrt_xe = sqrt(te * te + 1.0);
		m_length = m * (te * sqrt_xe - t0 * sqrt_x0  + log((te + sqrt_xe) / (t0 + sqrt_x0)));
		m_is_select_calc = true;
	}
	else {
		m_length = m_radius * m_angle;
		m_is_select_calc = true;
	}
}
//设置起点坐标
bool SpiralPath::SetStartPoint(const Vector& point, bool is_point_on_path) {
	//TODO：待完善
	return false;
}
//设置终点坐标
bool SpiralPath::SetEndPoint(const Vector& point, bool is_point_on_path) {
	//TODO：待完善
	return false;
};
//根据起点，终点，圆心和法向量计算起点半径的大小以及张角
bool SpiralPath::CalcBasicInfo(const Vector& start_point,
		   	     	 	  	  	 const Vector& end_point,
		   	     	 	  	  	 const Vector& center,
		   	     	 	  	  	 const Vector& arc_normal,
		   	     	 	  	  	 double& end_radius) {
	//计算螺线的半径
	m_start_radius_dir = start_point - center;
	if(m_start_radius_dir.is_zero()) {
		return false;
	}
	m_radius = m_start_radius_dir.norm();
	m_end_radius_dir = end_point -center;
	if(m_end_radius_dir.is_zero()) {
		return false;
	}
	end_radius = m_end_radius_dir.norm();
	//计算圆心到起点的的单位方向矢量
	m_start_radius_dir /= m_radius;
	//计算圆心到终点的的单位方向矢量
	m_end_radius_dir /= end_radius;

	if((m_radius < kZeroDouble) && (end_radius > kZeroDouble)) {
		m_start_radius_dir = m_end_radius_dir;
	}
	//计算起点和终点圆弧切向的单位方向矢量
	m_start_tangent = arc_normal.cross(m_start_radius_dir);
	m_end_tangent = arc_normal.cross(m_end_radius_dir);

	//计算圆心到起点的向量和圆心到终点的向量的张角大小
	double cos_angle = m_start_radius_dir * m_end_radius_dir;

	//如果m_param不等于1，表示起点和终点到圆心的方向不重合
	Vector cross_product(m_start_radius_dir.cross(m_end_radius_dir));
	if((cross_product * arc_normal) > 0.0) {
		//张角小于180度
		m_angle =  my_acos(cos_angle);
	}
	else {
		//张角大于180度
		m_angle = TWO_PI - my_acos(cos_angle);
	}
	return true;
}
}
