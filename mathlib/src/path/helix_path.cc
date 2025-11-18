/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file helix_path.h
 * @author 陈晓颖
 * @date 2013-12-24
 * @brief 本头文件包含螺旋线路径类的定义
 */
#include "helix_path.h"

namespace mathlib {
//根据起点，终点，圆心和法向量构造螺旋线，并返回构造是否成功的结果
HelixPath::HelixPath(const Vector& start_point,
					 const Vector& end_point,
					 const Vector& center,
					 const Vector& arc_normal,
					 const Vector& axe,
					 bool& is_success,
					 double rev,
					 double arc_error) : m_start_point(start_point), m_end_point(end_point), m_center(center), m_normal(arc_normal) {
	is_success = false;
	//因为终点不在螺旋底面上，首先将终点投影到螺旋底面上
	Vector project_end_point(end_point - axe);

	//检验圆心是否在起点和终点的中垂面上，即圆心到两点的距离相等
	m_start_radius_dir = start_point - center;	//圆心到起点的向量
	m_end_radius_dir = project_end_point - center;		//圆心到终点的向量
	double start_dis = m_start_radius_dir * m_start_radius_dir;
	double end_dis = m_end_radius_dir * m_end_radius_dir;
	if(fabs(start_dis - end_dis) > arc_error) {
		//如果起点和终点到圆心的距离不同，并且路径不是螺线，需要报错
		return;
	}
	//半径为起点到圆心的距离
	m_radius = sqrt(start_dis);
	//计算起点和终点方向沿半径和切线方向的单位方向矢量
	m_start_radius_dir /= m_radius;
	m_end_radius_dir /= m_radius;

	//计算其他的基本信息
	CalcBasicInfo(rev, axe);
	m_arc_err = arc_error;
	is_success = true;
}
//根据起点，终点，半径和法向量构造螺旋线，并返回构造是否成功的结果
HelixPath::HelixPath(const Vector& start_point,
					 const Vector& end_point,
					 double radius,
					 const Vector& arc_normal,
					 const Vector& axe,
					 bool& is_success,
					 double rev,
					 double arc_error) : m_start_point(start_point), m_end_point(end_point), m_normal(arc_normal), m_radius(radius) {
	is_success = false;
	m_arc_err = arc_error;
	//因为终点不在螺旋底面上，首先将终点投影到螺旋底面上
	Vector project_end_point(end_point - axe);

	//根据半径和其他信息计算圆心。设起点为A，终点为B，圆心为O，AB终点为M
	Vector M = (start_point + project_end_point) * 0.5;
	Vector MA = start_point - M;
	double l_MA = MA.norm();
	if(l_MA > kZeroDouble) {
		Vector OM = arc_normal.cross(MA / l_MA);
		double l_OM = radius * radius - l_MA * l_MA;

		if(l_OM < 0.0) {
			//由于计算误差可能导致l_OM实际为零时，计算得到的值为负。在一定误差范围内，可以认为l_OM为零
			if (l_OM > -kZeroDouble) {
				l_OM = 0.0;
			}
			else {
				//直径小于起点和终点之间的距离，报错
				return;
			}
		}

		OM *= sqrt(l_OM);
		//根据半径的正负判断，如果半径大于零，表示螺旋线张角大于180度
		if(radius > 0.0) {
			m_center = M - OM;
			m_radius = radius;
		}
		else {
			//否则，表示螺旋线张角小于180
			m_center = M + OM;
			m_radius = - radius;
		}
		//检验圆心是否在起点和终点的中垂面上，即圆心到两点的距离相等
		m_start_radius_dir = (start_point - m_center) / m_radius;			//圆心到起点的向量
		m_end_radius_dir = (project_end_point - m_center) / m_radius;		//圆心到终点的向量
		//计算其他的基本信息
		CalcBasicInfo(rev, axe);
		is_success = true;
	}
	else {
		//如果起点和终点相同，螺旋线为零度螺旋线
		m_is_select_calc = false;
		m_angle = 0.0;
		m_length = 0.0;
		//轴线是从底面螺旋线圆心作为起点，顶面螺旋线圆心作为终点的曲线
		m_axe_length = axe.norm();
		m_axe_dir = axe / m_axe_length;
		m_axe_normal_product = m_axe_dir * m_normal;
		m_line_angle_ratio = -1.0;
		is_success = true;
	}
}
HelixPath::~HelixPath() {
}
//复制一个路径实例
HelixPath* HelixPath::Clone() const {
	HelixPath* helix_path = new HelixPath();
	helix_path->m_start_point = m_start_point;
	helix_path->m_end_point = m_end_point;
	helix_path->m_center = m_center;
	helix_path->m_normal = m_normal;
	helix_path->m_radius = m_radius;
	helix_path->m_angle = m_angle;
	helix_path->m_start_radius_dir = m_start_radius_dir;
	helix_path->m_end_radius_dir = m_end_radius_dir;
	helix_path->m_start_tangent = m_start_tangent;
	helix_path->m_end_tangent = m_end_tangent;
	helix_path->m_axe_dir = m_axe_dir;
	helix_path->m_axe_length = m_axe_length;
	helix_path->m_axe_normal_product = m_axe_normal_product;
	helix_path->m_line_angle_ratio = m_line_angle_ratio;
	helix_path->m_length = m_length;
	helix_path->m_is_select_calc = m_is_select_calc;
	helix_path->m_arc_err = m_arc_err;
	return helix_path;
}
//将曲线沿一向量平移
HelixPath* HelixPath::Translate(const Vector& vector) {
	m_start_point += vector;
	m_end_point += vector;
	m_center += vector;
	return this;
}
//指定平面法向量，将曲线上每个点沿切线垂直的方向平移指定的距离
HelixPath* HelixPath::Translate(const Vector& normal, double distance, int& result) {
	//如果指定平面法向量与螺旋线的法向量平行，则处理平移
	double product = normal * m_normal;
	if((fabs(fabs(product) - 1.0) > kZeroDouble)) {
		result = -1;
		return this;
	}

	if(product > 0.0) {
		//刀具半径补偿法向量与螺旋线旋转法向量相同时，求法向量与螺旋线切向的叉积，指向圆心，因此螺旋线半径减小
		m_start_point -= (m_start_radius_dir * distance);
		m_end_point -= (m_end_radius_dir * distance);
		m_radius -= distance;
		if(m_radius < 0.0) {
			result = -1;
			return this;
		}
	}
	else {
		//刀具半径补偿法向量与螺旋线旋转法向量相反时，求法向量与螺旋线切向的叉积，由圆心向外，因此螺旋线半径增大
		m_start_point += (m_start_radius_dir * distance);
		m_end_point += (m_end_radius_dir * distance);
		m_radius += distance;
	}
	//平移螺旋线之后需要重新计算其他的参数
	m_is_select_calc = false;
	result = 0;
	return this;
}
//得到路径的长度
double HelixPath::GetLength() {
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
Vector HelixPath::GetPosByParam(double param) const {
	if(m_angle > kZeroDouble) {
		//得到螺旋线旋转之后的位置
		Vector pos(m_center + m_start_radius_dir * (m_radius * cos(param)) + m_start_tangent * (m_radius * sin(param)));

		double axe_length = param * m_line_angle_ratio;
		pos += m_axe_dir * axe_length;
		return pos;
	}
	else {
		//当旋转角度为零时，螺旋线退化成一条直线，输入参数被当作直线参数处理
		Vector pos(m_start_point + m_axe_dir * param);
		return pos;
	}
}
//根据路径的长度计算对应的位置坐标
Vector HelixPath::GetPosByLength(double length) const {
	//首先根据螺旋线的长度计算旋转角度
	if((m_radius > kZeroDouble) || (m_angle > kZeroDouble)) {
		double angle = length / (sqrt(m_radius * m_radius + m_line_angle_ratio * m_line_angle_ratio));

		//首先根据旋转角度求出在螺旋线上的运动
		Vector pos(m_center + m_start_radius_dir * (m_radius * cos(angle)) + m_start_tangent * (m_radius * sin(angle)));
		//然后求出螺旋线在直线轴上的运动
		double axe_length = angle * m_line_angle_ratio;
		pos += m_axe_dir * axe_length;
		return pos;
	}
	else if(m_angle < kZeroDouble) {
		//如果旋转角度为零，螺旋线退化成直线，直接求直线上的点
		Vector pos(m_start_point + m_axe_dir * length);
	}
	//如果半径和直线长度都是零，则螺旋线为一个点，直接返回终点
	return m_end_point;
}
//将类的成员变量按照一定顺序存放到数组中
void HelixPath::GetMemberData(double data[]) const {
	//0～2为圆心数据
	m_center.output(data);
	//3~5为法向量数据
	m_normal.output(data + 3);
	//6为半径
	data[6] = m_radius;
	//7为张角
	data[7] = m_angle;
}
//计算路径的可选参数
void HelixPath::CompletePathInfo() {
	//如果可选参数已经计算，直接返回
	if(m_is_select_calc) {
		return;
	}
	double arc_length = m_angle * m_radius;
	m_length = sqrt(arc_length * arc_length + m_axe_length * m_axe_length);
	m_is_select_calc = true;
}
//设置起点坐标
bool HelixPath::SetStartPoint(const Vector& point, bool is_point_on_path) {
	double axe_length = (m_end_point - point) * m_axe_dir;
	Vector axe = m_axe_dir * axe_length;
	//因为终点不在螺旋底面上，首先将终点投影到螺旋底面上
	Vector project_end_point(m_end_point - axe);

	//检验圆心是否在起点和终点的中垂面上，即圆心到两点的距离相等
	Vector start_radius_dir = point - m_center;	//圆心到起点的向量
	Vector end_radius_dir = project_end_point - m_center;		//圆心到终点的向量
	double start_dis = start_radius_dir * start_radius_dir;
	double end_dis = end_radius_dir * end_radius_dir;
	if(fabs(start_dis - end_dis) > m_arc_err) {
		//如果起点和终点到圆心的距离不同，并且路径不是螺线，需要报错
		return false;
	}
	m_start_radius_dir = start_radius_dir;
	m_end_radius_dir = end_radius_dir;
	m_start_point = point;
	//半径为起点到圆心的距离
	m_radius = sqrt(start_dis);
	//计算起点和终点方向沿半径和切线方向的单位方向矢量
	m_start_radius_dir /= m_radius;
	m_end_radius_dir /= m_radius;

	//计算其他的基本信息
	CalcBasicInfo(0, axe);
	return true;
}
//设置终点坐标
bool HelixPath::SetEndPoint(const Vector& point, bool is_point_on_path) {
	double axe_length = (point - m_start_point) * m_axe_dir;
	Vector axe = m_axe_dir * axe_length;
	//因为终点不在螺旋底面上，首先将终点投影到螺旋底面上
	Vector project_end_point(point - axe);

	//检验圆心是否在起点和终点的中垂面上，即圆心到两点的距离相等
	Vector start_radius_dir = m_start_point - m_center;	//圆心到起点的向量
	Vector end_radius_dir = project_end_point - m_center;		//圆心到终点的向量
	double start_dis = start_radius_dir * start_radius_dir;
	double end_dis = end_radius_dir * end_radius_dir;
	if(fabs(start_dis - end_dis) > m_arc_err) {
		//如果起点和终点到圆心的距离不同，并且路径不是螺线，需要报错
		return false;
	}
	m_start_radius_dir = start_radius_dir;
	m_end_radius_dir = end_radius_dir;
	m_end_point = point;
	//半径为起点到圆心的距离
	m_radius = sqrt(start_dis);
	//计算起点和终点方向沿半径和切线方向的单位方向矢量
	m_start_radius_dir /= m_radius;
	m_end_radius_dir /= m_radius;

	//计算其他的基本信息
	CalcBasicInfo(0, axe);
	return true;
}
//根据起点，终点，半径计算其他的基本信息，如选择角度，起点和终点处的半径矢量和切线方向矢量
void HelixPath::CalcBasicInfo(double rev, const Vector& axe_dir) {
	if(m_radius > kZeroDouble) {
		m_start_tangent = m_normal.cross(m_start_radius_dir);
		m_end_tangent = m_normal.cross(m_end_radius_dir);

		//计算螺旋线张角余弦参数
		double cos_angle = m_start_radius_dir * m_end_radius_dir;

		//如果螺旋线起点与终点相同时指定圆心，则螺旋线为一个整圆
		if(fabs(cos_angle - 1.0) > kZeroDouble) {
			//起点半径方向与终点半径方向的叉积，如果与法向量方向相同，则张角小于180；否则，张角大于180
			Vector cross_product(m_start_radius_dir.cross(m_end_radius_dir));
			if((cross_product * m_normal) > 0.0) {
				//将螺旋线参数表示成张角的增函数，当张角小于180度时，f = -cos(theta) + 1.0
				m_angle = my_acos(cos_angle);
			}
			else {
				//将螺旋线参数表示成张角的增函数，当张角小于180度时，f = cos(theta) + 3.0
				m_angle = TWO_PI - my_acos(cos_angle);
			}
		}
		else {
			m_angle = TWO_PI;
		}
	}
	else {
		//如果半径为零，将角度置为2*PI，这样在计算m_line_angle_ratio可以免去除零的错误
		m_angle = TWO_PI;
	}
	m_angle += rev * TWO_PI;
	//轴线是从底面螺旋线圆心作为起点，顶面螺旋线圆心作为终点的曲线
	m_axe_length = axe_dir.norm();
	if(m_axe_length > kZeroDouble) {
		m_axe_dir = axe_dir / m_axe_length;
		m_axe_normal_product = m_axe_dir * m_normal;
	}
	else {
		m_axe_dir = Vector(0.0, 0.0, 0.0);
		m_axe_normal_product = 0.0;
	}

	//求螺旋线旋转的角度
	if(m_angle > kZeroDouble) {
		m_line_angle_ratio = m_axe_length / m_angle;
	}
	else {
		//旋转角度为零，将ratio标志为负值，以区域开其他的正常情况
		m_line_angle_ratio = -1.0;
	}

	m_length = 0.0;
	m_is_select_calc = false;
}
}
