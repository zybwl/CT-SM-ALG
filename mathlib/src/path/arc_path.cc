/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file arc_path.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含圆弧路径类的定义
 *
 */
#include "math_common.h"
#include "arc_path.h"

namespace mathlib {
//根据起点，终点，圆心和法向量构造圆弧，并返回构造是否成功的结果
ArcPath::ArcPath(const Vector& start_point, const Vector& end_point, const Vector& center, const Vector& normal, bool& is_success, bool is_full_circle, double arc_error) {
	is_success = false;
	m_start_point = start_point;
	m_end_point = end_point;
	m_center = center;
	m_normal = normal;

	//检验圆心是否在起点和终点的中垂面上，即圆心到两点的距离相等
	m_start_radius_dir = start_point - center;	//圆心到起点的向量
	m_end_radius_dir = end_point - center;		//圆心到终点的向量
	double start_dis = m_start_radius_dir * m_start_radius_dir;
	double end_dis = m_end_radius_dir * m_end_radius_dir;
	//半径为起点到圆心的距离
	m_radius = sqrt(start_dis);
	double end_dis_radius = sqrt(end_dis);
	double radius_err = fabs(m_radius - end_dis_radius);
	if(radius_err > arc_error) {
		//如果起点和终点到圆心的距离不同，需要报错
		return;
	}

	//如果起点和终点的半径差值过大，则重新调整圆心的位置，使其在起点的终点的中垂线上
	if(radius_err > 0) {
		Vector M((start_point + end_point) * 0.5);
		Vector start_end_vector(end_point - start_point);
		//只有起点和终点不重合时才需要重新调整圆心的位置
		if(!start_end_vector.is_zero()) {
			start_end_vector.normalize();
			//得到起点和终点所在直线的中垂线
			Vector bisector(m_normal.cross(start_end_vector));
			Vector MO = m_center - M;
			m_center = M + bisector * (MO * bisector);
			m_start_radius_dir = m_start_point - m_center;
			m_end_radius_dir = m_end_point - m_center;
			m_radius = m_start_radius_dir.norm();
		}
	}

	if(m_radius > kZeroDouble) {
		//计算起点和终点方向沿半径和切线方向的单位方向矢量
		m_start_radius_dir /= m_radius;
		m_end_radius_dir /= m_radius;
		m_start_tangent = normal.cross(m_start_radius_dir);
		m_end_tangent = normal.cross(m_end_radius_dir);
		//如果圆弧起点与终点相同时指定圆心，则圆弧为一个整圆
		if(!is_full_circle) {
			//计算圆弧张角余弦参数
			m_param = m_start_radius_dir * m_end_radius_dir;

			//起点半径方向与终点半径方向的叉积，如果与法向量方向相同，则张角小于180；否则，张角大于180
			Vector cross_product(m_start_radius_dir.cross(m_end_radius_dir));
			if((cross_product * normal) > 0.0) {
				//将圆弧参数表示成张角的增函数，当张角小于180度时，f = -cos(theta) + 1.0
				m_param = - m_param + 1.0;
			}
			else {
				//将圆弧参数表示成张角的增函数，当张角小于180度时，f = cos(theta) + 3.0
				m_param = 3.0 + m_param;
			}
		}
		else {
			m_param = 4.0;
		}
	}
	else {
		m_param = 0.0;
	}

	m_is_select_calc = false;

	m_angle = 0.0;
	m_length = 0.0;

	is_success = true;
}
//根据起点，终点，半径和法向量构造圆弧，并返回构造是否成功的结果
ArcPath::ArcPath(const Vector& start_point, const Vector& end_point, double radius, const Vector& normal, bool& is_success, double radius_error) {
	is_success = false;
	m_start_point = start_point;
	m_end_point = end_point;
	m_normal = normal;

	//根据半径和其他信息计算圆心。设起点为A，终点为B，圆心为O，AB终点为M
	Vector M = (start_point + end_point) * 0.5;
	Vector MA = start_point - M;
	double l_MA = MA.norm();
	if(l_MA < kZeroDouble) {
		//如果起点和终点相同，圆弧为零度圆弧
		m_radius = 0.0;
		m_is_select_calc = true;
		m_angle = 0.0;
		m_length = 0.0;
		m_param = 0.0;
		m_angle = 0.0;
		is_success = true;
		return;
	}
	Vector OM = normal.cross(MA / l_MA);
	double fabs_radius = fabs(radius);
	double error = fabs_radius - l_MA;
	if(error < 0.0) {
		//如果计算得到的起点和终点距离的二分之一大于半径，但是在允许误差范围内，可以认为其距离等于半径
		if (error > -fabs(radius_error)) {
			fabs_radius = l_MA;
			error = 0.0;
		}
		else {
			//直径小于起点和终点之间的距离，报错
			return;
		}
	}else if(error < kZeroDouble) {
		//如果计算得到的起点和终点距离的二分之一接近半径，同样认为其距离等于半径
		fabs_radius = l_MA;
		error = 0.0;
	}

	double l_OM = error * (fabs_radius + l_MA);
	OM *= sqrt(l_OM);
	if(radius > 0.0) {
		//根据半径的正负判断，如果半径大于零，表示圆弧张角大于180度
		m_center = M - OM;
	}
	else {
		//否则，表示圆弧张角小于180
		m_center = M + OM;
	}
	m_radius = fabs_radius;
	ComputeRequiredParam(m_start_point, m_end_point, m_center, m_normal, m_radius, false);

	m_is_select_calc = false;
	m_angle = 0.0;
	m_length = 0.0;

	is_success = true;
}
//根据起点，终点，圆心，法向量和半径构造圆弧
ArcPath::ArcPath(const Vector& start_point, const Vector& end_point, const Vector& center, const Vector& normal, double radius, bool is_full_circle) {
	m_start_point = start_point;
	m_end_point = end_point;
	m_center = center;
	m_radius = fabs(radius);
	m_normal = normal;

	//给出起点，终点，圆心，法向量和半径时，如果起点终点方向重合，则圆弧为零度圆弧
	ComputeRequiredParam(m_start_point, m_end_point, m_center, m_normal, m_radius, is_full_circle);

	m_is_select_calc = false;
	m_angle = 0.0;
	m_length = 0.0;
}
ArcPath::ArcPath(const Vector& start_point, const Vector& end_point, const Vector& center, const Vector& normal, double radius, double angle) {
	m_start_point = start_point;
	m_end_point = end_point;
	m_center = center;
	m_radius = fabs(radius);
	m_normal = normal;

	if(radius > kZeroDouble) {
		double recip_radius = 1.0 / radius;
		m_start_radius_dir = (start_point - center) * recip_radius;
		m_end_radius_dir = (end_point - center) * recip_radius;
		m_start_tangent = normal.cross(m_start_radius_dir);
		m_end_tangent = normal.cross(m_end_radius_dir);
	}
	int rev = angle / TWO_PI;
	double rest = angle - rev * TWO_PI;
	if(rest < PI) {
		m_param = 1.0 - cos(rest);
	}
	else {
		m_param = 3.0 + cos(rest);
	}
	m_param += rev * 4.0;
	m_is_select_calc = true;
	m_angle = angle;
	m_length = angle * m_radius;
}
//根据起点，终点，和中间点构造圆弧，并返回构造是否成功的结果
ArcPath::ArcPath(const Vector& start_point, const Vector& end_point, const Vector& middle_point, bool& is_success) {
	/************************************************************************************
	 * 算法说明：
	 * 起点为A，终点为B，中间点为C，圆心为O
	 * AC的中点为D，BC的中点为E
	 * 根据三角形外接圆的性质，圆心O为线段AC和BC的中垂线的交点，所以
	 * 1.OD垂直于AC，DO * AC = 0									---公式1
	 * 2.OE垂直与BC，EO * BC = 0									---公式2
	 * 3.O点在平面ABC内，则O点可以表示成O = C + AC * t + BC * s		---公式3
	 * 将公式3代入公式1和公式2，可得到方程组1：
	 * (DC + AC * t + BC * s) * AC = 0
	 * (EC + AC * t + BC * s) * BC = 0
	 * 设m = AC * DC，n = BC * EC，p = AC^2，q = BC^2，w = AC * BC
	 * 则方程组1可以化为：
	 * m + p * t + w * s = 0
	 * n + w * t + q * s = 0
	 * 消元可得：
	 * s = (m * w - n * p) / (w * w - p * q)
	 * t = (m - s * w) / p
	 ************************************************************************************/
	is_success = false;
	//起点，终点和中间点三点不能共线，如果共线，返回错误
	Vector AC = middle_point - start_point;
	Vector BC = middle_point - end_point;

	//判断A，B，C三点是否共线
	m_normal = BC.cross(AC);	//圆弧平面的法向量
	double norm = m_normal.norm();
	if(norm < kZeroDouble) {
		//如果法向量为零向量，A，B，C三点共线
		return;
	}

	//求圆弧所在的平面法向量
	m_normal /= norm;

	//求AC和BC的中点D和E分别与中间点组成的向量
	Vector DC = (start_point - middle_point) * 0.5;
	Vector EC = (end_point - middle_point) * 0.5;

	double m = AC * DC;
	double n = BC * EC;
	double p = AC * AC;
	double q = BC * BC;
	double w = AC * BC;

	double s = (m * w - n * p) / (w * w - p * q);
	double t = (m - s * w) / p;
	m_center = middle_point + AC * t + BC * s;		//圆心坐标

	//半径
	m_radius = (m_center - start_point).norm();
	m_start_point = start_point;
	m_end_point = end_point;

	//如果起点和终点方向重合，则圆弧为零度圆弧
	ComputeRequiredParam(start_point, end_point, m_center, m_normal, m_radius, false);
	m_is_select_calc = false;
	is_success = true;
}
//复制一个路径实例
ArcPath* ArcPath::Clone() const {
	ArcPath* arc_path = new ArcPath(m_start_point, m_end_point, m_center, m_normal, m_radius, true);
	return arc_path;
}
//将圆弧沿一向量平移
ArcPath* ArcPath::Translate(const Vector& vector) {
	m_start_point += vector;
	m_end_point += vector;
	m_center += vector;
	return this;
}
//指定圆弧平面，将圆弧沿线上每一个点的切线的垂线方向平移指定的距离
ArcPath* ArcPath::Translate(const Vector& normal, double distance, int& result) {
	//法向量应该与圆弧的旋转法向量平行，两者平行时内积绝对值为1.0
	double product = normal * m_normal;
	//hmc2016.03.08 解决TR3322，由于会导致误报警，所以删除条件(m_radius < distance)，
	//在函数结束前作刀补偏移后统一判断是否报警
	if(fabs(fabs(product) - 1.0) > kZeroDouble) {
		result = -1;
		return this;
	}

	if(product > 0.0) {
		//刀具半径补偿法向量与圆弧旋转法向量相同时，求法向量与圆弧切向的叉积，指向圆心，因此圆弧半径减小
		m_start_point -= (m_start_radius_dir * distance);
		m_end_point -= (m_end_radius_dir * distance);
		m_radius -= distance;
		//hmc2016.03.08 解决TR3322，在函数结束前作刀补偏移后统一判断是否报警
		//if(m_radius < 0.0) {
		//	result = -1;
		//	return this;
		//}
	}
	else {
		//刀具半径补偿法向量与圆弧旋转法向量相反时，求法向量与圆弧切向的叉积，由圆心向外，因此圆弧半径增大
		m_start_point += (m_start_radius_dir * distance);
		m_end_point += (m_end_radius_dir * distance);
		m_radius += distance;
	}

	//hmc2016.03.08 解决TR3322，防止漏报警，在函数结束前作刀补偏移后统一判断是否报警
	//znn2016.06.24 不再使用0.0，防止接近0值跳过判断，而接近0的微小负数则返回报错。这使得同一个加工文件产生不同的结果
	if(m_radius < -kZeroDouble) {
		result = -1;
		return this;
	}
	//平移圆弧之后需要重新计算其他的参数
	m_is_select_calc = false;
	result = 0;
	return this;
}
//得到路径的长度
double ArcPath::GetLength() {
	if(!m_is_select_calc) {
		CompletePathInfo();
		m_is_select_calc = true;
	}
	return m_length;
}
//计算可选计算变量
void ArcPath::CompletePathInfo() {
	//如果可选参数已经计算，直接返回
	if(m_is_select_calc) {
		return;
	}
	double cos_theta;
	//计算圆弧张角
	if(m_param > 2.0) {
		//张角余弦参数大于2.0表示张角大于180，f = 3.0 + cos(theta)
		cos_theta = m_param - 3.0;
		m_angle = my_acos(-cos_theta) + PI;
	}
	else {
		//余弦参数小于2.0表示张角小于180，f = -cos(theta) + 1.0
		cos_theta = - m_param + 1.0;
		m_angle = my_acos(cos_theta);
	}
	m_length = m_angle * m_radius;
}
//设置起点坐标
bool ArcPath::SetStartPoint(const Vector& point, bool is_point_on_path) {
	if(is_point_on_path) {
		m_start_point = point;
		ComputeRequiredParam(m_start_point, m_end_point, m_center, m_normal, m_radius, false);
		//重新设置了起点坐标，其他的几何信息需要重新计算
		m_is_select_calc = false;
		return true;
	}
	else {
		return false;
	}
}
///设置终点坐标
bool ArcPath::SetEndPoint(const Vector& point, bool is_point_on_path) {
	if(is_point_on_path) {
		m_end_point = point;
		ComputeRequiredParam(m_start_point, m_end_point, m_center, m_normal, m_radius, false);
		//重新设置了终点坐标，其他的几何信息需要重新计算
		m_is_select_calc = false;
		return true;
	}
	else {
		return false;
	}
}
//根据圆弧的弧长计算对应的位置坐标
Vector ArcPath::GetPosByLength(double length) const {
	double angle = length / m_radius;
	/*****************************************************************************************
	 * 圆弧上的点P可以表示成P = O + x * cos(theta) + y * sin(theta)，其中O为圆心，x为起点半径方向单位矢量，
	 * y为x单位方向矢量沿圆弧旋转方向旋转90度后的单位方向矢量。theta为张角
	 * ***************************************************************************************/
	Vector pos(m_center + m_start_radius_dir * (cos(angle) * m_radius) + m_start_tangent * (sin(angle) * m_radius));
	return pos;
}
/**
 * @brief 根据余弦参数获取圆弧上点的位置
 * @param double param：指定余弦参数值
 * @return 无
 */
Vector ArcPath::GetPosByParam(double param) const {
	if(param < 2.0) {
		//此时sin(theta)>0,0<theta<180,余弦参数值f = -cos(theta) + 1.0
		double cos_theta = -param + 1.0;
		//处理在1附近的问题
		if(cos_theta > 1.0) {
			cos_theta = 1.0;
		}
		double sin_theta = sqrt(1.0 - cos_theta * cos_theta);
		Vector pos(m_center + m_start_radius_dir * (cos_theta * m_radius) + m_start_tangent * (sin_theta * m_radius));
		return pos;
	}
	else {
		//此时sin(theta)<0,180<theta<360,余弦参数值f = 3.0 + cos(theta)
		double cos_theta = param - 3.0;
		//处理在1附近的问题
		if(cos_theta > 1.0) {
			cos_theta = 1.0;
		}
		double sin_theta = -sqrt(1.0 - cos_theta * cos_theta);
		Vector pos(m_center + m_start_radius_dir * (cos_theta * m_radius) + m_start_tangent * (sin_theta * m_radius));
		return pos;
	}
}
//给定张角余弦值，获得圆弧参数值，一般会得到两个参数值，考虑theta大于和小于180的情况
int ArcPath::GetParamByCos(double cos_theta, double param[]) {
	//theta小于180的情况，参数为-cos(theta) + 1.0
	param[0] = - cos_theta + 1.0;
	//theta大于180的情况，参数为cos(theta) + 3.0
	param[1] = cos_theta + 3.0;
	return 2;
}
//给定张角的正弦值和余弦值，获得圆弧的参数值，得到唯一的参数值
double ArcPath::GetParam(double cos_theta, double sin_theta) {
	if(sin_theta > 0.0) {
		//thete小于180度，参数为-cos(theta) + 1.0
		return (-cos_theta + 1.0);
	}
	else {
		//thete大于180度，参数为cos(theta) + 3.0
		return (3.0 + cos_theta);
	}
}
//给定张角的正弦值，得到圆弧参数
int ArcPath::GetParamBySin(double sin_theta, double param[]) {
	double cos_theta;
	//正弦值约等于1时，视为1
	if((sin_theta > 1.0 - kZeroDouble) || (sin_theta < -1.0 + kZeroDouble)) {
		cos_theta = 0.0;
	}
	else {
		cos_theta = sqrt(1.0 - sin_theta * sin_theta);
	}
	if(sin_theta > 0.0) {
		param[0] = - cos_theta + 1.0;
		param[1] = cos_theta + 1.0;
	}
	else {
		param[0] = 3.0 - cos_theta;
		param[1] = 3.0 + cos_theta;
	}
	return 2;
}
//根据参数计算对应的旋转角度
int ArcPath::GetAngleByParam(double param, double& angle) {
	if(param < 2.0) {
		angle = my_acos(-param + 1.0);
	}
	else if(param < 4.0) {
		angle = my_acos(param - 3.0) + PI;
	}
	else {
		return -1;
	}
	return 0;
}
//将类的成员变量按照一定顺序存放到数组中
void ArcPath::GetMemberData(double data[]) const {
	//0～2为圆心数据
	m_center.output(data);
	//3~5为法向量数据
	m_normal.output(data + 3);
	//6为半径
	data[6] = m_radius;
	//7为张角
	data[7] = m_angle;
}
//根据圆心，半径，法向量计算起点和终点的半径以及切线方向单位矢量，和张角余弦参数
void ArcPath::ComputeRequiredParam(const Vector& start_point, const Vector& end_point, const Vector& center, const Vector& normal, double radius, bool is_a_circle) {
	if(radius > kZeroDouble) {
		double recip_radius = 1.0 / radius;
		m_start_radius_dir = (start_point - center) * recip_radius;
		m_end_radius_dir = (end_point - center) * recip_radius;
		m_start_tangent = normal.cross(m_start_radius_dir);
		m_end_tangent = normal.cross(m_end_radius_dir);

		//计算圆弧张角余弦参数
		m_param = m_start_radius_dir * m_end_radius_dir;

		// 2016.06.06 解决TR CNCB197,修改圆弧参数的计算逻辑，使其与构造函数逻辑一致
		if(m_start_point == m_end_point && is_a_circle) {
			m_param = 4.0;
		}
		else {
			//起点半径方向与终点半径方向的叉积，如果与法向量方向相同，则张角小于180；否则，张角大于180
			Vector cross = m_start_radius_dir.cross(m_end_radius_dir);
			if((cross * normal) > 0.0) {
				m_param = - m_param + 1.0;
			}else {
				m_param = 3.0 + m_param;
			}
		}
	}
}
//根据给定坐标计算对应的参数值，要求给定坐标必须在圆弧所在的圆上，否则返回的结果为错误结果
double ArcPath::CalcParamForPos(const Vector& pos) {
	Vector OP(pos - m_center);
	double L_OP = OP.norm();
	if(L_OP > kZeroDouble) {
		OP /= L_OP;
		double cos_theta = m_start_radius_dir * OP;
		Vector cross = m_start_radius_dir.cross(OP);
		if((cross * m_normal) > 0.0) {
			cos_theta = -cos_theta + 1.0;
		}
		else {
			cos_theta = 3.0 + cos_theta;
		}
		return cos_theta;
	}
	else {
		return 0.0;
	}
}
}
