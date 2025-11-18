/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file path_intersect.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含路径求交点类的定义
 * 本文件主要用于求路径之间的交点，将交点的个数和交点坐标返回
 *
 */
#include "path_intersect.h"
#include "path.h"
#include "line_path.h"
#include "arc_path.h"
#include "spiral_path.h"
#include "equation_solving.h"

namespace mathlib {
double PathIntersect::m_coeff[10] = {0.0};
//得到两条曲线的交点
int PathIntersect::Intersect(Path* path1, Path* path2, double*& param) {
	int num = 0;
	if((path1->GetId() == LINE_ID) && (path2->GetId() == LINE_ID)) {
		//直线与直线相交交点最多为1个
		double result[1];
		num = IntersectPath((LinePath*)path1, (LinePath*)path2, result);
		copy_data(num, param, result);
	}
	else if((path1->GetId() == LINE_ID) && (path2->GetId() == ARC_ID)) {
		//直线与圆弧相交交点最多为2个
		double result[2];
		num = IntersectPath((LinePath*)path1, (ArcPath*)path2, result);
		copy_data(num, param, result);
	}
	else if((path1->GetId() == ARC_ID) && (path2->GetId() == LINE_ID)) {
		//直线与圆弧相交交点最多为2个
		double result[2];
		num = IntersectPath((ArcPath*)path1, (LinePath*)path2, result);
		copy_data(num, param, result);
	}
	else if((path1->GetId() == ARC_ID) && (path2->GetId() == ARC_ID)) {
		//圆弧与圆弧相交交点最多为2个
		double result[2];
		num = IntersectPath((ArcPath*)path1, (ArcPath*)path2, result);
		copy_data(num, param, result);
	}
	else {
		param = NULL;
	}
	return num;
}
//求两条直线的交点
int PathIntersect::IntersectPath(LinePath* line_path1, LinePath* line_path2, double param[]) {
	/*******************************************************************
	 * 设第一条直线的起点为A，斜率为k1,；第二条直线的起点为B，斜率为k2
	 * 第一条直线上的点P表示为P = A + t * k1，t = 0时表示起点坐标
	 * 第二条直线上的点P表示为P = A + s * k2，s = 0时表示起点坐标
	 *******************************************************************/
	Vector BA = line_path1->get_start_point() - line_path2->get_start_point();
	Vector k1 = line_path1->m_direction;
	Vector k2 = line_path2->m_direction;

	double p1 = BA * k1;
	double p2 = BA * k2;
	double m = k1 * k2;
	double square_m = m * m;

	//如果m的平方不为1.0，表示两条直线不平行，则一定有一条交点
	if(fabs(square_m - 1.0) > kZeroDouble) {
		param[0] = (p1 - p2 * m) / (square_m - 1.0);
		if(fabs(param[0]) < kZeroDouble) {
			param[0] = 0.0;
		}
		return 1;
	}
	else if((BA.cross(k1).is_zero())) {
		//BA向量与直线平行，说明两条直线重合，返回-1
		return kInfinitePoints;
	}
	else {
		return 0;
	}
}
//求一条直线和一条圆弧的交点，交点用直线参数表示
int PathIntersect::IntersectPath(LinePath* line_path, ArcPath* arc_path, double param[]) {
	/****************************************************************************
	 * 设直线上一点为A，圆弧的圆心为O。
	 * 直线的单位方向矢量为k
	 * 圆弧圆心指向起点的单位方向矢量为x，在圆弧平面内沿圆弧旋转方向旋转90度后得到的单位方向矢量为y。
	 * 直线上的点P表示为P = A + s * k，s = 0时表示起点坐标
	 * 圆弧上的点P表示为P = O + r * cos(theta) * x + r * sin(theta) * y，theta = 0时表示
	 * 起点坐标
	 * 直线和圆弧的方程联立，得到一元二次方程：
	 * s^2 + 2 * (OA * k) * s + OA^2 - r^2 = 0
	 * 解方程即可得到交点在直线中的参数表示
	 ****************************************************************************/
	Vector OA = line_path->m_start_point - arc_path->m_center;
	Vector k = line_path->m_direction;
	double r = arc_path->m_radius;

	double a = 1.0;
	double b = 2.0 * (OA * k);
	double c = OA * OA - r * r;
	int result = EquationSolving::SolveQuadratic(a, b, c, param);
	for(int i=0; i<result; i++) {
		if(fabs(param[i]) < kZeroDouble) {
			param[i] = 0.0;
		}
	}
	return result;
}
//求一条直线和一条圆弧的交点，交点用圆弧参数表示
int PathIntersect::IntersectPath(ArcPath* arc_path, LinePath* line_path, double param[]) {
	/****************************************************************************
	 * 设直线上一点为A，圆弧的圆心为O。
	 * 直线的单位方向矢量为k
	 * 圆弧圆心指向起点的单位方向矢量为x，在圆弧平面内沿圆弧旋转方向旋转90度后得到的单位方向矢量为y。
	 * 直线上的点P表示为P = A + s * k，s = 0时表示起点坐标
	 * 圆弧上的点P表示为P = O + r * cos(theta) * x + r * sin(theta) * y，theta = 0时表示
	 * 起点坐标
	 ****************************************************************************/
	Vector OA = line_path->m_start_point - arc_path->m_center;
	Vector k = line_path->m_direction;
	double r = arc_path->m_radius;

	//直线和圆弧的方程联立，得到一元二次方程k^2 * s^2 + 2.0 * k * OA * s + oA^2 - r^2 = 0
	//解方程即可得到交点在直线中的参数表示
	double a = 1.0;
	double b = 2.0 * (OA * k);
	double c = OA * OA - r * r;
	int result = EquationSolving::SolveQuadratic(a, b, c, param);

	//根据直线的参数计算交点在圆弧上对应的参数表示
	if(arc_path->m_radius > kZeroDouble) {
		double sin_theta;
		for(int i=0; i<result; i++) {
			Vector OP(OA + k * param[i]);
			param[i] = (OP * arc_path->m_start_radius_dir) / r;
			sin_theta = (OP * arc_path->m_start_tangent) / r;
			param[i] = ArcPath::GetParam(param[i], sin_theta);
			if(4.0 - param[i] < kMachineZero) {
				param[i] = 0.0;
			}
		}
	}
	else {
		//如果圆弧的半径为0，则直线与圆弧最多可能存在一个交点，交点即为圆弧起点
		param[0] = -1.0;
	}
	return result;
}
//求两条圆弧的交点
int PathIntersect::IntersectPath(ArcPath* arc_path1, ArcPath* arc_path2, double param[]) {
	/*******************************************************************************
	 * 设：
	 * 第一条圆弧的圆心为O1，半径为r1。第一条圆弧上的点P = O1 + r1 * x * cos(theta) + r1 * y * sin(theta)，
	 * theta = 0时表示起点坐标
	 * 第二条圆弧的圆心为O2，半径为r2
	 * 两个圆弧的圆心距离为d，距离的平方为square_d
	 * 两条圆弧的交点P满足|O2P| = r2
	 ********************************************************************************/
	double r1 = arc_path1->m_radius;
	double r2 = arc_path2->m_radius;
	Vector O2O1 = arc_path1->m_center - arc_path2->m_center;

	//首先排除两个圆弧同心的情况
	//if(O2O1.is_zero()){
	//hmc2016.02.24  解决TR3293，降低判断同心圆的精度限制，防止在圆弧插入型刀补时，求不出交点
	if(fabs(O2O1.x()) < kMachineZero && fabs(O2O1.y()) < kMachineZero && fabs(O2O1.z()) < kMachineZero) {
		if(fabs(r1 - r2) < kMachineZero) {
			//两个圆弧重合
			return kInfinitePoints;
		}
		else {
			//两个圆弧同心，但是没有交点
			return 0;
		}
	}

	//其次排除圆心距大于半径之和的情况
	//znn 2016.04.27 解决TR-3293 设定判断同心圆的精度限制，防止在圆弧缩短型刀补时，求不出交点
	if((O2O1.norm()-(r1+r2)) > kMachineZero) {
		//两圆不相交，没有交点
		return 0;
	}

	int param_num = 0;
	//圆弧不同心的情况
	Vector x = arc_path1->m_start_radius_dir;
	Vector y = arc_path1->m_start_tangent;
	double square_d = O2O1 * O2O1;

	double m = r1 * r1 - r2 * r2 + square_d;
	double n1 = 2.0 * (O2O1 * x) * r1;
	double n2 = 2.0 * (O2O1 * y) * r1;
	//根据|O2P| = r2得到方程：n1 * cos(theta) + n2 * sin(theta) + m = 0

	//znn 2016.05.04 解决TR CNCB-147
	//m, n1, n2三个方程系数在临界过渡时都会非常小，但决定走哪个求解分支的是三者之间的比例
	//如果单看n1,或者n2，会导致临界过渡时，计算交点位置有误，不能满足后续精度要求
	if(m != 0.0){
		n1 /= m;
		n2 /= m;
		m = 1.0;
	}else if(n1 != 0.0 && n1 <= n2) {
		n2 /= n1;
		n1 = 1.0;
	}else if(n2 != 0.0 && n2 < n1) {
		n1 /= n2;
		n2 = 1.0;
	}

	if(fabs(n1) < kZeroDouble) {
		//如果n1为零，直接得到sin(theta)的值
		double sin_theta = - m / n2;
		param_num = ArcPath::GetParamBySin(sin_theta, param);
	}
	else if(fabs(n2) < kZeroDouble) {
		//如果n2为零，直接得到cos(theta)的值
		double cos_theta = - m / n1;
		param_num = ArcPath::GetParamByCos(cos_theta, param);
	}
	else {
		//根据n1 * cos(theta) + n2 * sin(theta) + m = 0得到方程：
		//(n1 * n1 + n2 * n2) * cos^2(theta) + 2 * m * n1 * cos(theta) + m * m - n2 * n2 = 0
		double square_n2 = n2 * n2;
		double a = n1 * n1 + square_n2;
		double b = (2.0 * m * n1) / a;		//将二次项系数a标准化为1.0，则b和c需要除以a
		double c = (m * m - square_n2) / a;
		a = 1.0;

		//通过解二次方程得到cos_theta的值
		double solution[2];
		int num = EquationSolving::SolveQuadratic(a, b, c, solution);
		if(num == 2) {
			//如果通过第一个solution得到的余弦无效，index为零；否则为1
			int index = 0;
			//判断param[0]=cos(theta)是否在有效范围内
			if(fabs(solution[0]) < 1.0 + kZeroDouble) {
				param[index++] = ArcPath::GetParam(solution[0], -(n1 * solution[0] + m) / n2);
			}
			param[index++] = ArcPath::GetParam(solution[1], -(n1 * solution[1] + m) / n2);
			param_num = index;
		}
		else if(num == 1) {
			if(fabs(solution[0]) < 1.0 + kZeroDouble) {
				//根据n1 * cos(theta) + n2 * sin(theta) + m = 0得到sin_theta的值
				param[0] = ArcPath::GetParam(solution[0], -(n1 * solution[0] + m) / n2);
				param_num = 1;
			}
			else {
				param_num = 0;
			}
		}
		else {
			param_num = 0;
		}
	}
	//如果计算得到的圆弧参数为4.0（整圆），应该按照零度圆弧计算
	for(int i=0; i<param_num; i++) {
		if(4.0 - param[i] < kMachineZero) {
			param[i] = 0.0;
		}
	}
	return param_num;
}
//int PathIntersect::IntersectPath(SpiralPath* spiral_path, LinePath* line_path, double param[]) {
//	//首先计算直线的倾斜角度，螺线上划分区域以便按照区间牛顿迭代求解，这个区域就是按照直线的倾斜角度（与螺线起点法向量夹角）划分
//	Vector line_dir(line_path->get_direction());
//	double cos_theta = line_dir * spiral_path->get_start_radius_dir();
//	Vector cross = spiral_path->get_start_radius_dir().cross(line_dir);
//	double sin_theta = cross * spiral_path->get_normal();
//	double decline_angle;
//	if(sin_theta > 0) {
//		decline_angle = my_acos(cos_theta);
//	}
//	else {
//		//寻找离起点位置最近的直线方向
//		decline_angle = PI - my_acos(cos_theta);
//		line_dir = -line_dir;
//	}
//	//寻找交点的区域被穿过螺线中心与line_path平行的直线分为两部分，寻找包含line_path的那部分
//	Vector OP(line_path->get_end_point() - spiral_path->get_center());
//	cross = line_dir.cross(OP);
//	cos_theta = cross * spiral_path->get_normal();
//	double domain[2] = {decline_angle, decline_angle + PI};
//	if(cos_theta < 0) {
//		domain[0] = decline_angle - PI;
//		domain[1] = decline_angle;
//	}
//	double spiral_angle = spiral_path->get_angle();
//	if(domain[0] < spiral_angle) {
//		//计算直线与螺线相交时的目标函数系数
//		//与直线垂直并且在螺线所在平面上的向量
//		Vector n(spiral_path->get_normal().cross(line_path->get_direction()));
//		//PO表示直线终点指向螺线中心的向量
//		Vector PO(spiral_path->get_center() - line_path->get_end_point());
//		double cos_alpha = n * spiral_path->get_start_radius_dir();
//		double sin_alpha = n * spiral_path->get_start_tangent();
//		//计算向量n与螺线起点法向量的夹角
//		m_coeff[2] = my_acos(cos_alpha);
//		if(sin_alpha < 0) {
//			m_coeff[2] = TWO_PI - m_coeff[2];
//		}
//		m_coeff[0] = spiral_path->get_radius();
//		m_coeff[1] = spiral_path->get_radius_angle_ratio();
//		m_coeff[3] = PO * n;
//
//		int res_num = 0;
//		double solution;
//		int res;
//		domain[0] -= TWO_PI;
//		domain[1] -= TWO_PI;
//		do {
//			domain[0] += TWO_PI;
//			domain[1] += TWO_PI;
//			res = EquationSolving::NewTonDichotomy(Spiral_Line_P, Spiral_Line_D, domain[0] + HALF_PI, domain[0], domain[1], 0, solution);
//			if(res == 1) {
//				param[0] = solution;
//				res_num++;
//			}
//			res = EquationSolving::NewTonDichotomy(Spiral_Line_P, Spiral_Line_D, domain[0] + HALF_PI, domain[0], domain[1], 1, solution);
//			if(res == 1) {
//				param[1] = solution;
//				res_num++;
//				return res_num;
//			}
//		} while(domain[1] < spiral_angle);
//		return res_num;
//	}
//	else {
//		//直接求交点
//		return 0;
//	}
//}
double PathIntersect::Spiral_Line_P(double param) {
	//m_coeff[0]:r0	m_coeff[1]:k	m_coeff[2]:alpha	m_coeff[3]:OP*n
	double res = (m_coeff[0] + m_coeff[1] * param) * cos(param - m_coeff[2]) - m_coeff[3];
	return res;
}
double PathIntersect::Spiral_Line_D(double param) {
	//m_coeff[0]:r0	m_coeff[1]:k	m_coeff[2]:alpha	m_coeff[3]:OP*n
	double res = m_coeff[1] * cos(m_coeff[2] - param) - (m_coeff[0] + m_coeff[1] * param) * sin(param - m_coeff[2]);
	return res;
}
void PathIntersect::SetCoeff(double coeff[], int num) {
	for(int i=0; i<num; i++) {
		m_coeff[i] = coeff[i];
	}
}
}
