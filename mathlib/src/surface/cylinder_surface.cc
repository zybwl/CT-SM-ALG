/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file cylinder_surface.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含圆弧平面类的定义
 *
 */
#include "cylinder_surface.h"
#include "line_path.h"
#include "inequality_solving.h"
#include "arc_path.h"

namespace mathlib {

CylinderSurface::CylinderSurface(const Vector& center, const Vector& direction, double radius) {
	m_axis = new Line(center, direction);
	m_radius = radius;
}
//求在柱面法向量一侧并且在直线上的点集
Set<double> CylinderSurface::GetLineFrontPart(LinePath* line_path, double deviation) const {
	/************************************************************************************
	 * 设直线的起点为A，单位方向矢量为k，直线上的任意一点P = A + k * t，其中t为P到起点的长度
	 * 设柱面的轴线单位方向矢量为n，轴线上的一点为M，柱面半径为r
	 * 根据P点到柱面轴线的距离小于柱面半径radius，PM^2 - (PM * n)^2 <= r^2	---不等式1
	 * 根据设置的偏差为deviation，则不等式修改为：
	 * M^2 - (PM * n)^2 <= (r + deviation)^2
	 * 展开得到关于t的一元二次方程：
	 * (1 - (k * n)^2) * t^2 + 2((MA * k) - (MA * n) * (k * n)) * t
	 * + MA^2 - (r + deviation)^2 - (MA * n)^2 <= 0
	 *************************************************************************************/
	Vector MA = line_path->get_start_point() - m_axis->GetPoint();
	Vector k(line_path->m_direction);
	Vector n(m_axis->GetDirection());

	double k_n = k * n;
	double MA_k = MA * k;
	double MA_n = MA * n;
	//求一元二次方程的系数
	double a = 1 - k_n * k_n;
	double b = 2.0 * (MA_k - MA_n * k_n);
	double radius = m_radius + deviation;
	double c = MA * MA - radius * radius - MA_n * MA_n;

	//解关于不等式
	Set<double> intersection = InequalitySolving::SolveQuadratic(-a, -b, -c);
	return intersection;
}
//求在柱面法向量一侧并且在圆弧上的点集
Set<double> CylinderSurface::GetArcFrontPart(ArcPath* arc_path, double deviation) const {
	/********************************************************************************
	 * 设圆弧的圆心为O，半径为R，圆弧上的任意一点P表示成
	 * P = O + x * cos(theta) + y * sin(theta)，其中x为圆心到起点方向的单位矢量，y为沿圆弧
	 * 平面法向量将x旋转90度后得到的单位矢量
	 * 设柱面的轴线单位方向矢量为n，轴线上的一点为M，取M点使得满足MO * n = 0，柱面半径为r
	 * 根据P点到柱面轴线的距离小于柱面半径radius，得到关于t的一元二次方程：
	 * PM^2 - (PM * n)^2 <= (r + deviation)^2，代入以上关系展开可得：
	 * -R^2 * ((x * n)^2 - (y * n)^2) * cos^2(theta) + 2.0 * MO * x * cos(theta) * R +
	 * MO^2 + R^2 - r + deviation^2 - R^2 * (y * n) <= 2.0 * sin(theta) * (
	 * (x * n) * (y * n) * R^2 * cos(theta) - MO * y * R)		--不等式1
	 *******************************************************************************/
	Vector O(arc_path->m_center);
	Vector N(m_axis->GetPoint());		//N为圆柱轴线上的任意一点
	Vector NO = O - N;
	Vector n(m_axis->GetDirection());

	//在圆柱的轴线上找一点M，使得OM与单位矢量n垂直
	Vector M(N + n * (NO * n));
	double R = arc_path->m_radius;
	Vector MO = O -M;

	Vector x = arc_path->m_start_radius_dir;
	Vector y = arc_path->m_start_tangent;
	double x_n = x * n;
	double y_n = y * n;
	double squ_y_n = y_n * y_n;
	double squ_R = R * R;

	//将不等式1化为不等式2：m * cos(theta)^2 + p * cos(theta) + q >= sin(theta) * (u * cos(theta) + w)的形式
	double m = squ_R  * (x_n * x_n - y_n * y_n);
	double p = -2.0 * (MO * x) * R;
	double radius = m_radius;
	double q = radius * radius + squ_R * squ_y_n - MO * MO - squ_R;
	double u = -2.0 * squ_R * x_n * y_n;
	double w = 2.0 * R * (MO * y);

	/*************************************************************************
	 * 设不等式2的左边表达式为left，右边表达式为right，part_r = u * cos(theta) + w，
	 * 则原不等式可以表示为：left >= right = sin(theta) * part_r
	 * 不等式2可以表示成不等式3：
	 * left > sin(theta) * part_r = right
	 * 设left > 0得到的cos(theta)取值范围的集合为S1
	 * 设part_r > 0得到的cos(theta)取值范围的集合为S2
	 * 设left^2 > right^2得到的cos(theta)取值范围的集合为S3
	 **************************************************************************/
	//left > 0的解集
	Set<double> s1(InequalitySolving::SolveQuadratic(m, p, q));
	//将cos(theta)取值范围之外的子区间去除
	s1 &= kCosSet;
	Set<double> c_s1(s1.get_complement(kCosSet));	//S1的补集
	//part_r > 0的解集
	Set<double> s2(InequalitySolving::SolveLinear(u, w));
	//将cos(theta)取值范围之外的子区间去除
	s2 = kCosSet;
	Set<double> c_s2(s2.get_complement(kCosSet));	//S2的补集
	//left^2 > right^2的解集
	//m^2 * t^4 + (2 * m * p - u) * t^3 + (2 * m * q + p^2 + w) * t^2 + (2 * p * q - u) * t + q^2 - w >= 0
	Set<double> s3(InequalitySolving::SolveQuartic(m * m, 2 * m * p - u, 2 * m * q + p * p + w, 2 * p * q - u, q * q - w));
	//将cos(theta)取值范围之外的子区间去除
	s3 &= kCosSet;
	Set<double> c_s3(s3.get_complement(kCosSet));	//S3的补集

	//对不等式3分情况讨论
	//第一种情况，sin(theta) > 0, 0 < theta < 180
	Set<double> set_case1_1(s1 & c_s2);				//left > 0时，part_r < 0
	Set<double> set_case1_2(s1 & s2 & s3);			//left > 0时，part_r > 0，并且left^2 > right^2
	Set<double> set_case1_3(c_s1 & c_s2 & c_s3);	//left < 0时，part_r < 0，并且left^2 < right^2
	//取以上三种case的并集
	Set<double> set_case1(set_case1_1 | set_case1_2 | set_case1_3);
	//对于以上情况，前提是sin(theta) > 0, 0 < theta < 180，用圆弧的参数制表示，param = -cos(theta) + 1.0
	//cos(theta)的取值范围是(0, 2)
	set_case1 = -set_case1;
	set_case1 += 1.0;

	//第二种情况，sin(theta) < 0，180 < theta < 360
	Set<double> set_case2_1(s1 & s2);				//left > 0时，part_r > 0
	Set<double> set_case2_2(s1 & c_s2 & s3);		//left > 0时，part_r < 0，并且left^2 > right^2
	Set<double> set_case2_3(c_s1 & s2 & c_s3);		//left < 0时，part_r > 0，并且left^2 < right^2
	//取以上三种case的并集
	Set<double> set_case2(set_case2_1 | set_case2_2 | set_case2_3);
	//对于以上情况，前提是sin(theta) < 0，180 < theta < 360，用圆弧的参数制表示，param = cos(theta) + 2。0
	//cos(theta)的取值范围是(2, 4)
	set_case2 += 3.0;

	//将以上两种情况合并，取其并集
	set_case1 |= set_case2;
	if(arc_path->get_radius() > kZeroDouble) {
		set_case1.enlarge(deviation / arc_path->get_radius());
	}
	return set_case1;
}
//判断点是否在曲面的内侧
bool CylinderSurface::IsInFront(const Vector& point, double deviation) const {
	/**************************************************************
	 * 设指定点为A，圆柱面轴线上的一点为P，轴线的方向单位矢量为k
	 * A点在轴线上的投影为B
	 * error = AB^2 - r^2
	 **************************************************************/
	Vector PA = m_axis->GetPoint() - point;
	Vector normal = m_axis->GetDirection();
	//PA向量在轴线上的投影
	double l_PB = PA * normal;
	double AB_square = PA * PA - l_PB * l_PB;
	double error = AB_square - m_radius * m_radius;

	//AB的长度为A到柱面轴线的距离，如果距离小于柱面半径，则点在柱面内侧
	if(error < deviation * deviation) {
		return true;
	}
	return false;
}
}
