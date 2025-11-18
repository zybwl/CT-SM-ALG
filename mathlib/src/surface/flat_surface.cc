/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file flat_surface.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含平面类的定义
 *
 */
#include "flat_surface.h"
#include "line_path.h"
#include "arc_path.h"
#include "inequality_solving.h"
#include "spiral_path.h"
#include "helix_path.h"
#include "path_intersect.h"
#include "equation_solving.h"

namespace mathlib {
//求在平面法向量一侧并且在直线上的点集
Set<double> FlatSurface::GetLineFrontPart(LinePath* line_path, double deviation) const {
	/****************************************************************
	 * 设平面上的点为P，平面的前方方向法向量为m_normal
	 * 直线路径的起点为M，单位方向矢量为k，设直线路径上的任意一点为Q
	 * 如果直线路径在平面的前方，则对直线路径上的任意一点Q，都满足：
	 * PQ * m_normal > 0，
	 * 给定偏差时，上式变为：PQ * m_normal > -deviation		---不等式1
	 * 将P = M + t * k代入不等式1，得到：
	 * (M + t * k - P) * m_normal > -deviation，展开得：
	 * t * (k * m_normal) + PM * m_normal + deviation > 0
	 *****************************************************************/
	Vector PM = line_path->get_start_point() - m_point;
	double PM_n = PM * m_normal + deviation;
	double k_n = line_path->m_direction * m_normal;

	return Set<double>(InequalitySolving::SolveLinear(k_n, PM_n));
}
//求在平面法向量一侧并且在圆弧上的点集
Set<double> FlatSurface::GetArcFrontPart(ArcPath* arc_path, double deviation) const {
	//设圆弧起点半径方向的矢量为x
	Vector x_vector = arc_path->m_start_point - arc_path->m_center;
	//在圆弧平面内将x轴沿圆弧指定方向旋转90度之后得到的方向矢量为y，也是圆弧起点切线方向
	Vector y_vector = arc_path->m_normal.cross(x_vector);
	//设圆弧圆心为O，平面上的点为P
	Vector PO = arc_path->m_center - m_point;
	/****************************************************************************************
	 * 圆弧上的任意一点表示为Q = O + x_vector * cos(theta) + y_vector * sin(theta)
	 * 如果点Q在平面的前方，则PQ * m_normal >= 0
	 * 给定偏差时，上式变为：
	 * PQ * m_normal > -deviation		---不等式1
	 * 将Q = O + x_vector * cos(theta) + y_vector * sin(theta)代入不等式1，得到：
	 * PO * m_normal + x_vector * m_normal * cos(theta) +
	 * 		y_vector * m_normal * sin(theta) + deviation >= 0	不等式2
	 * 设	x = x_vector * m_normal
	 * 		y = y_vector * m_normal
	 * 		p = PO * m_normal + deviation
	 * 不等式2可化为： x * cos(theta) + y * sin(theta) + p >= 0
	 * 设t = cos(theta)，可以得到关于t的不等式：
	 * x * t + p >= -y * sin(theta)，其解集分为以下两种情况讨论：
	 * 1. -y * sin(theta) > 0时，
	 * 		x * t + p > 0并且(x * t + p)^2 >= y^2 * (1 - t^2)即：
	 * 		x * t + p > 0并且(x^2 + y^2) * t^2 - 2 * p * x * t + p^2 - y^2 >= 0
	 * 2. -y * sin(theta) < 0时，
	 * 		- 第一种分支情况：x * t + p >= 0
	 * 		- 第二种分支情况：x * t + p < 0并且(x * t + p)^2 < y^2 * (1 - t^2)，即：
	 * 			x * t + p < 0并且(x^2 + y^2) * t^2 - 2 * p * x * t + p^2 - y^2 < 0
	*****************************************************************************************/
	double x = x_vector * m_normal;
	double y = y_vector * m_normal;
	double p = PO * m_normal;

	double square_y = y * y;
	double a = x * x + square_y;
	double b = 2.0 * p * x;
	double c = p * p - square_y;

	//一元二次不等式(x^2 + y^2) * t^2 - 2 * p * x * t + p^2 - y^2 >= 0的解集
	Set<double> quadratic_set(InequalitySolving::SolveQuadratic(a, b, c));
	//cos(theta)的取值范围是(-1.0, 1.0)，舍去cos取值范围之外的区域
	quadratic_set &= kCosSet;
	//一元一次不等式 x * t + p >= 0的解集
	Set<double> linear_set(InequalitySolving::SolveLinear(x, p));
	//cos(theta)的取值范围是(-1.0, 1.0)，舍去cos取值范围之外的区域
	linear_set &= kCosSet;

	//首先讨论第一种情况，-y * sin(theta) > 0
	Set<double> set1(quadratic_set & linear_set);
	//处理-y * sin(theta) > 0时t的范围
	if(y >= 0.0) {
		//如果y>0，则sin(theta) = -sqrt(1 - t^2)取负才能满足-y * sin(theta) > 0的要求
		//sin(theta) < 0，180 < theta < 360, 2 < 圆弧参数f = 3 + t = 3 + cos(theta) < 4
		set1 += 3.0;
	}
	else {
		//如果y<0，则sin(theta) = sqrt(1 - t^2)取正才能满足-y * sin(theta) > 0的要求
		//sin(theta) > 0，0 < theta < 180, 0 < 圆弧参数f = -t + 1 = -cos(theta) + 1 < 2
		set1 = -set1;
		set1 += 1.0;
	}


	//然后讨论第二种情况，-y * sin(theta) < 0
	//第二种情况的第一个分支
	Set<double> set2(linear_set);

	//第二种情况的第二个分支
	Set<double> set2_2((quadratic_set.get_complement(kCosSet)) & (linear_set.get_complement(kCosSet)));

	//取两个分支的并集
	set2 |= set2_2;
	//处理(+/-) y * sqrt(1 - t^2) < 0时t的范围
	if(y >= 0.0) {
		//如果y>0，则sin(theta) = sqrt(1 - t^2)取正才能满足-y * sin(theta) < 0的要求
		//sin(theta) > 0，0 < theta < 180, 0 < 圆弧参数f = -t + 1 = -cos(theta) + 1 < 2
		set2 = -set2;
		set2 += 1.0;
	}
	else {
		//如果y<0，则sin(theta) = -sqrt(1 - t^2)取负才能满足-y * sin(theta) < 0的要求
		//sin(theta) < 0，180 < theta < 360, 2 < 圆弧参数f = 2 + t = 3 + cos(theta) < 4
		set2 += 3.0;
	}
	set1 |= set2;
	if(arc_path->get_radius() > kZeroDouble) {
		set1.enlarge(deviation / arc_path->get_radius());
	}
	return set1;
}
//求在平面法向量一侧并且在螺旋线上的点集
Set<double> FlatSurface::GetHelixFrontPart(HelixPath* helix_path, double deviation) const {
	//TODO：目前只处理螺旋线的底面轴线与平面垂直或平行的情况
	Vector helix_axe_dir(helix_path->get_axe_dir());
	//用内积判断螺旋线轴的方向与平面法向量的夹角
	double product = helix_axe_dir * m_normal;
	if(fabs(product) < kZeroDouble) {
		//理螺旋线的底面轴线与平面垂直
		double angle = helix_path->get_angle();
		double first_round_angle = angle;
		//螺旋线轴的方向与平面法向量垂直，将螺旋线沿轴方向投影到圆弧平面上，这样只需要计算投影后的圆弧在平面之前的部分
		//检查时只需要获取2*PI之内的圆弧
		if(first_round_angle > TWO_PI) {
			first_round_angle = TWO_PI;
		}
		ArcPath* arc_path = new ArcPath(helix_path->get_start_point(), helix_path->get_end_point() - helix_axe_dir * helix_path->get_axe_length(),
				helix_path->get_center(), helix_path->get_normal(), helix_path->get_radius(), first_round_angle);
		Set<double> arc_param_set = GetArcFrontPart(arc_path, deviation);
		//获取圆弧在平面前的参数集合的节点
		int num = arc_param_set.get_node_num();
		double nodes[num];
		arc_param_set.get_nodes(nodes);
		//将这些节点(角度余弦的变形函数)转化为角度
		for(int i=0; i<num; i++) {
			if(nodes[i] < 2.0) {
				nodes[i] = my_acos(1.0 - nodes[i]);
			}
			else {
				nodes[i] = TWO_PI - my_acos(nodes[i] - 3.0);
			}
		}
		Set<double> set = Set<double>(nodes, num);
		int rev = angle / TWO_PI;
		Set<double> next_set(set);
		//将后续螺线圈数依次添加到集合中
		for(int i=1; i<rev; i++) {
			next_set += TWO_PI;
			set |= next_set;
		}
		if(rev > 1) {
			//最后一圈的处理，最后一圈可能不满整2*PI，需要做特殊处理
			double round_angle = rev * TWO_PI;
			Set<double> rest_set(round_angle, angle);
			next_set += TWO_PI;
			next_set &= rest_set;
			set |= next_set;
		}

		delete arc_path;
		return set;
	}
	else if(fabs(fabs(product) - 1.0) < kZeroDouble) {
		//理螺旋线的底面轴线与平面平行，只需要判断螺线的轴线是否在平面之上
		LinePath* helix_axe = new LinePath(helix_path->get_start_point(), helix_axe_dir, true, helix_path->get_axe_length());
		Set<double> set = GetLineFrontPart(helix_axe, deviation);
		set /= helix_path->get_line_angle_ratio();
		delete helix_axe;
		return set;
	}
	return Set<double>();
}
//求在平面法向量一侧并且在螺线上的点集
Set<double> FlatSurface::GetSpiralFrontPart(SpiralPath* spiral_path, double deviation) const {
	//根据螺线的法向量与平面法向量的乘积确定螺线所在平面与当前平面的关系
	Vector n1(spiral_path->get_normal());
	double product = n1 * m_normal;
	if(fabs(fabs(product) - 1.0) < kZeroDouble) {
		//螺线所在的平面与当前平面平行
		if(IsInFront(spiral_path->get_center(), deviation)) {
			//如果圆心在平面的前方，则整个螺线在平面的前方；否则返回空集
			return Set<double>(0.0, spiral_path->GetRange());
		}
		else {
			return Set<double>();
		}
	}
	else {
		Set<double> set = Set<double>();
		//螺线所在的平面与当前平面不平行
		/************************************************************************************
		 * 设螺线平面的法向量为n1
		 * 设当前平面的法向量为n2
		 * 设螺线平面与当前平面的交线的单位法向量为l，则l为n1和n2的公垂线
		 * 设螺线的中心为O，从O点向当前平面做垂线交平面于Q
		 * 设OQ的单位向量为q，则q为n1和l的公垂线
		 *************************************************************************************/
		Vector l(m_normal.cross(n1));
		l.normalize();

		Vector q(n1.cross(l));	//n1和l垂直，所以m向量为单位向量
		Vector O(spiral_path->get_center());
		//连接螺线中心与当前平面上一点P的向量，其在单位向量m上的投影即为OQ
		double l_OQ = (q * (m_point - O));
		Vector OQ(q * l_OQ);
		Vector Q(O + OQ);
		if(l_OQ < 0.0) {
			//使q与OQ方向相同；l_OQ表示为向量OQ的长度，所以应该为正
			q.negate();
			l_OQ = -l_OQ;
		}
		/************************************************************************************
		 * TODO：如果计算螺线与直线的全部交点，因为需要迭代，可能导致计算时间非常长。在此只做简化的计算。
		 * 简化计算的目的是只在最有可能与直线相交的两圈螺线内寻找其与直线的交点，这个范围应该为半径最大的两圈。
		 * 用螺线的旋转角度作为参数表示这个搜索范围
		 * 因此对螺线分两种情况讨论：
		 * 	设螺线总的旋转角度为alpha，即起点处角度为0，终点处角度为alpha
		 * 	1.螺线半径随旋转角度逐渐增大的情况。
		 * 		设螺线终点径向量为x，向量OQ与向量x的夹角为theta，-pi<theta<pi
		 *		每次搜索包含四个区域：
		 *			区域1:[alpha-(theta), alpha-(theta-0.5*pi)]
		 *			区域2:[alpha-(theta+0.5*pi), alpha-(theta)]
		 *			区域3:[alpha-(theta+pi), alpha-(theta+0.5*pi)]
		 *			区域4:[alpha-(theta+1.5*pi), alpha-(theta+pi)]
		 *		就半径而言，区域1>区域2>区域3>区域4，对于螺线刀补后的路径，考虑到刀补后的点所在区域，螺线与直线
		 *		的交点一定不在区域3内；对于没有刀补的螺线来说，其与直线交点只能在区域1和区域4内。所以4个区域搜索
		 *		时，只检查区域1，区域2和区域3，根据出现交点的最大可能性，搜索顺序为区域1，区域2，区域3
		 *		下一次搜索的范围即为这四个区域平移-2*pi
		 * 	2.螺线半径随旋转角度逐渐减小的情况。
		 * 		设螺线起点径向量为x，向量OQ与向量x的夹角为theta，-pi<theta<pi
		 *		每次搜索包含四个区域：
		 *			区域1:[theta-0.5*pi, theta]
		 *			区域2:[theta, theta+0.5*pi]
		 *			区域3:[theta+0.5*pi, theta+pi]
		 *			区域4:[theta+pi, theta+1.5*pi]
		 *		就半径而言，区域1>区域2>区域3>区域4，对于螺线刀补后的路径，考虑到刀补后的点所在区域，螺线与直线
		 *		的交点一定不在区域3内；对于没有刀补的螺线来说，其与直线交点只能在区域1和区域4内。所以4个区域搜索
		 *		时，只检查区域1，区域2和区域3，根据出现交点的最大可能性，搜索顺序为区域1，区域2，区域3
		 *		下一次搜索的范围即为这四个区域平移2*pi
		 *************************************************************************************/
		double ratio = spiral_path->get_radius_angle_ratio();
		double cos_theta;
		double sin_theta;
		double theta;
		void (*GetInterval)(double&, double&, int, double[]);
		void (*GetTotalinterval)(double&, double&, double[]);
		if(ratio > 0.0) {
			//螺线半径随旋转角度逐渐增大的情况
			Vector x(spiral_path->get_end_radius_dir());
			Vector y(spiral_path->get_end_tangent());
			cos_theta = q * x;
			sin_theta = q * y;
			theta = my_acos(cos_theta);
			if(sin_theta < 0.0) {
				//因为-pi<theta<pi，所以此时theta为负值
				theta = -theta;
			}
			else if(theta > HALF_PI){
				theta -= TWO_PI;
			}
			GetInterval = FlatSurface::GetEndinterval;
			GetTotalinterval = FlatSurface::GetTotalEndinterval;
		}
		else {
			//螺线半径随旋转角度逐渐减小的情况
			Vector x(spiral_path->get_start_radius_dir());
			Vector y(spiral_path->get_start_tangent());
			cos_theta = q * x;
			sin_theta = q * y;
			theta = my_acos(cos_theta);
			if(sin_theta < 0.0) {
				//因为-pi<theta<pi，所以此时theta为负值
				theta = -theta;
			}
			else if(theta > HALF_PI){
				theta -= TWO_PI;
			}
			GetInterval = FlatSurface::GetStartinterval;
			GetTotalinterval = FlatSurface::GetTotalStartinterval;
		}
		/****************************************************************************************
		 * 直线与螺线求交点，将直线与螺线方程联立
		 * 直线方程：P = Q + line_param * l
		 * 螺线方程：P = (r0 + k * spiral_param) * (x * cos(spiral_param) + y * sin(spiral_param))，
		 * x和y为螺线起点的径向量和切向向量
		 * 将直线和螺线方程联立：
		 * Q + line_param * l = (r0 + k * spiral_param) * (x * cos(spiral_param) + y * sin(spiral_param))
		 * 方程两边同时乘以向量q，因为向量q与l垂直，可以消去line_param:
		 * l_OQ = (r0 + k * spiral_param) * cos(spiral_param - theta)，
		 * 	其中theta为q与x方向的夹角
		 *****************************************************************************************/
		double coeff[4] = {spiral_path->get_radius(), ratio, theta, l_OQ};
		PathIntersect::SetCoeff(coeff, 4);
		double total_angle = spiral_path->get_angle();
		double end_theta = total_angle + ONE_AND_HALF_PI;	//表示theta超过此值就退出while循环
		double sides[2] = {0.0, 0.0};
		double solution;
		int total_intersect_num = 0;		//两次搜索找到的交点总个数
		int search_intersect_num = 0;		//每次搜索找到交点的个数
		int search_times = 0;				//表示搜索次数，每次搜索1～4区域
		int search_index[3] = {1, 2, 3};	//每次搜索区域的顺序
		int interval_intersect_num;			//表示在一个区域内交点的个数
		double intersect_param[2];			//表示每次搜索得到的交点参数

		double OQ_normal = OQ * m_normal;	//OQ与m_normal的乘积，为负表示螺线中心在平面前方；否则在后方
		do {
			if(search_times < 2) {
				search_intersect_num = 0;
				//如果搜索次数没有达到2次，计算螺线与直线的交点
				for(int i=0; i<3 && (search_intersect_num<2); i++) {
					GetInterval(theta, total_angle, search_index[i], sides);
					//在当前区域计算螺线与直线的交点
					interval_intersect_num = EquationSolving::NewtonDichotomy(PathIntersect::Spiral_Line_P, PathIntersect::Spiral_Line_D, sides[0], sides[0], sides[1], 0, solution);
					if(interval_intersect_num == 1) {
						//在本区域内只有一个交点，将得到的交点参数存储
						intersect_param[search_intersect_num] = solution;
					}
					else if(interval_intersect_num == 2) {
						intersect_param[0] = solution;
						interval_intersect_num = EquationSolving::NewtonDichotomy(PathIntersect::Spiral_Line_P, PathIntersect::Spiral_Line_D, sides[0], sides[0], sides[1], 1, solution);
						intersect_param[1] = solution;
					}
					search_intersect_num += interval_intersect_num;
				}
				//如果本次搜索得到两个交点，则将这两个交点组成在平面前方的螺线区域加入集合中
				if(search_intersect_num == 2) {
					if(OQ_normal > 0.0) {
						//螺线中心在平面后方
						if(intersect_param[0] > intersect_param[1]) {
							set.add(intersect_param[1], intersect_param[0]);
						}
						else {
							set.add(intersect_param[0], intersect_param[1]);
						}
					}
					else {
						//螺线中心在平面前方
						GetTotalinterval(theta, total_angle, sides);
						if(intersect_param[0] > intersect_param[1]) {
							set.add(sides[0], intersect_param[1]);
							set.add(intersect_param[0], sides[1]);
						}
						else {
							set.add(sides[0], intersect_param[0]);
							set.add(intersect_param[1], sides[1]);
						}
					}
					total_intersect_num += search_intersect_num;
				}
				else {
					if(OQ_normal <= 0.0) {
						//螺线中心在平面前方，并且没有交点，则当前区域所有点都是在平面前方
						GetTotalinterval(theta, total_angle, sides);
						set.add(sides[0], sides[1]);
					}
				}
			}
			else {
				//半径最大的两圈已经检查，剩余的螺线不再与直线求交点，根据螺线中心在平面前或是平面后直接加入集合或者直接舍弃
				if(OQ_normal > 0.0) {
					//螺线中心在平面后方，其余的点集直接舍弃
					break;
				}
				else {
					//螺线中心在平面前方，将其余点集增加到集合中
					GetTotalinterval(theta, total_angle, sides);
					set.add(sides[0], sides[1]);
				}
			}
			theta += TWO_PI;
			search_times++;
		} while(theta < end_theta);
		set.enlarge(deviation);
		return set;
	}
}
//判断点是否在曲面的内侧
bool FlatSurface::IsInFront(const Vector& point, double deviation) const {
	//首先求点到平面的距离
	double distance = (point - m_point) * m_normal;
	if(distance > -deviation) {
		return true;
	}
	return false;
}
}
