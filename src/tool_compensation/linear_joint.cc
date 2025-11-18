/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file linear_joint.cc
 * @author 陈晓颖
 * @date 2013-12-9
 * @brief 本源文件包含刀具半径补偿直线转接类定义。
 *
 */
#include "data_definition.h"
#include "linear_joint.h"
#include "path.h"
#include "line_path.h"
#include "arc_path.h"
#include "path_intersect.h"
#include "equation_solving.h"
using namespace mathlib;

//将两条路径转接
int LinearJoint::Join(Path* path1, Path* path2, Vector& normal, Path**& pathes, Joint::JointType joint_type) {
	//根据转接类型进行转接处理
	switch(joint_type) {
	case SMOOTHING:
	{
		//平滑型过渡，是自然转接，插入一条直线，将第一条路径终点与第二条路径起点直接连接起来
		//插入路径
		//插入两条路径
		pathes = new Path*[1];
		pathes[0] = new LinePath(path1->get_end_point(), path2->get_start_point());
		return 1;
	}
	break;
	case ELONGATION:
	{
		//伸长型转接，用第一条路径的终点处切线与第二条路径的起点切线的交点连接两条路径
		//由第一条路径终点生成直线
		LinePath line_path1(path1->get_end_point(), path1->get_end_tangent(), false);
		//由第二条路径起点生成直线
		LinePath line_path2(path2->get_start_point(), path2->get_start_tangent(), false);

		double param[1];
		int num = PathIntersect::IntersectPath(&line_path1, &line_path2, param);
		//如果两条直线有且只有一个交点，则在两条路径中间加入转接直线路径
		if(num == 1) {
			Vector intersect_point(line_path1.GetPosByParam(param[0]));
			pathes = new Path*[2];
			//插入两条路径
			pathes[0] = new LinePath(path1->get_end_point(), intersect_point, path1->get_end_tangent());
			pathes[1] = new LinePath(intersect_point, path2->get_start_point(), path2->get_start_tangent());
			return 2;
		}
		else if(num == 0) {
			//两条路径没有交点，转接失败
			return -1;
		}
		//两条直线路径重合，不再需要转接路径
		return 0;
	}
	break;
	case SHORTEN:
	{
		double* param;
		//缩短型转接，直接求两个路径的交点
		int num = PathIntersect::Intersect(path2, path1, param);
		//如果路径有交点，则从交点中筛选离第二条路径起点最近的值
		if(num > 0) {
			//因为交点参数是用第二条路径表示，参数在起点为零，与当前点到起点的距离成正比。因此从中选择大于零并且最小的值作为交点的参数解
			int search_index = 0;
			double intersect_param = param[search_index++];
			while(search_index < num) {
				if(param[search_index-1] < -ZERO) {
					//如果之前参数小于零，直接取下一个参数
					intersect_param = param[search_index];
				}
				else if((param[search_index - 1] > ZERO) && (param[search_index] >= -ZERO) && (param[search_index - 1] > param[search_index])){
					intersect_param = param[search_index];
				}
				search_index++;
			}
			//检验得到的交点参数值的合法性
			if(intersect_param < -ZERO) {
				delete[] param;
				param = NULL;
				return -1;
			}
			else if(intersect_param < ZERO) {
				intersect_param = 0.0;
			}
			//路径的交点
			Vector intersect_point(path2->GetPosByParam(intersect_param));
			//求出路径的交点之后需要检验交点是否合法，即如果交点在第二条刀补路径终点之后或者第一条刀补路径起点之前，则交点不合法，刀补半径值过大
			if(intersect_param > path2->GetRange()) {
				//交点参数即为用第二条路径表示的参数，直接对比范围即可
				delete[] param;
				param = NULL;
				return -1;
			}
			else {
				//判断交点是否在第一条路径起点之前
				double path1_param = path1->CalcParamForPos(intersect_point);
				if(path1_param < 0.0) {
					delete[] param;
					param = NULL;
					return -1;
				}
			}
			//连接后的两条路径直接在交点处转接
			path1->SetEndPoint(intersect_point);
			path2->SetStartPoint(intersect_point);
			delete[] param;
			param = NULL;
		}
		else if(num == 0) {
			return -1;
		}
		//两条路径为缩短型转接，中间不需要转接路径
		return 0;
	}
	break;
	default:
	{
		//插入型转接，在两个路径交汇处插入直线段
		/*********************************************************************************
		 * 设第一条路径的终点为A，在A点处的切线方向向量为k1；第二条路径的起点为B，在起点处的切线方向向量为k2
		 * 在两条路径中间插入的直线线段AP，PQ，QB满足：
		 * P = A + t * k1
		 * Q = B - t * k2
		 * |PQ| = 2 * t, t > 0
		 * 得到PQ^2 = AB^2 - 2 * AB * (k1 + k2) * t + t^2 * (k1 + k2)^2 = 4 * t^2
		 * 即：(4 - (k1 + k2)^2) * t^2 + 2 * AB * (k1 + k2) * t - AB^2 = 0
		 * 解方程1得到t，从而可以得到P和Q的坐标
		 *********************************************************************************/
		Vector AB(path2->get_start_point() - path1->get_end_point());
		Vector k1_k2(path1->get_end_tangent() + path2->get_start_tangent());

		double a = 4.0 - k1_k2 * k1_k2;
		double b = 2.0 * (AB * k1_k2);
		double c = -AB * AB;
		double param[2];
		int num = EquationSolving::SolveQuadratic(a, b, c, param);
		//只有在a，b，c都为零时才出现有无穷多解的情况，这时第一条路径刀补后的终点和第二条路径刀补后的起点重合，直接将
		//方程解设置为0
		if(num == -1) {
			param[0] = 0.0;
			num = 1;
		}
		if(num > 0) {
			//从所有根中选择大于零并且值最小的解
			if((num == 2) && (param[1] > -ZERO)) {
				if(param[0] < -ZERO) {
					param[0] = param[1];
				}
				else if(param[0] > param[1]) {
					param[0] = param[1];
				}
			}
			if(param[0] > -ZERO) {
				//找到相应的解，求P和Q的坐标
				Vector P(path1->get_end_point() + path1->get_end_tangent() * param[0]);
				Vector Q(path2->get_start_point() - path2->get_start_tangent() * param[0]);

				pathes = new Path*[3];
				//线段AP
				pathes[0] = new LinePath(path1->get_end_point(), P, path1->get_end_tangent());
				//线段PQ
				pathes[1] = new LinePath(P, Q);
				//线段QB
				pathes[2] = new LinePath(Q, path2->get_start_point(), -path2->get_start_tangent());
				return 3;
			}
		}
		//不能求出转接线段，则转接失败
		return -1;
	}
	break;
	}
	return 0;
}


