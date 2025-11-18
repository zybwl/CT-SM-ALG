/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file round_joint.cc
 * @author 陈晓颖
 * @date 2013-12-9
 * @brief 本源文件包含刀具半径补偿圆弧转接类定义。
 *
 */
#include "line_path.h"
#include "round_joint.h"
#include "arc_path.h"
#include "path_intersect.h"
#include "data_definition.h"

//将两条路径转接
int RoundJoint::Join(Path* path1, Path* path2, const Vector& normal, const Vector& arc_center, double radius, Path**& joint_pathes, Joint::JointType joint_type) {
	//根据转接类型进行转接处理
	switch(joint_type) {
	case SMOOTHING:
	{
		//平滑型过渡，是自然转接，插入一条直线，将第一条路径终点与第二条路径起点直接连接起来
		//插入路径
		//插入两条路径
		joint_pathes = new Path*[1];
		joint_pathes[0] = new LinePath(path1->get_end_point(), path2->get_start_point());
		return 1;
	}
	break;

	case ELONGATION:
	case INSERTION: {
		joint_pathes = new Path*[1];
		if(radius > 0.0) {
			//伸长型和插入型的圆弧转接处理相同，都是在路径中间插入一段圆弧，半径大于零，圆弧的法向量与半径补偿的法向量相反
			joint_pathes[0] = new ArcPath(path1->get_end_point(), path2->get_start_point(),
					arc_center, -normal, radius, false);
		}
		else {
			//伸长型和插入型的圆弧转接处理相同，都是在路径中间插入一段圆弧，半径小于零，圆弧的法向量与半径补偿的法向量相同
			joint_pathes[0] = new ArcPath(path1->get_end_point(), path2->get_start_point(),
					arc_center, normal, radius, false);
		}
		return 1;
	}
	break;
	default: {
		//缩短型，同直线转接的缩短型，直接求两条路径的交点
		double* param;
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
			//目前计算精度不能达到1e-8的要求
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
		//缩短型不需要转接路径
		return 0;
	}
	break;
	}
	return 0;
}

