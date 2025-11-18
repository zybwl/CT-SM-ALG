/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file radius_compensation.cc
 * @author 陈晓颖
 * @date 2013-2-17
 * @brief 本源文件包含刀具半径补偿算法抽象类定义，具体的刀补算法将继承此类。
 *
 */
#include "data_definition.h"
#include "radius_compensation.h"
#include "path.h"
#include "line_path.h"
#include "helix_path.h"
#include "linear_joint.h"
#include "round_joint.h"

RadiusCompensation::RadiusCompensation() {
	m_linear_joint = new LinearJoint();
	m_round_joint = new RoundJoint();
	m_tool_path1 = NULL;
	m_tool_path2 = NULL;
	m_is_path1_start_changed = false;
	m_is_path2_start_changed = false;
	m_is_path2_end_changed = false;
	m_last_start_param = 0.0;
}

RadiusCompensation::~RadiusCompensation() {
	if(m_linear_joint != NULL) {
		delete m_linear_joint;
		m_linear_joint = NULL;
	}
	if(m_round_joint != NULL) {
		delete m_round_joint;
		m_round_joint = NULL;
	}
	if(m_tool_path1 != NULL) {
		delete m_tool_path1;
		m_tool_path1 = NULL;
	}
	if(m_tool_path2 != NULL) {
		delete m_tool_path2;
		m_tool_path2 = NULL;
	}
}
//建立刀补算法
ErrorType RadiusCompensation::Establish(const Path* path1, const Path* path2,
        double tool_radius, Path**& tool_pathes, int& tool_path_num, LinePath**& joint_vector, int& joint_vector_num) {
	int res = ERROR_NONE;
	//第一条路径刀补后起点位置的参数初始化
	m_last_start_param = 0.0;
	//如果两条路径不在刀补平面内，则将两条路径映射到过第一条路径终点，法向量为刀补法向量的平面上
	//产生第一条刀具路径
	ProjectFirstPath(path1);
	//产生第二条刀具路径
	ProjectSecondPath(path1->get_end_point(), path2);

	//将编程路径投影后产生的刀具路径按照刀具半径补偿方向平移
	m_tool_path1->Translate(m_normal_vector, tool_radius, res);
	m_tool_path2->Translate(m_normal_vector, tool_radius, res);
	if(res != ERROR_NONE) {
		//将编程路径按照刀具半径补偿的方向平移没有成功，说明刀具半径过大
		return TOOL_RADIUS_EXCEED;
	}

	bool is_normal_reversed = false;
	if(tool_radius < 0.0) {
		is_normal_reversed = true;
	}
	//判断两条路径的转接类型
	//20170123 Li Zhe 004: 螺旋和圆弧希望使用相同的判断转接类型的方法，如果直接
	//传入path1和path2，则必须分别判断，如果传入m_tool_path1和m_tool_path2，
	//则可以将螺旋和圆弧的判断融合。同时投影和平移不会影响第一条路径终点和第二条路径
	//起点在刀补平面内的切线方向。
//    Joint::JointType joint_type = Joint::JudgeJointType(path1, path2,
//            m_normal_vector, is_normal_reversed);
	Joint::JointType joint_type = Joint::JudgeJointType(m_tool_path1,
			m_tool_path2, m_normal_vector, is_normal_reversed);
    //20170123 Li Zhe 004: End
	//根据半径补偿转接类型选择刀具路径
    //20170123 Li Zhe 002:X86架构下模拟时选择起刀类型
#ifdef RUN_ON_X86
    m_channel_config->tool_radius_establish_type = RADIUS_ESTABLISH_A;
#endif
    //20170123 Li Zhe 002: End
	if(m_channel_config->tool_radius_establish_type == RADIUS_ESTABLISH_A ||
			(m_channel_config->tool_radius_establish_type == RADIUS_ESTABLISH_B &&
					joint_type == Joint::SHORTEN)) {
		//A类型刀具半径补偿，直接由第一条路径的起点过渡到第二条路径的起点，中间转接路径直接跳过
		tool_path_num = 1;
		tool_pathes = new Path*[1];
		tool_pathes[0] = new LinePath(path1->get_start_point(), m_tool_path2->get_start_point());
		//A类型交点偏置矢量
		joint_vector_num = 1;
		joint_vector = new LinePath*[1];
		joint_vector[0] = new LinePath(path1->get_end_point(), m_tool_path2->get_start_point());
		//将由编程路径投影的刀具路径恢复投影之前的位置
		//20170113 Li Zhe 006:使用新的RestoreProject函数，并判断螺旋是否成功
		//恢复投影之前的位置
//		RestoreProject();
		bool is_helix_success;	//螺旋是否成功恢复投影之前的位置
		RestoreProject(is_helix_success);
		//构造螺旋线失败，参数给定错误
		if(!is_helix_success) {
			return PARAM_RADIUS_INVALID;
		}
		//20170113 Li Zhe 006: End
		delete m_tool_path1;
		m_tool_path1 = NULL;
	}
	else if(m_channel_config->tool_radius_establish_type == RADIUS_ESTABLISH_B) {
		//将两条刀具路径转接
		Path** joint_pathes = NULL;
		int joint_path_num;		//转接路径的个数
		//获取转接路径，B类型刀具半径补偿在起刀时不应改合并转接路径，在起刀之后的第二条刀具路径可以与转接路径合并
        res = JoinToolPath(joint_pathes, path1->get_end_point(), tool_radius,
                false, true, joint_path_num, joint_type);
		if(res != ERROR_NONE) {
			return (ErrorType)res;
		}
		//将由编程路径投影的刀具路径恢复投影之前的位置
		//20170113 Li Zhe 006:使用新的RestoreProject函数，并判断螺旋是否成功
		//恢复投影之前的位置
//		RestoreProject();
		bool is_helix_success;	//螺旋是否成功恢复投影之前的位置
		RestoreProject(is_helix_success);
		//构造螺旋线失败，参数给定错误
		if(!is_helix_success) {
			return PARAM_RADIUS_INVALID;
		}
		//20170113 Li Zhe 006: End

		//B类型刀具半径补偿，从第一条路径起点到第一条路径刀补后的路径的终点
		tool_path_num = 1 + joint_path_num;
		tool_pathes = new Path*[tool_path_num];
		m_tool_path1->SetStartPoint(path1->get_start_point(), false);

		tool_pathes[0] = m_tool_path1;
		for(int i=0; i<joint_path_num; i++) {
			tool_pathes[i+1] = joint_pathes[i];
		}

		//B类型交点偏置矢量
		joint_vector_num = 1+joint_path_num;
		joint_vector = new LinePath*[joint_vector_num];
		for(int i=0; i<joint_vector_num; i++) {
			joint_vector[i] = new LinePath(path1->get_end_point(), tool_pathes[i]->get_end_point());
		}
		//删除转接路径
		if(joint_pathes != NULL) {
			delete[] joint_pathes;
			joint_pathes = NULL;
		}
	}
	else {
		//C类型刀具半径补偿，保留所有的转接路径
		//将两条刀具路径转接
		Path** joint_pathes = NULL;
		int joint_path_num;		//转接路径的个数
		//获取转接路径，C类型刀具半径补偿在起刀时和起刀之后都可以将刀具路径与转接路径合并
        res = JoinToolPath(joint_pathes, path1->get_end_point(), tool_radius,
                true, true, joint_path_num, joint_type);
		if(res != ERROR_NONE) {
			return (ErrorType)res;
		}
		//将由编程路径投影的刀具路径恢复投影之前的位置
		//20170113 Li Zhe 006:使用新的RestoreProject函数，并判断螺旋是否成功
		//恢复投影之前的位置
//		RestoreProject();
		bool is_helix_success;	//螺旋是否成功恢复投影之前的位置
		RestoreProject(is_helix_success);
		//构造螺旋线失败，参数给定错误
		if(!is_helix_success) {
			return PARAM_RADIUS_INVALID;
		}
		//20170113 Li Zhe 006: End

		tool_path_num = 2 + joint_path_num;
		tool_pathes = new Path*[tool_path_num];
		//C类刀具半径补偿起刀的两条路径
		tool_pathes[0] = new LinePath(path1->get_start_point(), m_tool_path1->get_start_point());
		tool_pathes[1] = m_tool_path1;
		//将转接路径插入
		for(int i=0; i<joint_path_num; i++) {
			tool_pathes[i+2] = joint_pathes[i];
		}

		//C类型交点偏置矢量
		joint_vector_num = 1+joint_path_num;
		joint_vector = new LinePath*[joint_vector_num];
		for (int i = 0; i < joint_vector_num; i++) {
			joint_vector[i] = new LinePath(path1->get_end_point(), tool_pathes[i+1]->get_end_point());
		}
		//删除转接路径
		if(joint_pathes != NULL) {
			delete[] joint_pathes;
			joint_pathes = NULL;
		}
	}
	m_tool_path1 = m_tool_path2;
	m_tool_path2 = NULL;
	return (ErrorType)ERROR_NONE;
}

//刀补进行算法
ErrorType RadiusCompensation::Compensate(const Path* path1, const Path* path2,
        double tool_radius, Path**& tool_pathes, int& tool_path_num, LinePath**& joint_vector, int& joint_vector_num,
        bool is_r_comp_changed) {
	int res = ERROR_NONE;
	//如果上一条刀具半径补偿指令有参数变化，则需要保存其当前的起点坐标，在转接之后第一条刀具路径是从当前起点到重新计算后的刀具路径的终点
	m_cur_tool_path1_start = m_tool_path1->get_start_point();
	ProjectFirstPath(path1);
	m_tool_path1->Translate(m_normal_vector, tool_radius, res);
	//产生第二条刀具路径
	ProjectSecondPath(path1->get_end_point(), path2);
	//将编程路径投影后产生的刀具路径按照刀具半径补偿方向平移
	m_tool_path2->Translate(m_normal_vector, tool_radius, res);
	if(res != ERROR_NONE) {
		//将编程路径按照刀具半径补偿的方向平移没有成功，说明刀具半径过大
		return TOOL_RADIUS_EXCEED;
	}

	//将两条刀具路径转接
	Path** joint_pathes = NULL;
	bool is_normal_reversed = false;
	if(tool_radius < 0.0) {
		is_normal_reversed = true;
	}

	//判断两条路径的转接类型
	//20170123 Li Zhe 004: 螺旋和圆弧希望使用相同的判断转接类型的方法，如果直接
	//传入path1和path2，则必须分别判断，如果传入m_tool_path1和m_tool_path2，
	//则可以将螺旋和圆弧的判断融合。同时投影和平移不会影响第一条路径终点和第二条路径
	//起点在刀补平面内的切线方向。
//    Joint::JointType joint_type = Joint::JudgeJointType(path1, path2,
//            m_normal_vector, is_normal_reversed);
	Joint::JointType joint_type = Joint::JudgeJointType(m_tool_path1,
			m_tool_path2, m_normal_vector, is_normal_reversed);
    //20170123 Li Zhe 004: End
	int joint_path_num;		//转接路径的个数
	//获取转接路径，在起刀时和起刀之后都可以将刀具路径与转接路径合并
    res = JoinToolPath(joint_pathes, path1->get_end_point(), tool_radius, true,
            true, joint_path_num, joint_type);
	if(res != ERROR_NONE) {
		return (ErrorType)res;
	}
	//将由编程路径投影的刀具路径恢复投影之前的位置
	//20170113 Li Zhe 006:使用新的RestoreProject函数，并判断螺旋是否成功
	//恢复投影之前的位置
//		RestoreProject();
	bool is_helix_success;	//螺旋是否成功恢复投影之前的位置
	RestoreProject(is_helix_success);
	//构造螺旋线失败，参数给定错误
	if(!is_helix_success) {
		return PARAM_RADIUS_INVALID;
	}
	//20170113 Li Zhe 006: End

	//B类型刀具半径补偿，从第一条路径起点到第一条路径刀补后的路径的终点
	tool_path_num = 1 + joint_path_num;
	tool_pathes = new Path*[tool_path_num];

	//如果重新计算了第一条刀具路径，因为半径补偿参数有变化，第一条路径就作为过渡路径使用，将第一条路径设置为直线
	if(is_r_comp_changed) {
        LinePath* turn_path = new LinePath(m_cur_tool_path1_start,
                m_tool_path1->get_end_point());
		delete m_tool_path1;
		m_tool_path1 = turn_path;
	}
	else {
		if(joint_type != Joint::SHORTEN) {
            if (!((m_tool_path1->GetId() == ARC_ID)
                    && (m_tool_path1->GetRange() > 4.0 - kZeroDouble)
                    && (m_tool_path1->get_end_point() == m_cur_tool_path1_start))) {
				//如果路径原本是整圆并且起点位置没有变，则不再设置起点值
				m_tool_path1->SetStartPoint(m_cur_tool_path1_start, true);
			}
		}
		else {
			m_tool_path1->SetStartPoint(m_cur_tool_path1_start, true);
		}
	}
	tool_pathes[0] = m_tool_path1;
	for(int i=0; i<joint_path_num; i++) {
		tool_pathes[i+1] = joint_pathes[i];
	}

	//交点偏置矢量
	joint_vector_num = 1+joint_path_num;
	joint_vector = new LinePath*[joint_vector_num];
	for(int i=0; i<joint_vector_num; i++) {
		joint_vector[i] = new LinePath(path1->get_end_point(), tool_pathes[i]->get_end_point());
	}

	//删除转接路径
	if(joint_pathes != NULL) {
		delete[] joint_pathes;
		joint_pathes = NULL;
	}
	m_tool_path1 = m_tool_path2;
	m_tool_path2 = NULL;

	return (ErrorType)ERROR_NONE;
}
//取消刀补算法
ErrorType RadiusCompensation::Cancel(const Path* path1, const Path* path2,
        double tool_radius, Path**& tool_pathes, int& tool_path_num, int& all_data_num,
        LinePath**& joint_vector, int& joint_vector_num, bool is_r_comp_changed) {
	int res = ERROR_NONE;
	//如果第一条路径需要重新（更改了半径补偿方向，刀具半径时）计算，根据编程路径计算第一条路径
//	if(is_r_comp_changed) {
		//如果上一条刀具半径补偿指令有参数变化，则需要保存其当前的起点坐标，在转接之后第一条刀具路径是从当前起点到重新计算后的刀具路径的终点
		m_cur_tool_path1_start = m_tool_path1->get_start_point();
		ProjectFirstPath(path1);
		//将编程轨迹按照刀具半径补偿的方向平移，因为在半径补偿指令发生变化时一定是G01指令，直线平移一定成功，所以在此不做检查
		m_tool_path1->Translate(m_normal_vector, tool_radius, res);
		//20170113 Li Zhe 003:取消刀补的前一条路径可以是圆弧，因此需要检查平移
		//是否成功。
		if(res != ERROR_NONE) {
			//将编程路径按照刀具半径补偿的方向平移没有成功，说明刀具半径过大
			return TOOL_RADIUS_EXCEED;
		}
		//20170113 Li Zhe 003: End
//	}
	//产生第二条刀具路径
	ProjectSecondPath(path1->get_end_point(), path2);
	//将编程路径投影后产生的刀具路径按照刀具半径补偿方向平移
	m_tool_path2->Translate(m_normal_vector, tool_radius, res);
	if(res != ERROR_NONE) {
		//将编程路径按照刀具半径补偿的方向平移没有成功，说明刀具半径过大
		return TOOL_RADIUS_EXCEED;
	}

	bool is_normal_reversed = false;
	if(tool_radius < 0.0) {
		is_normal_reversed = true;
	}
	//判断两条路径的转接类型
	//20170123 Li Zhe 004: 螺旋和圆弧希望使用相同的判断转接类型的方法，如果直接
	//传入path1和path2，则必须分别判断，如果传入m_tool_path1和m_tool_path2，
	//则可以将螺旋和圆弧的判断融合。同时投影和平移不会影响第一条路径终点和第二条路径
	//起点在刀补平面内的切线方向。
//    Joint::JointType joint_type = Joint::JudgeJointType(path1, path2,
//            m_normal_vector, is_normal_reversed);
	Joint::JointType joint_type = Joint::JudgeJointType(m_tool_path1,
			m_tool_path2, m_normal_vector, is_normal_reversed);
	//20170123 Li Zhe 004: End

	//根据半径补偿转接类型选择刀具路径
    //20170123 Li Zhe 002:X86架构下模拟时选择起刀类型
#ifdef RUN_ON_X86
    m_channel_config->tool_radius_establish_type = RADIUS_ESTABLISH_A;
#endif
    //20170123 Li Zhe 002: End
	if(m_channel_config->tool_radius_establish_type == RADIUS_ESTABLISH_A ||
			(m_channel_config->tool_radius_establish_type == RADIUS_ESTABLISH_B &&
					joint_type == Joint::SHORTEN)) {
		//A类型刀具半径补偿，直接由第一条路径的起点过渡到第二条路径的起点，中间转接路径直接跳过
		//20170210 Li Zhe: 这里是直接由第一条路径的终点过渡到第二条路径的终点。
		tool_path_num = 1;
		all_data_num = 2;
		tool_pathes = new Path*[2];

		//如果重新计算了第一条刀具路径，因为半径补偿参数有变化，第一条路径就作为过渡路径使用，将第一条路径设置为直线
		if(is_r_comp_changed) {
            LinePath* turn_path = new LinePath(m_cur_tool_path1_start,
                    m_tool_path1->get_end_point());
			delete m_tool_path1;
			m_tool_path1 = turn_path;
		}
		else {
			//20170210 Li Zhe 002:如果取消刀补前一条路径是螺旋，即这里的
			//m_tool_path1是螺旋，投影之后就是圆弧。这里没有区分圆弧起点是不是经过
			//平移，就直接设置圆弧起点。如果它之前是个圆弧，那么重设起点之后就是一个
			//Id是圆弧的起点与终点不在同一平面的“圆弧”。由于下位机会将圆弧和螺旋作
			//为一类，螺旋还是圆弧的区别是通过起点终点z坐标单独判断的，所以这个奇
			//怪的圆弧会被判断为螺旋而正常插补
			//Todo:正规做法当然还是判断m_tool_path1起点是否有移动，如果有，重建
			//螺旋，而不是当前这种重设起点的投机取巧的办法。
			//20170210 Li Zhe 002: End
			//20170306 Li Zhe 001: 不再使用重设起点的投机取巧的方法，使用与B
			//C类型相同的restoreProject函数
//			if(joint_type != Joint::SHORTEN) {
//				if(!((m_tool_path1->GetId() == ARC_ID) && (m_tool_path1->GetRange() > 4.0 - ZERO) && (m_tool_path1->get_end_point() == m_cur_tool_path1_start))) {
//					//如果路径原本是整圆并且起点位置没有变，则不再设置起点值
//					m_tool_path1->SetStartPoint(m_cur_tool_path1_start, true);
//				}
//			}
//			else {
//				m_tool_path1->SetStartPoint(m_cur_tool_path1_start, true);
//			}
			bool is_helix_success;	//螺旋是否成功恢复投影之前的位置
			RestoreProject(is_helix_success);
			//构造螺旋线失败，参数给定错误
			if(!is_helix_success) {
				return PARAM_RADIUS_INVALID;
			}
			//20170306 Li Zhe 001: End
			//20170309 Li Zhe 001: 增加倒数第二段与倒数第三段为缩短型转接时
			//重设倒数第二段起点的函数
			//TODO：如果路径原本是整螺旋并且起点位置没有变会不会出现退化为一条直线？
			if(joint_type != Joint::SHORTEN) {
				if(!((m_tool_path1->GetId() == ARC_ID) && (m_tool_path1->GetRange() > 4.0 - ZERO) && (m_tool_path1->get_end_point() == m_cur_tool_path1_start))) {
					//如果路径原本是整圆并且起点位置没有变，则不再设置起点值
					m_tool_path1->SetStartPoint(m_cur_tool_path1_start, true);
				}
			}
			else {
				m_tool_path1->SetStartPoint(m_cur_tool_path1_start, true);
			}
			//20170309 Li Zhe 001: End
		}
		tool_pathes[0] = m_tool_path1;
		if(m_is_path2_start_changed) {
			//2016.3.9，GLH，修复CNC-3324，修正LinePath的起点
			//tool_pathes[1] = new LinePath(m_tool_path1->get_end_point() - m_end_trans_vector2, path2->get_end_point());
			tool_pathes[1] = new LinePath(m_tool_path1->get_end_point() - m_start_trans_vector2, path2->get_end_point());
		}
		else {
			tool_pathes[1] = new LinePath(m_tool_path1->get_end_point(), path2->get_end_point());
			//20170302 Li Zhe 001: test
#ifdef RUN_ON_X86
			printf("\nThe position of m_tool_path2's start point is (%f,%f,%f)\n",tool_pathes[1]->get_start_point().x(),
					tool_pathes[1]->get_start_point().y(),
					tool_pathes[1]->get_start_point().z());
#endif
			//20170302 Li Zhe 001: End
		}
		delete m_tool_path2;
		m_tool_path2 = NULL;

		//A类型交点偏置矢量
		joint_vector_num = 1;
		joint_vector = new LinePath*[1];
		joint_vector[0] = new LinePath(path1->get_end_point(), m_tool_path1->get_end_point());
	}
	else if(m_channel_config->tool_radius_establish_type == RADIUS_ESTABLISH_B) {
		//将两条刀具路径转接
		Path** joint_pathes = NULL;
		int joint_path_num;		//转接路径的个数

		//获取转接路径，B类型取消刀具半径补偿，在取消前一条路径可以合并转接路径，取消时的刀具路径不能被合并
        res = JoinToolPath(joint_pathes, path1->get_end_point(), tool_radius,
                true, false, joint_path_num, joint_type);
		if(res != ERROR_NONE) {
			return (ErrorType)res;
		}
		//将由编程路径投影的刀具路径恢复投影之前的位置
		//20170113 Li Zhe 006:使用新的RestoreProject函数，并判断螺旋是否成功
		//恢复投影之前的位置
//		RestoreProject();
		bool is_helix_success;	//螺旋是否成功恢复投影之前的位置
		RestoreProject(is_helix_success);
		//构造螺旋线失败，参数给定错误
		if(!is_helix_success) {
			return PARAM_RADIUS_INVALID;
		}
		//20170113 Li Zhe 006: End

		//B类型刀具半径补偿
		tool_path_num = 1 + joint_path_num;
		all_data_num = tool_path_num + 1;
		tool_pathes = new Path*[all_data_num];

		//如果重新计算了第一条刀具路径，因为半径补偿参数有变化，第一条路径就作为过渡路径使用，将第一条路径设置为直线
		if(is_r_comp_changed) {
			LinePath* turn_path = new LinePath(m_cur_tool_path1_start, m_tool_path1->get_end_point());
			delete m_tool_path1;
			m_tool_path1 = turn_path;
		}
		else {
			if(joint_type != Joint::SHORTEN) {
				if(!((m_tool_path1->GetId() == ARC_ID) && (m_tool_path1->GetRange() > 4.0 - ZERO) && (m_tool_path1->get_end_point() == m_cur_tool_path1_start))) {
					//如果路径原本是整圆并且起点位置没有变，则不再设置起点值
					m_tool_path1->SetStartPoint(m_cur_tool_path1_start, true);
				}
			}
			else {
				m_tool_path1->SetStartPoint(m_cur_tool_path1_start, true);
			}
		}
		tool_pathes[0] = m_tool_path1;

		//将转接路径插入
		for(int i=0; i<joint_path_num; i++) {
			tool_pathes[i+1] = joint_pathes[i];
		}
		//将刀补后的最后一个路径设置为m_tool_path2
		m_tool_path2->SetEndPoint(path2->get_end_point());
		tool_pathes[all_data_num - 1] = m_tool_path2;

		//B类型交点偏置矢量
		joint_vector_num = 1+joint_path_num;
		joint_vector = new LinePath*[joint_vector_num];
		for(int i=0; i<joint_vector_num; i++) {
			joint_vector[i] = new LinePath(path1->get_end_point(), tool_pathes[i]->get_end_point());
		}

		//20170123 Li Zhe 001:m_tool_path1和m_tool_path2赋值给tool_pathes
		//以后就可以指向NULL了
		m_tool_path1 = NULL;
		m_tool_path2 = NULL;
		//20170123 Li Zhe 001: End
		//Todo:代确认之前析构的时候为什么没有出错li zhe
		//删除转接路径
		if(joint_pathes != NULL) {
			delete[] joint_pathes;
			joint_pathes = NULL;
		}
	}
	else{
		//C类刀具补偿，保留所有的转接路径
		//将两条刀具路径转接
		Path** joint_pathes = NULL;
		int joint_path_num;		//转接路径的个数
		//获取转接路径，C类型取消刀具半径补偿，在取消前和取消时都可以将刀具路径和转接路径合并
        res = JoinToolPath(joint_pathes, path1->get_end_point(), tool_radius,
                true, true, joint_path_num, joint_type);
		if(res != ERROR_NONE) {
			return (ErrorType)res;
		}
		//将由编程路径投影的刀具路径恢复投影之前的位置
		//20170113 Li Zhe 006:使用新的RestoreProject函数，并判断螺旋是否成功
		//恢复投影之前的位置
//		RestoreProject();
		bool is_helix_success;	//螺旋是否成功恢复投影之前的位置
		RestoreProject(is_helix_success);
		//构造螺旋线失败，参数给定错误
		if(!is_helix_success) {
			return PARAM_RADIUS_INVALID;
		}
		//20170113 Li Zhe 006: End

		tool_path_num = 1 + joint_path_num;
		all_data_num = tool_path_num + 2;
		tool_pathes = new Path*[all_data_num];

		//如果重新计算了第一条刀具路径，因为半径补偿参数有变化，第一条路径就作为过渡路径使用，将第一条路径设置为直线
		if(is_r_comp_changed) {
			LinePath* turn_path = new LinePath(m_cur_tool_path1_start, m_tool_path1->get_end_point());
			delete m_tool_path1;
			m_tool_path1 = turn_path;
		}
		else {
			if(joint_type != Joint::SHORTEN) {
				if(!((m_tool_path1->GetId() == ARC_ID) && (m_tool_path1->GetRange() > 4.0 - ZERO) && (m_tool_path1->get_end_point() == m_cur_tool_path1_start))) {
					//如果路径原本是整圆并且起点位置没有变，则不再设置起点值
					m_tool_path1->SetStartPoint(m_cur_tool_path1_start, true);
				}
			}
			else {
				m_tool_path1->SetStartPoint(m_cur_tool_path1_start, true);
			}
		}
		tool_pathes[0] = m_tool_path1;

		//将转接路径插入
		for(int i=0; i<joint_path_num; i++) {
			tool_pathes[i+1] = joint_pathes[i];
		}
		tool_pathes[all_data_num -2] = m_tool_path2;
		tool_pathes[all_data_num - 1] = new LinePath(m_tool_path2->get_end_point(), path2->get_end_point());

		//C类型交点偏置矢量
		joint_vector_num = 1+joint_path_num;
		joint_vector = new LinePath*[joint_vector_num];
		for (int i = 0; i < joint_vector_num; i++) {
			joint_vector[i] = new LinePath(path1->get_end_point(), tool_pathes[i]->get_end_point());
		}

		//删除转接路径
		if(joint_pathes != NULL) {
			delete[] joint_pathes;
			joint_pathes = NULL;
		}
	}
	m_tool_path1 = NULL;
	m_tool_path2 = NULL;
	return (ErrorType)ERROR_NONE;
}
//设置补偿平面法向量
void RadiusCompensation::SetNormalVector(Vector& normal) {
	m_normal_vector = normal;
}
//根据编程路径产生第一条刀具中心路径
void RadiusCompensation::ProjectFirstPath(const Path* path) {
	//在过第一条路径终点，法向量为刀补法向量的平面内投影
	Vector start_end(path->get_end_point() - path->get_start_point());
	if(m_tool_path1 != NULL) {
		delete m_tool_path1;
	}
	double distance = start_end * m_normal_vector;
	if(fabs(distance) > ZERO) {
		m_end_trans_vector1 = m_normal_vector * distance;
		//第一条路径不在刀补平面内，将其在过第一条路径终点，法向量为刀补法向量的平面上投影作为第一条刀具路径
//		m_tool_path1 = new LinePath(path->get_start_point() + m_end_trans_vector1,
//			path->get_end_point());
		//lizhe2017.1.13:区分第一条路径是空间直线还是螺旋线
		if (path->GetId() == LINE_ID) {
			m_tool_path1 = new LinePath(path->get_start_point() + m_end_trans_vector1,
				path->get_end_point());
		} else if (path->GetId() == HELIX_ID) {
			//如果第一条路径是螺旋，则需要构建一个圆弧，
			HelixPath* helixPath = (HelixPath*)path;
			//20170123 Li Zhe 003:m_line_angle_ratio1一直没用
			//m_line_angle_ratio1 = helixPath->get_line_angle_ratio();
			//螺旋的圆心和起点Z方向坐标相同，因此投影时圆心也要移动
			m_tool_path1 = new ArcPath(helixPath->get_start_point() +
					m_end_trans_vector1,
					helixPath->get_end_point(),
					helixPath->get_center() + m_end_trans_vector1,
					helixPath->get_normal(),
					helixPath->get_radius(),
					helixPath->get_angle());
			//lizhe2017011301:这个报警目前的代码里没有，是从陈晓颖20151103里
			//粘过来的，没有迹象表明投影会失败，暂时注掉。
//			if(m_tool_path1 == NULL) {
//				return NC_INIT_ERR;
//			}
			//lizhe2017110301：end
		}
		//lizhe2017.1.13:end
		m_is_path1_start_changed = true;
	}
	else {
		//投影时第一条路径不需要改变，直接拷贝后作为刀具路径
		m_tool_path1 = path->Clone();
		m_is_path1_start_changed = false;
	}
}
//根据编程路径以及上一条路径的终点产生第二条刀具中心路径
void RadiusCompensation::ProjectSecondPath(const Vector& point, const Path* path) {
	m_is_path2_start_changed = false;
	m_is_path2_end_changed = false;
	//20170118 Li Zhe 001: test m_tool_path1做了这个检查，为什么
	//m_tool_path2不检查呢？
	//TODO:用top看内存是否有增长。
	if(m_tool_path2 != NULL) {
		delete m_tool_path2;
	}
	//20170118 Li Zhe 001: End
	//先将路径投影在过起点的平面上
	Vector start_end(path->get_start_point() - path->get_end_point());
	double distance = start_end * m_normal_vector;
	if(fabs(distance) > ZERO) {
		//在进行刀具路径投影之前有检验，如果除了直线之外的路径不在刀补平面内，则会报错。
		//因此在此情况下路径只可能是直线
		//lizhe20170113:现在也可能是螺旋了。
		m_end_trans_vector2 = m_normal_vector * distance;
		m_is_path2_end_changed = true;
		//20170113 Li Zhe 002:增加第二条路径是螺旋的处理
//		m_tool_path2 = new LinePath(path->get_start_point(), path->get_end_point() + m_end_trans_vector2);
		if(path->GetId() == LINE_ID) {
			m_tool_path2 = new LinePath(path->get_start_point(),
					path->get_end_point() + m_end_trans_vector2);
		} else if (path->GetId() == HELIX_ID) {
			HelixPath* helixPath = (HelixPath *)path;
			//20170123 Li Zhe 003:m_line_angle_ratio2一直没用
			//m_line_angle_ratio2 = helixPath->get_line_angle_ratio();
			m_tool_path2 = new ArcPath(helixPath->get_start_point(),
					helixPath->get_end_point() + m_end_trans_vector2,
					helixPath->get_center(),
					helixPath->get_normal(),
					helixPath->get_radius(),
					helixPath->get_angle());
		}
		//20170113 Li Zhe 002: End
	}
	else {
		m_end_trans_vector2 = Vector(0.0, 0.0, 0.0);
		m_tool_path2 = path->Clone();
	}

	Vector start_to_surface(point - path->get_start_point());
	//如果第二条路径起点与第一条路径的终点不相等，则需要将第二条路径平移
	if(!start_to_surface.is_zero()) {
		m_start_trans_vector2 = start_to_surface;
		m_end_trans_vector2 += start_to_surface;
		m_tool_path2->Translate(start_to_surface);
		m_is_path2_start_changed = true;
		m_is_path2_end_changed = true;
	}
}
//恢复投影之前的位置
void RadiusCompensation::RestoreProject(bool& is_helix_success) {
	//将由编程路径投影的刀具路径恢复投影之前的位置
	//20170113 Li Zhe 008:如果是直线，或者螺旋恢复成功，则在调用estoreProject
	//的地方不报警。
	is_helix_success = true;
	//20170113 Li Zhe 008: End
	if(m_is_path1_start_changed) {
		//第一条路径如果起点和终点不在刀补平面上，则一定是直线
		//20170113 Li Zhe 004:第一条路径如果起点和终点不在刀补平面上，也可能是
		//螺旋
//		m_tool_path1->SetStartPoint(m_tool_path1->get_start_point() - m_end_trans_vector1, false);
		if (m_tool_path1->GetId() == LINE_ID) {
			//第一条路径如果是直线,挪动起点
			m_tool_path1->SetStartPoint(m_tool_path1->get_start_point()
					- m_end_trans_vector1, false);
		} else if(m_tool_path1->GetId() == ARC_ID) {
			//第一条路径如果是圆弧，则用该圆弧构造螺旋
			ArcPath* arcPath = static_cast<ArcPath*>(m_tool_path1);
//			double radius = arcPath->get_radius();
//			if(arcPath->get_angle() > PI) {
//				radius = (-1)*radius;
//			}
			//20170204 Li Zhe 002:这里没必要把is_helix_success置为false，
			//因为HelixPath的构造函数中第一条语句就是将它置为false.
//			is_helix_success = false;
			//20170204 Li Zhe 002:End
			//20170207 Li Zhe 002 :螺旋的圆心和起点Z方向坐标相同，因此解除投
			//影时圆心也要移动
			HelixPath* helixPath  = new HelixPath(
					arcPath->get_start_point() - m_end_trans_vector1,
					arcPath->get_end_point(),
					arcPath->get_center() - m_end_trans_vector1,
					arcPath->get_normal(),
					m_end_trans_vector1,
					is_helix_success,
					0,	//非多圈螺旋
					m_channel_config->arc_rad_err);
			if(helixPath == NULL) {
//				return NC_INIT_ERR;
				is_helix_success = false;
			}
			if(m_tool_path1 != NULL) {
				delete m_tool_path1;
				m_tool_path1 = NULL;
			}
			m_tool_path1 = helixPath;
			helixPath = NULL;
		}
		//20170113 Li Zhe 004: End
	}
	//路径分两种类型处理：如果是圆弧，直接平移；如果是直线，则可以分别挪动起点和终点
	//20170113 Li Zhe:考虑到螺旋，其它情况先恢复起点，再分类处理
	if(m_tool_path2->GetId() == LINE_ID) {
		if(m_is_path2_start_changed) {
			//平移起点时可以暂时不计算斜率
			m_tool_path2->SetStartPoint(m_tool_path2->get_start_point() - m_start_trans_vector2);
		}
		if(m_is_path2_end_changed) {
			//设置了起点和终点之后，需要重新计算直线的斜率
			m_tool_path2->SetEndPoint(m_tool_path2->get_end_point() - m_end_trans_vector2, false);
		}
	}
	//20170113 Li Zhe 007:针对空间曲线的处理
//	else if(m_is_path2_start_changed) {
//		m_tool_path2->Translate(-m_start_trans_vector2);
//	}
	//第一条曲线如果是螺旋，只有它恢复投影前的曲线成功，才有必要判断第二条曲线（如果
	//是螺旋）恢复投影前曲线是否成功。否则，如果第一条曲线恢复失败而第二条曲线恢复
	//成功，也不会产生报警。
	else if (is_helix_success) {
		if(m_is_path2_start_changed) {
			//只要起点移动过，就要先平移投影后的曲线
			m_tool_path2->Translate(-m_start_trans_vector2);
		}
		if(m_is_path2_end_changed) {//如果终点移动过，说明是3维曲线，要重新构造
			if(m_tool_path2->GetId() == ARC_ID) {//第二条路径如果是如果是螺旋，则用圆弧构造螺旋
				ArcPath* arcPath = static_cast<ArcPath*>(m_tool_path2);
//				bool is_success;
//				double radius = arcPath->get_radius();
//				if(arcPath->get_angle() > PI) {
//					radius = (-1)*radius;
//				}
				//20170204 Li Zhe 002:这里没必要把is_helix_success置为false，
				//因为HelixPath的构造函数中第一条语句就是将它置为false.
//				is_helix_success = false;
				//20170204 Li Zhe 002: End
				HelixPath* helixPath  = new HelixPath(
						arcPath->get_start_point(),
						arcPath->get_end_point() - m_end_trans_vector2,
						arcPath->get_center(),
						arcPath->get_normal(),
						-m_end_trans_vector2,
						is_helix_success,
						0,	//非多圈圆弧
						m_channel_config->arc_rad_err);
				if(helixPath == NULL) {
//					return NC_INIT_ERR;
					is_helix_success = false;
				}
//
//				//构造螺旋线失败，参数给定错误
//				if(!is_helix_success) {
//					return PARAM_RADIUS_INVALID;
//				}

				if(m_tool_path2 != NULL) {
					delete m_tool_path2;
					m_tool_path2 = NULL;
				}
				m_tool_path2 = helixPath;
			}
		}
	}
	//20170113 Li Zhe 007: End
}
//将两条刀具路径转接
ErrorType RadiusCompensation::JoinToolPath(Path**& joint_pathes,
        const Vector& round_joint_center, double tool_radius,
        bool is_extend_path1, bool is_extend_path2, int& joint_path_num,
        Joint::JointType joint_type) {
	//获取第二条路径的起点位置
	Path* init_path2 = NULL;
	Path* init_path1 = NULL;
	m_last_end_param = 0.0;
	if(joint_type == Joint::SHORTEN) {
		//如果是缩短型转接，则记录当前第二条路径刀补后起点的参数，用来与终点刀补后的参数比较，前者大于后者，说明刀具半径过大
		init_path2 = m_tool_path2->Clone();
		init_path1 = m_tool_path1->Clone();
//		if(m_last_start_param > ZERO) {
//			init_path1 = m_tool_path1->Clone();
//		}
	}
	//把两条路径轨迹转接
	if(m_channel_config->tool_radius_turning_type == LINEAR_JOINT) {
		joint_path_num = m_linear_joint->Join(m_tool_path1, m_tool_path2, m_normal_vector, joint_pathes, joint_type);
		//将插入的路径与前后路径进行合并
		//没有插入路径或者只有自然过渡单独插入的一段路径，则不合并
		if(joint_path_num > 1) {
			int merged_joint = 0;		//表示被合并的转接轨迹个数
			//存在直线转接路径，将第一条刀具路径与第一条转接路径合并
			if(is_extend_path1 && (m_tool_path1->GetId() == LINE_ID)) {
				m_tool_path1->SetEndPoint(joint_pathes[0]->get_end_point());
				delete joint_pathes[0];
				//将之后的路径前移一个位置
				joint_pathes[0] = joint_pathes[1];
				merged_joint++;
				//将其他的转接路径向前移一个位置
				for(int i=1; i<joint_path_num-1; i++) {
					joint_pathes[i] = joint_pathes[i+1];
				}
			}
			//存在直线转接路径，将第二条刀具路径与最后一条转接路径合并
			if(is_extend_path2 && (m_tool_path2->GetId() == LINE_ID)) {
				m_tool_path2->SetStartPoint(joint_pathes[joint_path_num-1]->get_start_point());
				delete joint_pathes[joint_path_num-1];
				joint_pathes[joint_path_num-1] = NULL;
				merged_joint++;
			}
			//从转接路径中减去被合并的转接路径
			joint_path_num -= merged_joint;
		}
	}
	else {
        joint_path_num = m_round_joint->Join(m_tool_path1, m_tool_path2,
                m_normal_vector, round_joint_center, tool_radius, joint_pathes,
                joint_type);
	}

	if(joint_type == Joint::SHORTEN) {
		//对于缩短型转接，第一个加工段的终点必须满足：
		//1.终点参数大于刀补后第一个加工段的起点参数。因为这一段可能在上一次刀补中改变了起点位置，所以比较时要统一比较基准
		//2.终点参数要小于刀补前第一个加工段的终点参数。因为缩短型转接必然令第一个加工段终点位置提前。同样要注意统一比较基准
		m_last_end_param = init_path1->CalcParamForPos(init_path1->get_end_point());
		double end_param = init_path1->CalcParamForPos(m_tool_path1->get_end_point());
		if(m_last_start_param > ZERO) {
			//终点参数不得小于未做半径补偿前的起点的参数
			if((end_param - m_last_start_param)< -ZERO) {
				joint_path_num = -1;
			}
		}

		//比较终点参数前先处理参数精度引起的特殊情况
		//对圆弧指令特殊对待，由于计算精度的问题，如果得到的终点参数为0.0（整圆），将其看作4.0
		if((init_path1->GetId() == ARC_ID) && fabs(m_last_end_param) < ZERO) {
			m_last_end_param = 4.0;
		}

		if((init_path1->GetId() == ARC_ID) && fabs(end_param) < ZERO) {
			end_param = 4.0;
		}

		//缩短型转接，如果计算的到的交点，在第一条路径上对应的参数大于该段刀补之前的终点参数，则发生过切，说明刀具半径过大
		if((end_param - m_last_end_param) > ZERO) {
			joint_path_num = -1;
		}

		//如果是缩短型转接，则记录当前第二条路径刀补后起点的参数，用来与终点刀补后的参数比较，前者大于后者，说明刀具半径过大
		m_last_start_param = init_path2->CalcParamForPos(m_tool_path2->get_start_point());
		//对圆弧指令特殊对待，由于计算精度的问题，如果得到的参数为4.0（整圆），将其看作0.0
		if((init_path2->GetId() == ARC_ID) && fabs(m_last_start_param - 4.0) < ZERO) {
			m_last_start_param = 0.0;
		}
	}
	else {
		//非缩短型，则参数必定为零
		m_last_start_param = 0.0;
	}

	if(init_path2 != NULL) {
		delete init_path2;
		init_path2 = NULL;
	}
	if(init_path1 != NULL) {
		delete init_path1;
		init_path1 = NULL;
	}
	if(joint_path_num == -1) {
		delete m_tool_path1;
		m_tool_path1 = NULL;
		delete m_tool_path2;
		m_tool_path2 = NULL;
		//转接失败，一般是由刀具半径设置过大导致
		return TOOL_RADIUS_EXCEED;
	}
	return ErrorType(ERROR_NONE);
}

//设置本模块的通道号
void RadiusCompensation::SetChannelIndex(int channel_index, NCCSMChannelConfig* config) {
    m_channel_index = channel_index;
    m_channel_config = config;
}
