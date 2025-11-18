/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file radius_compensation.h
 * @author 陈晓颖
 * @date 2013-2-17
 * @brief 本源文件包含刀具补偿算法抽象类声明，具体的刀补算法将继承此类。
 *
 */

#ifndef RADIUS_COMPENSATION_H_
#define RADIUS_COMPENSATION_H_

#include "tool_comp_common.h"
#include "vector.h"
#include "joint.h"
#include "path.h"
#include "data_definition.h"

class LinearJoint;
class RoundJoint;

/**
 * @brief 刀具补偿算法抽象类。
 * 具体的刀补算法将继承此类。
 */
class RadiusCompensation {
public:
	/**
	 * @brief 	构造函数
	 * @param	无
	 * @return	无
	 */
	RadiusCompensation();
	/**
	 * @brief 	析构函数
	 * @param	无
	 * @return	无
	 */
	~RadiusCompensation();

	/**
	 * @brief 建立刀补算法。根据起刀类型A，B，C以及转接类型（圆弧转接和直线转接）进行计算
	 * @param const Path* path1：第一条编程轨迹
	 * @param const Path* path2：第二条编程轨迹
	 * @param double tool_radius：刀具半径
	 * @param Path** tool_pathes：刀补后的刀具中心路径
	 * @param int& tool_path_num：刀补后的刀具中心路径条数
	 * @return 半径补偿建立结果
	 */
	ErrorType Establish(const Path* path1, const Path* path2, double tool_radius, Path**& tool_pathes, int& tool_path_num, LinePath**& joint_vector, int& joint_vector_num);
	/**
	 * @brief 刀补进行算法。根据转接类型（圆弧转接和直线转接）进行计算
	 * @param const Path* path1：第一条编程轨迹
	 * @param const Path* path2：第二条编程轨迹
	 * @param double tool_radius：刀具半径
	 * @param Path** tool_pathes：刀补后的刀具中心路径
	 * @param int& tool_path_num：刀补后的刀具中心路径条数
	 * @param bool is_r_comp_changed：当前指令是否有刀具半径补偿的参数变化
	 * @return 半径补偿结果
	 */
	ErrorType Compensate(const Path* path1, const Path* path2, double tool_radius, Path**& tool_pathes, int& tool_path_num, LinePath**& joint_vector, int& joint_vector_num, bool is_r_comp_changed);
	/**
	 * @brief 	取消刀补算法。根据取消类型A，B，C以及转接类型（圆弧转接和直线转接）进行计算
	 * @param const Path* path1：第一条编程轨迹
	 * @param const Path* path2：第二条编程轨迹
	 * @param double tool_radius：刀具半径
	 * @param Vector& last_point：刀补取消之前刀具路径所在的坐标
	 * @param Path** tool_pathes：刀补后的刀具中心路径
	 * @param int& tool_path_num：刀补后的刀具中心路径条数
	 * @param int& all_data_num：取消刀补时所有刀具路径的个数
	 * @param bool is_r_comp_changed：当前指令是否有刀具半径补偿的参数变化
	 * @return	半径补偿取消结果，补偿后的位置以及数据个数
	 */
	ErrorType Cancel(const Path* path1, const Path* path2, double tool_radius, Path**& tool_pathes, int& tool_path_num, int& all_data_num, LinePath**& joint_vector, int& joint_vector_num, bool is_r_comp_changed);
	/**
	 * @brief 	设置补偿平面法向量
	 * @param	Vector& normal：刀具半径补偿平面法向量
	 * @return	无
	 */
	void SetNormalVector(Vector& normal);
    /*
     * @brief 设置本模块的通道号
     */
    void SetChannelIndex(int channel_index, NCCSMChannelConfig* config);
private:
	/**
	 * @brief 根据编程路径产生第一条刀具中心路径
	 * @param Path* path：第一条编程路径
	 * @return 第一条编程路径投影时是否有改变
	 */
	void ProjectFirstPath(const Path* path);
	/**
	 * @brief 根据编程轨迹以及上一条路径的终点产生第二条刀具中心路径
	 * @param Vector& point：第一条编程路径的终点
	 * @param Path* path：第二条编程路径
	 * @return 无
	 */
	void ProjectSecondPath(const Vector& point, const Path* path);
	//20170113 Li Zhe 005:
//	/**
//		 * @brief 恢复刀补路径投影之前的位置
//		 * @param 无
//		 * @return 无
//		 */
//	void RestoreProject();
	/**
	 * @brief 恢复刀补路径投影之前的位置
	 * @param bool is_success: 是否成功恢复螺旋投影之前的形状
	 * @return 无
	 */
	void RestoreProject(bool& is_helix_success);
	//20170113 Li Zhe 005: End
	/**
	 * @brief 将两条刀具路径转接
	 * @param Path**& joint_pathes：刀具路径的转接轨迹
	 * @param const Vector& round_joint_center：使用圆弧转接类型时转接圆弧的圆心
	 * @param double tool_radius：刀具半径
	 * @param is_extend_path1：如果是直线型转接，并且有转接路径，是否将第一条刀具路径与第一条转接路径合并
	 * @param is_extend_path2：如果是直线型转接，并且有转接路径，是否将第二条刀具路径与最后一条转接路径合并
	 * @param int& joint_path_num：转接路径个数
	 * @return 无
	 */
	ErrorType JoinToolPath(Path**& joint_pathes, const Vector& round_joint_center, double tool_radius, bool is_extend_path1, bool is_extend_path2, int& joint_path_num, Joint::JointType joint_type);

	//进行半径补偿的第一条路径
	Path* m_tool_path1;
	//进行半径补偿的第二条路径
	Path* m_tool_path2;
	//20170210 Li Zhe :上一次而不是上一条
	//上一条刀具路径补偿的第二条刀具路径的起点，也即当前刀具路径补偿的第一条刀具路径的起点
	Vector m_cur_tool_path1_start;
	double m_last_end_param;		//表示刀具路径刀补前终点的参数值
	double m_last_start_param;		//表示刀具路径刀补后起点的参数值

	//将第一条路径投影在过第一条路径终点且法向量为刀补法向量的平面时终点需要平移的矢量
	//lizhe2017.1.13:终点不需要平移，起点需要平移，因此命名应该为
	//m_start_trans_vector1
	Vector m_end_trans_vector1;
	//将第二条路径投影在过第一条路径终点且法向量为刀补法向量的平面时起点需要平移的矢量
	Vector m_start_trans_vector2;
	//将第二条路径投影在过第一条路径终点且法向量为刀补法向量的平面时终点需要平移的矢量
	Vector m_end_trans_vector2;
	//Li Zhe:表示第一条路径投影时是否需要改变起点位置
	bool m_is_path1_start_changed;	//表示第一条路径投影时是否需要改变终点位置
	bool m_is_path2_start_changed;	//表示第二条路径投影时是否需要改变起点位置
	bool m_is_path2_end_changed;	//表示第二条路径投影时是否需要改变终点位置

	//半径补偿的平面法向量
	Vector m_normal_vector;

	//刀具半径补偿转接类
	LinearJoint* m_linear_joint;
	RoundJoint* m_round_joint;

	uint8_t m_channel_index;	//通道序号
	NCCSMChannelConfig* m_channel_config;//通道配置参数指针，指向全局配置数据结构
	//20170123 Li Zhe 003: 这两个成员变量一直没有用
//	//20170113 Li Zhe 009:恢复陈晓颖20151103代码
//	//三维曲线周的变化率
//	//表示第一条路径投影前，每旋转1度，曲线直线轴上运行的距离
//	double m_line_angle_ratio1;
//	//表示第二条路径投影前，每旋转1度，曲线直线轴上运行的距离
//	double m_line_angle_ratio2;
//	//20170113 Li Zhe 009: End
	//20170123 Li Zhe 003: End
};

#endif /* RADIUS_COMPENSATION_H_ */
