/*
 * nurbs_smooth_path.h
 *
 *  Created on: Mar 13, 2018
 *      Author: root
 */

#ifndef NURBS_SMOOTH_PATH_H_
#define NURBS_SMOOTH_PATH_H_

#include <vector>
#include <cstdio>
#include <fstream>
#include <cmath>
#include "vector.h"
#include "data_definition.h"
#include "circular_buffer.h"
#include "math_common.h"
#include "transition_process.h"
#include "protection_zone_limit.h"
#include "nurbs_path.h"
using namespace mathlib;

//const int NUM = 15; //处理数据量大小。
const double INTERVAL = 1.0e-3; //Nurbs插补周期
const double ERRORLEN = 1.0e-9; //Nurbs弓高误差
const double simpsonErr = 1.0e-10; //曲线长度迭代误差

class NurbsSmoothPath{

public:

	/**
	 *@brief    构造函数
	 *@param    CircleTransition* circle_transition：圆弧过度类的指针
	 *@param    NCCSMChannelConfig* channel_config：通道配置数据指针
	 *@return   无
	 */
	NurbsSmoothPath(int channel_index,TransitionProcess* transition_process,
			NCCSMChannelConfig* channel_config,ProtectionZoneLimit* protection_zone_limit);

	/**
	 *@brief    析构函数
	 *@param    无
	 *@return   无
	 */
	~NurbsSmoothPath();

	/**
	 *@brief    初始化模块参数
	 *@param    无
	 *@return   无
	 */
	void Init();

	/**
	 *@brief    重新设定模块参数
	 *@param    无
	 *@return   无
	 */
	void Reset();

	/**
	 *@brief    B样条拟合处理对外接口，将数据放入拟合缓冲区中，并调用B样条拟合处理程序进行处理
	 *@param    CompileData* data：本条指令的编译结果
	 *@return   成功返回0，不成功返回其他值
	 */
	int Process(CompileData* data);

private:

	/**
	 *@brief    nurbs曲线路径分析，求断点，分包传送
	 *@param    无
	 *@return   无
	 */
	int ManageNurbsPath(int p,int length,double* m_knot_vector,double *m_weight,Vector *m_control_point,vector<vector<double> >&recorddata);
	/**
	 *@brief    将缓冲区len及以前的点生成B样条曲线
	 *@param    无
	 *@return   无
	 */
	int CreateNurbsPath(int len,int num,CompileData*data,vector<vector<double> >&paraSegment);
	/**
	 *@brief    nurbs曲线路径分析，求断点，分包传送
	 *@param    无
	 *@return   无
	 */
	void ComputeCurveDerivs(double u,int p,int length,double* m_knot_vector,double *m_weight,Vector *m_control_point, double CurveDeri[2][3]);
	/**
	 *@brief    计算nurbs参数点
	 *@param    无
	 *@return   无
	 */
	void GetNurbsPoint(double u,int p,int length,double* m_knot_vector,Vector *m_control_point,double *m_weight,Vector &Cu,double& W);
	/**
	 *@brief    二分法确定参数u所在节点区间的下标i
	 *@param    double u：B样条参数
	 *@param	int n：B样条控制点个数为n+1
	 *@param	int p：B样条次数
	 *@param	double* knot_vector：B样条节点向量
	 *@return   参数u所在节点区间的下标
	 */
	int FindSpan(double u,int n,int p,double* knot_vector);

	/**
	 *@brief    迭代计算非零B样条基函数的值
	 *@param    int i：参数u所在节点区间的下标
	 *@param    double u：B样条参数u
	 *@param    int p：B样条次数
	 *@param	double* knot_vector：B样条节点向量
	 *@param	double* b_spline_basic_fun：B样条基函数
	 *@return   无
	 */
	void NurbsBasisFun(int i,double u,int p,double* knot_vector,double* b_spline_basic_fun);
	/**
	 *@brief    迭代求导公式
	 *@param    double u：B样条参数u
	 *@param    int p：B样条次数
	 *@param	double* m_control_point：控制点向量
	 *@param	CurveDeri：保存一二阶导数
	 *@return   无
	 */
	void DersOfNurbsByRecur(double u,int p,int length,Vector *m_control_point, double *U, double CurveDeri[2][3]);
	/**
	 *@brief    迭代求导公式
	 *@param    double u：B样条参数u
	 *@param    int p：B样条次数
	 *@param	double* W：权重向量
	　*@param	CurveDeri：保存一二阶导数
	 *@return   无
	 */
	void WDersOfNurbsByRecur(double u,int p,int length,double *W, double *U, double CurveDeri[2]);

	/**
	 *@brief    nurbs路径处理程序
	 *@param    无
	 *@return   无
	 */
	int NurbsPathHandle(CompileData*data);


	//nurbs参数
	int m_p;//nurbs次数
	int m_n;//控制点的个数减1
	int length;//计数用于权重、节点向量、控制点。
	double *m_knot_vector;//节点矢量
	double *m_weight_vector;//权重矢量
	Vector *m_control_point;//控制点矢量
	Vector m_start_tangent; // tangent of the start point
	Vector m_end_tangent; // tangent of the end point
	Vector *WPi;//中间存储变量
	Vector *Q;//中间存储变量
	Vector *QQ;//中间存储变量
	double curve_deri[2][3];//保存一阶导和二阶导
    double A_center;//向心加速度。
    int counter_num;
    int end_flag;
	//vector<vector<double> > paraSegment;
	//vector<vector<double> > recorddata; //滤波后存储数据，限制 NUM 个

	CompileData m_data0;
	double m_max_usr_target_speed;//用户最大目标速度
	int NUM; //处理数据量大小。

	int m_channel_index;
	TransitionProcess* m_transition_process;	//圆弧过渡模块
	NCCSMChannelConfig* m_channel_config;
	ProtectionZoneLimit* m_protection_zone_limit;
};


#endif /* NURBS_SMOOTH_PATH_H_ */
