 /**Copyright(C) 2012-2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file:	b_spline_smooth_path.cc
 * @author: LiKangNing
 * @date: 	2017-1-14
 * @brief: 	本头文件包含平滑路径类的声明*/
#ifndef B_SPLINE_SMOOTH_PATH_H_
#define B_SPLINE_SMOOTH_PATH_H_

#include <Eigen/Sparse>
#include <Eigen/SparseLU>
#include <vector>
#include <cstdio>
#include <fstream>
#include <cmath>
#include "vector.h"
#include "data_definition.h"
#include "circular_buffer.h"
#include "math_common.h"
#include "b_spline_path.h"
#include "transition_process.h"
#include "protection_zone_limit.h"
#include "nurbs_smooth_path.h"
using namespace mathlib;

const int BSPLINE_SMOOTH_BUF_SIZE = 100; //B样条拟合缓冲区大小
const int DISCRETE_CURVATURE_BUF_SIZE = 6;//离散曲率滤波缓冲区大小，是滤波窗口大小+1
const double LENGTH_RATIO = 10;//两条线段之间的长度比例
const double MAX_LINE_ANGLE = PI/8;//两条直线最大夹角，单位为弧度
const double INTERPOLARION_RATIO = 2.5;//LM逼近法实际控制点和被拟合曲线的比例,最小值为2
const double FILTER_WEIGHT = 0.7;//曲率滤波器中被滤波点的权重，0<weight<1
const double SMOOTH_LIMIT_RATIO = 0.8;//如果拟合后最大速度比用户目标速度小的不是很多，可以降低用户目标速度

class BSplineSmoothPath{

public:

	/**
	 *@brief    构造函数
	 *@param    CircleTransition* circle_transition：圆弧过度类的指针
	 *@param    NCCSMChannelConfig* channel_config：通道配置数据指针
	 *@return   无
	 */
	BSplineSmoothPath(int channel_index,NurbsSmoothPath* nurbs_smooth_path,TransitionProcess* transition_process,
			NCCSMChannelConfig* channel_config,ProtectionZoneLimit* protection_zone_limit);

	/**
	 *@brief    析构函数
	 *@param    无
	 *@return   无
	 */
	~BSplineSmoothPath();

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
	 *@brief    计算B样条节点向量
	 *@param    无
	 *@return   无
	 */
	void ComputeKnotVector();

	/**
	 *@brief    插值法计算B样条节点向量
	 *@param    无
	 *@return   无
	 */
	void ComputeKnotVectorInInterpolation();

	/**
	 *@brief    最小二乘法计算B样条节点向量
	 *@param    无
	 *@return   无
	 */
	void ComputeKnotVectorInLSM();

	/**
	 *@brief    采用弦长拟合法将待拟合点进行参数化
	 *@param    无
	 *@return   无
	 */
	void ComputeSegmentParameter();

	/**
	 *@brief    求拟合B样条的控制点
	 *@param    无
	 *@return   无
	 */
	void ComputeControlPoint();

	/**
	 *@brief    插值法求解控制点
	 *@param    无
	 *@return   无
	 */
	void ComputeControlPointInInterpolation();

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
	void BSplineBasisFun(int i,double u,int p,double* knot_vector,double* b_spline_basic_fun);

	/**
	 *@brief    最小二乘法求解控制点
	 *@param    无
	 *@return   无
	 */
	void ComputeControlPointInLSM();

	/**
	 *@brief    B样条平滑插补处理程序
	 *@param    无
	 *@return   无
	 */
	int BSplineSmoothPathHandle();

	/**
	 *@brief    将缓冲区len及以前的点生成拟合曲线
	 *@param    int len：用来生成拟合曲线的缓冲区数据长度
	 *@return   无
	 */
	int CreateSmoothPath(int len);

	/**
	 *@brief    将缓冲区len及以前的点生成B样条曲线
	 *@param    int len：用来生成B样条的缓冲区数据长度
	 *@return   无
	 */
	int CreateBSplinePath(int len);

	/**
	 *@brief    求三点围成的面积
	 *@param    Vector point_a：三点中的一点
	 *@param    Vector point_b：三点中的一点
	 *@param    Vector point_c：三点中的一点
	 *@return   三点围成的面积
	 */
	double ComputeTriangleArea(Vector point_a,Vector point_b,Vector point_c);

	/**
	 *@brief    离散曲率滤波器
	 *@param    double* discrete_curvature：待滤波的离散曲率
	 *@return   无
	 */
	void DiscreteCurvatureFilter(double* discrete_curvature);

	/**
	 *@brief    均值滤波器
	 *@param    无
	 *@return  	均值滤波结果
	 */
	double AverageFilter();

	/**
	 *@brief    计算最大曲率
	 *@param    CompileData* data:本条指令的编译结果
	 *@return   无
	 */
	void ComputeMaxDiscreteCurvature(CompileData* data);

	bool SmoothPathAxis(CompileData* data);

	//待构建B样条参数
	int m_p;//B样条次数
	int m_n;//控制点的个数减1
	double *m_knot_vector;//节点矢量
	Vector *m_control_point;//控制点矢量
	int m_knot_vector_number;//节点矢量个数

	//输入小线段参数
	Vector *m_segment_point;//被拟合的小线段的端点
	int m_segment_point_number;//被拟合的小线段的端点个数
	bool m_construction_type;//拟合B样条的方法，其中 0:插值法  1：最小二乘法（LSM）
	double *m_segment_parameter;//待拟合点参数化后对应的参数
	CircularBuffer<CompileData>* m_data_buffer;//B样条拟合缓冲区

	double m_max_discrete_curvature;//最大离散曲率
	CircularBuffer<double>* m_discrete_curvature;//离散曲率滤波缓冲区
	CompileData *m_data;//拟合后的数据
	double m_max_usr_target_speed;//用户最大目标速度

	int m_channel_index;
	TransitionProcess* m_transition_process;	//圆弧过渡模块
	NCCSMChannelConfig* m_channel_config;
	ProtectionZoneLimit* m_protection_zone_limit;
	NurbsSmoothPath* m_nurbs_smooth_path;
};
#endif /* B_SPLINE_SMOOTH_PATH_H_ */
