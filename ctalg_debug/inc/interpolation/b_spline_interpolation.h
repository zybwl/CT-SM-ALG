/**Copyright(C) 2012-2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file:	b_spline_interpolation.h
 * @author: Li Kangning
 * @date: 	2016-12-19
 * @brief: 	本头文件包含B样条插补类声明。B样条插补算法继承自父类InterpolationAlgorithm。*/

#ifndef B_SPLINE_INTERPOLATION_H_
#define B_SPLINE_INTERPOLATION_H_

#include "interpolation_algorithm.h"

/**
 *@brief B样条插补类
 */
class BSplineInterpolation: public InterpolationAlgorithm {
public:
	/**
	*@brief 构造函数
	*@param Geometry* geometry 几何信息对象
	*@param DynamicInfo* dynamic_info[MAX_AXIS_NUM+1] 速度规划对象指针数组
	*@return 无
	*/
	BSplineInterpolation(Geometry* geometry,DynamicInfo** dynamic_info, int channel_index,
			NCCCTChannelConfig* channel_config,ChannelRealtimeState* realtime_state);

	/**
	*@brief 析构函数
	*@param 无
	*@return 无
	*/
	virtual ~BSplineInterpolation();

	/**
	 *@brief 已经做速度规划的曲线部分是否插补完成
	 *@param 无
	 *@return true：插补已经完成；false：插补没有完成
	 */
	virtual bool IsInterpolationFinished();

	/**
	 *@brief 根据进给倍率进行速度规划，进给倍率乘以终点速度和目标速度分别为实际的终点速度和目标速度
	 *@param double target_feed_rate：目标速度的进给倍率
	 *@param double end_feed_rate：终点速度的进给倍率
	 *@param bool is_tapping_mode：是否为刚性攻丝方式
	 *@return 速度规划的步数
	 */
	virtual int32_t PlanVelocity(double target_feed_rate, double end_feed_rate = 1.0, bool is_tapping_mode = false);

	/**
	*@brief 根据输入数据得到曲线几何信息
	*@param LineData* data：插补指令数据
	*@return 无
	*/
	virtual void ComputeGeometry();
private:
	/**
	*@brief 根据实际速度和加速度在每个轴上的分量不大于每个轴的最大允许速度和加速度的原则，计算合速度和加速度的值
	*@param 无
	*@return 无
	*/
	virtual void ValidateDynamic();
	/**
	 *@brief  根据指定距离计算当前所在位置，计算后得到的结果放在data中
	 *@param double current_l：当前速度规划所到达距离
	 *@param LineData* data：插补后的位置返回值
	 *@return 无
	 */
	virtual void ComputePosition(double current_l, LineData* data);
	/**
	 *@brief    在速度规划的一段曲线插补完成之后计算剩下的距离等信息
	 *@param    无
	 *@return   无
	 */
	virtual inline void ComputeRemainDistance();

	/**
	 *@brief    二分法确定参数u所在节点区间的下标i
	 *@param    double u:B样条参数
	 *@param    int n：B样条控制点个数为n+1
	 *@param    int p：B样条次数
	 *@param    double* knot_vector：B样条节点向量
	 *@return   参数u所在节点区间的下标
	 */
	int FindSpan(double u,int n,int p,double* knot_vector)const;

	/**
	 *@brief    计算B样条参数u处的坐标值
	 *@param    const BSplineMovData *b_spline：指向保存B样条基本信息的指针
	 *@return   B样条参数u处的坐标向量
	 */
	Vector ComputeBSpline(double u)const;

	/**
	 *@brief    求B样条在u处的一阶导矢
	 *@param    const BSplineMovData *b_spline：指向保存B样条基本信息的指针
	 *@return   B样条在u处的一阶导矢
	 */
	Vector FirstDerivative(double u)const;

	/**
	 *@brief    牛顿迭代求解弧长所对应的参数u
	 *@param    double u0：迭代前的B样条参数
	 *@param	double deta_l：本次插补的步长
	 *@param    const BSplineMovData *b_spline：指向保存B样条基本信息的指针
	 *@return   B样条在u处的一阶导矢
	 */
	void ComputeWithNewtonIteration(double u0,double deta_l,int max_time,double max_error);

	/**
	 *@brief    计算B样条参数
	 *@param    int p:B样条次数
	 *@param    int n：控制点个数-1
	 *@param	double* knot_vector：节点矢量
	 *@param    double** b_parameter：B样条参数
	 *@return   无
	 */
	void ComputeBSplineParameter(int p,int n,double* knot_vector,double** b_parameter);

	double m_u;//B样条参数
	int m_p;//B样条次数
	int m_n;//控制点的个数减1
	//int m_segment_no; //记录构建样条小线段的段数 张瑞   CNCC-675 2017.7.19
	int m_line_no; //记录最开始行号 张瑞   CNCC-675 2017.7.19
	double *m_para_vector;//参数向量　张瑞　CNCC-675 2017.7.19
	double *m_knot_vector;//节点矢量
	Vector *m_control_point;//控制点矢量
	double **m_b_parameter;//B样条基函数参数，只与B节点矢量有关
//	double m_knot_vector_first_order[MAX_KNOT_VECTOR_NUMBER-2];//求B样条一阶导时使用的节点矢量
	double *m_knot_vector_first_order;//求B样条一阶导时使用的节点矢量
	Vector m_control_point_first_order[MAX_CONTROL_POINT_NUMBER-1];//求B样条一阶导时使用的控制点矢量
	double **m_b_parameter_first_derivative;//一阶导参数，只与B样条节点矢量有关
	double m_b_current_l;//B样条已经插补的长度

	void SetChannelIndex(int channel_index, NCCCTChannelConfig* channel_config);//设置通道号
    uint8_t m_channel_index;	//通道序号
    NCCCTChannelConfig* m_channel_config;//通道配置参数指针，指向全局配置数据结构
    ChannelRealtimeState* m_realtime_state;

};

//在速度规划的一段曲线插补完成之后计算剩下的距离等信息
inline void BSplineInterpolation::ComputeRemainDistance() {
	//将当前终点数据保存，作为一条新的数据。终点数据减去当前所加工的数据即为新的数据的参数
	m_geometry->end_data->axis_mov_data.dist -= m_dynamic_info[m_trajectory_index]->current_l;
}


#endif /* B_SPLINE_INTERPOLATION_H_ */
