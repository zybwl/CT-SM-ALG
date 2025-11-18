/*
 * nurbs_interpolation.h
 *
 *  Created on: Apr 8, 2018
 *      Author: root
 */

#ifndef NURBS_INTERPOLATION_H_
#define NURBS_INTERPOLATION_H_
#include "interpolation_algorithm.h"
#include <vector>
using namespace std;
/**
 *@brief B样条插补类
 */
class NurbsInterpolation: public InterpolationAlgorithm {
public:
	/**
	*@brief 构造函数
	*@param Geometry* geometry 几何信息对象
	*@param DynamicInfo* dynamic_info[MAX_AXIS_NUM+1] 速度规划对象指针数组
	*@return 无
	*/
	NurbsInterpolation(Geometry* geometry,DynamicInfo** dynamic_info, int channel_index,
			NCCCTChannelConfig* channel_config,ChannelRealtimeState* realtime_state);

	/**
	*@brief 析构函数
	*@param 无
	*@return 无
	*/
	virtual ~NurbsInterpolation();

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
	/**
    当前分段是否插补完成，是的话——重新进行速度规划
　　　　*/
	bool IsSegmentFinished();
	/**
   	根据输入数据得到曲线分段信息
　　　　*/
	void GetSegment();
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
	//int FindSpan(double u,int n,int p,double* knot_vector)const;

	/**
	 *@brief    计算B样条参数u处的坐标值
	 *@param    const BSplineMovData *b_spline：指向保存B样条基本信息的指针
	 *@return   B样条参数u处的坐标向量
	 */
	//Vector ComputeNurbs(double u)const;

	/**
	 *@brief    nurbs曲线路径分析，求断点，分包传送
	 *@param    无
	 *@return   无
	 */
	void ComputeCurveDerivs(double u,int p,int length,double* m_knot_vector,double *m_weight,Vector *m_control_point, double CurveDeri[2][3]);
	//计算nurbs参数点
	void GetNurbsPoint(double u,int p,int length,double* m_knot_vector,Vector *m_control_point,double *m_weight,Vector &Cu,double& W);
	/**
	 *@brief    二分法确定参数u所在节点区间的下标i
	 *@param    double u：B样条参数
	 *@param	int n：B样条控制点个数为n+1
	 *@param	int p：B样条次数
	 *@param	double* knot_vector：B样条节点向量
	 *@return   参数u所在节点区间的下标
	 */
	int FindSpan(double u,int n,int pp,double* knot_vector);

	/**
	 *@brief    迭代计算非零B样条基函数的值
	 *@param    int i：参数u所在节点区间的下标
	 *@param    double u：B样条参数u
	 *@param    int p：B样条次数
	 *@param	double* knot_vector：B样条节点向量
	 *@param	double* b_spline_basic_fun：B样条基函数
	 *@return   无
	 */
	void NurbsBasisFun(int i,double u,int pp,double* knot_vector,double* b_spline_basic_fun);
	//迭代求导公式
	void DersOfNurbsByRecur(double u,int p,int length,Vector *m_control_point, double *U, double CurveDeri[2][3]);
	//迭代W求导公式
	void WDersOfNurbsByRecur(double u,int p,int length,double *W, double *U, double CurveDeri[2]);
	//牛顿迭代求解弧长所对应的参数u
	void ComputeWithNewtonIteration(double u0,double deta_l,
			int max_time,double max_error);

	//Vector FirstDerivative(double u)const;
	/**
	 *@brief    牛顿迭代求解弧长所对应的参数u
	 *@param    double u0：迭代前的B样条参数
	 *@param	double deta_l：本次插补的步长
	 *@param    const BSplineMovData *b_spline：指向保存B样条基本信息的指针
	 *@return   B样条在u处的一阶导矢
	 */
	//void ComputeWithNewtonIteration(double u0,double deta_l,int max_time,double max_error);

	/**
	 *@brief    计算B样条参数
	 *@param    int p:B样条次数
	 *@param    int n：控制点个数-1
	 *@param	double* knot_vector：节点矢量
	 *@param    double** b_parameter：B样条参数
	 *@return   无
	 */
	//void ComputeNurbsParameter(int p,int n,double* knot_vector,double** b_parameter);

	double m_u;//样条参数
	int m_p;//样条次数
	int m_n;//控制点的个数减1
	int num_segment;//分段数量
	//double *m_para_vector;//参数向量　张瑞　CNCC-675 2017.7.19
	double *m_weight_vector;//权重向量
	double *m_knot_vector;//节点矢量
	Vector *m_control_point;//控制点矢量
	double m_n_current_l;//样条已经插补的长度
	//vector<vector<double> > m_paraSegment;//记录分段数据以便前瞻用
	//vector<double> vector_u;
	//vector<double> vector_ve;
	//vector<double> vector_length;
	//double m_temp_data[3];//存储当前的u,ve,length
	//double U_end;//当前分段最后一个参数u,插值结束的标志
	Vector *WPi;//中间存储变量
	Vector *Q;//中间存储变量
	Vector *QQ;//中间存储变量

	void SetChannelIndex(int channel_index, NCCCTChannelConfig* channel_config);//设置通道号
    uint8_t m_channel_index;	//通道序号
    NCCCTChannelConfig* m_channel_config;//通道配置参数指针，指向全局配置数据结构
    ChannelRealtimeState* m_realtime_state;
    //bool read_vector;//是否读取速度规划数据，true:读取，false:可能是暂停或者继续，进行速度规划，但不读取vector

};

//在速度规划的一段曲线插补完成之后计算剩下的距离等信息
inline void NurbsInterpolation::ComputeRemainDistance() {
	//将当前终点数据保存，作为一条新的数据。终点数据减去当前所加工的数据即为新的数据的参数
	m_geometry->end_data->axis_mov_data.dist -= m_dynamic_info[m_trajectory_index]->current_l;

}




#endif /* NURBS_INTERPOLATION_H_ */
