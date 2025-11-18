/**Copyright(C) 2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file:	bezier_interpolation.h
 * @author: tanshiyong
 * @date: 	2017-3-9
 * @brief: 	本头文件包含Bezier插补类声明。继承自父类InterpolationAlgorithm。*/
#ifndef BEZIER_INTERPOLATION_H_
#define BEZIER_INTERPOLATION_H_


#include "interpolation_algorithm.h"
#include "data_definition.h"
#include "vector.h"

const double tol = 1e-8;		// tolerance for the Newton iteration.

class BezierInterpolation : public InterpolationAlgorithm {
public:
	BezierInterpolation(Geometry* geometry, DynamicInfo** dynamic_info,
			int channel_index, NCCCTChannelConfig* channel_config, ChannelRealtimeState* realtime_state) :
				InterpolationAlgorithm(geometry,dynamic_info,
						channel_index, channel_config, realtime_state),
//					m_channel_config(channel_config),
					m_param0(0), m_param1(0), is_finished(false)
					 {
		SetChannelIndex(channel_index, channel_config);
	};

	~BezierInterpolation() {};

	void Init();

	/**
	*@brief 根据输入数据得到曲线几何信息, initialize the member in BezierInterpolation
	*@param LineData* data：插补指令数据
	*@return 无
	*/
	virtual void ComputeGeometry();

	/**
	 *@brief 根据进给倍率进行速度规划，进给倍率乘以终点速度和目标速度分别为实际的终点速度和目标速度
	 *@param double target_feed_rate：目标速度的进给倍率
	 *@param double end_feed_rate：终点速度的进给倍率
	 *@param bool is_tapping_mode：是否为刚性攻丝方式
	 *@return 速度规划的步数
	 */
	virtual int32_t PlanVelocity(double target_feed_rate, double end_feed_rate = 1.0, bool is_tapping_mode = false);

	/**
	 *@brief 进行单步插补，调用一次向前插补一步
	 *@param LineData* data：插补后的位置返回值
	 *@return 无
	 */
	virtual void Interpolate(LineData* data);

	/**
	 *@brief 已经做速度规划的曲线部分是否插补完成
	 *@param 无
	 *@return true：插补已经完成；false：插补没有完成
	 */
	virtual bool IsInterpolationFinished();

	/**
	 *@brief 判断是否整条曲线已经做速度规划，根据速度规划的终点距离le和曲线几何信息的终点距离做对比得出结论
	 *@param 无
	 *@return 无
	 */
	virtual bool HasReachedEnd();

private:
	virtual void ValidateDynamic() {};

	virtual inline void ComputeRemainDistance() {};
	/**
	 *@brief  根据指定距离计算当前所在位置，计算后得到的结果放在data中
	 *@param double current_l：当前速度规划所到达距离
	 *@param LineData* data：插补后的位置返回值
	 *@return 无
	 */
	virtual void ComputePosition(double current_l, LineData* data);
	/**
	 *@brief  根据指定距离计算当前所在位置，计算后得到param1
	 *@param double current_l：当前速度规划所到达距离
	 *@return 无
	 */
	void GetParam(double current_l, double param0, double* param1);
	/**
	 *@brief  get the point in Bezier curve according to input parameter
	 *@return 无
	 */
	Vector Bezier(double param);
	/**
	 *@brief  get the result of chord equation
	 *@param param0 and param1 are parameters needed to calculate the result
	 *@return 无
	 */
	double ChordEquation(double current_l, double param0, double param1);
	/**
	 *@brief  get the differentiation of chord equation
	 *@param param is the position needed to be differentiated.
	 *@return 无
	 */
	Vector DiffChordEquation(double param);

	void SetChannelIndex(int channel_index, NCCCTChannelConfig* channel_config);

	Vector* m_control_points;
	double m_param0;		//parameter corresponding to the start point
	double m_param1;		//parameter corresponding to the end point
	bool is_finished;		// to indicate the interpolation is finished or not

	uint8_t m_channel_index;	//通道序号
	NCCCTChannelConfig* m_channel_config;
};

#endif
