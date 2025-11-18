/**Copyright(C) 2012-2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file:	b_spline_interpolation.cpp
 * @author: Li Kangning
 * @date: 	2016-12-19
 * @brief: 	本源文件包含B样条插补类定义。B样条插补算法继承自父类InterpolationAlgorithm。*/

#include "b_spline_interpolation.h"
#include "s_velocity_planning.h"
#include "t_velocity_planning.h"
#include <iostream>
using namespace std;
extern ALGLogTrace* alg_log_trace;

//构造函数
BSplineInterpolation::BSplineInterpolation(Geometry* geometry,
		DynamicInfo** dynamic_info, int channel_index, NCCCTChannelConfig* channel_config,ChannelRealtimeState* realtime_state):
	InterpolationAlgorithm(geometry, dynamic_info, channel_index, channel_config,realtime_state){

	SetChannelIndex(channel_index, channel_config);
	m_realtime_state = realtime_state;
	//初始化参数，申请内存
	m_u = 0;
	m_p = 0;
	//m_segment_no = 0; //记录构建样条小线段的段数 张瑞   CNCC-675 2017.7.19
	m_line_no = 0; //记录行号 张瑞   CNCC-675 2017.7.19
	m_b_current_l = 0;
	m_n = 0;
	m_knot_vector = NULL;
	m_control_point = NULL;
	m_b_parameter = new double*[16];//内存申请
	if(m_b_parameter == NULL){
		alg_log_trace->PrintTrace(TRACE_ERROR, INTERPOLATION,"B样条插补申请内存失败！");
	}
	for (int i = 0;i<16;i++){
		m_b_parameter[i] = new double[MAX_CONTROL_POINT_NUMBER+1];
		if(m_b_parameter[i] == NULL){
			alg_log_trace->PrintTrace(TRACE_ERROR, INTERPOLATION,"B样条插补申请内存失败！");
		}
	}
	m_b_parameter_first_derivative = new double*[9];//内存申请
	if(m_b_parameter_first_derivative == NULL){
		alg_log_trace->PrintTrace(TRACE_ERROR, INTERPOLATION,"B样条插补申请内存失败！");
	}
	for (int i = 0;i<9;i++){
		m_b_parameter_first_derivative[i] = new double[MAX_CONTROL_POINT_NUMBER];
		if(m_b_parameter_first_derivative[i] == NULL){
			alg_log_trace->PrintTrace(TRACE_ERROR, INTERPOLATION,"B样条插补申请内存失败！");
		}
	}
	m_knot_vector_first_order = new double[MAX_KNOT_VECTOR_NUMBER-2];
	if(m_knot_vector_first_order == NULL){
		alg_log_trace->PrintTrace(TRACE_ERROR, INTERPOLATION,"B样条插补申请内存失败！");
	}
}

//析构函数
BSplineInterpolation::~BSplineInterpolation(){
	if(m_b_parameter != NULL){
		for(int i=0;i<16;i++){
			delete[] m_b_parameter[i];
		}
		delete[] m_b_parameter;
		m_b_parameter = NULL;
	}
	if(m_b_parameter_first_derivative != NULL){
		for(int i=0;i<9;i++){
			delete[] m_b_parameter_first_derivative[i];
		}
		delete[] m_b_parameter_first_derivative;
		m_b_parameter_first_derivative = NULL;
	}
	if(m_knot_vector_first_order != NULL){
		delete[] m_knot_vector_first_order;
		m_knot_vector_first_order = NULL;
	}
}

//当前速度规划部分曲线是否已经插补完成
bool BSplineInterpolation::IsInterpolationFinished() {

	if(m_dynamic_info[m_trajectory_index]->current_step >= m_dynamic_info[m_trajectory_index]->step_number) {
		return true;
	}
	else if((1.0-m_u) < ZERO_DOUBLE){//如果当前位置u==1，认为该段曲线已经插补完成
		m_dynamic_info[m_trajectory_index]->current_step = m_dynamic_info[m_trajectory_index]->step_number;
		m_dynamic_info[m_trajectory_index]->current_l =
				m_geometry->end_data->axis_mov_data.dist - m_dynamic_info[m_trajectory_index]->left_dist;
		m_dynamic_info[m_trajectory_index]->last_fe = m_dynamic_info[m_trajectory_index]->current_f;
		m_dynamic_info[m_trajectory_index]->left_time = 0.0;
		return true;
	}
	else{
		return false;
	}
}

//根据输入数据得到曲线几何信息
void BSplineInterpolation::ComputeGeometry() {

	//计算B样条参数
	if(m_geometry->is_start){	//只有曲线在起点时更新u
		m_u = 0;
	}else{
		m_geometry->is_start = true;
	}

	m_p = 3;
	m_b_current_l = 0;
	//m_segment_no=m_geometry->end_data->b_spline_mov_data.segment_number;    //zhangrui 增加b样条小线段数量
	m_para_vector = m_geometry->end_data->b_spline_mov_data.para_vector;    //zhangrui 增加b样条参数向量
	m_n = m_geometry->end_data->b_spline_mov_data.b_spline_n;
	m_knot_vector = m_geometry->end_data->b_spline_mov_data.knot_vector;
	m_control_point = m_geometry->end_data->b_spline_mov_data.control_point;

	ComputeBSplineParameter(m_p, m_n, m_knot_vector, m_b_parameter);
	for(int i = 0;i<m_n+m_p;i++){
		m_knot_vector_first_order[i] = m_knot_vector[i+1];
	}
	ComputeBSplineParameter(m_p-1, m_n-1, m_knot_vector_first_order, m_b_parameter_first_derivative);
	for(int i = 0;i <= m_n-1;i++){
		m_control_point_first_order[i] = (m_control_point[i+1] - m_control_point[i])*m_p
				/(m_knot_vector[i+m_p+1] - m_knot_vector[i+1]);
	}
}

//TODO:
//根据实际速度和加速度在每个轴上的分量不大于每个轴的最大允许速度和加速度的原则，计算合速度和加速度的值
void BSplineInterpolation::ValidateDynamic() {

	//B样条插补目前不需要使用此函数
}

//根据指定距离计算当前所在位置，计算后得到的结果放在data中
void BSplineInterpolation::ComputePosition(double current_l, LineData* data) {

	double u0 = m_u;//插补前参数
	//if (m_u == 0) {
	//   	m_line_no = m_realtime_state->line_no; //记录最开始行号 张瑞   CNCC-675 2017.7.19
	//}

	double deta_l = current_l - m_b_current_l;//本插补周期需要走的距离
	if(deta_l < ZERO_DOUBLE){
		return;
	}

	//一阶泰勒展开加牛顿迭代求解参数u
	//一阶泰勒展开作为初值
	Vector first_derivative_vector = FirstDerivative(m_u);
	m_u = u0 + deta_l/first_derivative_vector.Norm();
	if(m_u >= 1){
		m_u = 1;
		m_line_no=0;  //还原行号记录标志
	}
	//TODO：u>1

	//牛顿迭代求解弧长所对应的参数u
	int max_time = 2;//最大迭代次数,为保证计算效率不大于二阶泰勒展开，设定成2
	double error = ZERO_DOUBLE;//迭代误差
	ComputeWithNewtonIteration(u0,deta_l,max_time,error);

	//B样条行号判断根据参数u  张瑞  2017.7.20
	//int line_number = FindSpan(m_u, m_segment_no, 0, m_path_vector);	//参数u所在节点下标   二分法会耗时间
	//m_realtime_state->line_no = m_line_no + line_number - 1;          //二分法会耗时间
	//判断行号
	if (m_u<1) { //TODO,极小线段可能跳段。
		//int line_number = m_u*m_segment_no;
		//double ratio = current_l / data->axis_mov_data.dist; //采用距离的方式，判断
		//int line_number = ratio * m_segment_no;
		//	for(m_line_no;m_u < m_path_vector[m_line_no], m_line_no++) {
		//		m_realtime_state->line_no = m_realtime_state->line_no + 1;
		//	}
		if (m_u >= m_para_vector[m_line_no+1]) {  //m_para_vector[0]==0;从第一个开始判断
			m_realtime_state->line_no = m_realtime_state->line_no + 1;
			m_realtime_state->sub_line_no = m_realtime_state->sub_line_no + 1;
			m_line_no+=1;
		};
	}
	//B样条行号判断根据参数u  张瑞  2017.7.20
	//printf("line_no_interpolation:%d\n",m_realtime_state->line_no); //zhangrui
	//alg_log_trace->PrintTrace(TRACE_ERROR, INTERPOLATION,"行号:%d\n",m_realtime_state->line_no);

	Vector position = ComputeBSpline(m_u);//计算B样条参数u处的坐标值

	data->axis_mov_data.dest_pos[0] = position.x();//TODO：移动轴不是XYZ轴，而是它们的平行轴时的处理
	data->axis_mov_data.dest_pos[1] = position.y();
	data->axis_mov_data.dest_pos[2] = position.z();

	m_b_current_l = current_l;//更新当前已走过的距离
}

//计算B样条参数u处的坐标值
Vector BSplineInterpolation::ComputeBSpline(double u)const{

	int j = FindSpan(u,m_n,m_p,m_knot_vector);//参数u所在节点下标

	double b_basic_fun[4];//B样条基函数
	b_basic_fun[0] = m_b_parameter[0][j]*pow(u,3) + m_b_parameter[1][j]*pow(u,2) + m_b_parameter[2][j]*u + m_b_parameter[3][j];
	b_basic_fun[1] = m_b_parameter[4][j]*pow(u,3) + m_b_parameter[5][j]*pow(u,2) + m_b_parameter[6][j]*u + m_b_parameter[7][j];
	b_basic_fun[2] = m_b_parameter[8][j]*pow(u,3) + m_b_parameter[9][j]*pow(u,2) + m_b_parameter[10][j]*u + m_b_parameter[11][j];
	b_basic_fun[3] = m_b_parameter[12][j]*pow(u,3) + m_b_parameter[13][j]*pow(u,2) + m_b_parameter[14][j]*u + m_b_parameter[15][j];

	Vector position;//坐标值
	position = (m_control_point[j])*b_basic_fun[0] + (m_control_point[j-1])*b_basic_fun[1]
			+ (m_control_point[j-2])*b_basic_fun[2] + (m_control_point[j-3])*b_basic_fun[3];

	return(position);
}

//二分法确定参数u所在节点区间的下标i
int BSplineInterpolation::FindSpan(double u,int n,int p,double* knot_vector)const{
	int low,high,mid;

	if(u > 1){//避免因为某种原因u不在取值范围内，引起死循环
		u = 1.0;
	}
	if(u < ZERO_DOUBLE){
		u = 0;
	}

	if(u == knot_vector[n+1]){//特殊情况
		return(n);
	}
	low = p;
	high = n + 1;
	mid = (low + high)/2;
	//进行二分搜索
	while(u < knot_vector[mid] || u >= knot_vector[mid +1]){
		if(u < knot_vector[mid]){
			high = mid;
		}
		else{
			low = mid;
		}
		mid = (low + high)/2;
	}
	return(mid);
}

//求B样条在u处的一阶导矢
Vector BSplineInterpolation::FirstDerivative(double u)const{

	int j = FindSpan(u, m_n-1, m_p-1, m_knot_vector_first_order);//参数u所在节点下标

	double b_basic_fun[3];
	b_basic_fun[0] = m_b_parameter_first_derivative[0][j]*pow(u,2) + m_b_parameter_first_derivative[1][j]*u + m_b_parameter_first_derivative[2][j];
	b_basic_fun[1] = m_b_parameter_first_derivative[3][j]*pow(u,2) + m_b_parameter_first_derivative[4][j]*u + m_b_parameter_first_derivative[5][j];
	b_basic_fun[2] = m_b_parameter_first_derivative[6][j]*pow(u,2) + m_b_parameter_first_derivative[7][j]*u + m_b_parameter_first_derivative[8][j];

	Vector first_derivative_vector = (m_control_point_first_order[j])*b_basic_fun[0] + (m_control_point_first_order[j-1])*b_basic_fun[1]
					+ (m_control_point_first_order[j-2])*b_basic_fun[2];

	return(first_derivative_vector);
}

//牛顿迭代求解弧长所对应的参数u
void BSplineInterpolation::ComputeWithNewtonIteration(double u0,double deta_l,
		int max_time,double max_error){

	double error;//每次Newton迭代后的实际误差；
	int i = 1;//实际迭代次数
	Vector position_start;//插补前的位置
	Vector position_end;//插补后的位置
	Vector first_derivative_vector;
	double length;//B样条两点之间的距离

	position_start = ComputeBSpline(u0);
	position_end = ComputeBSpline(m_u);
	length = position_end.Norm(position_start);

	if(max_error < ZERO_DOUBLE){//避免因为误差精度指定的过小，导致迭代时出现死循环
		max_error = ZERO_DOUBLE;
	}

	//TODO:此处应该再仔细调试一下
	error = length - deta_l;
	double u_old;
	while((fabs(error) > max_error) && (i <= max_time)){
		first_derivative_vector = FirstDerivative(m_u);
		u_old = m_u;
		m_u = m_u - error/(first_derivative_vector*(position_end - position_start)/length);//返回值
		if(m_u > 1){
			m_u = 1;
		}
		if(m_u < u0){//牛顿迭代可能会收敛到邻域的极值，即上一个点，这时会出现死循环
			m_u = u_old;
		}
		if(fabs(u_old-m_u) < ZERO_DOUBLE){//有时可能无法收敛到零点，只能收敛到极小值
			break;
		}
		position_end = ComputeBSpline(m_u);
		length = position_end.Norm(position_start);
		error = length - deta_l;
		i++;
		//TODO:迭代时u>1的处理方法
	}
}

//设置通道号
void BSplineInterpolation::SetChannelIndex(int channel_index, NCCCTChannelConfig* channel_config) {
	m_channel_index = channel_index;
	m_channel_config = channel_config;
}

//计算B样条参数
void BSplineInterpolation::ComputeBSplineParameter(int p,int n,double* knot_vector,double** b_parameter){
//为了提高代码执行效率，对B样条基函数的求解过程进行了化简，代码中是推导公式化简结果
	if(p == 3){
		double b_down_1[MAX_CONTROL_POINT_NUMBER+1],b2_down_1[MAX_CONTROL_POINT_NUMBER+1],
			b2_down_2[MAX_CONTROL_POINT_NUMBER+1],b_down_4[MAX_CONTROL_POINT_NUMBER+1];
		double b2_up_1[MAX_CONTROL_POINT_NUMBER+1],b2_up_2[MAX_CONTROL_POINT_NUMBER+1],
			b2_up_3[MAX_CONTROL_POINT_NUMBER+1],b2_up_4[MAX_CONTROL_POINT_NUMBER+1],
			b2_up_5[MAX_CONTROL_POINT_NUMBER+1],b2_up_6[MAX_CONTROL_POINT_NUMBER+1],
			b2_up_7[MAX_CONTROL_POINT_NUMBER+1],b2_up_8[MAX_CONTROL_POINT_NUMBER+1],
			b2_up_9[MAX_CONTROL_POINT_NUMBER+1];
		double b3_up_1[MAX_CONTROL_POINT_NUMBER+1],b3_up_2[MAX_CONTROL_POINT_NUMBER+1],
			b3_up_3[MAX_CONTROL_POINT_NUMBER+1],b3_up_4[MAX_CONTROL_POINT_NUMBER+1],
			b3_up_5[MAX_CONTROL_POINT_NUMBER+1],b3_up_6[MAX_CONTROL_POINT_NUMBER+1],
			b3_up_7[MAX_CONTROL_POINT_NUMBER+1],b3_up_8[MAX_CONTROL_POINT_NUMBER+1],
			b3_up_9[MAX_CONTROL_POINT_NUMBER+1];

		for(int j = p;j < n+1;j++){//j不能等于n+1

			b_down_1[j] = (knot_vector[j+3]-knot_vector[j])*(knot_vector[j+2]-knot_vector[j])*(knot_vector[j+1]-knot_vector[j]);

			b_parameter[0][j] = 1/b_down_1[j];
			b_parameter[1][j] = -3*knot_vector[j]/b_down_1[j];
   			b_parameter[2][j] = 3*pow(knot_vector[j],2)/b_down_1[j];
   			b_parameter[3][j] = -pow(knot_vector[j],3)/b_down_1[j];

   			b2_up_1[j] = 2*knot_vector[j]+knot_vector[j+3];
   			b2_up_2[j] = pow(knot_vector[j],2)+2*knot_vector[j]*knot_vector[j+3];
   			b2_up_3[j] = pow(knot_vector[j],2)*knot_vector[j+3];
   			b2_up_4[j] = knot_vector[j+2]+knot_vector[j]+knot_vector[j-1];
   			b2_up_5[j] = knot_vector[j+2]*(knot_vector[j]+knot_vector[j-1])+knot_vector[j]*knot_vector[j-1];
   			b2_up_6[j] = knot_vector[j+2]*knot_vector[j]*knot_vector[j-1];
   			b2_up_7[j] = 2*knot_vector[j-1]+knot_vector[j+1];
   			b2_up_8[j] = pow(knot_vector[j-1],2)+2*knot_vector[j-1]*knot_vector[j+1];
   			b2_up_9[j] = pow(knot_vector[j-1],2)*knot_vector[j+1];

   			b2_down_1[j] = (knot_vector[j+2]-knot_vector[j-1])*(knot_vector[j+2]-knot_vector[j])*(knot_vector[j+1]-knot_vector[j]);
   			b2_down_2[j] = (knot_vector[j+2]-knot_vector[j-1])*(knot_vector[j+1]-knot_vector[j-1])*(knot_vector[j+1]-knot_vector[j]);

   			b_parameter[4][j] = -1/b_down_1[j]-1/b2_down_1[j]-1/b2_down_2[j];
   			b_parameter[5][j] = b2_up_1[j]/b_down_1[j]+b2_up_4[j]/b2_down_1[j]+b2_up_7[j]/b2_down_2[j];
   			b_parameter[6][j] = -b2_up_2[j]/b_down_1[j]-b2_up_5[j]/b2_down_1[j]-b2_up_8[j]/b2_down_2[j];
   			b_parameter[7][j] = b2_up_3[j]/b_down_1[j]+b2_up_6[j]/b2_down_1[j]+b2_up_9[j]/b2_down_2[j];

   			b3_up_1[j] = 2*knot_vector[j+2]+knot_vector[j];
   			b3_up_2[j] = pow(knot_vector[j+2],2)+2*knot_vector[j]*knot_vector[j+2];
   			b3_up_3[j] = pow(knot_vector[j+2],2)*knot_vector[j];
   			b3_up_4[j] = knot_vector[j+2]+knot_vector[j+1]+knot_vector[j-1];
   			b3_up_5[j] = knot_vector[j+2]*(knot_vector[j+1]+knot_vector[j-1])+knot_vector[j+1]*knot_vector[j-1];
   			b3_up_6[j] = knot_vector[j+2]*knot_vector[j+1]*knot_vector[j-1];
   			b3_up_7[j] = 2*knot_vector[j+1]+knot_vector[j-2];
   			b3_up_8[j] = pow(knot_vector[j+1],2)+2*knot_vector[j-2]*knot_vector[j+1];
   			b3_up_9[j] = pow(knot_vector[j+1],2)*knot_vector[j-2];

   			b_down_4[j] = (knot_vector[j+1]-knot_vector[j-2])*(knot_vector[j+1]-knot_vector[j-1])*(knot_vector[j+1]-knot_vector[j]);

   			b_parameter[8][j] = 1/b2_down_1[j]+1/b2_down_2[j]+1/b_down_4[j];
   			b_parameter[9][j] = -b3_up_1[j]/b2_down_1[j]-b3_up_4[j]/b2_down_2[j]-b3_up_7[j]/b_down_4[j];
   			b_parameter[10][j] = b3_up_2[j]/b2_down_1[j]+b3_up_5[j]/b2_down_2[j]+b3_up_8[j]/b_down_4[j];
   			b_parameter[11][j] = -b3_up_3[j]/b2_down_1[j]-b3_up_6[j]/b2_down_2[j]-b3_up_9[j]/b_down_4[j];
   			b_parameter[12][j] = -1/b_down_4[j];
   			b_parameter[13][j] = 3*knot_vector[j+1]/b_down_4[j];
   			b_parameter[14][j] = -3*pow(knot_vector[j+1],2)/b_down_4[j];
   			b_parameter[15][j] = pow(knot_vector[j+1],3)/b_down_4[j];
		}
	}
	else if(p == 2){//为三次B样条的一阶导服务
		double b_down_1[MAX_CONTROL_POINT_NUMBER+1],b_down_3[MAX_CONTROL_POINT_NUMBER+1];

		for(int j = p;j < n+1;j++){

			b_down_1[j] = (knot_vector[j+1]-knot_vector[j])*(knot_vector[j+2]-knot_vector[j]);

			b_parameter[0][j] = 1/b_down_1[j];
			b_parameter[1][j] = -2*knot_vector[j]/b_down_1[j];
			b_parameter[2][j] = pow(knot_vector[j],2)/b_down_1[j];

			b_down_3[j] = (knot_vector[j+1]-knot_vector[j])*(knot_vector[j+1]-knot_vector[j-1]);

			b_parameter[3][j] = -1/b_down_1[j]-1/b_down_3[j];
			b_parameter[4][j] = (knot_vector[j]+knot_vector[j+2])/b_down_1[j]+(knot_vector[j+1]+knot_vector[j-1])/b_down_3[j];
			b_parameter[5][j] = -knot_vector[j]*knot_vector[j+2]/b_down_1[j]-knot_vector[j+1]*knot_vector[j-1]/b_down_3[j];

			b_parameter[6][j] = 1/b_down_3[j];
			b_parameter[7][j] = -2*knot_vector[j+1]/b_down_3[j];
			b_parameter[8][j] = pow(knot_vector[j+1],2)/b_down_3[j];
		}
	}
}

//根据进给倍率进行速度规划，进给倍率乘以终点速度和目标速度分别为实际的终点速度和目标速度
int32_t BSplineInterpolation::PlanVelocity(double target_feed_rate, double end_feed_rate, bool is_tapping_mode) {

	if(target_feed_rate > 1.0){//加工B样条时倍率不能超过1.0
		target_feed_rate = 1.0;
	}

		double max_speed = m_channel_config->max_speed;
		m_dynamic_info[m_trajectory_index]->f = m_geometry->end_data->feed_info.calc_target_feed_speed * target_feed_rate;
		//对当前的目标速度进行校验，如果大于系统最大合成速度，则将速度降低到系统最大合成速度
		if (m_dynamic_info[m_trajectory_index]->f > max_speed) {
			m_dynamic_info[m_trajectory_index]->f = max_speed;
		}
		//检查F值是否超过刀具最大值
		uint16_t tool_no = m_realtime_state->tool_no;
		if(tool_no > 0 && tool_no <= m_channel_config->tool_magazine.max_tool_num) {
			if (m_dynamic_info[m_trajectory_index]->f > m_channel_config->tool_magazine.tool[tool_no - 1].max_f) {
				m_dynamic_info[m_trajectory_index]->f = m_channel_config->tool_magazine.tool[tool_no - 1].max_f;
			}
		}
		m_dynamic_info[m_trajectory_index]->fe = m_geometry->end_data->feed_info.end_feed_speed * end_feed_rate;
		//对当前的终点速度进行校验，如果大于系统最大合成速度，则将速度降低到系统最大合成速度
		if (m_dynamic_info[m_trajectory_index]->fe > max_speed) {
			m_dynamic_info[m_trajectory_index]->fe = max_speed;
		}

	if(m_dynamic_info[m_trajectory_index]->current_step >= m_dynamic_info[m_trajectory_index]->step_number) {
		//因为两条直线转接，由于夹角的原因，需要决定初始速度的大小
		double trans_time = m_dynamic_info[m_trajectory_index]->left_time;
		double left_trans_time = m_interpolation_cycle - trans_time;
		if(trans_time < left_trans_time) {
			trans_time = left_trans_time;
		}
		if(!is_tapping_mode) {//此处可能需要改成dec 待后续确认 dyb 2018.07.20
			m_dynamic_info[m_trajectory_index]->fs = m_dynamic_info[m_trajectory_index]->last_fe - trans_time * m_geometry->end_data->acc * 0.5;
		}
		else {
			m_dynamic_info[m_trajectory_index]->fs = m_dynamic_info[m_trajectory_index]->last_fe - trans_time * m_channel_config->tapping_max_stop_acc * 0.5;
		}
		if(m_dynamic_info[m_trajectory_index]->fs < 0.0) {
			m_dynamic_info[m_trajectory_index]->fs = 0.0;
		}
	}
	else {
		//如果是本条线段没有运行完毕，则起始速度为当前速度
		m_dynamic_info[m_trajectory_index]->fs = m_dynamic_info[m_trajectory_index]->current_f;
		m_dynamic_info[m_trajectory_index]->left_time = 0.0;
		m_dynamic_info[m_trajectory_index]->left_dist = 0.0;
	}

	m_dynamic_info[m_trajectory_index]->le = m_geometry->end_data->axis_mov_data.dist;
	m_dynamic_info[m_trajectory_index]->ls = m_dynamic_info[m_trajectory_index]->current_l;
	if(!is_tapping_mode) {
		m_dynamic_info[m_trajectory_index]->acceleration = m_geometry->end_data->acc;
//		m_dynamic_info[m_trajectory_index]->deceleration = m_geometry->end_data->acc;
		m_dynamic_info[m_trajectory_index]->deceleration = m_geometry->end_data->dec;//dyb 2017.12.15 停止加速度
		m_dynamic_info[m_trajectory_index]->Ja = m_geometry->end_data->jerk;
		m_dynamic_info[m_trajectory_index]->Jd = m_geometry->end_data->jerk;
	}
	else {
		m_dynamic_info[m_trajectory_index]->acceleration = m_channel_config->tapping_max_acc;
		m_dynamic_info[m_trajectory_index]->deceleration = m_channel_config->tapping_max_stop_acc;
		m_dynamic_info[m_trajectory_index]->Ja = m_channel_config->tapping_max_jerk;
		m_dynamic_info[m_trajectory_index]->Jd = m_channel_config->tapping_max_jerk;
	}
	ValidateDynamic();

	//对曲线进行速度规划，计算速度规划参数，包括f1~f6，T1～T7，A，D等
	m_velocity_planning->PlanVelocity(m_dynamic_info[m_trajectory_index]);
//	g_log_trace->PrintTrace(TRACE_ERROR, CHANNEL_CONTROL_CT,
//				"%d",m_geometry->end_data->interpolation_type);
//	g_log_trace->PrintTrace(TRACE_ERROR, CHANNEL_CONTROL_CT,
//			"%f,%f,%f,%f,%d",m_dynamic_info[m_trajectory_index]->le,m_dynamic_info[m_trajectory_index]->f,m_dynamic_info[m_trajectory_index]->acceleration,m_dynamic_info[m_trajectory_index]->fs,m_dynamic_info[m_trajectory_index]->step_number);
	return m_dynamic_info[m_trajectory_index]->step_number;
}
