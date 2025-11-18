/**Copyright(C) 2012-2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file:	b_spline_interpolation.cpp
 * @author: Li Kangning
 * @date: 	2016-12-19
 * @brief: 	本源文件包含B样条插补类定义。B样条插补算法继承自父类InterpolationAlgorithm。*/

#include "nurbs_interpolation.h"
#include "s_velocity_planning.h"
#include "t_velocity_planning.h"
#include <iostream>
using namespace std;
vector<double> vector_u;
vector<double> vector_ve;
vector<double> vector_length;
static double U_end=0.0;
static double m_temp_data[3]={0};
static bool read_vector=true;
extern ALGLogTrace* alg_log_trace;

//构造函数
NurbsInterpolation::NurbsInterpolation(Geometry* geometry,
		DynamicInfo** dynamic_info, int channel_index, NCCCTChannelConfig* channel_config,ChannelRealtimeState* realtime_state):
	InterpolationAlgorithm(geometry, dynamic_info, channel_index, channel_config,realtime_state){

	SetChannelIndex(channel_index, channel_config);
	m_realtime_state = realtime_state;
	//初始化参数，申请内存
	m_u = 0;
	m_p = 0;
	m_n = 0;
	num_segment=0;//分段数量
	//temp_data[3]=0;
	//temp_data[4]=0;
	//U_end=1;
	//m_segment_no = 0; //记录构建样条小线段的段数 张瑞   CNCC-675 2017.7.19
	//m_line_no = 0; //记录行号 张瑞   CNCC-675 2017.7.19
	m_n_current_l = 0;
	m_knot_vector = NULL;
	m_control_point = NULL;
	m_weight_vector = NULL;
	WPi = NULL;
	Q = NULL;
	QQ = NULL;
	int NUM=25;
	WPi = new Vector[NUM+3];
	if(WPi == NULL){
		cout<<"Nurbs模块申请内存失败!"<<endl;
	}
	Q = new Vector[NUM+3];
	if(Q == NULL){
		cout<<"Nurbs模块申请内存失败!"<<endl;
	}
	QQ = new Vector[NUM+3];
	if(QQ == NULL){
		cout<<"Nurbs模块申请内存失败!"<<endl;
	}
}

//析构函数
NurbsInterpolation::~NurbsInterpolation(){
		if(WPi != NULL){
			delete[] WPi;
			WPi = NULL;
		}
		if(QQ != NULL){
			delete[] QQ;
			QQ = NULL;
		}
		if(Q != NULL){
			delete[] Q;
			Q = NULL;
		}

}

//当前速度规划部分曲线是否已经插补完成
bool NurbsInterpolation::IsInterpolationFinished() {
	if(fabs(U_end-m_u) < ZERO_DOUBLE){//如果当前位置u==U_end，认为该段曲线已经插补完成
		//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "当前buf规划完成\n");
		m_dynamic_info[m_trajectory_index]->current_step = m_dynamic_info[m_trajectory_index]->step_number;
		m_dynamic_info[m_trajectory_index]->current_l =
				m_geometry->end_data->axis_mov_data.dist - m_dynamic_info[m_trajectory_index]->left_dist;
		m_dynamic_info[m_trajectory_index]->last_fe = m_dynamic_info[m_trajectory_index]->current_f;
		m_dynamic_info[m_trajectory_index]->left_time = 0.0;
		//m_temp_data[0]=0;
		//m_temp_data[1]=0;
		//m_temp_data[2]=0;
		return true;
	}else if(m_dynamic_info[m_trajectory_index]->current_step >=m_dynamic_info[m_trajectory_index]->step_number && m_geometry->is_NURBS_pause){
		return true;
	}
	else{
		return false;
	}
}
//当前速度规划部分曲线是否已经插补完成
bool NurbsInterpolation::IsSegmentFinished() {
    if(m_u==m_temp_data[0]){
    	m_n_current_l=0;
    	m_dynamic_info[m_trajectory_index]->current_step = m_dynamic_info[m_trajectory_index]->step_number;
    	m_dynamic_info[m_trajectory_index]->current_l =0;
    	m_dynamic_info[m_trajectory_index]->last_fe = m_dynamic_info[m_trajectory_index]->current_f;
    	m_dynamic_info[m_trajectory_index]->left_time = 0.0;
    	//当前分段结束插补才可以读取下一个插补段。
    	read_vector=true;
		//m_temp_data[0]=0;
		//m_temp_data[1]=0;
		//m_temp_data[2]=0;
    	//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "当前小段结束　read_vector:true\n");
    	return true;
    }else{
    	return false;
    }
}
//根据输入数据得到曲线分段信息
void NurbsInterpolation::GetSegment(){
	num_segment=m_geometry->end_data->b_spline_mov_data.segment_number;//分段数量
	vector_u.clear();
	vector_ve.clear();
	vector_length.clear();
	for(int i=num_segment-1;i>0;i--){
		vector_u.push_back(m_geometry->end_data->b_spline_mov_data.control_point[i][0]);
		vector_ve.push_back(m_geometry->end_data->b_spline_mov_data.control_point[i][2]);
		vector_length.push_back(m_geometry->end_data->b_spline_mov_data.control_point[i][1]);
	}
	U_end=m_geometry->end_data->b_spline_mov_data.control_point[num_segment-1][0];//保存当前分段插值的最后参数u
	m_u=m_geometry->end_data->b_spline_mov_data.control_point[0][0];
}
//根据输入数据得到曲线几何信息
void NurbsInterpolation::ComputeGeometry() {

	m_p = 3;
	m_n_current_l = 0;
	m_n = m_geometry->end_data->b_spline_mov_data.b_spline_n;//控制点数量
	m_weight_vector = m_geometry->end_data->b_spline_mov_data.para_vector; //zhangrui 权重向量
	m_knot_vector = m_geometry->end_data->b_spline_mov_data.knot_vector;
	m_control_point = m_geometry->end_data->b_spline_mov_data.control_point;
	//速度规划标志，第一次要进行速度规划，需要PlanVelocity读取vector中的信息
	if(m_geometry->is_NURBS_pause){
		//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "插入的一段数据:%d\n",read_vector);
		read_vector=false;
	}else{
		//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "非插入下一段数据:%d\n",read_vector);
		read_vector=true;
	}
}

//TODO:
//根据实际速度和加速度在每个轴上的分量不大于每个轴的最大允许速度和加速度的原则，计算合速度和加速度的值
void NurbsInterpolation::ValidateDynamic() {

	//Nurbs插补目前不需要使用此函数
}

//根据指定距离计算当前所在位置，计算后得到的结果放在data中
void NurbsInterpolation::ComputePosition(double current_l, LineData* data) {

	double u0 = m_u;//插补前参

    double CurveDeri[2][3]; //存放一阶导和二阶导

	double deta_l = current_l - m_n_current_l;//本插补周期需要走的距离
	double a=m_velocity_planning->Get_acc(m_dynamic_info[m_trajectory_index]);
    double v=m_velocity_planning->GetSpeed(m_dynamic_info[m_trajectory_index]);

   if(v<0){
	   v=0;
    }
    ComputeCurveDerivs(u0,m_p,m_n,m_knot_vector,m_weight_vector,m_control_point,CurveDeri);
	//二阶泰勒展开
	double dP = sqrt(pow(CurveDeri[0][0],2)+pow(CurveDeri[0][1],2)+pow(CurveDeri[0][2],2));
	double ddP = (CurveDeri[0][0]*CurveDeri[1][0]+CurveDeri[0][1]*CurveDeri[1][1]+CurveDeri[0][2]*CurveDeri[1][2])/dP;
	m_u = u0 + v*m_interpolation_cycle/dP +0.5*m_interpolation_cycle*m_interpolation_cycle*a/dP-0.5*v*v*m_interpolation_cycle*m_interpolation_cycle*ddP/(dP*dP*dP);
	//牛顿迭代求解弧长所对应的参数u
	//int max_time = 8;//最大迭代次数,为保证计算效率不大于二阶泰勒展开，设定成2
	//double error = ZERO_DOUBLE*0.001;//迭代误差
	//m_u = u0 + deta_l/dP;
	//ComputeWithNewtonIteration(u0,deta_l,max_time,error);
	if(m_u > 1){
		m_u = 1;
	}
	//判断当前插补m_u位置，否则不在当前控制点的范围内，要往后读包更新控制点和参数点。
	if(m_u>=m_temp_data[0]||m_dynamic_info[m_trajectory_index]->current_step >= m_dynamic_info[m_trajectory_index]->step_number){
		// m_u<m_temp_data[0]-0.001 保存余量，防止当前段末速度为０,插补非暂停，但是提前插补完成，参数ｕ不大于m_temp_data[0]，此时，不进入暂停状态。
		if(fabs(v)<ZERO_DOUBLE && (m_dynamic_info[m_trajectory_index]->current_step >= m_dynamic_info[m_trajectory_index]->step_number)&&m_u<m_temp_data[0]-0.001){
			//暂停功能判断，暂停插补，不更新m_u
			//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "小段暂停,%f\n",m_u);
			//流程放在速度规划的后面
			m_geometry->is_NURBS_pause=true;
			m_dynamic_info[m_trajectory_index]->current_f=0;
			m_dynamic_info[m_trajectory_index]->current_step = m_dynamic_info[m_trajectory_index]->step_number;
		}else{
		    //alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "小段规划完成,%f\n",m_u);
		    m_u=m_temp_data[0];
		    m_dynamic_info[m_trajectory_index]->current_step = m_dynamic_info[m_trajectory_index]->step_number;
		}
	}

	Vector Cu,position;
	double W;
	GetNurbsPoint(m_u,m_p,m_n,m_knot_vector,WPi,m_weight_vector,Cu,W);//参数Ｕ的nurbs点
	position=Cu/W;//nurbs曲线上的点
	data->axis_mov_data.dest_pos[0] = position.x();//TODO：移动轴不是XYZ轴，而是它们的平行轴时的处理
	data->axis_mov_data.dest_pos[1] = position.y();
	data->axis_mov_data.dest_pos[2] = position.z();
	m_n_current_l = current_l;//更新当前已走过的距离
}

//求在u处的一阶导矢和二阶导矢
void  NurbsInterpolation::ComputeCurveDerivs(double u,int p,int length,double* m_knot_vector,double *m_weight,Vector *m_control_point, double CurveDeri[2][3]){
	double x1,y1,z1;
	for(int i=0;i<length;i++){
		x1=m_control_point[i][0]*m_weight[i];
		y1=m_control_point[i][1]*m_weight[i];
		z1=m_control_point[i][2]*m_weight[i];
		WPi[i].SetValue(x1,y1,z1);
	}
    Vector Cu,Point;
    double W;
    GetNurbsPoint(u,p,length,m_knot_vector,WPi,m_weight,Cu,W);//参数Ｕ的nurbs点
    Point=Cu/W;//nurbs曲线上的点
    //nurbs一阶导，二阶导
    double WPiDeri[2][3];
    //权重W的一阶导，二阶导
    double WDeri[2];
    DersOfNurbsByRecur(u,p,length,WPi,m_knot_vector,WPiDeri);
    WDersOfNurbsByRecur(u,p,length,m_weight,m_knot_vector,WDeri);
    //一阶导
    CurveDeri[0][0]=(WPiDeri[0][0]-WDeri[0]* Point.x())/W;
    CurveDeri[0][1]=(WPiDeri[0][1]-WDeri[0]* Point.y())/W;
    CurveDeri[0][2]=(WPiDeri[0][2]-WDeri[0]* Point.z())/W;
    //二阶导
    CurveDeri[1][0]=(WPiDeri[1][0]-2*WDeri[0]* CurveDeri[0][0]-WDeri[1]*Point.x())/W;
    CurveDeri[1][1]=(WPiDeri[1][1]-2*WDeri[0]* CurveDeri[0][1]-WDeri[1]*Point.y())/W;
    CurveDeri[1][2]=(WPiDeri[1][2]-2*WDeri[0]* CurveDeri[0][2]-WDeri[1]*Point.z())/W;
}
//计算nurbs参数点
void NurbsInterpolation::GetNurbsPoint(double u,int p,int length,double* knot_vector,Vector *control_point,double *weight,Vector &Cu,double& W){

		int j = FindSpan(u,length,p,knot_vector);//参数u所在节点下标

		double b_basic_fun[4];//B样条基函数
		NurbsBasisFun(j,u,p,knot_vector,b_basic_fun);
		Cu = (control_point[j-3])*b_basic_fun[0] + (control_point[j-2])*b_basic_fun[1]
				+ (control_point[j-1])*b_basic_fun[2] + (control_point[j])*b_basic_fun[3];
		W = weight[j-3]*b_basic_fun[0] + (weight[j-2])*b_basic_fun[1]+ (weight[j-1])*b_basic_fun[2] + (weight[j])*b_basic_fun[3];
}

//二分法确定参数u所在节点区间的下标i
int NurbsInterpolation::FindSpan(double u,int n,int pp,double* knot_vector){
	int low,high,mid;

	if(u > 1){//避免因为某种原因u不在取值范围内，引起死循环
		u = 1.0;
	}
	if(u < ZERO){
		u = 0;
	}

	if(u == knot_vector[n+1]){//特殊情况
		return(n-1);
	}
	if(u==0){
	low = pp;}else{
		low=1;
	}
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
	if(mid==n){mid=n-1;}
	return(mid);
}

//迭代计算非零B样条基函数的值
void NurbsInterpolation::NurbsBasisFun(int i,double u,int pp,double* knot_vector,double* b_spline_basic_fun){

	b_spline_basic_fun[0] = 1.0;
	double left[3],right[3],saved,temp;
	//double left[p],right[p],saved,temp;
	int r;
	for(int j=1;j<=pp;j++){
		left[j] = u - knot_vector[i+1-j];
		right[j] = knot_vector[i+j] - u;
		saved = 0.0;
		for(r=0;r<j;r++){
			temp = b_spline_basic_fun[r]/(right[r+1]+left[j-r]);
			b_spline_basic_fun[r] = saved + right[r+1]*temp;
			saved = left[j-r]*temp;
		}
		b_spline_basic_fun[j] = saved;
	}
}
//迭代求导公式
void NurbsInterpolation::DersOfNurbsByRecur(double u,int p,int length,Vector *control_point, double *U, double CurveDeri[2][3]){

	//Vector *Q;//由p+1的控制点变成p个控制点
	double x1,y1,z1;
	for (int i=0;i<length-1;i++){
			x1=(control_point[i+1][0]-control_point[i][0])*p/(U[i+p+1]-U[i+1]);
			y1=(control_point[i+1][1]-control_point[i][1])*p/(U[i+p+1]-U[i+1]);
			z1=(control_point[i+1][2]-control_point[i][2])*p/(U[i+p+1]-U[i+1]);
			Q[i].SetValue(x1,y1,z1);
	}
	double nurbs_basic_der[3];//B样条基函数 m_p+1,求一阶导减去１
	//此处和后续的15,跟上位机接受的多少段就处理有关系。　2018 7.2 ZR
	double UU[15+3+3-1];  //2*p-1=5
	//double nurbs_basic_der[p];//B样条基函数 m_p+1,求一阶导减去１
	//double UU[length+p-1];  //2*p-1=5
	for(int i=0;i<length+p-1;i++){
		UU[i]=U[i+1];
	}
	int k_p;
	k_p=p-1;
	int j = FindSpan(u,length-1,k_p,UU);//参数u所在节点下标
	NurbsBasisFun(j,u,k_p,UU,nurbs_basic_der);
	Vector point = (Q[j-2])*nurbs_basic_der[0] + (Q[j-1])*nurbs_basic_der[1]
			+ (Q[j])*nurbs_basic_der[2];
    //一阶导数
	CurveDeri[0][0]=point.x();
	CurveDeri[0][1]=point.y();
	CurveDeri[0][2]=point.z();

	//Vector *QQ;//由p个的控制点变成k_p=p-1个控制点
	for (int i=0;i<length-2;i++){
			x1=(Q[i+1][0]-Q[i][0])*k_p/(UU[i+k_p+1]-UU[i+1]);
			y1=(Q[i+1][1]-Q[i][1])*k_p/(UU[i+k_p+1]-UU[i+1]);
			z1=(Q[i+1][2]-Q[i][2])*k_p/(UU[i+k_p+1]-UU[i+1]);
			QQ[i].SetValue(x1,y1,z1);
	}
	double nurbs_basic_der1[2-1];//B样条基函数
	double UUU[15+3+3-3];
	//double nurbs_basic_der1[k_p-1];//B样条基函数
	//double UUU[length+p-3];
	for(int i=0;i<length+p-3;i++){
		UUU[i]=UU[i+1];
	}

	k_p=k_p-1;
	j = FindSpan(u,length-2,k_p,UUU);//参数u所在节点下标
	NurbsBasisFun(j,u,k_p,UUU,nurbs_basic_der1);
	point = (QQ[j-1])*nurbs_basic_der1[0] + (QQ[j])*nurbs_basic_der1[1];
	//二阶导数
	CurveDeri[1][0]=point.x();
	CurveDeri[1][1]=point.y();
	CurveDeri[1][2]=point.z();
}
//迭代W求导公式
void NurbsInterpolation::WDersOfNurbsByRecur(double u,int p,int length,double *W, double *U, double CurveDeri[2]){

	//length=23;//由p+1的控制点变成p个控制点,length最大20+3
	//p=3;//设定ｐ=3
	double Qw[15+3-1];//由p+1的控制点变成p个控制点
	//double Qw[length-1];//由p+1的控制点变成p个控制点
	for (int i=0;i<length-1;i++){
			Qw[i]=p*(W[i+1]-W[i])/(U[i+p+1]-U[i+1]);
	}
	double nurbs_basic_der[3];//B样条基函数 m_p+1,求一阶导减去１
	double UU[15+3+3-1];  //2*p-1=5
	//double nurbs_basic_der[p];//B样条基函数 m_p+1,求一阶导减去１
	//double UU[length+p-1];  //2*p-1=5
	for(int i=0;i<length+p-1;i++){
		UU[i]=U[i+1];
	}

	int k_p;
	k_p=p-1;
	int j = FindSpan(u,length-1,k_p,UU);//参数u所在节点下标
	NurbsBasisFun(j,u,k_p,UU,nurbs_basic_der);
	//一阶导数
	CurveDeri[0]=(Qw[j-2])*nurbs_basic_der[0] + (Qw[j-1])*nurbs_basic_der[1]
			+ (Qw[j])*nurbs_basic_der[2];

	double QQw[15+3-2];//由p个的控制点变成k_p=p-1个控制点
	//double QQw[length-2];//由p个的控制点变成k_p=p-1个控制点
	for (int i=0;i<length-2;i++){
			QQw[i]=k_p*(Qw[i+1]-Qw[i])/(UU[i+k_p+1]-UU[i+1]);
	}
	double nurbs_basic_der1[2-1];//B样条基函数
	double UUU[15+3+3-3];
	//double nurbs_basic_der1[k_p-1];//B样条基函数
	//double UUU[length+p-3];
	for(int i=0;i<length+p-3;i++){
		UUU[i]=UU[i+1];
	}

	k_p=k_p-1;
	j = FindSpan(u,length-2,k_p,UUU);//参数u所在节点下标
	NurbsBasisFun(j,u,k_p,UUU,nurbs_basic_der1);
	//二阶导数
	CurveDeri[1]=(QQw[j-1])*nurbs_basic_der1[0] + (QQw[j])*nurbs_basic_der1[1];
}

//设置通道号
void NurbsInterpolation::SetChannelIndex(int channel_index, NCCCTChannelConfig* channel_config) {
	m_channel_index = channel_index;
	m_channel_config = channel_config;
}

//根据进给倍率进行速度规划，进给倍率乘以终点速度和目标速度分别为实际的终点速度和目标速度
int32_t NurbsInterpolation::PlanVelocity(double target_feed_rate, double end_feed_rate, bool is_tapping_mode) {

	if(target_feed_rate > 1.0){//加工nurbs倍率不能超过1.0
		target_feed_rate = 1.0;
	}
	//暂停状态下，不读取vector中的数据。continue也不读取vector
	if(read_vector==true && !m_geometry->is_NURBS_pause){
		//读取第一个分段数据，然后出队列。
		m_temp_data[0]=vector_u.back();
		m_temp_data[1]=vector_ve.back();
		m_temp_data[2]=vector_length.back();
		//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "分段规划%f,%f,%f\n",m_temp_data[0],m_temp_data[1],m_temp_data[2]);
		m_geometry->end_data->feed_info.end_feed_speed=m_temp_data[1];
		m_geometry->end_data->axis_mov_data.dist=m_temp_data[2];
		vector_u.pop_back();
		vector_ve.pop_back();
		vector_length.pop_back();
		read_vector=false;
	}
	if(m_geometry->is_NURBS_pause==true){
		m_geometry->is_NURBS_pause=false;
	}
	//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "111111规划\n");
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
		if(!is_tapping_mode) {
			m_dynamic_info[m_trajectory_index]->fs = m_dynamic_info[m_trajectory_index]->last_fe;//- trans_time * m_geometry->end_data->acc * 0.5;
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
		m_dynamic_info[m_trajectory_index]->deceleration = m_geometry->end_data->acc;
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
	//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "步数:%d\n",m_dynamic_info[m_trajectory_index]->step_number);
	//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "当前步数:%d\n",m_dynamic_info[m_trajectory_index]->current_step);
	//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "当前速度:%f,%f\n",m_dynamic_info[m_trajectory_index]->fs,m_dynamic_info[m_trajectory_index]->fe);
	//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "当前距离:%f\n",m_dynamic_info[m_trajectory_index]->distance);
	//alg_log_trace->PrintTrace(TRACE_ERROR, LOOKAHEAD, "分段时间:%f,%f,%f\n",m_dynamic_info[m_trajectory_index]->T[0],m_dynamic_info[m_trajectory_index]->T[1],m_dynamic_info[m_trajectory_index]->T[2]);
	return m_dynamic_info[m_trajectory_index]->step_number;
}
//牛顿迭代求解弧长所对应的参数u
void NurbsInterpolation::ComputeWithNewtonIteration(double u0,double deta_l,
		int max_time,double max_error){

	double error;//每次Newton迭代后的实际误差；
	int i = 1;//实际迭代次数
	Vector position_start;//插补前的位置
	Vector position_end;//插补后的位置
	Vector first_derivative_vector;
	double length;//B样条两点之间的距离

	Vector Cu;
	double W;
	GetNurbsPoint(u0,m_p,m_n,m_knot_vector,WPi,m_weight_vector,Cu,W);//参数Ｕ的nurbs点
	position_start=Cu/W;//nurbs曲线上的点
	GetNurbsPoint(m_u,m_p,m_n,m_knot_vector,WPi,m_weight_vector,Cu,W);//参数Ｕ的nurbs点
	position_end =Cu/W;//nurbs曲线上的点

	length = position_end.Norm(position_start);

	if(max_error < ZERO_DOUBLE*0.001){//避免因为误差精度指定的过小，导致迭代时出现死循环
		max_error = ZERO_DOUBLE*0.001;
	}
	//TODO:此处应该再仔细调试一下
	error = length - deta_l;
	double u_old;
	while((fabs(error) > max_error) && (i <= max_time)){

		double CurveDeri[2][3]; //存放一阶导和二阶导
		ComputeCurveDerivs(m_u,m_p,m_n,m_knot_vector,m_weight_vector,m_control_point,CurveDeri);
		first_derivative_vector.SetValue(CurveDeri[0][0],CurveDeri[0][1],CurveDeri[0][2]);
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
		GetNurbsPoint(m_u,m_p,m_n,m_knot_vector,WPi,m_weight_vector,Cu,W);//参数Ｕ的nurbs点
		position_end=Cu/W;//nurbs曲线上的点
		length = position_end.Norm(position_start);
		error = length - deta_l;
		i++;
		//TODO:迭代时u>1的处理方法
	}
}
