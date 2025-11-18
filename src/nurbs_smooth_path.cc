/*
 * nurbs_smooth_path.cc
 *
 *  Created on: Mar 13, 2018
 *      Author: root
 */
/**Copyright(C) 2012-2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file:	b_spline_smooth_path.cc
 * @author: LiKangNing
 * @date: 	2017-1-14
 * @brief: 	将小线段拟合成B样条*/

#include "nurbs_smooth_path.h"
#include "line_path.h"
#include <iostream>
using namespace std;
using namespace mathlib;


//构造函数
NurbsSmoothPath::NurbsSmoothPath(int channel_index,TransitionProcess* transition_process,
		NCCSMChannelConfig* channel_config,ProtectionZoneLimit* protection_zone_limit){

	m_channel_index = channel_index;
	m_data0.SetChannelIndex(m_channel_index);
	m_transition_process = transition_process;
	m_channel_config = channel_config;
	m_protection_zone_limit = protection_zone_limit;
	//m_data_buffer = NULL;
	//m_discrete_curvature = NULL;
}

//析构函数
NurbsSmoothPath::~NurbsSmoothPath(){

	if(m_knot_vector != NULL){
		delete[] m_knot_vector;
		m_knot_vector = NULL;
	}

	if(m_weight_vector != NULL){
		delete[] m_weight_vector;
		m_weight_vector = NULL;
	}

	if(m_control_point != NULL){
		delete[] m_control_point;
		m_control_point = NULL;
	}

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

//初始化模块参数
void NurbsSmoothPath::Init(){

	//初始化模块参数
	m_p = 0;
	m_n = 0;
	length=0;
	counter_num=0;
	end_flag=0;
	m_start_tangent.set_value(0,0,0);
	m_end_tangent.set_value(0,0,0);
	NUM = 15; //处理数据量大小 可以设置为20 或者其他。
	m_knot_vector = new double[NUM+7];//NUM=20个数据，还原前四个(24),２４个保留后７个，下次继续读入２０个，最大２７个。
	if(m_knot_vector == NULL){
		cout<<"Nurbs模块申请内存失败!"<<endl;
	}

	m_weight_vector = new double[NUM+3];
	if(m_weight_vector == NULL){
		cout<<"Nurbs模块申请内存失败!"<<endl;
	}

	m_control_point = new Vector[NUM+3];
	if(m_control_point == NULL){
		cout<<"Nurbs模块申请内存失败!"<<endl;
	}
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
	m_max_usr_target_speed = 0;
}

//重新设定模块参数
void NurbsSmoothPath::Reset(){

	m_p = 0;
	m_n = 0;
    length = 0;
    counter_num=0;
    end_flag=0;
	m_max_usr_target_speed = 0;
}

//B样条拟合处理对外接口，将数据放入拟合缓冲区中，并调用B样条拟合处理程序进行处理
int NurbsSmoothPath::Process(CompileData* data){

	int res = ERROR_NONE;
	res = NurbsPathHandle(data);
	return res;
}

//nurbs插补处理程序
int NurbsSmoothPath::NurbsPathHandle(CompileData*data){

	int res = ERROR_NONE;
	int count=0;
	if(data->extra_mov_data.extra_data[0]==1){
		end_flag+=1;
	}
	//权重，节点向量，控制点读取。
	if (length==0){
		for(int i=0;i<4;i++){
			m_knot_vector[i]=0;
		}
	}
	length+=1;//数据段计数，初始为０，来一段加一
	if(length<=NUM){
		m_knot_vector[length+3]=data->extra_mov_data.extra_data[0];
		m_weight_vector[length-1]=data->extra_mov_data.extra_data[1];
		m_control_point[length-1]=data->path->get_end_point();
		count=length;
	}else if(length>NUM){
		m_knot_vector[counter_num+7]=data->extra_mov_data.extra_data[0];
		m_weight_vector[counter_num+3]=data->extra_mov_data.extra_data[1];
		m_control_point[counter_num+3]=data->path->get_end_point();
		counter_num=counter_num+1;
		count=counter_num;
	}
	//目前仅支持三次nurbs插补
	m_p=3;
	A_center=m_channel_config->max_centripetal_acc;
	double Vlimit=data->feed_info.usr_target_feed_speed/60/1000;//单位：m/s
	m_max_usr_target_speed=data->feed_info.usr_target_feed_speed;
	//buf长度等于分段处理的长度的时候，开始处理，否则等待。
	if (length%NUM==0||end_flag==4){//data中加一个结束标志
		int number=0;
		double backlength=0;
		double forwardlength=0;
		vector<vector<double> > paraSegment;
		vector<vector<double> > recorddata; //滤波后存储数据，限制 NUM 个
		int len;
		if(length<=NUM){
			len=ManageNurbsPath(m_p,length,m_knot_vector,m_weight_vector,m_control_point,recorddata);
		}else{
			count=counter_num+3;
			len=ManageNurbsPath(m_p,counter_num+3,m_knot_vector,m_weight_vector,m_control_point,recorddata);
		}
		//起点的切向量
		if(length<=NUM){
			double der[2][3];
			ComputeCurveDerivs(0,m_p,length,m_knot_vector,m_weight_vector,m_control_point,der);
			m_start_tangent.set_value(der[0][0],der[0][1],der[0][2]);
			m_start_tangent=m_start_tangent.normalize();
		}
		//终点的切向量
		if(end_flag==4){
			if(length<=NUM){counter_num=length-3;}
			double der[2][3];
			ComputeCurveDerivs(1,m_p,counter_num+3,m_knot_vector,m_weight_vector,m_control_point,der);
			m_end_tangent.set_value(der[0][0],der[0][1],der[0][2]);
			m_end_tangent=m_end_tangent.normalize();
		}
		//滤波处理
		if(recorddata[0][2]>Vlimit) recorddata[0][2]=Vlimit;
		if(recorddata[1][2]>Vlimit) recorddata[1][2]=Vlimit;
		paraSegment.push_back(recorddata[0]);
		for(int j=2;j<len-1;j++){
			//速度限制到最大进给速度，然后处理
			if(recorddata[j][2]>Vlimit)
				recorddata[j][2]=Vlimit;
			if(recorddata[j-1][2]<recorddata[j-2][2]&&recorddata[j-1][2]<recorddata[j][2]){//极小值点
				number = number + 1;
				forwardlength=recorddata[j-1][1];
				recorddata[j-1][1]=forwardlength-backlength;
				backlength=forwardlength;
				paraSegment.push_back(recorddata[j-1]);
			}
		}
		number = number + 1;
		recorddata[len-1][1]=recorddata[len-1][1]-backlength;
		if(recorddata[len-1][2]>Vlimit)
				recorddata[len-1][2]=Vlimit;
		paraSegment.push_back(recorddata[len-1]);
		recorddata.clear();
        //发送相关数据到
		res = CreateNurbsPath(count,number,data,paraSegment);//发送目前缓冲区数据
	}
	return res;
}

//将缓冲区len及以前的点生成B样条曲线
int NurbsSmoothPath::CreateNurbsPath(int len,int num,CompileData*data,vector<vector<double> >&paraSegment){

	int res = ERROR_NONE;
	//将样条信息放入m_data中
	data->path = new NurbsPath(m_p,m_n,m_knot_vector,m_weight_vector,m_control_point);
	memcpy(&m_data0, data, sizeof(CompileData));
	if(data->path == NULL){
		cout<<"样条平滑路径模块申请内存失败!"<<endl;
	}
	//计算曲线总长度，如果曲线总长度无法在限定迭代次数内计算准确，放弃拟合,防止因段长计算不准确出现超速现象。
	for(int i=0; i<num+1; i++){
		data->b_spline_mov_data.control_point[i][0] = paraSegment[i][0];
		data->b_spline_mov_data.control_point[i][1] = paraSegment[i][1];
		data->b_spline_mov_data.control_point[i][2] = paraSegment[i][2];
	}
	data->line_no = 1;
	data->b_spline_mov_data.b_start_vector = m_start_tangent;
	data->b_spline_mov_data.b_end_vector = m_end_tangent;
	data->b_spline_mov_data.b_spline_n = num+1;
	data->b_spline_mov_data.segment_number = num+1;
	data->interpolation_type = G05_2;
	data->interpolation_flag = 1;
	data->axis_mov_data.dist = 1;//插补数据不包含运动数据。
	data->feed_info.usr_target_feed_speed = m_max_usr_target_speed;//testLKN
	//发送至下一模块缓冲区
	res = m_transition_process->Process(data);
	if(res != ERROR_NONE){
		return res;
	}
	//计算曲线总长度，如果曲线总长度无法在限定迭代次数内计算准确，放弃拟合,防止因段长计算不准确出现超速现象。
	m_data0.path = new NurbsPath(m_p,m_n,m_knot_vector,m_weight_vector,m_control_point);
	//传输数据保证当前包能够完全插补，不需要前面后面的相关的包。第一个传输２４个节点向量，后续２７个节点向量
	for(int i=0; i<len+m_p+1; i++){
		m_data0.b_spline_mov_data.knot_vector[i] = m_knot_vector[i];
	}
	for(int i=0; i<len; i++){
		m_data0.b_spline_mov_data.control_point[i] = m_control_point[i];
	}
	for(int i=0; i<len; i++){   //张瑞，增加参数向量
		m_data0.b_spline_mov_data.para_vector[i] = m_weight_vector[i];
	}
	m_data0.line_no = 1;
	m_data0.b_spline_mov_data.b_spline_n = len;
	m_data0.b_spline_mov_data.segment_number = num+1;
	m_data0.interpolation_type = G05_2;
	m_data0.interpolation_flag = 0;
	m_data0.axis_mov_data.dist = 0;//插补数据包含运动数据。
	m_data0.feed_info.usr_target_feed_speed = m_max_usr_target_speed;//testLKN
	m_data0.feed_info.calc_target_feed_speed= m_max_usr_target_speed/60/1000;//testLKN
	res = m_transition_process->Process(&m_data0);
    //数据发送后保存回复相关有用信息
	counter_num =0;
	//节点向量保存７个
	for(int i=0;i<7;i++){
		m_knot_vector[i]=m_knot_vector[len-m_p+i];//平移保存相关数据包
	}
	//控制点保存３个
	for(int i=0;i<3;i++){
		m_control_point[i]=m_control_point[len-m_p+i];//平移保存相关数据包
		m_weight_vector[i]=m_weight_vector[len-m_p+i];
	}
	paraSegment.clear();
	if(res != ERROR_NONE){
		return res;
	}
	return res;
}

//将缓冲区len及以前的点生成拟合曲线
int NurbsSmoothPath::ManageNurbsPath(int p,int length,double* m_knot_vector,double *m_weight,Vector *m_control_point,vector<vector<double> >&recorddata){
    double left=m_knot_vector[p];//节点向量起点
    double right=m_knot_vector[length];//节点向量终点，倒数第四个点
    double mid=(left + right)/2; // 逼近区间的中点
    double h = (right-left)/2; //区间长度的一半
    double curve_deri[2][3],right_der[2][3];
    //计算左端点曲率
    ComputeCurveDerivs(left,p,length,m_knot_vector,m_weight,m_control_point,curve_deri);
    double leftder_norm=sqrt(pow(curve_deri[0][0],2)+pow(curve_deri[0][1],2)+pow(curve_deri[0][2],2));
	double cross_norm = sqrt(
			pow(
					curve_deri[0][1] * curve_deri[1][2]
							- curve_deri[0][2] * curve_deri[1][1], 2)
					+ pow(
							curve_deri[0][2] * curve_deri[1][0]
									- curve_deri[0][1] * curve_deri[1][2], 2)
					+ pow(
							curve_deri[0][0] * curve_deri[1][1]
									- curve_deri[0][1] * curve_deri[1][0], 2));
    double K=cross_norm/pow(leftder_norm,3);//左端点曲率
    //曲率速度限制
    double V=sqrt(pow(1/K,2)-pow((1/K-ERRORLEN),2))*(2/INTERVAL);
    double Va=sqrt(A_center/K);
    if(V>Va){
    	V=Va;
    }
    //计算中间端点曲率
    ComputeCurveDerivs(mid,p,length,m_knot_vector,m_weight,m_control_point,curve_deri);
    double midder_norm=sqrt(pow(curve_deri[0][0],2)+pow(curve_deri[0][1],2)+pow(curve_deri[0][2],2));
    //计算右端点曲率
    ComputeCurveDerivs(right,p,length,m_knot_vector,m_weight,m_control_point,right_der);
    double rightder_norm=sqrt(pow(right_der[0][0],2)+pow(right_der[0][1],2)+pow(right_der[0][2],2));
    vector<double>datasaved(8);
    datasaved[0]=left;
    datasaved[1]=mid;
    datasaved[2]=right;
    datasaved[3]=h;
    datasaved[4]=leftder_norm;
    datasaved[5]=midder_norm;
    datasaved[6]=rightder_norm;
    datasaved[7]=(leftder_norm + 4*midder_norm + rightder_norm) * h/3;
    //把datasaved压栈
    vector<vector<double> >stack_buf;
    stack_buf.push_back(datasaved);
    int len=0;
    vector<double> element_data(3);
    element_data[0]=left;
    element_data[1]=0;
    element_data[2]=V;
	recorddata.push_back(element_data);

	while(!stack_buf.empty()){
	    vector<double> temp(3);
		vector<double> datatemp(8);
		datatemp=stack_buf.back();
		stack_buf.pop_back();
		double left1,right1,left2,right2,h1,mid1,mid2;
		left1=datatemp[0];
		right1=datatemp[1];
		left2=datatemp[1];
		right2=datatemp[2];
		h1=datatemp[3]/2;
		//第一区间逼近中点
		mid1=left1+h1;
		//第二区间逼近中点
		mid2=left2+h1;
		double leftder1,rightder1,leftder2,rightder2,fm1,fm2;
		leftder1=datatemp[4];
		rightder1=datatemp[5];
		leftder2=datatemp[5];
		rightder2=datatemp[6];
		//计算中间点的导矢
		ComputeCurveDerivs(mid1,p,length,m_knot_vector,m_weight,m_control_point,curve_deri);
		fm1=sqrt(pow(curve_deri[0][0],2)+pow(curve_deri[0][1],2)+pow(curve_deri[0][2],2));
		ComputeCurveDerivs(mid2,p,length,m_knot_vector,m_weight,m_control_point,curve_deri);
		fm2=sqrt(pow(curve_deri[0][0],2)+pow(curve_deri[0][1],2)+pow(curve_deri[0][2],2));
		//计算长度误差
		double S,S1,S2;
		S=datatemp[7];
		S1=(leftder1 + 4*fm1 + rightder1) * h1/3;
		S2=(leftder2 + 4*fm2 + rightder2) * h1/3;
		if(abs(S1+S2-S)< simpsonErr){
			ComputeCurveDerivs(right2,p,length,m_knot_vector,m_weight,m_control_point,right_der);
			//计算最右端点速度限制
			cross_norm = sqrt(
					pow(
							right_der[0][1] * right_der[1][2]
									- right_der[0][2] * right_der[1][1], 2)
							+ pow(
									right_der[0][2] * right_der[1][0]
											- right_der[0][1] * right_der[1][2],
									2)
							+ pow(
									right_der[0][0] * right_der[1][1]
											- right_der[0][1] * right_der[1][0],
									2));
		    K=cross_norm/pow(rightder2,3);
		    V=sqrt(pow(1/K,2)-pow((1/K-ERRORLEN),2))*(2/INTERVAL);
		    Va=sqrt(A_center/K);
			if(V>Va){
				V=Va;
			}
		    len=len+1;
		    temp=recorddata.back();
		    element_data[0]=right2;
		    element_data[1]=S1+S2+temp[1];//长度，起始点
		    element_data[2]=V;//速度限制V
			recorddata.push_back(element_data);
		}else{
			//右段信息，压栈
		    datasaved[0]=left2;
		    datasaved[1]=mid2;
		    datasaved[2]=right2;
		    datasaved[3]=h1;
		    datasaved[4]=leftder2;
		    datasaved[5]=fm2;
		    datasaved[6]=rightder2;
		    datasaved[7]=S2;
		    stack_buf.push_back(datasaved);
			//左段信息，压栈
		    datasaved[0]=left1;
		    datasaved[1]=mid1;
		    datasaved[2]=right1;
		    datasaved[3]=h1;
		    datasaved[4]=leftder1;
		    datasaved[5]=fm1;
		    datasaved[6]=rightder1;
		    datasaved[7]=S1;
		    stack_buf.push_back(datasaved);
		}
	}
    return (len+1);

}

//求在u处的一阶导矢和二阶导矢
void  NurbsSmoothPath::ComputeCurveDerivs(double u,int p,int length,double* m_knot_vector,double *m_weight,Vector *m_control_point, double CurveDeri[2][3]){
	double x1,y1,z1;
	for(int i=0;i<length;i++){
		x1=m_control_point[i][0]*m_weight[i];
		y1=m_control_point[i][1]*m_weight[i];
		z1=m_control_point[i][2]*m_weight[i];
		WPi[i].set_value(x1,y1,z1);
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
void NurbsSmoothPath::GetNurbsPoint(double u,int p,int length,double* knot_vector,Vector *control_point,double *weight,Vector &Cu,double& W){

		int j = FindSpan(u,length,p,knot_vector);//参数u所在节点下标

		double b_basic_fun[4];//B样条基函数
		NurbsBasisFun(j,u,p,knot_vector,b_basic_fun);
		Cu = (control_point[j-3])*b_basic_fun[0] + (control_point[j-2])*b_basic_fun[1]
				+ (control_point[j-1])*b_basic_fun[2] + (control_point[j])*b_basic_fun[3];
		W = weight[j-3]*b_basic_fun[0] + (weight[j-2])*b_basic_fun[1]+ (weight[j-1])*b_basic_fun[2] + (weight[j])*b_basic_fun[3];
}

//二分法确定参数u所在节点区间的下标i
int NurbsSmoothPath::FindSpan(double u,int n,int p,double* knot_vector){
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
	low = p;}else{
		low=1;
	}
	high = n+ 1;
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
void NurbsSmoothPath::NurbsBasisFun(int i,double u,int p,double* knot_vector,double* b_spline_basic_fun){

	b_spline_basic_fun[0] = 1.0;

	double left[p],right[p],saved,temp;
	int r;
	for(int j=1;j<=p;j++){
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
void NurbsSmoothPath::DersOfNurbsByRecur(double u,int p,int length,Vector *control_point, double *U, double CurveDeri[2][3]){

	//Vector *Q;//由p+1的控制点变成p个控制点
	double x1,y1,z1;
	for (int i=0;i<length-1;i++){
			x1=(control_point[i+1][0]-control_point[i][0])*p/(U[i+p+1]-U[i+1]);
			y1=(control_point[i+1][1]-control_point[i][1])*p/(U[i+p+1]-U[i+1]);
			z1=(control_point[i+1][2]-control_point[i][2])*p/(U[i+p+1]-U[i+1]);
			Q[i].set_value(x1,y1,z1);
	}

	double nurbs_basic_der[p];//B样条基函数 m_p+1,求一阶导减去１
	double UU[length+p-1];  //2*p-1=5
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
			QQ[i].set_value(x1,y1,z1);
	}
	double nurbs_basic_der1[k_p-1];//B样条基函数
	double UUU[length+p-3];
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
void NurbsSmoothPath::WDersOfNurbsByRecur(double u,int p,int length,double *W, double *U, double CurveDeri[2]){

	double Qw[length-1];//由p+1的控制点变成p个控制点
	for (int i=0;i<length-1;i++){
			Qw[i]=p*(W[i+1]-W[i])/(U[i+p+1]-U[i+1]);
	}

	double nurbs_basic_der[p];//B样条基函数 m_p+1,求一阶导减去１
	double UU[length+p-1];  //2*p-1=5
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

	double QQw[length-2];//由p个的控制点变成k_p=p-1个控制点
	for (int i=0;i<length-2;i++){
			QQw[i]=k_p*(Qw[i+1]-Qw[i])/(UU[i+k_p+1]-UU[i+1]);
	}
	double nurbs_basic_der1[k_p-1];//B样条基函数
	double UUU[length+p-3];
	for(int i=0;i<length+p-3;i++){
		UUU[i]=UU[i+1];
	}

	k_p=k_p-1;
	j = FindSpan(u,length-2,k_p,UUU);//参数u所在节点下标
	NurbsBasisFun(j,u,k_p,UUU,nurbs_basic_der1);
	//二阶导数
	CurveDeri[1]=(QQw[j-1])*nurbs_basic_der1[0] + (QQw[j])*nurbs_basic_der1[1];
}
