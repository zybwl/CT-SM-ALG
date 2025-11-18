/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file b_spline_path.cc
 * @author LiKangNing
 * @date 2017-1-13
 * @brief 本头文件包含直线路径类的定义
 *
 */
#include <assert.h>
#include <stddef.h>
#include <iostream>
#include "b_spline_path.h"

namespace mathlib {

//构造函数
BSplinePath::BSplinePath(int p,int n,double* knot_vector,Vector* control_point){

	m_u = 0;
	m_p = p;
	m_n = n;
	m_knot_vector = knot_vector;
	m_control_point = control_point;
	m_b_parameter = new double*[16];//内存申请
	int i;
	for (i = 0;i<16;i++){
		m_b_parameter[i] = new double[n+2];
	}
	ComputeBSplineParameter(m_p, m_n, m_knot_vector, m_b_parameter);
	m_b_parameter_first_derivative = new double*[9];//内存申请
	for (i = 0;i<9;i++){
		m_b_parameter_first_derivative[i] = new double[n+1];
	}
	double knot_vector_first_order[n+p];
	for(i = 0;i<n+p;i++){
		knot_vector_first_order[i] = m_knot_vector[i+1];
	}
	ComputeBSplineParameter(m_p-1, m_n-1, knot_vector_first_order, m_b_parameter_first_derivative);

	m_start_tangent = FirstDerivative(0.0).normalize();
	m_end_tangent = FirstDerivative(1.0).normalize();
}

//析构函数
BSplinePath::~BSplinePath(){

	int i;
	if(m_b_parameter != NULL){
		for(i=0;i<16;i++){
			delete[] m_b_parameter[i];
		}
		delete[] m_b_parameter;
		m_b_parameter = NULL;
	}
	if(m_b_parameter_first_derivative != NULL){
		for(i=0;i<9;i++){
			delete[] m_b_parameter_first_derivative[i];
		}
		delete[] m_b_parameter_first_derivative;
		m_b_parameter_first_derivative = NULL;
	}
}

//复制一个路径实例
BSplinePath* BSplinePath::Clone() const {
	return new BSplinePath(m_p,m_n,m_knot_vector,m_control_point);
}

//将B样条沿一指定的向量平移
BSplinePath* BSplinePath::Translate(const Vector& vector) {

	for(int i = 0;i<=m_n;i++){
		m_control_point[i] += vector;
	}

	return this;
}

//指定平面法向量，将B样条上每个点沿切线垂直的方向平移指定的距离
BSplinePath* BSplinePath::Translate(const Vector& normal, double distance, int& result) {
	//B样条暂不支持此功能

	result = 1;

	return this;
}

//三次B样条曲线上点的位置
Vector BSplinePath::GetPosByParam(double param) const{
	Vector position;//坐标值

	int j = FindSpan(param,m_n,m_p,m_knot_vector);//参数u所在节点下标

	double b_basic_fun[4];//B样条基函数

	b_basic_fun[0] = m_b_parameter[0][j]*pow(param,3) + m_b_parameter[1][j]*pow(param,2) + m_b_parameter[2][j]*param + m_b_parameter[3][j];
	b_basic_fun[1] = m_b_parameter[4][j]*pow(param,3) + m_b_parameter[5][j]*pow(param,2) + m_b_parameter[6][j]*param + m_b_parameter[7][j];
	b_basic_fun[2] = m_b_parameter[8][j]*pow(param,3) + m_b_parameter[9][j]*pow(param,2) + m_b_parameter[10][j]*param + m_b_parameter[11][j];
	b_basic_fun[3] = m_b_parameter[12][j]*pow(param,3) + m_b_parameter[13][j]*pow(param,2) + m_b_parameter[14][j]*param + m_b_parameter[15][j];

	position = (m_control_point[j])*b_basic_fun[0] + (m_control_point[j-1])*b_basic_fun[1]
			+ (m_control_point[j-2])*b_basic_fun[2] + (m_control_point[j-3])*b_basic_fun[3];

	return(position);
}

//二分法确定参数u所在节点区间的下标i
int BSplinePath::FindSpan(double u,int n,int p,double* knot_vector) const{
	int low,high,mid;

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

//得到路径的长度
double BSplinePath::GetLength() {
	//自适应辛普森计算曲线长

	double us = 0;
	double ue = 1;
	double eps = 1.0e-9;//长度计算需要非常准确，否则会导致超速
	int max_recur = 200;//TODO：此数量待斟酌
	m_length = ComputeLengthBySimpson(us,ue,eps,max_recur);

	return m_length;
}

//自适应辛普森计算曲线长
double BSplinePath::ComputeLengthBySimpson(const double&us,const double&ue,double eps,int max_recur){

	double u_mid = (us+ue)/2.0;
	double s_tol = SimpsonIntegration(us,ue);
	double s_left = SimpsonIntegration(us,u_mid);
	double s_right = SimpsonIntegration(u_mid,ue);
	if (max_recur <= 0 || fabs(s_left+s_right-s_tol)/10.0 <= eps){
		if(max_recur == 0){
//			cout<<"max_recur:"<<endl;
//			cout<<max_recur<<endl;
			return 0.0;//超出最大迭代次数
		}
		else{
//			cout<<"max_recur:"<<endl;
//			cout<<max_recur<<endl;
			return (s_left + s_right);
		}
	}
	else{
		eps = eps/2.0;
		return (ComputeLengthBySimpson(us,u_mid,eps,max_recur-1)+ComputeLengthBySimpson(u_mid,ue,eps,max_recur-1));
	}
}

//辛普森积分
double BSplinePath::SimpsonIntegration(const double &us,const double &ue){

	double h = (ue-us)/2.0;
	double u_mid = (ue+us)/2.0;
	double fa = FirstDerivative(us).norm();
	double fb = FirstDerivative(ue).norm();
	double fc = FirstDerivative(u_mid).norm();
	return (h/3.0)*(fa+4.0*fc+fb);
}

//求B样条在u处的一阶导矢
Vector BSplinePath::FirstDerivative(double u) const{

	Vector first_derivative_vector;
	int n = m_n;
	int p = m_p;
	int m = n+p+1;//m+1为节点个数
	double knot_vector_first_order[m-1];//求一阶导时新的节点矢量
	Vector control_point_first_order[n];//求一阶导时新的控制点

	int i;
	for(i = 0;i <= m-2;i++){
		knot_vector_first_order[i] = m_knot_vector[i+1];
	}
	for(i = 0;i <= n-1;i++){
		control_point_first_order[i] = (m_control_point[i+1] - m_control_point[i])*p
				/(m_knot_vector[i+p+1] - m_knot_vector[i+1]);
	}

	int j = FindSpan(u,n-1,p-1,knot_vector_first_order);//参数u所在节点下标

	double b_basic_fun[3];

	b_basic_fun[0] = m_b_parameter_first_derivative[0][j]*pow(u,2) + m_b_parameter_first_derivative[1][j]*u + m_b_parameter_first_derivative[2][j];
	b_basic_fun[1] = m_b_parameter_first_derivative[3][j]*pow(u,2) + m_b_parameter_first_derivative[4][j]*u + m_b_parameter_first_derivative[5][j];
	b_basic_fun[2] = m_b_parameter_first_derivative[6][j]*pow(u,2) + m_b_parameter_first_derivative[7][j]*u + m_b_parameter_first_derivative[8][j];

	first_derivative_vector = (control_point_first_order[j])*b_basic_fun[0] + (control_point_first_order[j-1])*b_basic_fun[1]
					+ (control_point_first_order[j-2])*b_basic_fun[2];

	return(first_derivative_vector);
}

//根据的直线长度计算对应的位置坐标
Vector BSplinePath::GetPosByLength(double length) const {
	//B样条可通过迭代得到这个长度，但求解计算量太大

	Vector pos;
	pos.set_value(0,0,0);
	return pos;
}

//设置起点坐标
bool BSplinePath::SetStartPoint(const Vector& point, bool is_point_on_path) {
	//B样条不支持该功能

	return false;
}

//设置终点坐标
bool BSplinePath::SetEndPoint(const Vector& point, bool is_point_on_path) {
	//B样条不支持该功能

	return false;
}

//计算B样条的可选参数
void BSplinePath::CompletePathInfo(){
	//B样条暂无可选参数

}

//将类的成员变量按照一定顺序存放到数组中。B样条目前不支持此功能
void BSplinePath::GetMemberData(double data[]) const{

}

//获取B样条起点切线方向
const Vector& BSplinePath::get_start_tangent() const{
	return m_start_tangent;
}

//获取B样条终点切线方向
const Vector& BSplinePath::get_end_tangent() const{
	return m_end_tangent;
}

//根据给定坐标计算对应的参数值。B样条目前不支持此功能
double BSplinePath::CalcParamForPos(const Vector& pos){

	return 0;
}

//计算B样条参数
void BSplinePath::ComputeBSplineParameter(int p,int n,double* knot_vector,double** b_parameter){
//为了提高代码执行效率，对B样条基函数的求解过程进行了化简，代码中是推导公式化简结果
	if(p == 3){
		double b_down_1[n+1],b2_down_1[n+1],b2_down_2[n+1],b_down_4[n+1];
		double b2_up_1[n+1],b2_up_2[n+1],b2_up_3[n+1],b2_up_4[n+1],b2_up_5[n+1],b2_up_6[n+1],b2_up_7[n+1],b2_up_8[n+1],b2_up_9[n+1];
		double b3_up_1[n+1],b3_up_2[n+1],b3_up_3[n+1],b3_up_4[n+1],b3_up_5[n+1],b3_up_6[n+1],b3_up_7[n+1],b3_up_8[n+1],b3_up_9[n+1];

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
		double b_down_1[n+1],b_down_3[n+1];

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


}//namespace
