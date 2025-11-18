/**Copyright(C) 2012-2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file:	b_spline_smooth_path.cc
 * @author: LiKangNing
 * @date: 	2017-1-14
 * @brief: 	将小线段拟合成B样条*/

#include "b_spline_smooth_path.h"
#include "line_path.h"
#include <iostream>
using namespace std;
using namespace Eigen;
using namespace mathlib;
typedef SparseMatrix<double,RowMajor> SpMat;//稀疏矩阵


//构造函数
BSplineSmoothPath::BSplineSmoothPath(int channel_index,NurbsSmoothPath* nurbs_smooth_path,TransitionProcess* transition_process,
		NCCSMChannelConfig* channel_config,ProtectionZoneLimit* protection_zone_limit){

	m_channel_index = channel_index;
	m_nurbs_smooth_path=nurbs_smooth_path;
	m_transition_process = transition_process;
	m_channel_config = channel_config;
	m_protection_zone_limit = protection_zone_limit;
	m_data_buffer = NULL;
	m_discrete_curvature = NULL;
}

//析构函数
BSplineSmoothPath::~BSplineSmoothPath(){

	if(m_knot_vector != NULL){
		delete[] m_knot_vector;
		m_knot_vector = NULL;
	}

	if(m_segment_parameter != NULL){
		delete[] m_segment_parameter;
		m_segment_parameter = NULL;
	}

	if(m_control_point != NULL){
		delete[] m_control_point;
		m_control_point = NULL;
	}

	if(m_segment_point != NULL){
		delete[] m_segment_point;
		m_segment_point = NULL;
	}

	if(m_data_buffer != NULL){
		delete m_data_buffer;
		m_data_buffer = NULL;
	}

	if(m_discrete_curvature != NULL){
		delete m_discrete_curvature;
		m_discrete_curvature = NULL;
	}

	if(m_data != NULL){
		delete m_data;
		m_data = NULL;
	}
}

//初始化模块参数
void BSplineSmoothPath::Init(){

	//初始化模块参数
	m_p = 0;
	m_n = 0;
	m_knot_vector_number = 0;
	m_knot_vector = new double[MAX_KNOT_VECTOR_NUMBER];
	if(m_knot_vector == NULL){
		cout<<"B样条平滑路径模块申请内存失败!"<<endl;
	}
	m_control_point = new Vector[MAX_CONTROL_POINT_NUMBER];
	if(m_control_point == NULL){
		cout<<"B样条平滑路径模块申请内存失败!"<<endl;
	}

	m_segment_point = new Vector[BSPLINE_SMOOTH_BUF_SIZE+1];
	if(m_segment_point == NULL){
		cout<<"B样条平滑路径模块申请内存失败!"<<endl;
	}
	m_segment_point_number = 0;
	m_construction_type = true;
	m_segment_parameter = new double[BSPLINE_SMOOTH_BUF_SIZE+1];
	if(m_segment_parameter == NULL){
		cout<<"B样条平滑路径模块申请内存失败!"<<endl;
	}

	m_data = new CompileData(m_channel_index);
	if(m_data == NULL){
		cout<<"B样条平滑路径模块申请内存失败!"<<endl;
	}
	m_max_discrete_curvature = 0;
	m_max_usr_target_speed = 0;

	//初始化缓冲区
	if (m_data_buffer == NULL) {
		m_data_buffer = new CircularBuffer<CompileData>(BSPLINE_SMOOTH_BUF_SIZE);
		if(m_data_buffer == NULL){
			cout<<"B样条平滑路径模块缓冲区初始化失败!"<<endl;
		}
	}
	if(m_discrete_curvature == NULL){
		m_discrete_curvature = new CircularBuffer<double>(DISCRETE_CURVATURE_BUF_SIZE);
		if(m_data_buffer == NULL){
			cout<<"B样条平滑路径模块缓冲区初始化失败!"<<endl;
		}
	}
}

//重新设定模块参数
void BSplineSmoothPath::Reset(){

	m_p = 0;
	m_n = 0;
	m_knot_vector_number = 0;

	m_segment_point_number = 0;
	m_construction_type = true;

	m_data_buffer->ClearBuf();
	m_discrete_curvature->ClearBuf();

	m_data->Reset();
	m_max_discrete_curvature = 0;
	m_max_usr_target_speed = 0;

	m_nurbs_smooth_path->Reset();
	m_transition_process->Reset();
}

//B样条拟合处理对外接口，将数据放入拟合缓冲区中，并调用B样条拟合处理程序进行处理
int BSplineSmoothPath::Process(CompileData* data){

	int res = ERROR_NONE;

	//将G01路径放入缓冲区
	if(data->interpolation_type == G01 && data->interpolation_flag == true&& data->m_is_nurbs == true){
		//printf("nurbs开始操作：%d\n",data->m_is_nurbs);
		res = m_nurbs_smooth_path->Process(data);
	}
	else if(data->interpolation_type == G01 && data->interpolation_flag == true
		&& data->feed_info.feed_unit == 0 && data->feed_info.speed_ctrl_mode == 0
		&& data->tool_compensation_info.r_compensation_type == G40
		&& data->axis_data_mode.polar_flag == 0
		&& SmoothPathAxis(data)
		&& m_channel_config->machining_mode == 0){
		int res_buffer = m_data_buffer->WriteData(data,1);
		res = BSplineSmoothPathHandle();

//		if(data->over_flag){//如果程序结束，则发送缓冲区中的全部内容
//			BSplineSmoothPathHandle();
//		}
	}
	else{
		int len = m_data_buffer->BufLen();
		if(len != 0){
			res = CreateSmoothPath(len);//发送目前缓冲区数据
		}
		res = m_transition_process->Process(data);//向下一个模块传递本条数据
	}

	return res;
}

//B样条平滑插补处理程序
int BSplineSmoothPath::BSplineSmoothPathHandle() {

	int res = ERROR_NONE;

	int len = m_data_buffer->BufLen();
	CompileData* data;
	data = m_data_buffer->ReadDataPtr(len-1);//最后一点i
	if(len == 1){
		m_max_usr_target_speed = data->feed_info.usr_target_feed_speed;
	}

	//程序结束，发送缓冲区内所有数据
	if(data->over_flag){
		res = CreateSmoothPath(len);
		return res;
	}

	//单条线段长度限制
	double line_length = data->path->GetLength();
	if(line_length > m_channel_config->smooth_path_max_length){
		if(len != 1){//发送本条线段之前的线段
			res = CreateSmoothPath(len-1);
		}
		res = CreateSmoothPath(1);//发送本条线段
		return res;
	}

	if(len >= 2){

		//用户目标速度限制
		//如果用户在此行和上一行指定的加工速度不同，说明该条程序段和之前的不应属于同一个分类
		CompileData* data1;
		data1 = m_data_buffer->ReadDataPtr(len-2);//i-1点
		if(data->feed_info.usr_target_feed_speed != data1->feed_info.usr_target_feed_speed){
			res = CreateSmoothPath(len-1);
			//zhangrui  CNCC-674  2017.7.14 更改分段点后的进给速度，否则下次不会初始化,注意位置在CreateSmoothPath(len-1)后面，防止后面的进给速度对前面的修改。
			m_max_usr_target_speed = data->feed_info.usr_target_feed_speed;
			//zhangrui  CNCC-674  2017.7.14
			return res;
		}

		//长度比例限制
		double line_length1 = data1->path->GetLength();
		double length_ratio = line_length/line_length1;
		if(length_ratio > LENGTH_RATIO || length_ratio < 1/LENGTH_RATIO){
			res = CreateSmoothPath(len-1);
			return res;
		}

		//夹角限制
		Vector start_vector = data1->path->get_end_point() - data1->path->get_start_point();
		Vector end_vector = data->path->get_end_point() - data->path->get_start_point();
		double line_angle = my_acos(start_vector*end_vector/(start_vector.norm()*end_vector.norm()));
		if(line_angle > MAX_LINE_ANGLE && line_angle < (PI-MAX_LINE_ANGLE)){
			res = CreateSmoothPath(len-1);
			return res;
		}

		if(len >= 3){
//			//凹凸性限制
//			CompileData* data2 = m_data_buffer->ReadDataPtr(len-3);//i-2点
//			Vector old_vector = data2->path->get_end_point() - data2->path->get_start_point();
//			Vector old_normal_vector = old_vector.cross(start_vector).normalize();
//			Vector new_normal_vector = start_vector.cross(end_vector).normalize();
//			if(old_normal_vector != new_normal_vector){
//				CreateSmoothPath(len-1);
//				return;
//			}
		}

		//计算最后一点的离散曲率
		Vector direct_vector = start_vector + end_vector;
		double area = ComputeTriangleArea(data->path->get_end_point(),data->path->get_start_point(),data1->path->get_start_point());
		double discrete_curvature = 4*area/(start_vector.norm()*end_vector.norm()*direct_vector.norm());
		//将离散曲率放入滤波器中
		DiscreteCurvatureFilter(&discrete_curvature);
		ComputeMaxDiscreteCurvature(data);
		if(discrete_curvature > m_max_discrete_curvature){
			double limit_feed_speed = sqrt(discrete_curvature*m_channel_config->max_centripetal_acc);
			//如果拟合后最大速度比用户目标速度小的不是很多，可以降低用户目标速度
			if(limit_feed_speed > data->feed_info.usr_target_feed_speed*SMOOTH_LIMIT_RATIO){
				//不设置断点，修改速度
				if(m_max_usr_target_speed > limit_feed_speed){
					m_max_usr_target_speed = limit_feed_speed;
				}
			}
			else{
				res = CreateSmoothPath(len-1);
				return res;
			}
		}
	}

	//如缓冲区已满，强制发送数据
	if(len == BSPLINE_SMOOTH_BUF_SIZE){
		res = CreateSmoothPath(len);
		return res;
	}

	return res;
}

//将缓冲区len及以前的点生成拟合曲线
int BSplineSmoothPath::CreateSmoothPath(int len){

	int res = ERROR_NONE;
	int j;
	//生成直线
	if(len == 1){
		j = m_data_buffer->ReadData(m_data,1);
		res = m_transition_process->Process(m_data);
		if(res != ERROR_NONE){
			return res;
		}
	}
	else if(len == 2){
		j = m_data_buffer->ReadData(m_data,1);
		res = m_transition_process->Process(m_data);
		if(res != ERROR_NONE){
			return res;
		}

		j = m_data_buffer->ReadData(m_data,1);
		res = m_transition_process->Process(m_data);
		if(res != ERROR_NONE){
			return res;
		}
	}
	else{//生成B样条
		res = CreateBSplinePath(len);
		if(res != ERROR_NONE){
			return res;
		}
	}
	return res;
}

//将缓冲区len及以前的点生成B样条曲线
int BSplineSmoothPath::CreateBSplinePath(int len){

	int res = ERROR_NONE;

	//生成待拟合点集
	m_segment_point_number = len + 1;
	int j = m_data_buffer->ReadData(m_data,1);
	m_segment_point[0] = m_data->path->get_start_point();
	m_segment_point[1] = m_data->path->get_end_point();
	if(m_data->path != NULL){
		delete m_data->path;
		m_data->path = NULL;
	}
	for(int i = 2;i < m_segment_point_number;i++){
		j = m_data_buffer->ReadData(m_data,1);
		m_segment_point[i] = m_data->path->get_end_point();
		if(m_data->path != NULL){
			delete m_data->path;
			m_data->path = NULL;
		}
	}
//printf("segment_number=%d\n",m_segment_point_number);
	m_p = 3;
	//校验拟合类型,确定控制点数
	if(m_segment_point_number/INTERPOLARION_RATIO > MAX_CONTROL_POINT_NUMBER){
		m_construction_type = true;
		m_n = MAX_CONTROL_POINT_NUMBER - 1;
	}
	else if(m_segment_point_number < 4*INTERPOLARION_RATIO){
		m_construction_type = false;
		m_n = m_segment_point_number - 1;
	}
	else{
		m_construction_type = true;
		m_n = (int)(m_segment_point_number/INTERPOLARION_RATIO) - 1;
	}

	//求拟合B样条的节点矢量
	ComputeKnotVector();

	//求拟合B样条的控制点
	ComputeControlPoint();

	//TODO:拟合误差检查，若拟合误差较大，则不进行拟合
	//拟合误差理论上应该比机床加工精度相当，机床加工精度目前为0.01mm

//	//安全区域检查
//	//检查条件宽松时，待拟合小线段已经检查过，无须再对B样条进行检查
//	//检查条件严格时，根据B样条的凸包性，用控制点生成的曲线进行检查
//	if(m_channel_config->channel_axis_config[0]->axis_cmd_res < ZERO){
//		Path* control_point_path;
//		for(int i=0; i<m_n-1; i++){
//			control_point_path = new LinePath(m_control_point[i],m_control_point[i+1]);
//
////TODO:安全区域保护
//			delete control_point_path;
//		}
//	}

	//将拟合的B样条信息放入m_data中
	m_data->path = new BSplinePath(m_p,m_n,m_knot_vector,m_control_point);
//	for (int i = 0; i <= m_p + m_n + 1; i ++) {
//		printf("%f,", m_knot_vector[i]);
//	}
//	printf("\n");
	if(m_data->path == NULL){
		cout<<"B样条平滑路径模块申请内存失败!"<<endl;
	}

	//计算曲线总长度，如果曲线总长度无法在限定迭代次数内计算准确，放弃拟合,防止因段长计算不准确出现超速现象。
	double b_length = m_data->path->GetLength();
	if(b_length < ZERO){
		if(m_data->path != NULL){
			delete m_data->path;
			m_data->path = NULL;
		}
		for(int i=0; i<m_segment_point_number-1; i++){
			m_data->path = new LinePath(m_segment_point[i],m_segment_point[i+1]);
			if(m_data->path == NULL){
				cout<<"B样条平滑路径模块申请内存失败!"<<endl;
			}
			res = m_transition_process->Process(m_data);
			if(res != ERROR_NONE){
				return res;
			}
		}
	}
	else{
		m_data->b_spline_mov_data.b_spline_n = m_n;
		for(int i=0; i<m_p+m_n+2; i++){
			m_data->b_spline_mov_data.knot_vector[i] = m_knot_vector[i];
		}
		for(int i=0; i<m_n+1; i++){
			m_data->b_spline_mov_data.control_point[i] = m_control_point[i];
		}
		for(int i=0; i<m_segment_point_number-1; i++){   //张瑞，增加参数向量
			m_data->b_spline_mov_data.para_vector[i] = m_segment_parameter[i+1];
		}
		m_data->b_spline_mov_data.b_start_vector = m_data->path->get_start_tangent();
		m_data->b_spline_mov_data.b_end_vector = m_data->path->get_end_tangent();
		m_data->b_spline_mov_data.segment_number = m_segment_point_number - 1;
		m_data->interpolation_type = G05_1;
		m_data->axis_mov_data.dist = b_length;
		m_data->feed_info.usr_target_feed_speed = m_max_usr_target_speed;//testLKN

		//发送至下一模块缓冲区
		res = m_transition_process->Process(m_data);
		if(res != ERROR_NONE){
			return res;
		}
	}

	return res;
}

//求拟合B样条的节点矢量
void BSplineSmoothPath::ComputeKnotVector(){

	ComputeSegmentParameter();//将待拟合点进行参数化

	if (m_construction_type){//用最小二乘法拟合
		ComputeKnotVectorInLSM();
//		printf("test001\n");
	}
	else{//用插值法
		ComputeKnotVectorInInterpolation();
//		printf("test002\n");
	}
}

//插值法拟合求节点矢量
void BSplineSmoothPath::ComputeKnotVectorInInterpolation(){

	int m = m_p + m_n +1;//节点个数为m+1

	int j;
	double sum = 0;
	for(int i = 0;i < m+1;i++){
		if (i <= m_p){
			m_knot_vector[i] = 0.0;
		}
		else if(i >= m_n+1){
			m_knot_vector[i] = 1.0;
		}
		else{//方法参考算法文档
			sum = 0;
			for(j = i-m_p;j<=i-1;j++){
//				for(j = i-m_p-1;j<=i-1-1;j++){
				sum = sum + m_segment_parameter[j];
			}
			m_knot_vector[i] = sum/m_p;
		}
	}
}

//最小二乘法拟合求节点矢量
void BSplineSmoothPath::ComputeKnotVectorInLSM(){

	int m = m_p + m_n +1;//节点个数为m+1

	int i,j;
	double d,alpha;
	d = m_segment_point_number/(m_n-m_p+1.0);
	for (i = 0;i < m+1;i++){
		if (i <= m_p){
			m_knot_vector[i] = 0.0;
		}
		else if(i >= m_n+1){
			m_knot_vector[i] = 1.0;
		}
		else{//方法参考算法文档
			j = int((i-m_p)*d);
			alpha = (i-m_p)*d - j;
			m_knot_vector[i] = (1-alpha)*m_segment_parameter[j-1] + alpha*m_segment_parameter[j];
		}
	}
}

//将待拟合点进行参数化，采用弦长参数化法
void BSplineSmoothPath::ComputeSegmentParameter(){

	double distance[m_segment_point_number];
	distance[0] = 0;
	for(int i=1;i<m_segment_point_number;i++){
		distance[i] = distance[i-1] + (m_segment_point[i] - m_segment_point[i-1]).norm();
	}
	m_segment_parameter[0] = 0;
	for(int i=1;i<m_segment_point_number;i++){
		m_segment_parameter[i] = distance[i]/distance[m_segment_point_number-1];
	}
}

//求拟合B样条的控制点
void BSplineSmoothPath::ComputeControlPoint(){

	if(m_construction_type == false){
		ComputeControlPointInInterpolation();//插值法
	}
	else{
		ComputeControlPointInLSM();//最小二乘法
	}
}

//插值法求解控制点
void BSplineSmoothPath::ComputeControlPointInInterpolation(){
	//线性方程为NP=Q

	MatrixXd control_point_matrix(m_n+1,3);//元素为double类型的矩阵，P
	SpMat b_basicfun_matrix(m_n+1,m_n+1);//元素为double的稀疏矩阵,N
	b_basicfun_matrix.reserve(VectorXi::Constant(m_n+1,4));

	int j,i,k;
	double b_spline_basic_fun[m_p+1];
	for(j=0;j <= m_n;j++){
		control_point_matrix.row(j) << m_segment_point[j].x(), m_segment_point[j].y(), m_segment_point[j].z();//初始化P

		//初始化N
		i = FindSpan(m_segment_parameter[j],m_n,m_p,m_knot_vector);
		BSplineBasisFun(i,m_segment_parameter[j],m_p,m_knot_vector,b_spline_basic_fun);
		for (k = 0;k <= m_p;k++){
			b_basicfun_matrix.insert(j,i-m_p+k) = b_spline_basic_fun[k];//稀疏矩阵，只需插入非零的元素
		}
	}

	//解线性方程组NP=Q
	SparseLU<SpMat> solver;//This class implements the supernodal LU factorization for general matrices
	solver.compute(b_basicfun_matrix);//Compute the symbolic and numeric factorization of the input sparse matrix
	MatrixXd control_point = solver.solve(control_point_matrix);//the solution X of AX = B using the current decomposition of A
	for (j=0;j < m_n+1;j++){
		m_control_point[j].set_value(control_point(j,0),control_point(j,1),control_point(j,2));
	}
}

//最小二乘法求解控制点
void BSplineSmoothPath::ComputeControlPointInLSM(){
	//线性方程为(N'N)P=R

	MatrixXd Rk(m_segment_point_number-2,3);//矩阵Rk
	MatrixXd R(m_n-1,3);//矩阵R
	SpMat b_basicfun_matrix(m_segment_point_number-2,m_n-1);//矩阵N
	b_basicfun_matrix.reserve(VectorXi::Constant(m_segment_point_number-2,4));

	int j,i,k;
	Vector Rkj;
	double b_spline_basic_fun[m_p+1];
	for(j=0;j < m_segment_point_number-2;j++){
		//初始化N
		i = FindSpan(m_segment_parameter[j+1],m_n,m_p,m_knot_vector);
		BSplineBasisFun(i,m_segment_parameter[j+1],m_p,m_knot_vector,b_spline_basic_fun);

		if(m_n == m_p){//n=3的特殊情况
			for (k = 0;k < m_p-1;k++){
				b_basicfun_matrix.insert(j,i-m_p+k) = b_spline_basic_fun[k+1];//稀疏矩阵，只需插入非零的元素
			}
			Rkj = m_segment_point[j+1] - m_segment_point[0]*b_spline_basic_fun[0]
			        - m_segment_point[m_segment_point_number-1]*b_spline_basic_fun[m_p];
		}
		else{
			if(i == m_p){//i==p时，N0p不等于0
				for (k = 0;k < m_p;k++){
					b_basicfun_matrix.insert(j,i-m_p+k) = b_spline_basic_fun[k+1];//稀疏矩阵，只需插入非零的元素
				}
				Rkj = m_segment_point[j+1] - m_segment_point[0]*b_spline_basic_fun[0];
			}
			else if(i == m_n){//i==n时，Nnp不等于0
				for (k = 0;k < m_p;k++){
					b_basicfun_matrix.insert(j,i-m_p+k-1) = b_spline_basic_fun[k];//稀疏矩阵，只需插入非零的元素
				}
				Rkj = m_segment_point[j+1] - m_segment_point[m_segment_point_number-1]*b_spline_basic_fun[m_p];
			}
			else{
				for (k = 0;k <= m_p;k++){
					b_basicfun_matrix.insert(j,i-m_p+k-1) = b_spline_basic_fun[k];//稀疏矩阵，只需插入非零的元素
				}
				Rkj = m_segment_point[j+1];
			}
		}
		Rk.row(j) << Rkj.x(),Rkj.y(),Rkj.z();
	}
	//CoefMat.makeCompressed();//将矩阵转换为压缩模式，只存储N的非零项------------------------------------

	//得到矩阵R
	for(j = 0;j < m_n-1;j++){
		VectorXd col_N = b_basicfun_matrix.col(j);//N的列向量
		R.row(j) = (Rk.transpose()*col_N).transpose();
	}

	//解线性方程组(N'N)P=R
	SparseLU<SpMat> solver;
	solver.compute(b_basicfun_matrix.transpose()*b_basicfun_matrix);//N'N
	MatrixXd control_point = solver.solve(R);//求解得到控制点P
	for (int j=1;j<=m_n-1;j++){
		m_control_point[j].set_value(control_point(j-1,0),control_point(j-1,1),control_point(j-1,2));
	}
	m_control_point[0] = m_segment_point[0];//LSM法的始末两个控制点要经过给定的点
	m_control_point[m_n] = m_segment_point[m_segment_point_number-1];
}

//二分法确定参数u所在节点区间的下标i
int BSplineSmoothPath::FindSpan(double u,int n,int p,double* knot_vector){
	int low,high,mid;

	if(u > 1){//避免因为某种原因u不在取值范围内，引起死循环
		u = 1.0;
	}
	if(u < ZERO){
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

//迭代计算非零B样条基函数的值
void BSplineSmoothPath::BSplineBasisFun(int i,double u,int p,double* knot_vector,double* b_spline_basic_fun){

	b_spline_basic_fun[0] = 1.0;

	double left[p],right[p],saved,temp;
	int r;
	for(int j=1;j<=p;j++){
		left[j] = u - knot_vector[i+1-j];
		right[j] = knot_vector[i+j] - u;
		saved = 0.0;
		for(r = 0;r<j;r++){
			temp = b_spline_basic_fun[r]/(right[r+1]+left[j-r]);
			b_spline_basic_fun[r] = saved + right[r+1]*temp;
			saved = left[j-r]*temp;
		}
		b_spline_basic_fun[j] = saved;
	}
}

//求空间中三点围成的三角形的面积
double BSplineSmoothPath::ComputeTriangleArea(Vector point_a,Vector point_b,Vector point_c){
	//秦九韶公式

	double a = (point_a - point_b).norm();
	double b = (point_b - point_c).norm();
	double c = (point_c - point_a).norm();
	double p = 0.5*(a+b+c);
	double S = sqrt(p*(p-a)*(p-b)*(p-c));

	return S;
}

//离散曲率滤波器
void BSplineSmoothPath::DiscreteCurvatureFilter(double* discrete_curvature){

	int len = m_discrete_curvature->BufLen();
	int res = ERROR_NONE;
	double read_data;

	if(len == 0){//缓冲区为空
		for(int i=0;i<DISCRETE_CURVATURE_BUF_SIZE;i++){
			res = m_discrete_curvature->WriteData(discrete_curvature,1);
		}
	}
	else{
		res = m_discrete_curvature->ReadData(&read_data,1);//去掉缓冲区最前的数据
		res = m_discrete_curvature->WriteData(discrete_curvature,1);//在缓冲区的末尾加上最新的离散曲率
	}

	*discrete_curvature = AverageFilter();//TODO：其他滤波器
}

//均值滤波器
double BSplineSmoothPath::AverageFilter(){

	int filter_window_width = DISCRETE_CURVATURE_BUF_SIZE - 1;//滤波窗口宽度
	double discrete_curvature;
	double sum_discrdte_curvature = 0;

	for(int i=0;i<filter_window_width;i++){
		sum_discrdte_curvature += *(m_discrete_curvature->ReadDataPtr(0));
	}
	discrete_curvature = *(m_discrete_curvature->ReadDataPtr(filter_window_width))*FILTER_WEIGHT
			+ sum_discrdte_curvature/filter_window_width*(1-FILTER_WEIGHT);

	return discrete_curvature;
}

//计算最大曲率
void BSplineSmoothPath::ComputeMaxDiscreteCurvature(CompileData* data){

	//TODO:到底用什么标准确定？还是根据加工速度计算？还是指定一个加工速度？涉及到计算B样条曲率极值，应该在上位机完成，所以应该增加这样的模块
	//应该拟定一个最大的曲率上线，不同比较方法综合

	//用户目标速度限定
	double user_target_feed_speed = data->feed_info.usr_target_feed_speed/60/1000;//单位：m/s
	double cetripetal_acc_limit = m_channel_config->max_centripetal_acc/pow(user_target_feed_speed,2);
//	double chord_error_limit = m_channel_config->arc_rad_err;//TODO:弓高误差限制
	m_max_discrete_curvature = cetripetal_acc_limit;
}

//平滑插补使能的轴限制判断
bool BSplineSmoothPath::SmoothPathAxis(CompileData* data){

	bool res = true;

	if(data->smooth_path_enable == 0){
		res = false;
		return res;
	}

	uint64_t axis_mask = 0x0000000000000001LL;
	axis_mask = ~(axis_mask<<m_channel_config->spindle_index);
	uint64_t mov_mask = data->axis_mov_data.mask & axis_mask;//不考虑主轴 主轴号为32 TODO：此处应该排除掉多主轴的情况
	if( ~data->smooth_path_enable & mov_mask ){
		res = false;
	}

	return res;
}
