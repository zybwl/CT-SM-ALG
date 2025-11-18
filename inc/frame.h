/*
 * frame.h
 *
 *  Created on: Apr 25, 2013
 *      Author: root
 */

#ifndef FRAME_H_
#define FRAME_H_

class Pos;
#include "vector.h"
using namespace mathlib;

//齐次矩阵类
class Frame {
public:
	Frame() :m_Xx(1), m_Xy(0), m_Xz(0), m_Yx(0), m_Yy(1), m_Yz(0), m_Zx(0),
				m_Zy(0), m_Zz(1), m_Tx(0), m_Ty(0), m_Tz(0) {} //默认齐次方程，对角线1全部为1
	inline Frame(double Xx, double Xy, double Xz, double Yx, double Yy,
			double Yz, double Zx, double Zy, double Zz, double Tx, double Ty,
			double Tz);
	inline Frame(const Frame& arg); //复制构造
	inline void Init();
	inline void assign(const Frame& arg);//赋值
	friend Frame operator*(const Frame& lhs,const Frame& rhs);//齐次矩阵相乘
	friend Pos operator*(const Frame& frame, const Pos& pos);//齐次矩阵和齐次坐标相乘
	friend Vector operator*(const Frame& frame, const Vector& pos);//齐次矩阵和齐次坐标相乘
	inline Vector MultiVector(const Vector& vec);//齐次矩阵和齐次向量相乘
	//齐次矩阵求逆
	void Output();

	//旋转
	inline static Frame RotFrame(double a,double b,double c,double i,double j,double k,double angle); //旋转中心，旋转矢量，旋转角度的齐次矩阵
	inline static Frame RotYZFrame(double angle);//绕X轴旋转angle角的齐次矩阵
	inline static Frame RotZXFrame(double angle);//绕Y轴旋转angle角的齐次矩阵
	inline static Frame RotXYFrame(double angle);//绕Z轴旋转angle角的齐次矩阵
	//平移
	inline static Frame MovFrame(double x0,double y0,double z0); //将坐标系原点平移到另一个点的齐次矩阵
	inline static Frame MovXFrame(double dist);//沿X平移dist距离的齐次矩阵
	inline static Frame MovYFrame(double dist);//沿Y平移dist距离的齐次矩阵
	inline static Frame MovZFrame(double dist);//沿Z平移dist距离的齐次矩阵
	//缩放
	inline static Frame ScaleFrame(double x0,double y0,double z0,double x_ratio,double y_ratio,double z_ratio);//坐标相对点进行缩放，缩放比率可以不同的齐次矩阵
	inline static Frame ScaleXFrame(double ratio);//相对原点沿X缩放ratio比率的齐次矩阵
	inline static Frame ScaleYFrame(double ratio);//相对原点沿Y缩放ratio比率的齐次矩阵
	inline static Frame ScaleZFrame(double ratio);//相对原点沿Z缩放ratio比率的齐次矩阵
	//镜像
	inline static Frame MirrorFrame(bool x_rot,bool y_rot,bool z_rot,double x0,double y0,double z0);//对x=x0|y=y0|z=z0轴进行镜像的齐次矩阵，bool表示是否有该轴镜像
	inline static Frame MirrorXFrame(double axis);//相对X=axis的平面进行镜像的齐次矩阵
	inline static Frame MirrorYFrame(double axis);//相对Y=axis的平面进行镜像的齐次矩阵
	inline static Frame MirrorZFrame(double axis);//相对Z=axis的平面进行镜像的齐次矩阵

	inline static Frame EulerFrame(double angle_z,double angle_y,double angle_x);//得到欧拉变换齐次矩阵
	inline static Frame RpyFrame(double angle_x,double angle_y,double angle_z);//得到RPY变换齐次矩阵

	inline Frame Inverse() const;

public:
	double m_Xx;
	double m_Xy;
	double m_Xz;
	double m_Yx;
	double m_Yy;
	double m_Yz;
	double m_Zx;
	double m_Zy;
	double m_Zz;
	double m_Tx;
	double m_Ty;
	double m_Tz;
};

inline Frame::Frame(double Xx, double Xy, double Xz, double Yx, double Yy,
		double Yz, double Zx, double Zy, double Zz, double Tx, double Ty,
		double Tz){
	m_Xx = Xx;
	m_Xy = Xy;
	m_Xz = Xz;
	m_Yx = Yx;
	m_Yy = Yy;
	m_Yz = Yz;
	m_Zx = Zx;
	m_Zy = Zy;
	m_Zz = Zz;
	m_Tx = Tx;
	m_Ty = Ty;
	m_Tz = Tz;
}
inline Frame::Frame(const Frame& arg){
	m_Xx = arg.m_Xx;
	m_Xy = arg.m_Xy;
	m_Xz = arg.m_Xz;
	m_Yx = arg.m_Yx;
	m_Yy = arg.m_Yy;
	m_Yz = arg.m_Yz;
	m_Zx = arg.m_Zx;
	m_Zy = arg.m_Zy;
	m_Zz = arg.m_Zz;
	m_Tx = arg.m_Tx;
	m_Ty = arg.m_Ty;
	m_Tz = arg.m_Tz;
}
inline void Frame::Init(){
	m_Xx = 1;
	m_Xy = 0;
	m_Xz = 0;
	m_Yx = 0;
	m_Yy = 1;
	m_Yz = 0;
	m_Zx = 0;
	m_Zy = 0;
	m_Zz = 1;
	m_Tx = 0;
	m_Ty = 0;
	m_Tz = 0;
}

inline void Frame::assign(const Frame& arg) {
	m_Xx = arg.m_Xx;
	m_Xy = arg.m_Xy;
	m_Xz = arg.m_Xz;
	m_Yx = arg.m_Yx;
	m_Yy = arg.m_Yy;
	m_Yz = arg.m_Yz;
	m_Zx = arg.m_Zx;
	m_Zy = arg.m_Zy;
	m_Zz = arg.m_Zz;
	m_Tx = arg.m_Tx;
	m_Ty = arg.m_Ty;
	m_Tz = arg.m_Tz;
}


inline Frame Frame::RotFrame(double a,double b,double c,double i,double j,double k,double angle){
	double p;
	double u,v,w;
	p = sqrt(i*i+j*j+k*k);
	u = i/p;
	v = j/p;
	w = k/p;
	Frame rot_fram(
		u*u+(v*v+w*w)*cos(angle),u*v*(1-cos(angle))+w*sin(angle),u*w*(1-cos(angle))-v*sin(angle),
		u*v*(1-cos(angle))-w*sin(angle),v*v+(u*u+w*w)*cos(angle),v*w*(1-cos(angle))+u*sin(angle),
		u*w*(1-cos(angle))+v*sin(angle),v*w*(1-cos(angle))-u*sin(angle),w*w+(u*u+v*v)*cos(angle),
		(a*(v*v+w*w)-u*(b*v+c*w))*(1-cos(angle))+(b*w-c*v)*sin(angle),
		(b*(u*u+w*w)-v*(a*u+c*w))*(1-cos(angle))+(c*u-a*w)*sin(angle),
		(c*(u*u+v*v)-w*(a*u+b*v))*(1-cos(angle))+(a*v-b*u)*sin(angle)
	);
	return rot_fram;
}

inline Frame Frame::RotYZFrame(double angle){
	return Frame(1,0,0,0,cos(angle),sin(angle),0,-sin(angle),cos(angle),0,0,0);
}
inline Frame Frame::RotZXFrame(double angle){
	return Frame(cos(angle),0,-sin(angle),0,1,0,sin(angle),0,cos(angle),0,0,0);
}
inline Frame Frame::RotXYFrame(double angle){
	return Frame(cos(angle),sin(angle),0,-sin(angle),cos(angle),0,0,0,1,0,0,0);
}
//平移
inline Frame Frame::MovFrame(double x0,double y0,double z0){
	return Frame(1,0,0,0,1,0,0,0,1,x0,y0,z0);
}
inline Frame Frame::MovXFrame(double dist){
	return Frame(1,0,0,0,1,0,0,0,1,dist,0,0);
}
inline Frame Frame::MovYFrame(double dist){
	return Frame(1,0,0,0,1,0,0,0,1,0,dist,0);
}
inline Frame Frame::MovZFrame(double dist){
	return Frame(1,0,0,0,1,0,0,0,1,0,0,dist);
}
//缩放
inline Frame Frame::ScaleFrame(double x0,double y0,double z0,double x_ratio,double y_ratio,double z_ratio){
	return Frame(x_ratio,0,0,0,y_ratio,0,0,0,z_ratio,x0*(1-x_ratio),y0*(1-y_ratio),z0*(1-z_ratio));
}
inline Frame Frame::ScaleXFrame(double ratio){
	return Frame(ratio,0,0,0,1,0,0,0,1,0,0,0);
}
inline Frame Frame::ScaleYFrame(double ratio){
	return Frame(1,0,0,0,ratio,0,0,0,1,0,0,0);
}
inline Frame Frame::ScaleZFrame(double ratio){
	return Frame(1,0,0,0,1,0,0,0,ratio,0,0,0);
}
//镜像
inline Frame Frame::MirrorFrame(bool x_rot,bool y_rot,bool z_rot,double x0,double y0,double z0){
	double Xx,Yy,Zz,Tx,Ty,Tz;
	Xx = (x_rot == true)?-1:1;
	Yy = (y_rot == true)?-1:1;
	Zz = (z_rot == true)?-1:1;
	Tx = (x_rot == true)?(2*x0):0;
	Ty = (y_rot == true)?(2*y0):0;
	Tz = (z_rot == true)?(2*z0):0;
	return Frame(Xx,0,0,0,Yy,0,0,0,Zz,Tx,Ty,Tz);
}
inline Frame Frame::MirrorXFrame(double axis){
	return Frame(-1,0,0,0,1,0,0,0,1,2*axis,0,0);
}
inline Frame Frame::MirrorYFrame(double axis){
	return Frame(1,0,0,0,-1,0,0,0,1,0,2*axis,0);
}
inline Frame Frame::MirrorZFrame(double axis){
	return Frame(1,0,0,0,1,0,0,0,-1,0,0,2*axis);
}

inline Frame Frame::EulerFrame(double angle_z,double angle_y,double angle_x){
	return Frame::RotXYFrame(angle_z)*Frame::RotZXFrame(angle_y)*Frame::RotYZFrame(angle_x);
}
inline Frame Frame::RpyFrame(double angle_x,double angle_y,double angle_z){
	return Frame::RotYZFrame(angle_x)*Frame::RotZXFrame(angle_y)*Frame::RotXYFrame(angle_z);
}
/*
 * @brief 求矩阵的逆矩阵
 * @param 无
 * @return 矩阵的逆矩阵
 */
inline Frame Frame::Inverse() const {
	double Xx, Xy, Xz, Yx, Yy, Yz, Zx, Zy, Zz, Tx, Ty, Tz;
	/***************************************算法说明***************************************
	 * 1.将本矩阵F分块，左上方3*3矩阵为M，右边3*1矩阵为N，根据分块矩阵求逆的公式，有：
	 * F^-1 = [M^-1, -M^-1 * N;
	 * 		   0.0, 0.0, 0.0, 1.0]
	 * 2.将矩阵M再分块，左上方2*2矩阵为A，右边2*1矩阵为B，左下方1*2矩阵为C，右下方1*1矩阵为D，则有：
	 * M^-1 = [A^-1 + A^-1 * B * (D - C * A^-1 * B)^-1 * C * A^-1, 	-A * B^-1 * (D - C * A^-1 * B)^-1;
	 * 		   -(D - C * A^-1 * B)^-1 * C * A^-1,				 	(D - C * A^-1 * B)^-1]
	 *
	 ***************************************算法说明***************************************/
	double p1 = m_Xx * m_Yy - m_Xy * m_Yx;	//p1为矩阵左上方2*2矩阵的行列式
	if(fabs(p1) > ZERO) {	//行列式不等于零表示矩阵可逆
		//A的逆矩阵，为2*2矩阵，用二维数组表示
		double inv_A[2][2];
		inv_A[0][0] = m_Yy / p1;
		inv_A[0][1] = - m_Yx / p1;
		inv_A[1][0] = - m_Xy / p1;
		inv_A[1][1] = m_Xx / p1;

		//A的逆矩阵和B的乘积，为2*1矩阵
		double inv_A_B[2];
		inv_A_B[0] = m_Zx * inv_A[0][0] + m_Zy * inv_A[0][1];
		inv_A_B[1] = m_Zx * inv_A[1][0] + m_Zy * inv_A[1][1];

		//C矩阵和A的逆矩阵，为1*2矩阵
		double C_inv_A[2];
		C_inv_A[0] = m_Xz * inv_A[0][0] + m_Yz * inv_A[1][0];
		C_inv_A[1] = m_Xz * inv_A[0][1] + m_Yz * inv_A[1][1];

		//C * A-1 * B，为1*1矩阵
		double C_inv_A_B = m_Zx * C_inv_A[0] + m_Zy * C_inv_A[1];

		//从下面开始求M的逆矩阵
		//D - C * A^-1 * B的值，为M矩阵的逆矩阵的第(3,3)个元素，也是F逆矩阵的第(3,3)个元素，即Zz
		Zz = 1.0 / (m_Zz - C_inv_A_B);
		if(fabs(Zz) < ZERO) {
			//报错，矩阵不可逆
			return *this;
		}
		Xx = inv_A[0][0] + inv_A_B[0] * C_inv_A[0] * Zz;
		Yx = inv_A[0][1] + inv_A_B[0] * C_inv_A[1] * Zz;
		Xy = inv_A[1][0] + inv_A_B[1] * C_inv_A[0] * Zz;
		Yy = inv_A[1][1] + inv_A_B[1] * C_inv_A[1] * Zz;

		Xz = - C_inv_A[0] * Zz;
		Yz = - C_inv_A[1] * Zz;

		Zx = - inv_A_B[0] * Zz;
		Zy = - inv_A_B[1] * Zz;

		//求F矩阵的逆矩阵的右边3*1矩阵，即-M^-1 * N
		Tx = -(Xx * m_Tx + Yx * m_Ty + Zx * m_Tz);
		Ty = -(Xy * m_Tx + Yy * m_Ty + Zy * m_Tz);
		Tz = -(Xz * m_Tx + Yz * m_Ty + Zz * m_Tz);

		return Frame(Xx, Xy, Xz, Yx, Yy, Yz, Zx, Zy, Zz, Tx, Ty, Tz);
	}
	else {
		//报错，矩阵不可逆
		return *this;
	}
}


inline Vector Frame::MultiVector(const Vector& vec){
	return Vector(
		m_Xx * vec.x() + m_Yx * vec.y() + m_Zx * vec.z(),
		m_Xy * vec.x() + m_Yy * vec.y() + m_Zy * vec.z(),
		m_Xz * vec.x() + m_Yz * vec.y() + m_Zz * vec.z()
	);
}

#endif /* FRAME_H_ */
