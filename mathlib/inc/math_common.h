/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file math_common.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含公共变量结构体等的声明
 *
 */
#ifndef MATH_COMMON_H_
#define MATH_COMMON_H_

#include "math_set.h"
#include "vector.h"

#define MATH_LIB_VERSION "V2.2.170703_alpha" //math算法库版本号

namespace mathlib {
/**
 * @brief 体与线之间的关系
 */
enum SpatialRelation {
	OUTSIDE_ZONE = 0,
	INSIDE_ZONE = 1,
	INTERSECT_ZONE
};
/**
 * @brief 曲线的id
 */
enum CurveId {
	LINE_ID,			//直线
	ARC_ID,				//圆弧
	HELIX_ID,			//螺旋
	SPIRAL_ID,			//螺线
	CONICAL_HELIX_ID,	//圆锥螺旋线
	B_SPLINE_ID,			//B样条  LKN,20170121
	BEZIER_ID,			//Bezier Curve
	NURBS_ID        //NURBS
};
/**
 * @brief 点相对与面的位置关系
 */
enum SpatialType {
	IN_FORWARD_SIDE,	//点在面的正向
	IN_BACKWARD_SIDE,	//点在面的背向
	ON_SURFACE			//点在面上
};
//两条曲线有无穷多个交点
extern const int kInfinitePoints;
//double类型的最大正值
extern const double kMaxPositiveDbl;
//double类型的最大负值
extern const double kMinNegativeDbl;
//表示double类型的空集
extern const mathlib::Set<double> kNullDblSet;
//表示实数全集
extern const mathlib::Set<double> kCompleteDblSet;
//三角函数余弦值的取值范围
extern const mathlib::Set<double> kCosSet;
//表示零向量
extern const Vector kZeroVector;
//绝对值小于此值则标志double类型的数据为0.0
extern const double kZeroDouble;
extern const double kMachineZero;
//常数PI
extern const double PI;
extern const double ONE_AND_HALF_PI;
extern const double TWO_PI;
extern const double HALF_PI;
extern const double FOUR_PI;
//常数1/3
extern const double kOneThird;
//常数1/6
extern const double kOneSixth;
//常数3^0.5
extern const double kSqrtThree;
//重写计算反余弦函数，对余弦绝对值超出1.0的当作绝对值为1.0计算
extern inline double my_acos(double cos_theta);
//从一个数组中得到指定个数的数据，复制到指针中
extern inline void copy_data(int num, double*& dest, double src[]);
//计算一个实数的立方根
extern inline double cubrt(double data);
//将数组按照从小到大的顺序排序
extern inline void mergesort(int a[], int n);
//删除指针指向内存
template <typename T>
extern inline void delete_pointer(T*& p);
/**
 * @brief 重写计算反余弦函数，对余弦绝对值超出1.0的当作绝对值为1.0计算
 * @param double cos_theta：余弦值
 * @return 角度值
 */
inline double my_acos(double cos_theta) {
	//由于double计算精度的影响，可能得到的余弦值的绝对值会超出1.0，将超出1.0的视为绝对值为1.0
	if(cos_theta > 1.0) {
		return 0.0;
	}
	else if(cos_theta < -1.0) {
		return PI;
	}
	return acos(cos_theta);
}
/**
 * @brief 从一个数组中得到指定个数的数据，复制到指针中
 * @param int num：复制数据的个数
 * @param double* dest：拷贝的目标指针位置
 * @param double src[]：拷贝的源数据
 * @return 无
 */
inline void copy_data(int num, double*& dest, double src[]) {
	if(num > 0) {
		dest =  new double[num];
		for(int i=0; i< num; i++) {
			(dest)[i] = src[i];
		}
	}
	else {
		dest = NULL;
	}
}
/**
 * @brief 计算一个实数的立方根
 * @param double data：求立方根的数
 * @return 给定数的立方根
 */
inline double cubrt(double data) {
	if(data > 0.0) {
		return pow(data, kOneThird);
	}
	else {
		return -(pow(-data, kOneThird));
	}
}
inline void merge(double a[], double tmparray[], int lpos, int rpos, int rightend)
{
    int i, leftend, numelements, tmppos;

    leftend = rpos - 1;
    tmppos = lpos;
    numelements = rightend - lpos + 1;

    while (lpos <= leftend && rpos <= rightend) {
        if (a[lpos] <= a[rpos]) {
        	tmparray[tmppos++] = a[lpos++];
        }
        else {
        	tmparray[tmppos++] = a[rpos++];
        }
    }

    while (lpos <= leftend) {
    	tmparray[tmppos++] = a[lpos++];
    }

    while (rpos <= rightend) {
    	tmparray[tmppos++] = a[rpos++];
    }

    for (i = 0; i < numelements; i++, rightend--) {
    	a[rightend] = tmparray[rightend];
    }
}
inline void msort(double a[], double tmparray[], int left, int right)
{
    int center;

    if (left < right){
        center = (left + right) / 2;
        msort(a, tmparray, left, center);
        msort(a, tmparray, center + 1, right);
        merge(a, tmparray, left, center + 1, right);
    }
}
/**
 * @brief 将数组按照从小到达的顺序排序
 * @param int a[]：指定数组
 * @param int n：数组的长度
 * @return 无
 */
inline void mergesort(double a[], int n)
{
	double *tmparray = new double[n];

    if (tmparray != NULL){
        msort(a, tmparray, 0, n - 1);
        delete tmparray;
    }
}
/**
 * @brief 删除指针指向内存
 * @param void* p：需要删除的指针
 * @return 无
 */
template <typename T>
inline void delete_pointer(T*& p) {
	if(p != NULL) {
		delete p;
		p = NULL;
	}
}
}
#endif /* MATH_COMMON_H_ */
