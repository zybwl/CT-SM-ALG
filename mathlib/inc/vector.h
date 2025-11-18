/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file vector.h
 * @author 陈晓颖
 * @date 2013-1-4
 * @brief 本源文件包含向量与向量之间的操作算法函数声明
 *
 */

#ifndef VECTOR_H_
#define VECTOR_H_

//#include "global_include.h"
#include <math.h>
#include <stdio.h>

namespace mathlib {
//表示double类型绝对值最小的数
extern const double kZeroDouble;

/**
 * @brief 向量计算类
 */
class Vector {
public:
	/**
	 * @brief 无参构造函数
	 * @param 无
	 * @return 无
	 */
	inline Vector() {};
	/**
	 * @brief 构造函数，将给定的数组指针赋值给m_data
	 * @param double data[3]：用来构造Vector的数组指针
	 * @return 无
	 */
	inline Vector(double data[3]);
	/**
	 * @brief 构造函数，用指定的三个double值赋值给m_data
	 * @param double x：第一个元素值
	 * @param double y：第二个元素值
	 * @param double z：第三个元素值
	 * @return 无
	 */
	inline Vector(double x, double y, double z);
	/**
	 * @brief 用已知向量的数据构造向量
	 * @param Vector& vector：指定向量
	 * @return 无
	 */
	inline Vector(const Vector& vector);
	/**
	 * @brief 对向量赋值
	 * @param double x：向量第一个元素的值
	 * @param double y：向量第二个元素的值
	 * @param double z：向量第三个元素的值
	 * @return 无
	 */
	inline void set_value(double x, double y, double z);
	/**
	 * @brief 用数组对向量赋值
	 * @param double data[3]：指定数组
	 * @return 无
	 */
	inline void set_value(double data[3]);
	/**
	 * @brief 将向量取反
	 * @param double data[3]：指定数组
	 * @return 无
	 */
	inline void negate();
	/**
	 * @brief 获取向量第一个元素
	 * @param 无
	 * @return 向量第一个元素
	 */
	double x() const {return m_data[0];}
	/**
	 * @brief 获取向量第二个元素
	 * @param 无
	 * @return 向量第二个元素
	 */
	double y() const {return m_data[1];}
	/**
	 * @brief 获取向量第三个元素
	 * @param 无
	 * @return 向量第三个元素
	 */
	double z() const {return m_data[2];}
	/**
	 * @brief 将一个向量的data数值复制到m_data中
	 * @param Vector& vector：指定向量
	 * @return 赋值后的vector
	 */
	inline Vector& operator =(const Vector& vector);
	/**
	 * @brief 判断两个向量是否相等
	 * @param Vector& vector：指定向量
	 * @return true：两个向量相等；false：两个向量不相等
	 */
	inline bool operator ==(const Vector& vector) const;
	/**
	 * @brief 判断两个向量是否不相等
	 * @param Vector& vector：指定向量
	 * @return true：两个向量不相等；false：两个向量相等
	 */
	inline bool operator !=(const Vector& vector) const;
	/**
	 * @brief 取Vector数据中某一个元素
	 * @param uint32_t index：指定的元素下标
	 * @return 指定下标的元素值
	 */
	inline double& operator [](int index);
	/**
	 * @brief 两个向量相加，返回向量的和
	 * @param Vector& vector：所要加的向量
	 * @return 两个向量的和
	 */
	inline Vector operator +(const Vector& vector) const;
	/**
	 * @brief 计算两个向量的和，结果放在本实例中
	 * @param Vector& vector：所要加的向量
	 * @return 加上给定向量之后的向量值
	 */
	inline Vector& operator +=(const Vector& vector);
	/**
	 * @brief 两个向量相加，返回向量的差，不改变原来向量的值
	 * @param Vector& vector：所要减的向量
	 * @return 两个向量的差
	 */
	inline Vector operator -(const Vector& vector) const;
	/**
	 * @brief 计算两个向量的差，改变原来向量的值
	 * @param Vector& vector：所要减的向量
	 * @return 减去给定向量之后的向量值
	 */
	inline Vector& operator -=(const Vector& vector);
	/**
	 * @brief 计算两个向量的乘积
	 * @param Vector& vector：所要乘的向量
	 * @return 两个向量的乘积
	 */
	inline double operator *(const Vector& vector) const;
	/**
	 * @brief 计算两个向量的叉积
	 * @param Vector& vector：所要叉乘的向量
	 * @return 两个向量的叉积
	 */
	inline Vector cross(const Vector& vector) const;
	/**
	 * @brief 得到向量的相反值，不改变原来向量的值
	 * @param const Vector& vector：指定向量
	 * @return 向量的相反值
	 */
	inline Vector operator -() const;
	/**
	 * @brief 向量按照指定值进行放大，不改变原来的向量值
	 * @param double ratio：指定的放大值
	 * @return 放大后的向量值
	 */
	inline Vector operator *(double ratio) const;
	/**
	 * @brief 向量放大一个指定值，并将缩放后的值替换原来的值
	 * @param double ratio：指定的放大值
	 * @return 放大后的向量值
	 */
	inline Vector& operator *=(double ratio);
	/**
	 * @brief 向量按照指定值进行缩小，不改变原来的向量值
	 * @param double ratio：指定的缩小值
	 * @return 缩小后的向量值
	 */
	inline Vector operator /(double ratio) const;
	/**
	 * @brief 向量缩小一个指定值，并将缩放后的值替换原来的值
	 * @param double ratio：指定的缩小值
	 * @return 缩小后的向量值
	 */
	inline Vector& operator /=(double ratio);
	/**
	 * @brief 得到向量的模
	 * @param 无
	 * @return 向量的模
	 */
	inline double norm() const;
	/**
	 * @brief 得到与另外一个向量的差的模
	 * @param Vector& vector：指定另外一个向量
	 * @return 与另外一个向量的差的模
	 */
	inline double norm(const Vector& vector) const;
	/**
	 * @brief 将已知向量化为一个单位向量
	 * @param 无
	 * @return 单位化后的向量
	 */
	inline Vector normalize();
	/**
	 * @brief 判断向量是否为零向量
	 * @param 无
	 * @return true：向量为零向量；false：向量不为零向量
	 */
	inline bool is_zero() const;
	/**
	 * @brief 给定一个界限值，当指定两个向量每个元素之间的差小于此值时，认为两个向量相等
	 * @param const Vector& vector：作为比较的向量
	 * @return true：两个向量相等；false：两个向量不相等
	 */
	inline bool equal(const Vector& vector, double eps) const;
	/**
	 * @brief 判断两个向量是否大小相等，方向相反
	 * @param const Vector& a：第一个向量
	 * @param const Vector& b：第二个向量
	 * @return true：两个向量相等；false：两个向量不相等
	 */
	inline bool is_opposite(const Vector& vector) const;
	/**
	 * @brief 判断两个向量是否平行
	 * @param const Vector& vector：判断是否平行的向量
	 * @return true：两个向量相等；false：两个向量不相等
	 */
	inline bool is_parallel(const Vector& vector) const;
	/**
	 * @brief 将向量中的数据输出给指定的数组
	 * @param double data[3]：输出到的数组
	 * @return 无
	 */
	inline void output(double data[3]) const;
	/**
	 * @brief 打印Vector的信息
	 * @param 无
	 * @return 无
	 */
	inline void print() const;
private:
	double m_data[3];
};
#include "vector_inl.h"
}
#endif /* VECTOR_H_ */
