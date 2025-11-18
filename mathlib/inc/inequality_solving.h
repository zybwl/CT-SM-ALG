/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file inequality_solving.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含解不等式类的声明
 *
 */
#ifndef INEQUALITY_SOLVING_H_
#define INEQUALITY_SOLVING_H_

#include "math_set.h"

namespace mathlib {
/**
 * @brief 不等式方程求解
 */
class InequalitySolving {
public:
	/**
	 * @brief 解一元一次方程不等式，a * x + b >= 0
	 * @param double a：一元一次方程一次项参数
	 * @param double b：一元一次方程常数项参数
	 * @return 不等式解集
	 */
	static Set<double> SolveLinear(double a, double b);
	/**
	 * @brief 解一元二次方程不等式，a * x^2 + b * x + c >= 0
	 * @param double a：一元一次方程二次项参数
	 * @param double b：一元一次方程一次项参数
	 * @param double c：一元一次方程常数项参数
	 * @return 不等式解集
	 */
	static Set<double> SolveQuadratic(double a, double b, double c);
	/**
	 * @brief 解一元三次方程不等式，a * x^3 + b * x^2 + c * x + d >=0
	 * @param double a：一元一次方程三次次项参数
	 * @param double b：一元一次方程二次项参数
	 * @param double c：一元一次方程一次项参数
	 * @param double d：一元一次方程常数项参数
	 * @return 不等式解集
	 */
	static Set<double> SolveCubic(double a, double b, double c, double d);
	/**
	 * @brief 解一元四次方程不等式，a * x^4 + b * x^3 + c * x^2 + d * x + e >= 0
	 * @param double a：一元一次方程四次项参数
	 * @param double b：一元一次方程三次项参数
	 * @param double c：一元一次方程二数项参数
	 * @param double d：一元一次方程一数项参数
	 * @param double e：一元一次方程常数项参数
	 * @return 不等式解集
	 */
	static Set<double> SolveQuartic(double a, double b, double c, double d, double e);
};
}

#endif /* INEQUALITY_SOLVING_H_ */
