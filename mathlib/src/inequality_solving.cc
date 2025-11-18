/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file inequality_solving.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含解不等式类的实现
 *
 */
#include "math_common.h"
#include "inequality_solving.h"
#include "equation_solving.h"

namespace mathlib {
//解一元一次方程不等式，a * x + b >= 0
Set<double> InequalitySolving::SolveLinear(double a, double b) {
	if(a > kZeroDouble) {		//a大于零，交集取正向部分
		return Set<double>(RIGHT_BOUNDARY, - b / a);
	}
	else if(a < -kZeroDouble) {	//a小于零，交集取负向部分
		return Set<double>(LEFT_BOUNDARY, - b / a);
	}
	else if(b >= 0.0) {			//a等于零，如果b大于零，则交集为任意值
		return kCompleteDblSet;
	}
	else {						//a等于零，如果b小于零，则交集为空集
		return kNullDblSet;
	}
}
//解一元二次方程不等式，a * x^2 + b * x + c >= 0
Set<double> InequalitySolving::SolveQuadratic(double a, double b, double c) {
	if(a > kZeroDouble) {
		double delta = b * b - 4 * a * c;
		if(delta > 0.0) {
			double p1 = - b / (2.0 * a);
			double p2 = sqrt(delta) / (2.0 * a);
			Set<double> set(kMinNegativeDbl, p1 - p2);
			set.add(p1 + p2, kMaxPositiveDbl);
			return set;
		}
		//delta小于零，不等式恒成立
		return kCompleteDblSet;
	}
	else if(a < -kZeroDouble) {
		double delta = b * b - 4 * a * c;
		if(delta > 0.0) {
			double p1 = - b / (2.0 * a);
			double p2 = sqrt(delta) / (2.0 * a);
			return Set<double>(p1 + p2, p1 - p2);
		}
		//delta小于零，解为空集
		return kNullDblSet;
	}
	else {
		//不等式退化为一元一次不等式
		return SolveLinear(b, c);
	}
}
//解一元三次方程不等式，a * x^3 + b * x^2 + c * x + d >=0
Set<double> InequalitySolving::SolveCubic(double a, double b, double c, double d) {
	//如果a为零，则简化为一元二次不等式
	if(fabs(a) < kZeroDouble) {
		return SolveQuadratic(b, c, d);
	}
	//如果是一元三次不等式，求解一元三次方程
	double result[3];
	int num = EquationSolving::SolveCubic(a, b, c, d, result);

	//将一元三次方程按照升序排列
	mergesort(result, num);

	//根据三次项的正负返回不等式解集
	if(a > 0.0) {
		//取使一元三次多项式大于零的区间
		Set<double> set;
		//如果得到两个或两个以上的解，则最小的两个解构成的区间一定满足三次多项式大于零
		if(num > 1) {
			set.add(result[0], result[1]);
		}
		//最大的一个根到正无穷大的区间也一定满足三次多项式大于零
		if(num > 0) {
			set.add(RIGHT_BOUNDARY, result[num-1]);
		}

		return set;
	}
	else {
		//取使一元三次多项式大于零的区间
		Set<double> set;
		//最大的一个根到正无穷大的区间也一定满足三次多项式大于零
		if(num > 0) {
			set.add(LEFT_BOUNDARY, result[0]);
		}
		//如果得到两个或两个以上的解，则最小的两个解构成的区间一定满足三次多项式大于零
		if(num == 3) {
			set.add(result[1], result[2]);
		}

		return set;
	}
}
//解一元四次方程不等式，a * x^4 + b * x^3 + c * x^2 + d * x + e >= 0
Set<double> InequalitySolving::SolveQuartic(double a, double b, double c, double d, double e) {
	//如果a等于零，解一元三次方程不等式
	if(fabs(a) < kZeroDouble) {
		return SolveCubic(b, c, d, e);
	}

	//如果是一元四次不等式，求解一元四次不等式
	double result[4];
	int num = EquationSolving::SolveQuartic(a, b, c, d, e, result, true);

	//将一元三次方程按照升序排列
	mergesort(result, num);

	//根据四次项的正负返回不等式的解集
	if(a > 0.0) {
		//如果方程无解，则在实数R上不等式恒大于零，解集为全集
		if(num == 0) {
			return kCompleteDblSet;
		}
		//如果方程有解，则从负无穷到最小根一定大于零
		Set<double> set(LEFT_BOUNDARY, result[0]);
		//对于方程的其他根，按照子区间的顺序添加到解集中，每隔一个子区间为一个解集空间
		if(num > 2) {
			set.add(result[1], result[2]);
		}
		//剩下最后一个解，最后一个解到正无穷大区间上不等式一定大于零
		set.add(RIGHT_BOUNDARY, result[num-1]);
		return set;
	}
	else {
		//如果方程无解，则在实数R上不等式恒小于零，解集为空集
		if(num == 0) {
			return kNullDblSet;
		}
		//如果方程有解，则从第一个解到第二个解区间上不等式大于零。一元四次方程如果有解，
		//加上重根，则一定至少有两个解
		Set<double> set(result[0], result[1]);
		//如果一元四次方程有两个以上的根，则加上重根，一定有四个解
		if(num > 2) {
			set.add(result[2], result[3]);
		}
		return set;
	}
}
}
