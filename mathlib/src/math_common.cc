/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file math_common.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含公共变量结构体的实现
 *
 */
#include <limits>
#include "math_set.h"
#include "vector.h"

namespace mathlib {
//两条曲线有无穷多个交点
extern const int kInfinitePoints = -1;
//double类型的最大正值
extern const double kMaxPositiveDbl = numeric_limits<double>::max();
//double类型的最大负值
extern const double kMinNegativeDbl =  -numeric_limits<double>::max();
//表示double类型的空集
extern const Set<double> kNullDblSet = Set<double>();
//表示double类型的实数全集
extern const Set<double> kCompleteDblSet = Set<double>(kMinNegativeDbl, kMaxPositiveDbl);
//三角函数余弦值的取值范围
extern const Set<double> kCosSet = Set<double>(-1.0, 1.0);
//表示零向量
extern const Vector kZeroVector(0.0, 0.0, 0.0);
//绝对值小于此值则标志double类型的数据为0.0
extern const double kZeroDouble = 1.0e-11;
extern const double kMachineZero = 1.0e-7;
//圆周率pi
extern const double HALF_PI = 1.5707963267948966192313216916398;
extern const double PI = 3.1415926535897932384626433832795;
extern const double ONE_AND_HALF_PI = 4.7123889803846898576939650749193;
extern const double TWO_PI = 6.283185307179586476925286766559;
extern const double FOUR_PI = 12.566370614359172953850573533118;
//常数1/3
extern const double kOneThird = 1.0 / 3.0;
//常数1/6
extern const double kOneSixth = 1.0 / 6.0;
//常数3^0.5
extern const double kSqrtThree = sqrt(3.0);
}
