/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file set.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含集合类的声明
 *
 */
#ifndef SET_H_
#define SET_H_

#include <stddef.h>
#include <assert.h>
#include <iostream>
#include <limits>
#include <math.h>

using namespace std;

namespace mathlib {
/**
 * @brief 集合类中增加子集时边界的类型
 */
enum BoundaryType {
	LEFT_BOUNDARY,
	RIGHT_BOUNDARY
};
/**
 * @brief 集合的子区间
 */
template <typename T>
struct SubMathSet {
	inline SubMathSet(T t_min, T t_max) {
		min = t_min;
		max = t_max;
		next = NULL;
	};

	T min;
	T max;

	SubMathSet<T>* next;	//下一个子区间指针
};
//double类型的最大正值
extern const double kMaxPositiveDbl;
//double类型的最大负值
extern const double kMinNegativeDbl;
/**
 * @集合类
 */
template <typename T>
class Set {
public:
	/**
	 * @brief 集合类构造函数
	 * @param 无
	 * @return 无
	 */
	inline Set();
	/**
	 * @brief 集合类构造函数
	 * @param T min：区间的左边界
	 * @param T max：区间的右边界
	 * @return 无
	 */
	inline Set(T min, T max);
	/**
	 * @brief 给定区间的左边界或者右边界，构造集合
	 * @param bool is_left_limit：给定区间的边界是左边界还是右边界
	 * @param T limit：边界值
	 * @return 两个集合的交集
	 */
	inline Set(int boundary_type, T limit);
	/**
	 * @brief 复制构造函数
	 * @param const Set<T>& set：源集合
	 * @return 无
	 */
	inline Set(const Set<T>& set);
	/**
	 * @brief 用已知节点构造集合
	 * @param const T nodes[]：已知节点
	 * @return 无
	 */
	inline Set(const T nodes[], int node_num);
	/**
	 * @brief 集合类析构函数
	 * @param T min：区间的左边界
	 * @param T max：区间的右边界
	 * @return 无
	 */
	inline ~Set();
	/**
	 * @brief 给定子区间的边界值，增加一个子区间
	 * @param T min：区间的左边界
	 * @param T max：区间的右边界
	 * @return 无
	 */
	inline void add(T min, T max);
	/**
	 * @brief 给定区间的左边界或者右边界，将区间增加到集合中
	 * @param int boundary_type：边界类型，0表示左边界，1表示右边界
	 * @param T limit：边界值
	 * @return 两个集合的交集
	 */
	inline void add(int boundary_type, T limit);
	/**
	 * @brief 集合拷贝
	 * @param const Set<T>& set：源集合
	 * @return 拷贝后的集合
	 */
	inline Set<T>& operator =(const Set<T>& set);
	/**
	 * @brief 判断两个集合是否相等
	 * @param const Set<T>& set：比较的集合
	 * @return 两个集合是否相等
	 */
	inline bool operator ==(const Set<T>& set) const;
	/**
	 * @brief 判断两个集合在一定的误差范围内是否相等
	 * @param const Set<T>& set：比较的集合
	 * @param double deviation：允许误差
	 * @return 两个集合是否相等
	 */
	inline bool equal(const Set<T>& set, T deviation = 0) const;
	/**
	 * @brief 判断两个几何是否不相等
	 * @param const Set<T>& set：比较的集合
	 * @return 两个集合是否相等
	 */
	inline bool operator !=(const Set<T>& set) const;
	/**
	 * @brief 两个集合求交集
	 * @param const Set<T>& set：求交集的集合
	 * @return 两个集合的交集
	 */
	inline Set<T> operator &(const Set<T>& set) const;
	/**
	 * @brief 两个集合求交集，交集存储在本地
	 * @param const Set<T>& set：求并集的集合
	 * @return 两个集合的并集
	 */
	inline Set<T>& operator &=(const Set<T>& set);
	/**
	 * @brief 两个集合求并集
	 * @param const Set<T>& set：求并集的集合
	 * @return 两个集合的并集
	 */
	inline Set<T> operator |(const Set<T>& set) const;
	/**
	 * @brief 两个集合求并集
	 * @param const Set<T>& set：求并集的集合
	 * @return 两个集合的并集
	 */
	inline Set<T>& operator |=(const Set<T>& set);
	/**
	 * @brief 集合求补集
	 * @param 无
	 * @return 集合的补集
	 */
	inline Set<T> operator ~() const;
	/**
	 * @brief 求集合在指定的集合中的补集
	 * @param const Set<T>& set：指定的集合
	 * @return 集合的补集
	 */
	inline Set<T> get_complement(const Set<T>& set);
	/**
	 * @brief 将集合平移
	 * @param T data：集合平移的量
	 * @return 集合是否为空集
	 */
	inline Set<T>& operator +=(T data);
	/**
	 * @brief 集合缩放
	 * @param double ratio：集合缩放率
	 * @return 缩放后的集合
	 */
	inline Set<T>& operator /= (T ratio);
	/**
	 * @brief 将集合取反
	 * @param 无
	 * @return 集合是否为空集
	 */
	inline Set<T> operator -();
	/**
	 * @brief 将集合中每个子集扩展指定的范围，范围可为正或负。为正表示集合空间扩展，为负表示集合空间收缩
	 * @param 扩展范围
	 * @return 扩展后的集合
	 */
	inline Set<T> enlarge(T extent);
	/**
	 * @brief 判断子集关系，属于
	 * @param const Set<T>& set：指定集合
	 * @return 集合是否属于指定集合
	 */
	inline bool contained_by(const Set<T>& set);
	/**
	 * @brief 判断子集关系，包含
	 * @param const Set<T>& set：指定集合
	 * @return 集合是否包含指定集合
	 */
	inline bool contain(const Set<T>& set);
	/**
	 * @brief 获取子区间的节点数
	 * @param 无
	 * @return 子区间的节点个数
	 */
	inline int get_node_num();
	/**
	 * @brief 获取子区间的节点
	 * @param T nodes[]：子区间的节点
	 * @return 子区间的节点
	 */
	inline void get_nodes(T nodes[]);
	/**
	 * @brief 判断集合是否为空集
	 * @param 无
	 * @return 集合是否为空集
	 */
	inline bool is_empty();
	/**
	 * @brief 清空集合中的数据
	 * @param 无
	 * @return 集合是否为空集
	 */
	inline void clear();
	/**
	 * @brief 打印当前集合
	 * @param const Set<T>& set：求并集的集合
	 * @return 两个集合的并集
	 */
	inline void print() const;
private:
	SubMathSet<T>* m_head;
};

#include "math_set_inl.h"
}
#endif /* SET_H_ */
