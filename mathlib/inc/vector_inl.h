/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file vector.h
 * @author 陈晓颖
 * @date 2012-1-4
 * @brief 本源文件包含向量与向量之间的操作算法内联函数的实现
 *
 */
 
//构造函数，将指定数组的指针赋值给m_data
inline Vector::Vector(double data[3]) {
	m_data[0] = data[0];
	m_data[1] = data[1];
	m_data[2] = data[2];
}
//构造函数，用指定的三个double值赋值给m_data
inline Vector::Vector(double x, double y, double z) {
	m_data[0] = x;
	m_data[1] = y;
	m_data[2] = z;
}
//用已知向量的数据构造向量
inline Vector::Vector(const Vector& vector) {
	m_data[0] = vector.m_data[0];
	m_data[1] = vector.m_data[1];
	m_data[2] = vector.m_data[2];
}
//对向量赋值
inline void Vector::set_value(double x, double y, double z) {
	m_data[0] = x;
	m_data[1] = y;
	m_data[2] = z;
}
//用数组对向量赋值
inline void Vector::set_value(double data[3]) {
	m_data[0] = data[0];
	m_data[1] = data[1];
	m_data[2] = data[2];
}
//将向量取反
inline void Vector::negate() {
	m_data[0] = -m_data[0];
	m_data[1] = -m_data[1];
	m_data[2] = -m_data[2];
}
//将一个向量的data数值复制到m_data中
inline Vector& Vector::operator =(const Vector& vector) {
	m_data[0] = vector.m_data[0];
	m_data[1] = vector.m_data[1];
	m_data[2] = vector.m_data[2];
	return *this;
}
//判断两个向量是否相等
inline bool Vector::operator ==(const Vector& vector) const{
	if(fabs(vector.m_data[0] - m_data[0]) > kZeroDouble) {
		return false;
	}
	if(fabs(vector.m_data[1] - m_data[1]) > kZeroDouble) {
		return false;
	}
	if(fabs(vector.m_data[2] - m_data[2]) > kZeroDouble) {
		return false;
	}
	return true;
}
//判断两个向量是否不相等
inline bool Vector::operator !=(const Vector& vector) const{
	if(fabs(vector.m_data[0] - m_data[0]) > kZeroDouble) {
		return true;
	}
	if(fabs(vector.m_data[1] - m_data[1]) > kZeroDouble) {
		return true;
	}
	if(fabs(vector.m_data[2] - m_data[2]) > kZeroDouble) {
		return true;
	}
	return false;
}
//取Vector数据中某一个元素
inline double& Vector::operator [](int index) {
	return m_data[index];
}
//向量加另外一个向量，不改变向量原来的值
inline Vector Vector::operator +(const Vector& vector) const {
	return Vector(m_data[0]+vector.m_data[0], m_data[1]+vector.m_data[1], m_data[2]+vector.m_data[2]);
}
//计算两个向量的和，结果放在第一个向量中
inline Vector& Vector::operator +=(const Vector& vector) {
	m_data[0] += vector.m_data[0];
	m_data[1] += vector.m_data[1];
	m_data[2] += vector.m_data[2];
	return *this;
}
//两个向量相减，返回向量的差
inline Vector Vector::operator -(const Vector& vector) const {
	return Vector(m_data[0]-vector.m_data[0], m_data[1]-vector.m_data[1], m_data[2]-vector.m_data[2]);
}
//计算两个向量的差，结果放在第一个向量中
inline Vector& Vector::operator -=(const Vector& vector) {
	m_data[0] -= vector.m_data[0];
	m_data[1] -= vector.m_data[1];
	m_data[2] -= vector.m_data[2];
	return *this;
}
//计算两个向量的乘积
inline double Vector::operator *(const Vector& vector) const {
	return (m_data[0]*vector.m_data[0] + m_data[1]*vector.m_data[1] + m_data[2]*vector.m_data[2]);
}
//计算两个向量的叉积
inline Vector Vector::cross(const Vector& vector) const {
	//叉积公式：u x v = { u2v3-v2u3 , u3v1-v3u1 , u1v2-u2v1 }
	return Vector(m_data[1]*vector.m_data[2] - vector.m_data[1]*m_data[2],
			m_data[2]*vector.m_data[0] - vector.m_data[2]*m_data[0],
			m_data[0]*vector.m_data[1] - vector.m_data[0]*m_data[1]);
}
//向量元素取反
inline Vector Vector::operator -() const {
	return Vector(-m_data[0], -m_data[1], -m_data[2]);
}
//向量按照指定值进行放大，不改变原来的向量值
inline Vector Vector::operator *(double ratio) const {
	return Vector(m_data[0] * ratio, m_data[1] * ratio, m_data[2] * ratio);
}
//向量按照指定值进行放大，并将放大后的值替换原来的值
inline Vector& Vector::operator *=(double ratio) {
	m_data[0] *= ratio;
	m_data[1] *= ratio;
	m_data[2] *= ratio;
	return *this;
}
//向量按照指定值进行缩小，不改变原来的向量值
inline Vector Vector::operator /(double ratio) const {
	ratio = 1.0 / ratio;
	return Vector(m_data[0] * ratio, m_data[1] * ratio, m_data[2] * ratio);
}
//向量按照指定值进行缩小，并将缩小后的值替换原来的值
inline Vector& Vector::operator /=(double ratio) {
	ratio = 1.0 / ratio;
	m_data[0] *= ratio;
	m_data[1] *= ratio;
	m_data[2] *= ratio;
	return *this;
}
//得到向量的模
inline double Vector::norm() const {
	return sqrt(m_data[0]*m_data[0] + m_data[1]*m_data[1] + m_data[2]*m_data[2]);
}
//得到与另外一个向量的差的模
inline double Vector::norm(const Vector& vector) const {
	return sqrt(pow(vector.m_data[0] - m_data[0], 2) + pow(vector.m_data[1] - m_data[1], 2) + pow(vector.m_data[2] - m_data[2], 2));
}
//将向量单位化
inline Vector Vector::normalize() {
	double norm = this->norm();
	if(norm > kZeroDouble) {
		*this /= norm;
	}
	return *this;
}
//判断向量是否为零向量
inline bool Vector::is_zero() const {
	if(fabs(m_data[0]) > kZeroDouble) {
		return false;
	}
	if(fabs(m_data[1]) > kZeroDouble) {
		return false;
	}
	if(fabs(m_data[2]) > kZeroDouble) {
		return false;
	}
	return true;
}
//给定一个界限值，当指定两个向量每个元素之间的差小于此值时，认为两个向量相等
inline bool Vector::equal(const Vector& vector, double eps) const {
    return (fabs(m_data[0] - vector.m_data[0]) <= eps) &&
    		(fabs(m_data[1] - vector.m_data[1]) <= eps) &&
    		(fabs(m_data[2] - vector.m_data[2]) <= eps);
}
//判断两个向量是否大小相等，方向相反
inline bool Vector::is_opposite(const Vector& vector) const {
	if((fabs(vector.m_data[0] + m_data[0]) < kZeroDouble) &&
			(fabs(vector.m_data[1] + m_data[1]) < kZeroDouble) &&
			(fabs(vector.m_data[2] + m_data[2]) < kZeroDouble)) {
		return true;
	}
	return false;
}
//判断两个向量是否平行
inline bool Vector::is_parallel(const Vector& vector) const {
	if((fabs(vector.m_data[0] * m_data[1] - vector.m_data[1] * m_data[0]) < kZeroDouble)
	&& (fabs(vector.m_data[0] * m_data[2] - vector.m_data[2] * m_data[0]) < kZeroDouble)
	&& (fabs(vector.m_data[1] * m_data[2] - vector.m_data[2] * m_data[1]) < kZeroDouble)) {
		return true;
	}
	return false;
}
//将向量的值赋值给指定数组
inline void Vector::output(double data[3]) const {
	data[0] = m_data[0];
	data[1] = m_data[1];
	data[2] = m_data[2];
}
//打印Vector的信息
inline void Vector::print() const {
	printf("向量信息：%f,%f,%f，模：%f\n", m_data[0], m_data[1], m_data[2], norm());
}
