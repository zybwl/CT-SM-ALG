/**
 * Copyright(C) 2012 A&E. All Rights Reserved.
 * Information in this file is the intellectual property of A&E, and may
 * contains trade secrets that must be stored and viewed confidentially.
 *
 * @area.h
 * @author 曹华
 * @date 2013-4-23
 * @brief 带属性的区域类的定义，并由此派生出工作区域类，禁止区域类。
 */

#ifndef AREA_H_
#define AREA_H_

#include "vector.h"
#include "data_definition.h"

class Zone;
class Path;
using namespace mathlib;

//列举临时/固定属性
enum Tempst {TEMPORARY = 1, STATIONARY};
//区域内/外
enum Insidest {INSIDE = 1, OUTSIDE};
//激活/抑制
enum Activest {ACTIVE = 1, DEACTIVE};
//区域类别
enum Area_type {WORKTYPE = 1, BLOCKEDTYPE, SIGNALTYPE, SHAREDTYPE};

class Area{
public:
	//给出区域，形状，名称及各属性，构造Area区域类
	Area(Zone *z, const string &name, const Tempst temp_state = TEMPORARY, const Insidest inside_state = INSIDE, const Activest active_state = ACTIVE):
		m_zone(z), m_name(name), m_shape(z->GetShape()), m_temp_state(temp_state), m_inside_state(inside_state), m_active_state(active_state) {}
	virtual ~ Area();
	//获取区域指针
	Zone *GetZone() const { return m_zone; }
	//获取区域名称
	string GetName() const { return m_name; }
	//获取区域形状
	Shapes GetShape() const { return m_shape; }
	//获取区域类别
	virtual Area_type GetType() const = 0;
	//获取区域临时/固定属性
	Tempst GetTempst() const { return m_temp_state; }
	//获取区域内或外
	Insidest GetInsidest() const { return m_inside_state; }
	//获取区域激活/非激活状态
	Activest GetActivest() const { return m_active_state; }
	//激活区域
	inline void Active() { m_active_state = ACTIVE; }
	//抑制区域
	bool Deactive();
	//判断当前点是否在区域内
	bool IsInArea(const Vector &pos) const;
	//判断当前路径是否与区域相交
//	bool IsIntersect(Path *path) const { return m_zone->IsIntersect(path); }

private:
	//区域类指针，可以为圆柱类，可以为球类，可以为长方体类
	Zone *m_zone;
	//区域名称
	string m_name;
	//区域形状
	Shapes m_shape;
	//区域临时或固定状态
	Tempst m_temp_state;
	//区域内或外的状态
	Insidest m_inside_state;
	//区域激活或抑制的状态
	Activest m_active_state;
};

//定义了工作区域类
class WorkArea: public Area {
public:
	//构造函数
	WorkArea(Zone *z, const string &name, const Tempst temp_state = TEMPORARY, const Insidest inside_state = INSIDE, const Activest active_state = ACTIVE):
		Area(z, name, temp_state, inside_state, active_state) {}
	//析构函数
	~ WorkArea() {}
	//重写返回区域类型函数
	Area_type GetType() const {return WORKTYPE; }
};
//定义了禁止区域类
class BlockedArea: public Area {
public:
	//构造函数
	BlockedArea(Zone *z, const string &name, const Tempst temp_state = TEMPORARY, const Insidest inside_state = INSIDE, const Activest active_state = ACTIVE):
		Area(z, name, temp_state, inside_state, active_state) {}
	//析构函数
	~ BlockedArea() {}
	//重写返回区域类型函数
	Area_type GetType() const {return BLOCKEDTYPE; }
};

#endif /* AREA_H_ */
