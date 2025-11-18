/**
 * Copyright(C) 2012 A&E. All Rights Reserved.
 * Information in this file is the intellectual property of A&E, and may
 * contains trade secrets that must be stored and viewed confidentially.
 *
 * @area_management.h
 * @author 曹华
 * @date 2013-4-23
 * @brief 区域管理类的定义。
 */

#ifndef AREA_MANAGEMENT_H_
#define AREA_MANAGEMENT_H_

#include "area.h"
#include <list>

class Path;

class AreaManage{
public:
	//构造函数
	AreaManage(): m_num(0) {}
	//析构函数
	~ AreaManage() {}
	//利用起始点和长宽高添加长方体区域
	bool AddCuboid(const double length, const double width, const double height, const string &name, const Area_type type, const Tempst temp_state = TEMPORARY, const Insidest inside_state = INSIDE, const Activest active_state = ACTIVE);
	bool AddCuboid(const Vector &start_pos, const double length, const double width, const double height, const string &name, const Area_type type, const Tempst temp_state = TEMPORARY, const Insidest inside_state = INSIDE, const Activest active_state = ACTIVE);
	bool AddCuboid(const Vector &start_pos, const Vector &end_pos, const string &name, const Area_type type, const Tempst temp_state = TEMPORARY, const Insidest inside_state = INSIDE, const Activest active_state = ACTIVE);
	bool AddCuboid(const Frame &ref, const double length, const double width, const double height, const string &name, const Area_type type, const Tempst temp_state = TEMPORARY, const Insidest inside_state = INSIDE, const Activest active_state = ACTIVE);
	bool AddCuboid(const Frame &ref, const Vector &start_pos, const double length, const double width, const double height, const string &name, const Area_type type, const Tempst temp_state = TEMPORARY, const Insidest inside_state = INSIDE, const Activest active_state = ACTIVE);
	bool AddCuboid(const Frame &ref, const Vector &start_pos, const Vector &end_pos, const string &name, const Area_type type, const Tempst temp_state = TEMPORARY, const Insidest inside_state = INSIDE, const Activest active_state = ACTIVE);
	//根据区域的名称删除区域
	bool DeleteArea(const string &name);
	//用于结束程序时删除所有的临时区域。
	void FreeAreas();
	//激活所有区域
	void ActiveAllArea();
	//获取区域个数
	inline int GetAreaNum() const { return m_num; }
	//根据区域名获取指向区域的指针
	Area *GetArea(const string &name);
	//判断当前点是否合法
	bool IsPosValid(const Vector &pos);
	//判断路径是否合法
	bool IsPathValid(Path *path);

private:
	//私有成员函数
	bool HasSameName(const string &name);
	//区域个数
	int m_num;
	//储存所有区域
	list<Area*> m_areas;
};

#endif /* AREA_MANAGEMENT_H_ */
