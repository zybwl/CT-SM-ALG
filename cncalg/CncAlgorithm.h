#ifndef CNCALGORITHM_H
#define CNCALGORITHM_H
#include <QObject>
#include <QString>
#include <QDebug>
#include "interpolation.h"
#include "Path.h"
#include "Trajectory.h"
#include <iostream>
#include <fstream>

class CncAlgorithm : public QObject
{
    Q_OBJECT
public:
    CncAlgorithm(QObject *parent = 0x0);
    ~CncAlgorithm(){}
protected:
    void  CovertList2Matirx(QList<ctrlPoint> &cpts,MatrixXd &CptsOut);
    void  CovertList2Vector(QList<double> &kv,VectorXd &kvOut);
    //把所有的点归一化处理，化为一维 x + 1e3*y + 1e6 * z，最后进行排序，最小偏差小于1e-3mm
    void  SortAllPts(QList<CurveSortInfo> &pts_sort_list);
    //对所有的线进行分组，分割成不同图元，输出的是线段的标号，如果标号需要反序，则标号为负数
    void  GroupAllCurveIndex(QList<CurveSortInfo> &pts_sort_list, QList<QList<int>> &last_cell_index);
    // 把所有的线的信息进行汇总
    void  GroupAllCurveInfo(QList<QList<int>> &serveral_group_num, QList<QList<CurveInfo>> &all_curve_info);
public:
    void  makeNC();
    static bool Cmp(CurveSortInfo p1, CurveSortInfo p2);
    void  makeOneCurveNC(QList<CurveInfo> &one_curve_info, QTextStream &stream, bool is_knife_lift = false);
public:
    QList<CurveInfo> pathParamCells;
};

#endif
