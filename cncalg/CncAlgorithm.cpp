#include "CncAlgorithm.h"
#include "igs/ParaseIgs.h"

CncAlgorithm::CncAlgorithm(QObject *parent)
    :QObject(parent)
{

}

void  CncAlgorithm::CovertList2Matirx(QList<ctrlPoint> &cpts,MatrixXd &CptsOut)
{
    CptsOut.resize(4,cpts.count());
    for (int i = 0;i < cpts.count();i++)
    {
        VectorXd col(4);
        col << cpts.at(i).x,cpts.at(i).y,cpts.at(i).z,cpts.at(i).weight;
        CptsOut.col(i) = col;
    }
}

void  CncAlgorithm::CovertList2Vector(QList<double> &kv,VectorXd &kvOut)
{
    for (int i = 0;i < kv.count();i++)
    {
        kvOut[i] = kv[i];
    }
}

//void CncAlgorithm::setSplines(QList<CurveInfo> &splines)
//{

//}

bool CncAlgorithm::Cmp(CurveSortInfo p1, CurveSortInfo p2)
{
    return p1.unique_xyz_value < p2.unique_xyz_value;
}

//把所有的点归一化处理，化为一维 x + 1e3*y + 1e6 * z，最后进行排序，最小偏差1e-3mm
void CncAlgorithm::SortAllPts(QList<CurveSortInfo> &pts_sort_num_array)
{
    int path_num = pathParamCells.count();
    if (path_num <= 0)  return;

    MatrixXd cpts;
    double max_x, max_y, max_z, min_x, min_y, min_z;
    int i,j , cpts_num;
    max_x = -1e15;  min_x = 1e15;
    max_y = -1e15;  min_y = 1e15;
    max_z = -1e15;  min_z = 1e15;
    for (i = 0;i < path_num;i++)
    {
       cpts_num = pathParamCells[i].cpts_num;
       CovertList2Matirx(pathParamCells[i].ctrlpts, cpts);
       //找出所有曲线中最大最小xyz, 只对曲线的起点和终点进行判断
       for (j = 0; j < cpts_num; j=j+cpts_num-1)
       {
           max_x = max_x > cpts(0,j) ? max_x : cpts(0,j);
           min_x = min_x > cpts(0,j) ? cpts(0,j) : min_x;
           max_y = max_y > cpts(1,j) ? max_y : cpts(1,j);
           min_y = min_y > cpts(1,j) ? cpts(1,j) : min_y;
           max_z = max_z > cpts(2,j) ? max_z : cpts(2,j);
           min_z = min_z > cpts(2,j) ? cpts(2,j) : min_z;
        }
    }

    double normalize_x, normalize_y, normalize_z , norm_xyz;
    CurveSortInfo tempinfo;
    for (i = 0;i < path_num;i++)
    {
        cpts_num = pathParamCells[i].cpts_num;
        CovertList2Matirx(pathParamCells[i].ctrlpts, cpts);
        for (j = 0; j < cpts_num; j=j+cpts_num-1)
        {
            if (max_x - min_x >1e-6)
            {
                normalize_x = (cpts(0,j) - min_x)/(max_x - min_x);
            }
            else
            {
                normalize_x = 0;
            }
            if (max_y - min_y >1e-6)
            {
                normalize_y = (cpts(1,j) - min_y)/(max_y - min_y);
            }
            else
            {
                normalize_y = 0;
            }
            if (max_z - min_z >1e-6)
            {
                normalize_z = (cpts(2,j) - min_z)/(max_z - min_z);
            }
            else
            {
                normalize_z = 0;
            }
            norm_xyz = normalize_x + 1000 * normalize_y + 1000 * 1000 * normalize_z;
            tempinfo.unique_xyz_value = norm_xyz;
            if (j == 0)
                tempinfo.unique_xyz_id = 2*i + 1 ;
            else
                tempinfo.unique_xyz_id = 2*i + 2;
            pts_sort_num_array.append(tempinfo);
        }
    }
    sort(pts_sort_num_array.begin(), pts_sort_num_array.end(), this->Cmp);
}

void CncAlgorithm::GroupAllCurveIndex(QList<CurveSortInfo> &pts_sort_num_array, QList<QList<int>> &serveral_group_num)
{
    int path_num = pathParamCells.count();
    if (path_num <= 0)  return;

    MatrixXd collect_xyz = MatrixXd::Zero(path_num, 2);
    int i,j,j1,k1,j2,k2, b1,b2;
    for (i = 1; i < pts_sort_num_array.size(); i++)
    {
        b1 = pts_sort_num_array.at(i-1).unique_xyz_id;
        b2 = pts_sort_num_array.at(i).unique_xyz_id;
        if (abs(pts_sort_num_array.at(i-1).unique_xyz_value - pts_sort_num_array.at(i).unique_xyz_value)<1e-3)
        {
            j1 = ceil(b1/2.0);
            k1 = b1 - 2*j1 + 1;
            j2 = ceil(b2/2.0);
            k2 = b2 - 2*j2 + 1;
            collect_xyz(j1-1,k1) = j2;
            collect_xyz(j2-1,k2) = j1;
        }
    }

    int next_index, pre_index;
    i = 1;
    while ( collect_xyz(i-1,0) != 0 &&  collect_xyz(i-1,1) != 0)
    {
        i = i + 1;
        if (i > path_num)
            break;
    }

    VectorXi c(path_num);
    c.setOnes();
    if (i > path_num)
    {
        j = 1;
        while (c(j-1) != 1 && j < path_num )
            j = j + 1;
        next_index = collect_xyz(j-1,1);
        pre_index = collect_xyz(j-1,0);
    }
    else
    {
        next_index = i;
        pre_index = 0;
    }

    QList<int> n_array;
    int csum = path_num;
    qDebug()<<" ----------------- ";
    while (csum >1e-5)
    {
        if (next_index == 0 || c(next_index - 1) == 0)
        {
            serveral_group_num.append(n_array);
            qDebug()<<" ----------------- ";
            n_array.clear();
            i = 1;
            //查找下一个线段的入口
            while( c(i-1) != 1 || (collect_xyz(i-1,0) != 0 && collect_xyz(i-1,1) != 0))
            {
                i = i + 1;
                if (i > path_num)
                    break;
            }
            if (i > path_num)
            {
                j = 1;
                while( c(j-1) != 1 && j<path_num)
                    j = j+1;
                next_index = j;
                if (collect_xyz(j-1,0) == collect_xyz(j-1,1))
                {
                    c(next_index-1) = 0;
                    n_array.append(next_index);
                    qDebug()<<"n_array.append( pre_index):  " << next_index;
                    next_index = 0;
                    continue;
                }
                else
                {
                    next_index = j;
                }
            }
            else
            {
                next_index = i;
                pre_index = 0;
            }
        }
        c(next_index-1) = 0;
        if (collect_xyz(next_index-1,1) == abs(pre_index))
        {
            pre_index = -next_index;
            next_index = collect_xyz(next_index - 1,0);
        }
        else
        {
            pre_index = next_index;
            next_index = collect_xyz(next_index - 1,1);
        }
        qDebug()<<"n_array.append( pre_index):  " << pre_index;
        n_array.append(pre_index);
        csum = c.sum();
    }
    serveral_group_num.append(n_array);
}

void CncAlgorithm::GroupAllCurveInfo(QList<QList<int>> &serveral_group_num, QList<QList<CurveInfo>> &all_curve_info)
{
    QList<CurveInfo> one_curve_info;
    CurveInfo  now_curve_info, between_curve_info, pre_curve_info;
    QList<int> n_array;
    int i,j,k,path_cell_num ;
    // 抬刀的4个点
    ctrlPoint p1, p2, p3,p4;
    pre_curve_info.cpts_num = 1;
    pre_curve_info.ctrlpts.clear();
    // 增加抬刀曲线的4个点赋值
    p1.x = 0;  p1.y = 0;  p1.z = 0; p1.weight = 1;
    pre_curve_info.ctrlpts.append(p1);

    // 抬刀高度
    double lift_h = 10.0;
    for (i = 0; i< serveral_group_num.size(); i++)
    {
        one_curve_info.clear();
        n_array = serveral_group_num.at(i);
        for (j = 0; j < n_array.size(); j++)
        {
            path_cell_num = n_array.at(j);
            if (path_cell_num > 0)
            {
                now_curve_info = pathParamCells[path_cell_num - 1];
            }
            else
            {
                path_cell_num = abs(path_cell_num);
                now_curve_info = pathParamCells[path_cell_num - 1];
                //曲线的方向反转
                for(k = 0; k < (now_curve_info.ctrlpts.size()/2); k++)
                    now_curve_info.ctrlpts.swap(k, now_curve_info.ctrlpts.size()-(1+k));
                for(k = 0; k < (now_curve_info.kv.size()/2); k++)
                    now_curve_info.kv.swap(k, now_curve_info.kv.size()-(1+k));
                for(k = 0; k < now_curve_info.kv.size(); k++)
                    now_curve_info.kv[k] = 1.0 - now_curve_info.kv[k];
            }
            if (j == 0)
            {
                between_curve_info.cpts_num = 2;
                between_curve_info.p = 1;
                between_curve_info.kv = {0,0,1.0,1.0};
                between_curve_info.ctrlpts.clear();
                // 增加抬刀曲线的4个点赋值
                p1 = pre_curve_info.ctrlpts.at(pre_curve_info.cpts_num-1);
                p2 = p1;   p2.z = p2.z + lift_h;
                p4 = now_curve_info.ctrlpts.at(0);
                p3 = p4;  p3.z = p3.z + lift_h;
                // 增加抬刀动作的上升阶段
                between_curve_info.ctrlpts.append(p1);
                between_curve_info.ctrlpts.append(p2);
                one_curve_info.append(between_curve_info);
                // 增加抬刀动作的平行阶段
                between_curve_info.ctrlpts.clear();
                between_curve_info.ctrlpts.append(p2);
                between_curve_info.ctrlpts.append(p3);
                one_curve_info.append(between_curve_info);
                // 增加抬刀动作的下降阶段
                between_curve_info.ctrlpts.clear();
                between_curve_info.ctrlpts.append(p3);
                between_curve_info.ctrlpts.append(p4);
                one_curve_info.append(between_curve_info);
                all_curve_info.append(one_curve_info);
                one_curve_info.clear();
            }
            one_curve_info.append(now_curve_info);
            pre_curve_info = now_curve_info;
        }
       all_curve_info.append(one_curve_info);
    }
}

void CncAlgorithm::makeOneCurveNC(QList<CurveInfo> &one_curve_info, QTextStream &stream, bool is_knife_lift)
{
    qDebug() << "------ makeOneCurveNC begin --------";
    double vm ;
    double am = 1000;
    double jm = 30000;
    double ts = 1e-3;
    double ce = 1e-6;
    double v_start = 0;
    double v_end = 0;
    if (is_knife_lift)
    {
        vm = 1000;
    }
    else
    {
        vm = 200;
    }

    QList<double> kv;
    MatrixXd cpts;
    QList<double> kconstraint = {vm,am,jm};
    Interpolation itp(ts);
    double v_next_start = 0;
    VectorXd pre_tangent;
    int last_curve_num = one_curve_info.count()-1;
    for (int i = 0;i < one_curve_info.count();i++)
    {
        kv = one_curve_info[i].kv;
        VectorXd kv0(kv.size());
        CovertList2Vector(kv,kv0);
        CovertList2Matirx(one_curve_info[i].ctrlpts,cpts);
        Path one_path(cpts, kv0);
        VectorXd critical_u = one_path.divCurveToSegments(vm, am, jm, ts, ce);

         for (int j = 0;j < critical_u.size()-1;j++)
        {
            double us = critical_u(j);
            double ue = critical_u(j + 1);
            VectorXd kv1(kv.size());
            CovertList2Vector(kv,kv1);
            Path *new_path = new Path(cpts, kv1 , us , ue);
            VectorXd kconstraint1(kconstraint.size());
            CovertList2Vector(kconstraint,kconstraint1);
            Trajectory *onetraj = new Trajectory(new_path,kconstraint1, ts, ce);
            if (i == 0 && j == 0)
            {
                onetraj->vs = v_start;
            }
            else
            {
                VectorXd now_tangent = new_path->getBeginTangent();
                VectorXd tangent = now_tangent - pre_tangent;
                if (tangent.norm() > 1)
                {
                    double cos_alpha = pre_tangent.dot(now_tangent)  / pre_tangent.norm() / now_tangent.norm();
                    double cos_half_alpha = sqrt((1 + cos_alpha) / 2.0);
                    double R = ce * cos_half_alpha / (1 - cos_half_alpha);
                    double vc = sqrt( am * R);
                    double sin_half_alpha = sqrt((1 - cos_alpha) / 2);
                    double vt = am * ts / sin_half_alpha;
                    double minv = v_next_start;
                    minv = minv < vc ? minv : vc;
                    minv = minv < vt ? minv : vt;
                    onetraj->vs = minv;
                }
                else
                {
                    onetraj->vs = v_next_start;
                }
            }
            if ((i == last_curve_num) && (j == critical_u.size() - 2))
            {
                onetraj->ve = v_end;
            }
            itp.addTraj(onetraj);
            pre_tangent = new_path->getEndTangent();
            v_next_start = onetraj->ve;
        }
    }

    //提前规划，双向前瞻
    qDebug() << "------ makeOneCurveNC plan --------";
    itp.plan();
    bool run_flag;
    bool is_first_enter = true;
    QString str;
    while(1)
    {
        itp.run();
        run_flag = itp.isFinished();
        if (run_flag)
        {
            if (is_knife_lift)
            {
                str = tr("(#ToolUpEnd#)\r\n");
                stream << str;
            }
            qDebug() << "------ one curve is finished --------";
            break;
        }
        else
        { 
            if (is_first_enter && is_knife_lift)
            {
                is_first_enter = false;
                str = tr("(#ToolUpStart#)\r\n");
                stream << str;
            }

            str = tr("%1 %2 %3\r\n").arg(itp.now_point(0),0,'f',9).arg(itp.now_point(1),0,'f',9).arg(itp.now_point(2),0,'f',9);
//            str = tr("G01X%1Y%2Z%3\r\n").arg(itp.now_point(0),0,'f',9).arg(itp.now_point(1),0,'f',9).arg(itp.now_point(2),0,'f',9);
            stream<<str;
        }
    }

}

void CncAlgorithm::makeNC()
{
    //%% 找出所有的曲线参数
    //pathParamCells;//需要从编辑的图元数据结构中转换获取 = getIgsCurve(Full_name);

    // 所有点排序
    QList<CurveSortInfo> pts_sort_num_array;
    SortAllPts(pts_sort_num_array);

    // 线的标号的重组合
    QList<QList<int>> serveral_group_num;
    GroupAllCurveIndex(pts_sort_num_array, serveral_group_num);

    // 线的所有信息的组合
    QList<QList<CurveInfo>> all_curve_info;
    GroupAllCurveInfo(serveral_group_num, all_curve_info);

    // 定义输出文件
    QString filename = "output.NC";
    QFile file (filename);
    if(!file.open(QIODevice::WriteOnly))
    {
        return;
    }
    QTextStream stream(&file);
    QString str;

    // 循环加工
    QList<CurveInfo> one_curve_info;
    for (int i = 0; i<all_curve_info.size(); i++)
    {
//        str = tr("(------------line:[%1] begin---------)\r\n").arg(i+1);
//        stream << str;
        one_curve_info = all_curve_info.at(i);
        if (i %2 == 0)
            makeOneCurveNC(one_curve_info, stream, true);
        else
            makeOneCurveNC(one_curve_info, stream);
//        str = tr("(------------line:[%1] end---------)\r\n").arg(i+1);
//        stream << str;
    }

}
