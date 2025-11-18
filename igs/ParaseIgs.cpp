#include <QRegularExpression>
#include <QMessageBox>
#include <QList>
#include <QString>
#include "ParaseIgs.h"
//#define INTERVAL 1
QList<SurfaceInfo> ParaseIgs::NurbsSurfaces;
QList<CurveInfo> ParaseIgs::splines;
QList<SurfaceEdgeInfo> ParaseIgs::SurfaceEdges;

ParaseIgs::ParaseIgs(QObject *parent):QObject(parent)


{

}

QStringList ParaseIgs::regexp(QString line,QString rule)
{
    QRegularExpression reg(rule);
    QStringList res;
    QRegularExpressionMatchIterator  matchitor = reg.globalMatch(line);
    while (matchitor.hasNext())
    {
       res.append(matchitor.next().captured(0));
    }
    return res;
}

void ParaseIgs::ParaseCurve(QString filename)
{
    splines.clear();
    getIgsCurve(filename,splines);
    //emit sigRedraw(false);
}

void ParaseIgs::ParaseSurface(QString filename)
{
    NurbsSurfaces.clear();
    getIgsSurface(filename,NurbsSurfaces);
    qDebug()<<"ParaseIgs::ParaseSurface";
    //emit sigRedraw(false);
}

void ParaseIgs::ParaseSurfaceEdge(QString filename)
{
    SurfaceEdges.clear();
    ParaseSurfaceEdge(filename,SurfaceEdges);
    qDebug()<<"ParaseIgs::ParaseSurfaceEdge";
}

void ParaseIgs::makeSplinePoints()
{
//    FigTrace.clear();
    for (int i = 0;i < splines.count();i++)
    {
       getSplinePoints(splines[i].kv,splines[i].ctrlpts,splines[i].p);
       //emit sigRedraw(false);
    }
}

void ParaseIgs::getSplinePoints(QList<double> & knot,QList<ctrlPoint> &ctrlps,int p)
{
    //曲线
    unsigned int nPoints = 100;//每段曲线上的点数
    QList<double> kv;
    unsigned int i,j;
    int nKnots = knot.count();
    int nControl = ctrlps.count();
    double k_distance = knot[nKnots - 1] - knot[0];
    for(i=0; i < nKnots; i++)
    {
        kv.push_back((knot[i] - knot[0]) / k_distance);
//        qDebug() << "kv :" << i << ":" << kv.at(i);
    }

    QList<double> N;
    int span;
    double u ;
    for (i =0; i < p+1;i++)
    {
       N.push_back(0);
    }

    for (i = 0; i<nPoints; i++)
    {
        double points_xyzw[4] = {0};
        u = double(i)/double(nPoints - 1);
        span = findspan(nControl - 1 , p , u ,kv);
        basisfun( span , u ,p,kv, N);
        for (j = 0; j<=p; j++)
        {
            int bn = span - p + j;
            points_xyzw[0] = points_xyzw[0] + N[j] * ctrlps[bn].x * ctrlps[bn].weight;
            points_xyzw[1] = points_xyzw[1] + N[j] * ctrlps[bn].y * ctrlps[bn].weight;
            points_xyzw[2] = points_xyzw[2] + N[j] * ctrlps[bn].z * ctrlps[bn].weight;
            points_xyzw[3] = points_xyzw[3] + N[j] * ctrlps[bn].weight;
        }

//        CurveInfo splinePoint(points_xyzw[0]/points_xyzw[3],
//                        points_xyzw[1]/points_xyzw[3],
//                        points_xyzw[2]/points_xyzw[3]);

//        spline.push_back(splinePoint);
    }
}

void ParaseIgs::basisfun(int i, double u, int p, QList<double> &U, QList<double> &N)
{
  int j,r;
  double saved, temp;

  QList<double> left;
  QList<double> right;

  for (int i =0; i < p+1;i++)
  {
     left.push_back(0);
     right.push_back(0);
  }

  N[0] = 1.0;
  for (j = 1; j <= p; j++)
  {
    left[j]  = u - U[i+1-j];
    right[j] = U[i+j] - u;
    saved = 0.0;

    for (r = 0; r < j; r++)
    {
        temp = N[r] / (right[r+1] + left[j-r]);
        N[r] = saved + right[r+1] * temp;
        saved = left[j-r] * temp;
    }

    N[j] = saved;
  }
}

int ParaseIgs::findspan(int n, int p, double u, QList<double> &U)
{
    int low, high, mid;
    // special case
    if (u >= U[n+1]) return(n);

    // do binary search
    low = p;
    high = n + 1;
    mid = (low + high) / 2;
    while (u < U[mid] || u >= U[mid+1])
    {
      if (u < U[mid])
        high = mid;
      else
        low = mid;

      mid = (low + high) / 2;
    }

    return(mid);
}

void ParaseIgs::getIgsCurve(QString filename,QList<CurveInfo> &scell)
{
   QFile file(filename);
   //QList<CurveInfo> scell;
   QString expr1 = "126,[0-9]*,[0-9]*,[0-9]*,[0-9]*,[0-9]*,[0-9]*,";
   QString expr2 = "S[0-9]*G[0-9]*D[0-9]*P[0-9]*";
   QString expr3 = "-?[0-9]*.[0-9]*D-?[0-9]*";
   QString expr4 = "[0-9]*P";
   int slen = 0;
   if (file.open(QIODevice::ReadOnly))
   {
       QTextStream stream(&file);
       unsigned int line_number = 1;
       QString s = "";
       int p = 0;
       //% scell = cell(1,10);
       int onep = 0;
       int pre_onep = -1;
       int get_data_start_flag = 0;
       QString tline;
       int cpts_num = 0;
       while (!stream.atEnd())
       {
           tline = stream.readLine();
           QStringList search_head = regexp(tline,expr1);
           QStringList search_end = regexp(tline,expr2);

           QStringList seg_line_str;
           QStringList seg_line_data;
           QStringList usful_str_data;
           QString add_str;

           if (!search_head.isEmpty() || !search_end.isEmpty())
           {
               if (s.length() > 10)
               {
                   scell.append(CurveInfo());
                   // 最后一个为分号需要去掉
                   scell[slen].s = s.mid(0,s.length()-1);
                   scell[slen].cpts_num = cpts_num + 1;//样条控制点个数
                   scell[slen].p = p;//阶数
                   scell[slen].no = onep;//行组号
                   slen = slen + 1;
               }
               if (!search_end.isEmpty())
               {
                   break;
               }

               seg_line_str = regexp(tline,expr4);
               seg_line_data = seg_line_str[0].split("P");
               usful_str_data = tline.split(seg_line_str[0]);
               add_str = usful_str_data[0];
               add_str.remove(" ");
               onep = seg_line_data[0].toInt();
               QStringList head_data = search_head[0].split(",");
               cpts_num = head_data[1].toInt();
               p = head_data[2].toInt();
       //%         if (cpts1_num + cpts2_num) > 2
               get_data_start_flag = 1;
               s =  add_str;
       //%         else
       //%             s =  '';
       //%             get_data_start_flag = 0;
       //%         end

               continue;
           }

           seg_line_str = regexp(tline,expr4);
           if (!seg_line_str.isEmpty())
           {
               seg_line_data = seg_line_str[0].split("P");
               pre_onep = seg_line_data[0].toInt();
           }

           if (get_data_start_flag && pre_onep == onep)
           {
               usful_str_data = tline.split(seg_line_str[0]);
               add_str = usful_str_data[0];
               add_str.remove(" ");
               s =  QString("%1 %2").arg(s).arg(add_str);
           }

           line_number = line_number + 1;
       }
       file.close();
   }

//   % 最后总个数
//   % 控制点个数  cpts_num * 3
//   % knot点个数  cpts_num + p + 1
//   % w个数       cpts_num
//   % vectorxd = zeros(1, 5 * cpts_num + p + 1);
   if (slen > 0)
   {
       for (int i = 0; i < slen;i++)
       {
           //% 犀牛软件中含D的数据  128 和之后的9个数都搜索不到
   //%         i
           QStringList search_data = scell[i].s.split(",");
           search_data = search_data.mid(7);
           int data_num = search_data.length();

           //collect_data = zeros(1, data_num);
           QList<double> collect_data;
           for (int j = 0;j < data_num;j++)
           {
               QStringList serch_array = regexp(search_data[j],expr3);
               if (serch_array.isEmpty())
               {
                   collect_data.append(search_data[j].toDouble());
               }
               else
               {
                   QString one_result = search_data[j];
                   QStringList x12 = one_result.split("D");
                   double x1 = x12[0].toDouble();
                   double x2 = x12[1].toDouble();
                   if (x2 == 0)
                   {
                       collect_data.append(x1);
                   }
                   else
                   {
                       collect_data.append(x1 * pow(10,x2));
                   }
               }
           }
           int k = scell[i].cpts_num;  //% 第一个方向上的控制点个数
           int p = scell[i].p;        //% 第一个方向基函数的阶数
           int last_index = 3 + 5 * k + p - 1;
           QList<double> knot = collect_data.mid(0 , 1 + k + p);//节点
           QList<double> w     = collect_data.mid(1 + k + p, k);//节点权值
           QList<double> cpts  = collect_data.mid(1 + 2* k + p , 3*k);//控制点
           //cpts = reshape(cpts, 3, k);
           QList<double> points = cpts;

           for (int i1 = 0,j1 = 0;i1 < points.count();i1 += 3,j1++)
           {
               points[i1] = cpts[i1];//*w[j1];
           }
           double knot_first = collect_data[last_index - 1];
           double knot_end = collect_data[last_index];
           for (int m = 0;m < knot.count();m++)
           {
              knot[m] = (knot[m] - knot_first)/ (knot_end - knot_first);
           }
           for (int i1 = 0;i1 < k;i1++)
           {
               ctrlPoint ctrp;
               ctrp.x = points[3*i1] * w[i1];
               ctrp.y = points[3*i1+1] * w[i1];
               ctrp.z = points[3*i1+2] * w[i1];
               ctrp.weight = w[i1];
               scell[i].ctrlpts.append(ctrp);
           }
           //scell[i].ctrlpts = [points; w];
           scell[i].kv = knot;
       }
   }
   return;
}

void ParaseIgs::getIgsSurface(QString filename,
                              QList<SurfaceInfo> &surfaces)
{
    QFile file(filename);
    //QList<CurveInfo> scell;
    QString expr1 = "128,[0-9]*,[0-9]*,[0-9]*,[0-9]*,[0-9]*,[0-9]*,";
    QString expr2 = "S[0-9]*G[0-9]*D[0-9]*P[0-9]*";
    QString expr3 = "-?[0-9]*.[0-9]*D-?[0-9]*";
    QString expr4 = "[0-9]*P";
    int slen = 0;
    if (file.open(QIODevice::ReadOnly))
    {
        QTextStream stream(&file);
        unsigned int line_number = 1;
        QString s = "";
        int m_p = 0;
        int n_p = 0;
        //% scell = cell(1,10);
        int onep = 0;
        int pre_onep = -1;
        int get_data_start_flag = 0;
        QString tline;
        int cpts_num1 = 0;
        int cpts_num2 = 0;
        while (!stream.atEnd())
        {
            tline = stream.readLine();
            QStringList search_head = regexp(tline,expr1);
            QStringList search_end = regexp(tline,expr2);

            QStringList seg_line_str;
            QStringList seg_line_data;
            QStringList usful_str_data;
            QString add_str;
            if (!search_head.isEmpty() || !search_end.isEmpty())
            {
                if (s.length() > 10)
                {
                    surfaces.append(SurfaceInfo());
                    // 最后一个为分号需要去掉
                    surfaces[slen].s = s.mid(0,s.length()-1);
                    surfaces[slen].cpts_num1 = cpts_num1 + 1;//样条控制点个数
                    surfaces[slen].cpts_num2 = cpts_num2 + 1;//样条控制点个数
                    surfaces[slen].m_p = m_p;//阶数
                    surfaces[slen].n_p = n_p;//阶数
                    surfaces[slen].no = onep;//行组号
                    slen = slen + 1;
                }
                if (!search_end.isEmpty())
                {
                    break;
                }

                seg_line_str = regexp(tline,expr4);
                seg_line_data = seg_line_str[0].split("P");
                usful_str_data = tline.split(seg_line_str[0]);
                add_str = usful_str_data[0];
                add_str.remove(" ");
                onep = seg_line_data[0].toInt();
                QStringList head_data = search_head[0].split(",");
                cpts_num1 = head_data[1].toInt();
                cpts_num2 = head_data[2].toInt();
                m_p = head_data[3].toInt();
                n_p = head_data[4].toInt();
        //%         if (cpts1_num + cpts2_num) > 2
                get_data_start_flag = 1;
                s =  add_str;
        //%         else
        //%             s =  '';
        //%             get_data_start_flag = 0;
        //%         end

                continue;
            }

            seg_line_str = regexp(tline,expr4);
            if (!seg_line_str.isEmpty())
            {
                seg_line_data = seg_line_str[0].split("P");
                pre_onep = seg_line_data[0].toInt();
            }

            if (get_data_start_flag && pre_onep == onep)
            {
                usful_str_data = tline.split(seg_line_str[0]);
                add_str = usful_str_data[0];
                add_str.remove(" ");
                s =  QString("%1 %2").arg(s).arg(add_str);
            }

            line_number = line_number + 1;
        }
        file.close();
    }

//    % 最后总个数
//    % 控制点个数  cpts_num * 3
//    % knot点个数  cpts_num + p + 1
//    % w个数       cpts_num
//    % vectorxd = zeros(1, 5 * cpts_num + p + 1);
    if (slen > 0)
    {
        for (int i = 0; i < slen;i++)
        {
            //% 犀牛软件中含D的数据  128 和之后的9个数都搜索不到
    //%         i
            QStringList search_data = surfaces[i].s.split(",");
            search_data = search_data.mid(10);
            int data_num = search_data.length();

            //collect_data = zeros(1, data_num);
            QList<double> collect_data;
            for (int j = 0;j < data_num;j++)
            {
                QStringList serch_array = regexp(search_data[j],expr3);
                if (serch_array.isEmpty())
                {
                    collect_data.append(search_data[j].toDouble());
                }
                else
                {
                    QString one_result = search_data[j];
                    QStringList x12 = one_result.split("D");
                    double x1 = x12[0].toDouble();
                    double x2 = x12[1].toDouble();
                    if (x2 == 0)
                    {
                        collect_data.append(x1);
                    }
                    else
                    {
                        collect_data.append(x1 * pow(10,x2));
                    }
                }
            }
            int k1 = surfaces[i].cpts_num1;  //% 第一个方向上的控制点个数
            int k2 = surfaces[i].cpts_num2;  //% 第二个方向上的控制点个数
            int m_p = surfaces[i].m_p;        //% 第一个方向基函数的阶数
            int n_p = surfaces[i].n_p;        //% 第二个方向基函数的阶数
            int last_index = 5 + k1 + k2 + m_p + n_p + 4 * k1 * k2;
            QList<double> knot1 = collect_data.mid(0 , 1 + k1 + m_p);//节点
            QList<double> knot2 = collect_data.mid(1 + k1 + m_p , 1 + k2 + n_p);//节点
            QList<double> w     = collect_data.mid(2 + k1 + k2 + m_p + n_p, k1*k2);//节点权值
            QList<double> cpts  = collect_data.mid(2 + k1 + k2 + m_p + n_p+k1*k2 ,
                                                   3*k1*k2);//控制点
            //cpts = reshape(cpts, 3, k);
            QList<double> points = cpts;

            int knot1count = knot1.count();
            int knot2count = knot2.count();

            double knot1_first = knot1[0];
            double knot1_end = knot1[knot1count-1];
            double knot2_first = knot2[0];
            double knot2_end = knot2[knot2count-1];

            //for (int i1 = 0,j1 = 0;i1 < points.count();i1 += 3,j1++)
            //{
                //points[i1] = cpts[i1]*w[j1];
            //}
            //double knot_first = collect_data[last_index - 1];
            //double knot_end = collect_data[last_index];

            for (int m = 0;m < knot1.count();m++)
            {
               knot1[m] = (knot1[m] - knot1_first)/ (knot1_end- knot1_first);
            }

            for (int m = 0;m < knot2.count();m++)
            {
               knot2[m] = (knot2[m] - knot2_first)/ (knot2_end- knot2_first);
            }

            for (int i1 = 0;i1 < k1*k2;i1++)
            {
                ctrlPoint ctrp;
                ctrp.x = points[3*i1]*w[i1];
                ctrp.y = points[3*i1+1]*w[i1];
                ctrp.z = points[3*i1+2]*w[i1];
                ctrp.weight = w[i1];
                surfaces[i].ctrlpts.append(ctrp);
            }
            //scell[i].ctrlpts = [points; w];
            surfaces[i].kv1 = knot1;
            surfaces[i].kv2 = knot2;
        }
    }
    return;
}

void ParaseIgs::ParaseSurfaceEdge(QString filename,
                                  QList<SurfaceEdgeInfo> &SurfEdgs)
{
    QFile file(filename);
    //QList<CurveInfo> scell;
    QString expr1 = "141,[0-9]*,[0-9]*,[0-9]*,[0-9]*,[0-9]*,[0-9]*,";
    QString expr2 = "S[0-9]*G[0-9]*D[0-9]*P[0-9]*";
    QString expr3 = "-?[0-9]*.[0-9]*D-?[0-9]*";
    QString expr4 = "[0-9]*P";
    int slen = 0;
    if (file.open(QIODevice::ReadOnly))
    {
        QTextStream stream(&file);
        unsigned int line_number = 1;
        QString s = "";
        int surfnum = 0;
        int edgnum = 0;

        int onep = 0;
        int pre_onep = -1;
        int get_data_start_flag = 0;
        QString tline;
        //int cpts_num = 0;
        while (!stream.atEnd())
        {
            tline = stream.readLine();
            QStringList search_head = regexp(tline,expr1);
            QStringList search_end = regexp(tline,expr2);

            QStringList seg_line_str;
            QStringList seg_line_data;
            QStringList usful_str_data;
            QString add_str;

            if (!search_head.isEmpty() || !search_end.isEmpty())
            {
                if (s.length() > 10)
                {
                    SurfEdgs.append(SurfaceEdgeInfo());
                    // 最后一个为分号需要去掉
                    SurfEdgs[slen].s = s.mid(0,s.length()-1);
                    SurfEdgs[slen].surfno= surfnum;//样条控制点个数
                    SurfEdgs[slen].edgno = edgnum;//阶数
                    SurfEdgs[slen].no = onep;//行组号
                    slen = slen + 1;
                }
                if (!search_end.isEmpty())
                {
                    break;
                }

                seg_line_str = regexp(tline,expr4);
                seg_line_data = seg_line_str[0].split("P");
                usful_str_data = tline.split(seg_line_str[0]);
                add_str = usful_str_data[0];
                add_str.remove(" ");
                onep = seg_line_data[0].toInt();
                QStringList head_data = search_head[0].split(",");
                surfnum = head_data[3].toInt();
                edgnum = head_data[4].toInt();
        //%         if (cpts1_num + cpts2_num) > 2
                get_data_start_flag = 1;
                s =  add_str;
        //%         else
        //%             s =  '';
        //%             get_data_start_flag = 0;
        //%         end

                continue;
            }

            seg_line_str = regexp(tline,expr4);
            if (!seg_line_str.isEmpty())
            {
                seg_line_data = seg_line_str[0].split("P");
                pre_onep = seg_line_data[0].toInt();
            }

            if (get_data_start_flag && pre_onep == onep)
            {
                usful_str_data = tline.split(seg_line_str[0]);
                add_str = usful_str_data[0];
                add_str.remove(" ");
                s =  QString("%1 %2").arg(s).arg(add_str);
            }

            line_number = line_number + 1;
        }
        file.close();
    }

 //   % 最后总个数
 //   % 控制点个数  cpts_num * 3
 //   % knot点个数  cpts_num + p + 1
 //   % w个数       cpts_num
 //   % vectorxd = zeros(1, 5 * cpts_num + p + 1);
    if (slen > 0)
    {
        for (int i = 0; i < slen;i++)
        {
            //% 犀牛软件中含D的数据  128 和之后的9个数都搜索不到
    //%         i
            QStringList search_data = SurfEdgs[i].s.split(",");
            search_data = search_data.mid(5);
            int data_num = floor(search_data.length()/4);

            //collect_data = zeros(1, data_num);
            QList<int> collect_data;
            for (int j = 0;j < data_num;j++)
            {
               collect_data.append(search_data[4*(j+1)-4].toInt());
            }
            SurfEdgs[i].curveNums = collect_data;
        }
    }
    return;
}

void ParaseIgs::setFile(QString filename)
{
    m_fileName = filename;
}

void ParaseIgs::ParaseIgsData(QString filename)
{
    m_fileName = filename;
    ParaseCurve(filename);
    ParaseSurface(filename);
    ParaseSurfaceEdge(filename);
}

void ParaseIgs::readFile()
{

}

//QStringList ParaseIgs::parase(QString Linestr)
//{
//    if (Linestr.contains("("))
//    {
//       return QStringList();
//    }

//    //--------------------------------------------------
//    QString rule = "([a-zA-Z]-?\\d+)(.\\d+)?";
//    QString str = Linestr;//m_NcCodes.takeFirst();//"X0.0Y0.0Z0.0A4.546492745 X164.833913239Y0.0Z10.0";
//    QRegularExpression regexp(rule);
//    QRegularExpressionMatchIterator  matchitor =regexp.globalMatch(str);
//    QStringList NcInfoLst;
//    QString strcap;
//    while (matchitor.hasNext())
//    {
//        strcap = matchitor.next().captured(0);
//        NcInfoLst.append(strcap);
//        //qDebug()<<"capture:"<<strcap;
//    }

//    return NcInfoLst;
//    //qDebug()<<"Line*******************************";
//}
