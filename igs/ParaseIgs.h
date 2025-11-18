#ifndef _PARASEIGS_H_
#define _PARASEIGS_H_
#include <QObject>
//#include <QWidget>
#include <QFile>
#include <QTextStream>
#include <QDebug>
#include <QTimer>

struct ctrlPoint
{
   double x;
   double y;
   double z;
   double weight;
};

struct CurveSortInfo
{
   double unique_xyz_value;  // 曲线的起点终点唯一标识值（3维降为1维) 分辨率0.001mm  将数据归一化为1000*1000*1000的方阵
   int  unique_xyz_id;       // 第几条曲线
};

struct CurveInfo
{
   QString s;//样条对应参数字符串
   int cpts_num;//样条控制点个数
   int p;//样条阶数
   int no;//在igs文件中对应的行组号
   QList<ctrlPoint> ctrlpts;//控制点数组
   QList<double> kv;//节点
};

struct SurfaceInfo
{
    QString s;//样条对应参数字符串
    int cpts_num1;//第一个方向样条控制点个数
    int cpts_num2;//第二个方向样条控制点个数
    int m_p;//第一个方向样条阶数
    int n_p;//第二个方向样条阶数
    int no;//在igs文件中对应的行组号
    QList<ctrlPoint> ctrlpts;//控制点数组
    QList<double> kv1;//第一个方向节点
    QList<double> kv2;//第二个方向节点
};

struct SurfaceEdgeInfo
{
    QString s;//样条对应参数字符串
    int surfno;//曲面标号
    int edgno;//曲面边缘标总号
    QList<int> curveNums;//曲线组，组成曲面边缘的每条曲线的标号
    int no;//在igs文件中对应的行组号
};

class ParaseIgs: public QObject
{
    Q_OBJECT
public:
    ParaseIgs(QObject *parent = 0x0);
signals:
    void sigRedraw(bool isSimulation = false);
protected slots:
    void readFile();
public:      
    void setFile(QString filename);
    void ParaseIgsData(QString filename);
    void ParaseCurve(QString filename);
    void ParaseSurface(QString filename);
    void ParaseSurfaceEdge(QString filename);
    void makeSplinePoints();
protected:
    void getIgsCurve(QString filename, QList<CurveInfo> &scell);
    void getIgsSurface(QString filename,QList<SurfaceInfo> &Surfaces);
    void ParaseSurfaceEdge(QString filename, QList<SurfaceEdgeInfo> &SurfEdgs);
    void getSplinePoints(QList<double>& knot,QList<ctrlPoint> &ctrlps,int p);
    void basisfun(int i, double u, int p, QList<double> &U, QList<double> &N);
    int  findspan(int n, int p, double u, QList<double> &U);
    QStringList regexp(QString line,QString rule);
public:
    static QList<CurveInfo> splines;
    static QList<SurfaceInfo> NurbsSurfaces;
    static QList<SurfaceEdgeInfo> SurfaceEdges;
protected:
    //QTimer *m_timer;
    QFile m_File;
    QTextStream *m_stream;
    QString m_fileName;
};

#endif
