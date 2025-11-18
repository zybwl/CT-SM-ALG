#ifndef TRAJECTORY_H
#define TRAJECTORY_H

//#include <QObject>
#include <QString>
#include <QDebug>
#include "igs/ParaseIgs.h"
#include "Eigen/Dense"
#include "Path.h"

using namespace  Eigen;
class Trajectory //: public QObject
{
public:
    Trajectory();
    Trajectory(Path *onepath, VectorXd &kconstraint, double ts, double ce);
    ~Trajectory();
    void plan();
    void compute_start_stop_time();
    void interpolation();
    void compute_7_time(double v_max, double v_start, double v_end, double J ,double A, double L);
    double compute_time_to_length(double now_t);
    double computer_onecycle_ds(int fit_n,  int k , double serror);
    void setVs(double vs);
    void setVe(double ve);
    double getVs();
    double getVe();
    double getLength();

public:
    Path* oneMiniPath;
    VectorXd kconstraint;
    double   path_length;
    Vector3d beginTangent;
    Vector3d endTangent;
    double   beginCurvature;
    double   endCurvature;
    double   ki;
    double   ts;
    double   ce;
    double   pre_u;
    double   max_u;
    double   ve;
    double   vs;
    VectorXd t;      // 7个阶段，每个阶段的时间间隔
    VectorXd u_intp;
    VectorXd T;      // 7个阶段，每个阶段的时间
    VectorXd v;      // 7个阶段，每个阶段的速度
    VectorXd s;      // 7个阶段，每个阶段的距离
    double   now_u;
    Vector3d now_point;
    Vector3d next_point;
    int      distrib_n;
    VectorXd distribution_array;
    int      intp_num;
    double time_begin;
    double time_end;

};

#endif // TRAJECTORY_H
