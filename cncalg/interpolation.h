#ifndef INTERPOLATION_H
#define INTERPOLATION_H

#include <QList>
#include "Trajectory.h"
#include <deque>

using namespace std;

class Interpolation
{
public:
    Interpolation(double ts);
    ~Interpolation();

    void addTraj(Trajectory* one_traj);
    void run();
    bool isFinished();
    void plan();
    double newton_iteration(double Ja ,double Acc, double v_s, double L, double TOL);
    void bidirection_scanning();

public:
    double ts;  // 插补周期
    QList< Trajectory* >  trajectoryPool;
    int traj_num;
    bool finish_flag;
    double now_time ;
    bool  isneed_update;
    Trajectory* run_traj;
    //所有的插补时间
    double time_duration;
    int trajectry_run_num;
    VectorXd    now_point;

};

#endif // INTERPOLATION_H
