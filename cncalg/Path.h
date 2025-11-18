#ifndef PATH_H
#define PATH_H
//#include <QObject>
#include <QString>
#include <QDebug>
#include "Eigen/Dense"
#include "AlgProcessInterface.h"
using namespace  Eigen;
class Path : public AlgProcessInterface
{
//    Q_OBJECT
public:
	Path();
    Path(MatrixXd cpts, VectorXd kv, double us = 0, double ue = 1, QObject *parent = 0x0);
    ~Path(){}
public:
    int dimension = 0;
    int curveType = 0;
    double beginParameter = 0;
    double endParameter = 1;
    double path_length = 0;
    MatrixXd CtrlPts;//x,y,z,w 4*n vector
    VectorXd knots;// double 1*n vector
    int p = 0;//
    int degree;
    bool isHomogeneous;
    MatrixXd beginPoint;// x,y,z point
    MatrixXd endPoint;// x,y,z point
    MatrixXd beginTangent;//x,y,z struct
    MatrixXd endTangent;//x,y,z struct
    double beginCurvature = 0;
    double endCurvature = 0;
    int NCtrlPts = 0;
public:
    int getDimension();
    int getCurveType();
    double getBeginParameter();
    double getEndParameter();
    VectorXd  getBeginPoint();
    VectorXd  getEndPoint();
    VectorXd  getBeginTangent();
    VectorXd  getEndTangent();
    double getTotalLength();
    double  getBeginCurvature();
    double  getEndCurvature();
    double  calculateCurveLength(double u_s, double u_e);
    MatrixXd calculateCurvePts(VectorXd u_array);
    //VectorXd calculateDer1(double u);
    //VectorXd calculateDer2(double u);
    //void calculateDerN(double u, unsigned int order, std::vector<VectorXd> &rst);
    MatrixXd calculateCurveVec(VectorXd &u_array);
    MatrixXd calculateCurveAcc(VectorXd &u_array);
    double calculateCurvatureByDerivatives(double u)  ;
    VectorXd calculateCurveCurvature(VectorXd &u_array);
    VectorXd tempIterativeN(unsigned int index, unsigned int order);
    static double calculateThresholdCurvature(double vm, double am, double jm,
                                               double ts, double ce);
    VectorXd  divCurveToSegments(double vm, double am,
                                    double jm, double ts, double ce);
    VectorXd get_curvature_peak(double kcr,double u_s = 0,
                                double u_e = 1, VectorXd u_in = VectorXd());
    void get_curve_length_kv(double u_s, double u_e,
                        double max_error,  VectorXd u_in,double &L,VectorXd &kv);
    MatrixXd alphaMatrix(double u, unsigned int uIndex);
    void calculateDerN(double u, unsigned int order, std::vector<VectorXd> &rst);
    VectorXd calculateDer1(double u);
    VectorXd calculateDer2(double u);
};

#endif
