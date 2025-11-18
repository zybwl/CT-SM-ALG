#ifndef ALGPROCESSINTERFACE_H
#define ALGPROCESSINTERFACE_H
#include <QObject>
#include <QString>
#include <QDebug>
#include <QVector3D>
#include <QMap>
#include "igs/ParaseIgs.h"
#include "Eigen/Dense"
using namespace  Eigen;
class AlgProcessInterface : public QObject
{
    Q_OBJECT
public:
    AlgProcessInterface(QObject *parent = 0x0);
    ~AlgProcessInterface(){}
public:
    MatrixXd bsxfun(bool isDiv, MatrixXd &v1, VectorXd &v2);
    MatrixXd getSubMatrix(int startRow,int rows,int startCol,
                                int cols,MatrixXd &mat);
    VectorXd getSubVector(int startIndex,int Len,VectorXd &vec);
    VectorXd basisFunction(double u, unsigned int index, unsigned int deg,
                                       const VectorXd &knotVec);

    MatrixXd DersBasisFuns(double u, unsigned int index, unsigned int p , unsigned int order,
                           const VectorXd &U);

    MatrixXd basisMatrix(const VectorXd &u, unsigned int deg,
                                const VectorXd &knotVec);
    MatrixXd BsplineEval(VectorXd &knotVec, MatrixXd &controlPoints,VectorXd &uarray);
    int findSpan(double u, int p, const VectorXd &knotVec);
    void IniMatrix(MatrixXd &mat,double val);

    VectorXd affineHomogenous(const VectorXd &homoCoor);
    VectorXd RemoveRepeat(VectorXd &v);
    VectorXd diff(VectorXd v);
    VectorXd absfun(VectorXd v);
    double sum(VectorXd v);
    VectorXd sqrtfun(VectorXd v);
    VectorXd squrefun(VectorXd v);
    QList<bool> Cmpfun(VectorXd v, double value, bool isfindBigger);
};

#endif
