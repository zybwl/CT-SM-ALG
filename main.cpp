#include <QObject>
#include <QString>
#include <QDebug>
#include <QMap>
#include <QApplication>
#include "igs/ParaseIgs.h"
#include "Eigen/Dense"
#include "cncalg/Path.h"
#include "cncalg/Trajectory.h"
#include "cncalg/interpolation.h"
#include "cncalg/CncAlgorithm.h"
#include "cncalg/AlgProcessInterface.h"

using namespace  Eigen;

int main(int argc, char *argv[])
{
//    MatrixXd cpts(4,4);
//    VectorXd kv(8);
//    cpts << 0,0,1,1,
//            0,1,1,0,
//            0,0,0,0,
//            1,1,1,1;
//    kv << 0,0,0,0,1,1,1,1;
//    Path* kk = new Path(cpts, kv);
//    QApplication a(argc, argv);

    ParaseIgs* m_ParaseIgs = new ParaseIgs();
//    m_ParaseIgs->ParaseCurve("glass.igs");
//    m_ParaseIgs->ParaseCurve("multi_mix_curve.igs");
    m_ParaseIgs->ParaseCurve("butterfly.igs");

    CncAlgorithm* m_CncAlgorithm = new CncAlgorithm();
    m_CncAlgorithm->pathParamCells = m_ParaseIgs->splines;

    qDebug()<<"m_CncAlgorithm->makeNC()";
    m_CncAlgorithm->makeNC();

    return 0;
}

//int main(int argc, char *argv[])
//{
//    YbCnc::test();
//    QApplication a(argc, argv);
//    MainWindow w;
//    //w.iniCADWidget(a,argc,argv);
//    ///w.setApp(&a);
//    w.show();
//    a.exec();
//    return 0;
//}
