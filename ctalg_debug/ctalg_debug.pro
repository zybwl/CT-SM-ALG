#-------------------------------------------------
#
# Project created by QtCreator 2020-12-04T08:42:36
#
#-------------------------------------------------

QT       += core

QT       -= gui

TARGET = ctalg_debug
CONFIG   += console
CONFIG   -= app_bundle

TEMPLATE = app

LIBS += -L$$PWD/../mathlib/debug -lmathlib
LIBS += -LE:/Qt/Qt5.4.1/Tools/mingw491_32/i686-w64-mingw32/lib -lcomdlg32

INCLUDEPATH += \
    inc/interpolation \
    inc

DEFINES += X86_BUILD

SOURCES += \
    src/interpolation/b_spline_interpolation.cpp \
    src/interpolation/bezier_interpolation.cpp \
    src/interpolation/circle_interpolation.cpp \
    src/interpolation/interpolation.cpp \
    src/interpolation/interpolation_algorithm.cpp \
    src/interpolation/line_interpolation.cpp \
    src/interpolation/nurbs_interpolation.cpp \
    src/interpolation/quick_move_interpolation.cpp \
    src/interpolation/s_velocity_planning.cpp \
    src/interpolation/t_velocity_planning.cpp \
    src/interpolation/velocity_planning.cpp \
    src/alg_interface.cpp \
    src/log_trace.cpp \
    src/look_ahead.cpp \
    src/main.cpp \
    src/data_definition.cpp

HEADERS += \
    inc/interpolation/b_spline_interpolation.h \
    inc/interpolation/bezier_interpolation.h \
    inc/interpolation/circle_interpolation.h \
    inc/interpolation/interpolation.h \
    inc/interpolation/interpolation_algorithm.h \
    inc/interpolation/interpolation_data.h \
    inc/interpolation/line_interpolation.h \
    inc/interpolation/nurbs_interpolation.h \
    inc/interpolation/quick_move_interpolation.h \
    inc/interpolation/s_velocity_planning.h \
    inc/interpolation/t_velocity_planning.h \
    inc/interpolation/velocity_planning.h \
    inc/alg_interface.h \
    inc/alg_log_trace.h \
    inc/circular_buffer.h \
    inc/data_definition.h \
    inc/global_include.h \
    inc/look_ahead.h \
    inc/vector.h
