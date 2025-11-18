#-------------------------------------------------
#
# Project created by QtCreator 2020-11-26T14:09:27
#
#-------------------------------------------------

QT       -= gui

TARGET = mathlib
TEMPLATE = lib
CONFIG += staticlib

INCLUDEPATH += \
    inc/curve   \
    inc/path    \
    inc/surface \
    inc/zone    \
    inc

SOURCES += \
    src/curve/circle.cc \
    src/curve/line.cc \
    src/path/arc_path.cc \
    src/path/b_spline_path.cc \
    src/path/bezier_path.cc \
    src/path/conical_helix_path.cc \
    src/path/helix_path.cc \
    src/path/line_path.cc \
    src/path/nurbs_path.cc \
    src/path/path_intersect.cc \
    src/path/spiral_path.cc \
    src/surface/cylinder_surface.cc \
    src/surface/flat_surface.cc \
    src/surface/surface.cc \
    src/zone/cuboid.cc \
    src/zone/cylinder.cc \
    src/zone/zone.cc \
    src/equation_solving.cc \
    src/inequality_solving.cc \
    src/math_common.cc

HEADERS += \
    inc/curve/circle.h \
    inc/curve/curve.h \
    inc/curve/line.h \
    inc/path/arc_path.h \
    inc/path/b_spline_path.h \
    inc/path/bezier_path.h \
    inc/path/conical_helix_path.h \
    inc/path/helix_path.h \
    inc/path/line_path.h \
    inc/path/nurbs_path.h \
    inc/path/path.h \
    inc/path/path_intersect.h \
    inc/path/spiral_path.h \
    inc/surface/cylinder_surface.h \
    inc/surface/flat_surface.h \
    inc/surface/surface.h \
    inc/zone/cuboid.h \
    inc/zone/cylinder.h \
    inc/zone/zone.h \
    inc/equation_solving.h \
    inc/inequality_solving.h \
    inc/math_common.h \
    inc/math_set.h \
    inc/math_set_inl.h \
    inc/vector.h \
    inc/vector_inl.h
unix {
    target.path = /usr/lib
    INSTALLS += target
}
