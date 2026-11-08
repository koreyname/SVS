/** OpenCV/NumPy value conversion for the DynaSLAM Python interface.
 * Original DynaSLAM Copyright (C) 2018 Berta Bescos, University of Zaragoza.
 */
#ifndef DYNASLAM_CONVERSION_H
#define DYNASLAM_CONVERSION_H
#include <Python.h>
#include <opencv2/core.hpp>

namespace DynaSLAM {
// Both directions own their data. Call while holding the Python GIL.
class NDArrayConverter {
public:
    NDArrayConverter();
    cv::Mat toMat(const PyObject* object);
    PyObject* toNDArray(const cv::Mat& image);
};
}
#endif
