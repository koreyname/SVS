/** OpenCV/NumPy value conversion for the DynaSLAM Python interface.
 * Original DynaSLAM Copyright (C) 2018 Berta Bescos, University of Zaragoza.
 */
#include "Conversion.h"
#define NPY_NO_DEPRECATED_API NPY_1_7_API_VERSION
#include <numpy/arrayobject.h>
#include <cstring>
#include <stdexcept>

namespace DynaSLAM {
namespace {
int numpyType(int depth) {
    switch (depth) {
        case CV_8U: return NPY_UINT8;
        case CV_8S: return NPY_INT8;
        case CV_16U: return NPY_UINT16;
        case CV_16S: return NPY_INT16;
        case CV_32S: return NPY_INT32;
        case CV_32F: return NPY_FLOAT32;
        case CV_64F: return NPY_FLOAT64;
        default: throw std::runtime_error("Unsupported cv::Mat depth");
    }
}
int cvDepth(int type) {
    switch (type) {
        case NPY_BOOL:
        case NPY_UINT8: return CV_8U;
        case NPY_INT8: return CV_8S;
        case NPY_UINT16: return CV_16U;
        case NPY_INT16: return CV_16S;
        case NPY_INT32: return CV_32S;
        case NPY_FLOAT32: return CV_32F;
        case NPY_FLOAT64: return CV_64F;
        default: throw std::runtime_error("Unsupported NumPy dtype");
    }
}
}
NDArrayConverter::NDArrayConverter() {
    if (_import_array() < 0) throw std::runtime_error("Cannot initialize NumPy C API");
}
PyObject* NDArrayConverter::toNDArray(const cv::Mat& image) {
    if (image.empty() || image.dims != 2)
        throw std::runtime_error("Expected a nonempty 2D OpenCV image");
    npy_intp shape[] = {image.rows, image.cols, image.channels()};
    PyObject* result = PyArray_SimpleNew(image.channels() == 1 ? 2 : 3,
                                        shape, numpyType(image.depth()));
    if (!result) throw std::runtime_error("Cannot allocate NumPy image");
    auto* data = static_cast<unsigned char*>(PyArray_DATA(reinterpret_cast<PyArrayObject*>(result)));
    const size_t rowBytes = image.cols * image.elemSize();
    for (int row = 0; row < image.rows; ++row)
        std::memcpy(data + row * rowBytes, image.ptr(row), rowBytes);
    return result;
}
cv::Mat NDArrayConverter::toMat(const PyObject* object) {
    if (!object || !PyArray_Check(object))
        throw std::runtime_error("Mask R-CNN returned a non-NumPy result");
    auto* array = reinterpret_cast<PyArrayObject*>(PyArray_FromAny(
        const_cast<PyObject*>(object), nullptr, 2, 3,
        NPY_ARRAY_C_CONTIGUOUS | NPY_ARRAY_ALIGNED, nullptr));
    if (!array) throw std::runtime_error("Cannot make NumPy image contiguous");
    try {
        const int channels = PyArray_NDIM(array) == 3 ? PyArray_DIM(array, 2) : 1;
        if (channels < 1 || channels > CV_CN_MAX)
            throw std::runtime_error("Invalid NumPy channel count");
        cv::Mat view(static_cast<int>(PyArray_DIM(array, 0)),
                     static_cast<int>(PyArray_DIM(array, 1)),
                     CV_MAKETYPE(cvDepth(PyArray_TYPE(array)), channels), PyArray_DATA(array));
        cv::Mat result = view.clone();
        Py_DECREF(array);
        return result;
    } catch (...) {
        Py_DECREF(array);
        throw;
    }
}
}
