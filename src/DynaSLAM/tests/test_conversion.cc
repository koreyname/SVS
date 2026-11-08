#include "Conversion.h"
#include <iostream>
#include <stdexcept>

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

int main() {
    Py_Initialize();
    try {
        DynaSLAM::NDArrayConverter converter;
        cv::Mat source(4, 5, CV_8UC3, cv::Scalar(13, 71, 211));
        cv::Mat roi = source(cv::Rect(1, 1, 3, 2));  // non-contiguous
        PyObject* array = converter.toNDArray(roi);
        require(array != nullptr, "ROI conversion failed");
        source.setTo(cv::Scalar(0, 0, 0));
        cv::Mat roundtrip = converter.toMat(array);
        Py_DECREF(array);
        require(roundtrip.rows == 2 && roundtrip.cols == 3, "Wrong dimensions");
        require(roundtrip.type() == CV_8UC3, "Wrong type");
        require(roundtrip.at<cv::Vec3b>(0, 0) == cv::Vec3b(13, 71, 211),
                "Conversion did not own its data");

        PyRun_SimpleString("import numpy as np\nmask = np.arange(12, dtype=np.float64).reshape(3, 4)[:, ::2]\n");
        PyObject* globals = PyModule_GetDict(PyImport_AddModule("__main__"));
        cv::Mat mask = converter.toMat(PyDict_GetItemString(globals, "mask"));
        require(mask.rows == 3 && mask.cols == 2 && mask.type() == CV_64F,
                "Non-contiguous mask shape/type changed");
        require(mask.at<double>(2, 1) == 10, "Non-contiguous mask data changed");
        PyRun_SimpleString("del mask\n");
        require(mask.at<double>(2, 1) == 10, "cv::Mat references freed Python memory");

        bool rejected = false;
        try { converter.toMat(Py_None); }
        catch (const std::exception&) { rejected = true; }
        require(rejected, "Invalid Python result was accepted");
        std::cout << "OpenCV/NumPy conversion: PASS" << std::endl;
    } catch (const std::exception& error) {
        PyErr_Print();
        std::cerr << error.what() << std::endl;
        return 1;
    }
    Py_Finalize();
    return 0;
}
