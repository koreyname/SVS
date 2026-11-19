/**
 * This file is part of DynaSLAM.
 * Copyright (C) 2018 Berta Bescos, University of Zaragoza.
 * Python 3/OpenCV 4 glue: owned arrays, explicit errors and cwd-independent paths.
 */
#include "MaskNet.h"
#include <opencv2/imgcodecs.hpp>
#include <sys/stat.h>
#include <cerrno>
#include <fstream>
#include <memory>
#include <stdexcept>

namespace DynaSLAM {
namespace {
struct PyDeleter { void operator()(PyObject* object) const { Py_XDECREF(object); } };
using PyOwned = std::unique_ptr<PyObject, PyDeleter>;

void requirePython(PyObject* object, const char* message) {
    if (!object) {
        PyObject *type = nullptr, *value = nullptr, *traceback = nullptr;
        PyErr_Fetch(&type, &value, &traceback);
        PyErr_NormalizeException(&type, &value, &traceback);
        PyOwned errorType(type), errorValue(value), errorTraceback(traceback);
        PyOwned detail(value ? PyObject_Str(value) : nullptr);
        std::string text(message);
        if (detail) {
            const char* utf8 = PyUnicode_AsUTF8(detail.get());
            if (utf8) text += std::string(": ") + utf8;
        }
        PyErr_Clear();
        throw std::runtime_error(text);
    }
}
void makeDirectories(const std::string& path) {
    for (size_t end = 1; end <= path.size(); ++end) {
        if (end < path.size() && path[end] != '/') continue;
        const std::string part = path.substr(0, end);
        if (mkdir(part.c_str(), 0775) != 0 && errno != EEXIST)
            throw std::runtime_error("Cannot create mask directory: " + part);
    }
}
}

SegmentDynObject::SegmentDynObject() = default;

void SegmentDynObject::Initialize() {
    if (net) return;
    ImportSettings();
    if (!Py_IsInitialized()) {
        // Embed exactly the interpreter selected at build time.
        static wchar_t* program = Py_DecodeLocale(DYNA_SLAM_PYTHON_EXECUTABLE, nullptr);
        if (!program) throw std::runtime_error("Cannot decode Python executable path");
        Py_SetProgramName(program);
        Py_Initialize();
    }
    try {
        PyOwned path(PyUnicode_FromString(py_path.c_str()));
        requirePython(path.get(), "Cannot encode Mask R-CNN module path");
        if (PyList_Insert(PySys_GetObject("path"), 0, path.get()) != 0)
            throw std::runtime_error("Cannot add Mask R-CNN module path");
        std::unique_ptr<NDArrayConverter> converter(new NDArrayConverter());
        PyOwned module(PyImport_ImportModule(module_name.c_str()));
        requirePython(module.get(), "Cannot import Mask R-CNN; run scripts/setup_dynaslam_full.sh");
        PyOwned klass(PyObject_GetAttrString(module.get(), class_name.c_str()));
        requirePython(klass.get(), "Mask R-CNN class missing");
        PyOwned detector(PyObject_CallObject(klass.get(), nullptr));
        requirePython(detector.get(), "Cannot initialize Mask R-CNN; check dependencies and weights");
        // Publish only a complete initialization, so a failure can be retried.
        cvt = converter.release();
        py_module = module.release();
        py_class = klass.release();
        net = detector.release();
        std::cout << "Mask R-CNN initialized." << std::endl;
    } catch (...) {
        PyErr_Clear();
        throw;
    }
}

SegmentDynObject::~SegmentDynObject() {
    if (Py_IsInitialized()) {
        Py_XDECREF(net);
        Py_XDECREF(py_class);
        Py_XDECREF(py_module);
    }
    delete cvt;
}

cv::Mat SegmentDynObject::GetSegmentation(cv::Mat& image, std::string dir, std::string name) {
    const bool save = dir != "no_save";
    cv::Mat seg;
    if (save) {
        std::ifstream cached(dir + "/" + name);
        if (cached.good()) seg = cv::imread(dir + "/" + name, cv::IMREAD_UNCHANGED);
    }
    if (seg.empty()) {
        Initialize();
        PyOwned pyImage(cvt->toNDArray(image));
        PyOwned result(PyObject_CallMethod(net, const_cast<char*>(get_dyn_seg.c_str()),
                                            "(O)", pyImage.get()));
        requirePython(result.get(), "Mask R-CNN inference failed");
        seg = cvt->toMat(result.get());
        if (seg.size() != image.size() || seg.channels() != 1)
            throw std::runtime_error("Mask R-CNN returned an invalid mask shape");
        cv::compare(seg, 0, seg, cv::CMP_GT);
        seg /= 255;  // DynaSLAM expects 0=static, 1=potentially dynamic.
        if (save) {
            makeDirectories(dir);
            if (!cv::imwrite(dir + "/" + name, seg))
                throw std::runtime_error("Cannot save Mask R-CNN mask: " + dir + "/" + name);
        }
        std::cout << "Mask R-CNN inference: " << image.cols << "x" << image.rows
                  << ", dynamic pixels=" << cv::countNonZero(seg) << std::endl;
    } else {
        if (seg.size() != image.size() || seg.channels() != 1)
            throw std::runtime_error("Cached Mask R-CNN mask has invalid shape");
        cv::compare(seg, 0, seg, cv::CMP_GT);
        seg /= 255;
    }
    return seg;
}

void SegmentDynObject::ImportSettings() {
    const char* overridePath = std::getenv("DYNA_SLAM_MASK_SETTINGS");
    const std::string settings = overridePath ? overridePath :
        std::string(DYNA_SLAM_SOURCE_DIR) + "/Examples/RGB-D/MaskSettings.yaml";
    cv::FileStorage fs(settings, cv::FileStorage::READ);
    if (!fs.isOpened()) throw std::runtime_error("Cannot open Mask R-CNN settings: " + settings);
    py_path.clear();
    module_name.clear();
    class_name.clear();
    get_dyn_seg.clear();
    fs["py_path"] >> py_path;
    fs["module_name"] >> module_name;
    fs["class_name"] >> class_name;
    fs["get_dyn_seg"] >> get_dyn_seg;
    if (py_path.empty() || module_name.empty() || class_name.empty() || get_dyn_seg.empty())
        throw std::runtime_error("Incomplete Mask R-CNN settings: " + settings);
    if (py_path.front() != '/') py_path = std::string(DYNA_SLAM_SOURCE_DIR) + "/" + py_path;
}
}
