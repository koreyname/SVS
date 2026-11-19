/**
* This file is part of DynaSLAM.
* Copyright (C) 2018 Berta Bescos <bbescos at unizar dot es> (University of Zaragoza)
* For more information see <https://github.com/bertabescos/DynaSLAM>.
*
*/

#ifndef __MASKNET_H
#define __MASKNET_H

#ifndef NULL
#define NULL   ((void *) 0)
#endif

#include <Python.h>
#include <string>
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include <iostream>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <vector>
#include <cstdio>
#include <boost/thread.hpp>
#include "include/Conversion.h"

namespace DynaSLAM
{

class SegmentDynObject{
private:
	NDArrayConverter *cvt = nullptr;
	PyObject *py_module = nullptr;
	PyObject *py_class = nullptr;
	PyObject *net = nullptr;
	std::string py_path; 	/*!< Path to be included to the environment variable PYTHONPATH */
	std::string module_name; /*!< Detailed description after the member */
	std::string class_name; /*!< Detailed description after the member */
        std::string get_dyn_seg; 	/*!< Detailed description after the member */

	void ImportSettings();
	void Initialize();
public:

	SegmentDynObject();
        ~SegmentDynObject();
        cv::Mat GetSegmentation(cv::Mat &image, std::string dir="no_save", std::string rgb_name="no_file");
};


}

#endif
