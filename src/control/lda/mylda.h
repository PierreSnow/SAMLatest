#ifndef MYLDA_H
#define MYLDA_H

#include <iostream>
#include <set>
#include "opencv/cxcore.h"

using  namespace cv;
//using  namespace std;

/**
 * \brief The MyLDA class inherits from opencv LDA to implement some extra features used for classification.
 */
class MyLDA : public LDA
{

public:

    enum CLASS {
        CLASS_NULL,
        CLASS_THUMB_DOWN,
        CLASS_THUMB_UP,
        CLASS_FOREFINGER_DOWN,
        CLASS_FOREFINGER_UP,
        CLASS_MIDDLE_FINGER_DOWN,
        CLASS_MIDDLE_FINGER_UP,
        CLASS_RING_FINGER_DOWN,
        CLASS_RING_FINGER_UP,
        CLASS_LITTLEFINGER_DOWN,
        CLASS_LITTLEFINGER_UP,
        CLASS_PINCH_DOWN,
        CLASS_PINCH_UP,
        CLASS_HAND_DOWN,
        CLASS_HAND_UP,
        CLASS_WRIST_IN,
        CLASS_WRIST_OUT,
        CLASS_WRIST_DOWN,
        CLASS_WRIST_UP,
        CLASS_OTHER_1,
        CLASS_OTHER_2,
        CLASS_ELBOW_UP,
        CLASS_ELBOW_DOWN
    };

    MyLDA           ();
    MyLDA           (InputArrayOfArrays src, InputArray labels);
    void            computeMyLDA(InputArrayOfArrays src, InputArray labels);
    std::vector<double>  computeDiscriminantFunctions(std::vector<double> features);
    double          getDistanceBetweenCentroids(int class1, int class2);
    int             getLabelFromNumber(int num) {return _num2label[num];}  // a renforcer (if size > .....)
    int             getNumberFromLabel(int lab) {return _label2num[lab];}  // a renforcer (if size > .....)
    int             getLabelsNumber() {return _C;}
    double          getDistanceBetweenNormalizedCentroids(int class1, int class2);
    std::vector<double>  getCoordinatesOfCentroid(int centroidClass);
    std::vector<double>  getCoordinatesOfNormalizedCentroid(int centroidClass);
    const int       numOldValues = 100;
    std::vector<double>  getOldDistances(int centroidClass) {return _oldDistancesResults[centroidClass];}
    std::vector<int>     getOldLabels() {return _oldLabelResults;}
    Mat             getCovMat(int iClass) {return _covMati[iClass];}

private:
                    // NB : i (in the variable name) = of each class
    std::vector<int>     _num2label;
    std::map<int, int>   _label2num;
    int             _C;                    // Classes number
    std::vector<double>  *_projectedCentroids;  // class centroids in eigen space
    double          _maxDist;
    double          _meanDist;
    double          _stdDist;
    std::vector<double>  *_projectedNormalizedCentroids;
    Mat             *_covMatINVi;          // inverted covariance matrix
    Mat             *_covMati;             // covariance matrix

    std::vector<int>     _oldLabelResults;
    std::vector<int>     _oldBrutLabelResults;
    std::vector<double>  *_oldDistancesResults;
    const int       _oldAreaNum = 2;
    const double    _maxArea = 0.2;
    std::vector<double>  _minDisc;
    std::vector<double>  _min2Disc;

    int             _labelFilter(int inLabel);


};

#endif // MYLDA_H
