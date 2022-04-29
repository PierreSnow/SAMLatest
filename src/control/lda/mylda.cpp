// Error / debug handling
#ifndef DEBUG
#define QT_NO_DEBUG_OUTPUT
#endif
#//include <QCoreApplication>
#include "utils/log/log.h"
#include <algorithm>

#include "mylda.h"


/**
 * \brief Removes duplicate elements in a given vector. (FROM OPENCV)
 */
template<typename _Tp>
inline std::vector<_Tp> remove_dups(const std::vector<_Tp>& src) {
    typedef typename std::set<_Tp>::const_iterator constSetIterator;
    typedef typename std::vector<_Tp>::const_iterator constVecIterator;
    std::set<_Tp> set_elems;
    for (constVecIterator it = src.begin(); it != src.end(); ++it)
        set_elems.insert(*it);
    std::vector<_Tp> elems;
    for (constSetIterator it = set_elems.begin(); it != set_elems.end(); ++it)
        elems.push_back(*it);
    return elems;
}

/**
 * \brief MyLDA::MyLDA Constructor
 */
MyLDA::MyLDA() {
    _stdDist = 0;
    _meanDist = 0;
    _maxDist = 0;
}

/**
 * \brief MyLDA::MyLDA Create and compute LDA
 * \param src Labeled data
 * \param labels Associated labels
 */
MyLDA::MyLDA(InputArrayOfArrays src, InputArray labels)
{
    this->computeMyLDA(src,labels);
}

/**
 * \brief MyLDA::computeMyLDA
 * \param src Labeled data
 * \param labels Associated labels
 */
void MyLDA::computeMyLDA(InputArrayOfArrays src, InputArray labels) {
    Mat _src = src.getMat().clone();
    std::vector<int> _labels;
    // safely copy the labels
    {
        Mat tmp = labels.getMat();
        for(unsigned int i = 0; i < tmp.total(); i++) {
            _labels.push_back(tmp.at<int>(i));
        }
    }

    debug("### MYLDA : Eigenvectors computation...");
    this->compute(_src, _labels);

    debug("### MYLDA : Compute centroids");
    // turn into row sampled matrix
    Mat data;
    // ensure working matrix is double precision
    _src.convertTo(data, CV_64FC1);

    // maps the labels, so they're ascending: [0,1,...,C]
    std::vector<int> mapped_labels(_labels.size());
    _num2label = remove_dups(_labels);

    for (int i = 0; i < (int)_num2label.size(); i++)
        _label2num[_num2label[i]] = i;
    for (size_t i = 0; i < _labels.size(); i++)
        mapped_labels[i] = _label2num[_labels[i]];

    // number of unique labels
    int C = (int)_num2label.size();
    // Store value
    _C = C;

    // Allocate memory to store relevant data for discriminant functions computation
    Mat ordered_samples[C];
    std::vector<int> num_samples(C, 0);
    _projectedCentroids = new std::vector<double>[C];
    _projectedNormalizedCentroids = new std::vector<double>[C];
    for(int i=0; i<_C ; i++) {
        _projectedCentroids[i] = std::vector<double>(_C-1);
        _projectedNormalizedCentroids[i] = std::vector<double>(_C-1);
    }

    _maxDist = 0;
    std::vector<double> centroidK(data.cols);
    for(int i=0; i<data.cols; i++)
        centroidK[i] = 0;
    _covMatINVi = new Mat[C];
    _covMati = new Mat[C];

    // Extract samples depending on their labels
    for(int iClass=0 ; iClass<C; iClass++) {
        for(size_t i=0; i < _labels.size(); i++) {
            if(_label2num[_labels[i]] == iClass) {
                ordered_samples[iClass].push_back(data.row(i));
                num_samples[iClass]++;
            }
        }
    }
    std::cout << "centroid computation... "<< std::endl ;

    // Compute centroids and standard deviation
    for(int iClass=0 ; iClass < _C; iClass++) {
        for(int i=0; i < num_samples[iClass]; i++) {
            std::vector<double> tmp(ordered_samples[iClass].row(i));
            transform(centroidK.begin(), centroidK.end(), tmp.begin(), centroidK.begin(), std::plus<double>());

        }
        transform(centroidK.begin(), centroidK.end(), centroidK.begin(), bind1st(std::multiplies<double>(),1./num_samples[iClass]));
        {
            Mat tmp = this->project(centroidK).clone();
            for(unsigned int i = 0; i < tmp.total(); i++) {
                _projectedCentroids[iClass][i] = tmp.at<double>(i);
            }
        }
    }

    // Compute mean and max of distances
    double meanDist = 0.;
    double maxDist = 0.;
    int nbOfDist = 0;
    for(int i=0 ; i<_C ; i++) {
        for(int j=i+1 ; j<_C ; j++) {
            double tmpDist = getDistanceBetweenCentroids(i,j);
            meanDist += tmpDist;
            nbOfDist++;
            if(tmpDist > maxDist)
                maxDist = tmpDist;
        }
    }

    meanDist = meanDist / nbOfDist;
    _maxDist = maxDist;
    _meanDist = meanDist;

    // Compute std dev
    double stdDist = 0.;
    for(int i=0 ; i<_C ; i++) {
        for(int j=i+1 ; j<_C ; j++) {
            double tmpDist = getDistanceBetweenCentroids(i,j);
            stdDist += (tmpDist - meanDist)*(tmpDist - meanDist);
        }
    }

    stdDist = stdDist / nbOfDist;
    stdDist = sqrt(stdDist);
    _stdDist = stdDist;

    // "Normalized" distance BETWEEN centroids, applied to centroids (mmmmm ?)
    for(int i=0 ; i<_C; i++) {
        for(int k=0 ; k<_C-1 ; k++) {
            _projectedNormalizedCentroids[i][k] = (_projectedCentroids[i])[k] / _maxDist;
        }
    }

    // Compute inverted covariance matrix for samples in projected space, and get the mean of each
    for(int i=0; i<C; i++) {
        calcCovarMatrix(this->project(ordered_samples[i]), _covMatINVi[i], _projectedCentroids[i], CV_COVAR_NORMAL | CV_COVAR_SCALE | CV_COVAR_ROWS, CV_64FC1);   /// PROJECTED
        invert(_covMatINVi[i], _covMatINVi[i]);
    }

    // Init old results
    _oldLabelResults = std::vector<int>(numOldValues, 0);
    _oldBrutLabelResults = std::vector<int>(numOldValues, 0);
    _oldDistancesResults = new std::vector<double>[_C];
    for(int i=0; i<_C ; i++) {
        _oldDistancesResults[i] = std::vector<double>(numOldValues,0.);
    }
}

/**
 * \brief MyLDA::getDistanceBetweenCentroids
 * \param class1
 * \param class2
 * \return guess
 */
double MyLDA::getDistanceBetweenCentroids(int class1, int class2) {
    double disc = 0.0;
    for(unsigned int k=0; k<_projectedCentroids[class1].size(); k++)
        disc += (_projectedCentroids[class1][k] - _projectedCentroids[class2][k]) * (_projectedCentroids[class1][k] - _projectedCentroids[class2][k]);
    return sqrt(disc);
}

/**
 * \brief MyLDA::getDistanceBetweenNormalizedCentroids
 * \param class1
 * \param class2
 * \return
 */
double MyLDA::getDistanceBetweenNormalizedCentroids(int class1, int class2) {
    double disc = 0.0;
    for(unsigned int k=0; k<_projectedNormalizedCentroids[class1].size(); k++)
        disc += (_projectedNormalizedCentroids[class1][k] - _projectedNormalizedCentroids[class2][k]) * (_projectedNormalizedCentroids[class1][k] - _projectedNormalizedCentroids[class2][k]);
    return sqrt(disc);
}

/**
* \brief MyLDA::computeDiscriminantFunctions Compute all discriminent values for classification
* \param features Vector of features to classify
* \return filtered detected class + detected class + all discriminent values : [filt(class) ; class ; discriminentValueClass[0] ; discriminentValueClass[1] ; ... ; discriminentValueClass[C-1] ]
*/
std::vector<double> MyLDA::computeDiscriminantFunctions(std::vector<double> features) {

    std::vector<double> returnVector (_C + 2);
    std::vector<double> projectedInput = this->project(features);
    std::vector<double> projectedNormalizedInput (_C-1 ) ;
    for(int k=0 ; k<_C-1 ; k++)
        projectedNormalizedInput[k] = projectedInput[k] / _maxDist;

    // Create types of input vector for computation
    int detectedClass = -7742;
    double minDisc = 1000000.0;

    // Compute value of discriminant function for each class
    for(int iClass=0; iClass<_C ; iClass++) {
        // Compute new distances
        double disc = 0;

        /*******************/
        /** USED DISTANCE **/
        /*******************/

        /* Euclidian distance */
        for(unsigned int k=0; k<projectedInput.size(); k++) {
            disc += (projectedNormalizedInput[k] - _projectedNormalizedCentroids[iClass][k]) * (projectedNormalizedInput[k] - _projectedNormalizedCentroids[iClass][k]);
        }
        disc = sqrt( disc );

        /* EigenValue distance */
        //        double eigenSum = 0;
        //        for(unsigned int k=0; k<projectedInput.size(); k++) {
        //            eigenSum += this->eigenvalues().at<double>(k);
        //        }
        //        for(unsigned int k=0; k<projectedInput.size(); k++) {
        //            disc += ( this->eigenvalues().at<double>(k) / eigenSum ) * ( this->eigenvalues().at<double>(k) / eigenSum ) * (projectedNormalizedInput[k] - _projectedNormalizedCentroids[iClass][k]) * (projectedNormalizedInput[k] - _projectedNormalizedCentroids[iClass][k]);
        //        }
        //        disc = sqrt( disc );

        /* Cosine distance */
        //        double xy_k = 0;
        //        double xk_2 = 0;
        //        double yk_2 = 0;
        //        for(int k=0; k<projectedInput.size(); k++) {
        //            xy_k += (projectedInput[k] * _projectedCentroids[iClass][k]);
        //            xk_2 += projectedInput[k] * projectedInput[k];
        //            yk_2 += _projectedCentroids[iClass][k] * _projectedCentroids[iClass][k];
        //        }
        //        disc = 1 - xy_k / (sqrt(xk_2) * sqrt(yk_2));

        /* Mahalanobis distance */
        //                vector<double> diffVector(projectedInput.size());
        //                transform(projectedInput.begin(), projectedInput.end(), _projectedCentroids[iClass].begin(), diffVector.begin(), std::minus<double>());  // (x - mu)
        //                vector<double> tmpVector(projectedInput.size());
        //                Mat tmpMat = _covMatINVi[iClass] * Mat(diffVector, false); // sigma-1 * (x - mu)
        //                tmpMat.copyTo( Mat(tmpVector, false) );
        //                disc = inner_product(diffVector.begin(), diffVector.end(), tmpVector.begin(), 0);  // (x - mu)t * sigma-1 * (x - mu)

        returnVector[iClass + 2] = disc;

        // Update old distances values
        for(int i=numOldValues-1 ; i>0 ; i--) {
            _oldDistancesResults[iClass][i] = _oldDistancesResults[iClass][i-1];
        }
        _oldDistancesResults[iClass][0] = disc;

        // Check if min distance --> update label
        if(disc < minDisc) {
            minDisc = disc;
            detectedClass = _num2label[iClass];
        }
    }

    // Update old brut label values
    for(int i=numOldValues-1 ; i>0 ; i--) {
        _oldBrutLabelResults[i] = _oldBrutLabelResults[i-1];
    }
    _oldBrutLabelResults[0] = detectedClass;

    // Label filter
    int filteredDetectedClass = _labelFilter(detectedClass);

    returnVector[0] = (double) filteredDetectedClass;
    returnVector[1] = (double) detectedClass;

    // Update old label values
    for(int i=numOldValues-1 ; i>0 ; i--) {
        _oldLabelResults[i] = _oldLabelResults[i-1];
    }
    _oldLabelResults[0] = filteredDetectedClass;

    return returnVector;
}

/**
 * \brief MyLDA::getCoordinatesOfCentroid
 * \param centroidClass
 * \return
 */
std::vector<double>  MyLDA::getCoordinatesOfCentroid(int centroidClass) {
    return _projectedCentroids[centroidClass];
}

/**
 * \brief MyLDA::getCoordinatesOfNormalizedCentroid
 * \param centroidClass
 * \return
 */
std::vector<double>  MyLDA::getCoordinatesOfNormalizedCentroid(int centroidClass) {
    return _projectedNormalizedCentroids[centroidClass];
}

/**
 * \brief MyLDA::_labelFilter Homemade filter using old distances values
 * \param inLabel input label
 * \return filtered label
 */
int MyLDA::_labelFilter(int inLabel) {
    int outLabel = -7;

    // Get 2nd min dist
    double min2Disc = 1000000.0;
    for(int i=0 ; i<_C ; i++) {
        double disc = _oldDistancesResults[i][0];
        if(disc < min2Disc && _num2label[i] != inLabel) {
            min2Disc = disc;
        }
    }
    // Check if n-2 was the min dist
    bool wasLabeled = true;
    for(int iClass=0 ; iClass<_C ; iClass++) {
        if(_oldDistancesResults[iClass][1] < _oldDistancesResults[_label2num[inLabel]][1])
            wasLabeled = false;
    }

    if(min2Disc - _oldDistancesResults[_label2num[inLabel]][0] > 0.1 && wasLabeled) {
        outLabel = inLabel;
    } else {
        if(inLabel == 0) {
            outLabel = inLabel;
        }
        else {
            // Check if last 2 labels asked are 0
            bool areOldLabelsNull = true;
            for(int i=0; i<2 ; i++) {
                if(_oldLabelResults[i] != 0) {
                    areOldLabelsNull = false;
                }
            }
            if(areOldLabelsNull) {
                outLabel = 0;
            }
            else {
                // Check if last 7 labels are the same (and not zero cause we're here...)
                bool areOldLabelsEquals = true;
                for(int i=1 ; i<7 ; i++) {
                    if(_oldLabelResults[i] != _oldLabelResults[0]) {
                        areOldLabelsEquals = false;
                    }
                }
                if(areOldLabelsEquals) {
                    outLabel = _oldLabelResults[0];
                }
                else {
                    outLabel = inLabel;
                }
            }
        }
    }
    return outLabel;
}
