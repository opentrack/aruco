#pragma once

#include <opencv2/core.hpp>
#include <vector>

namespace aruco {

struct Contour
{
    size_t offset; // of its first point in ContourFinder::points
    int size;      // number of points
};

class ContourFinder
{
    std::vector<unsigned char> pixels;

    int followBorder(unsigned char* start, cv::Point pt, unsigned lastDir, ptrdiff_t stride, size_t offset, int maxSize);

public:
    std::vector<cv::Point> points;
    std::vector<Contour> contours;

    // Finds the contours cv::findContours returns for RETR_LIST and CHAIN_APPROX_NONE, in the same order,
    // but keeps only those with more than minSize and fewer than maxSize points.
    void find(const cv::Mat& img, int minSize, int maxSize);
};

// Stores in polygon the vertices cv::approxPolyDP returns for a closed contour.
void approximatePolygon(const cv::Point* points, int numPoints, double epsilon,
                        std::vector<cv::Range>& stack, std::vector<cv::Point>& polygon);

}
