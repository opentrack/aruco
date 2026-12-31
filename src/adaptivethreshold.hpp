#pragma once

#include <opencv2/core.hpp>
#include <cstdint>
#include <vector>

namespace aruco {

class AdaptiveThreshold
{
    std::vector<uint16_t> columnSums16;
    std::vector<uint32_t> columnSums32, prefixSums;

    void applyWithoutAllocating(const cv::Mat& img, cv::Mat& out, int windowSize, int delta);

public:
    // Stores in out what cv::adaptiveThreshold does for ADAPTIVE_THRESH_MEAN_C, THRESH_BINARY_INV and 255.
    // windowSize is odd.
    void apply(const cv::Mat& img, cv::Mat& out, int windowSize, double delta);
};

}
