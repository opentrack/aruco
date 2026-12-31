#include "contours.hpp"

#include <algorithm>
#include <bit>
#include <cstdint>
#include <cstring>
#if defined __SSE2__ || defined _M_X64 || defined _M_IX86_FP && _M_IX86_FP >= 2
#   include <emmintrin.h>
#   define ARUCO_HAS_SSE2
#endif

namespace aruco {

// Border following after S. Suzuki and K. Abe, "Topological Structural Analysis of Digitized Binary Images
// by Border Following", 1985. It gives the same points in the same order as cv::findContours.

namespace {

enum : unsigned char
{
    Foreground = 1,
    OnBorder   = 0x10, // a border that was followed contains the pixel
    EastPassed = 0x20, // and passed between it and the background pixel to its right
};

// Counterclockwise from east. y points down.
constexpr int dirX[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
constexpr int dirY[8] = { 0, -1, -1, -1, 0, 1, 1, 1 };

// For the direction of the last move and the set of foreground neighbors, holds the direction of the next
// move in the low 3 bits, and the flags to set in the pixel.
struct MoveTable
{
    unsigned char moves[8][256] {};

    constexpr MoveTable()
    {
        for (unsigned lastDir = 0; lastDir < 8; lastDir++)
            for (unsigned neighbors = 1; neighbors < 256; neighbors++)
            {
                // The neighbor just before this one was background as seen from the last pixel.
                const unsigned first = (lastDir + 6) % 8;
                unsigned dir = first, flags = OnBorder;
                if (first == 1)
                    flags |= EastPassed;
                while (!(neighbors >> dir & 1))
                {
                    if (dir == 0)
                        flags |= EastPassed;
                    dir = (dir + 1) % 8;
                }
                moves[lastDir][neighbors] = (unsigned char)(dir | flags);
            }
    }
};

constexpr MoveTable moveTable;

inline unsigned getForegroundNeighbors(const unsigned char* p, ptrdiff_t stride)
{
    const unsigned char *up = p - stride, *down = p + stride;
    return unsigned((p[1] & 1)        | (up[1] & 1) << 1    | (up[0] & 1) << 2   | (up[-1] & 1) << 3 |
                    (p[-1] & 1) << 4  | (down[-1] & 1) << 5 | (down[0] & 1) << 6 | (down[1] & 1) << 7);
}

// Sets each of the n pixels in dst to Foreground where src isn't 0, and to 0 elsewhere.
void copyForeground(const unsigned char* src, unsigned char* dst, int n)
{
    int x = 0;
#ifdef ARUCO_HAS_SSE2
    const __m128i foreground = _mm_set1_epi8(Foreground);
    for (; x + 16 <= n; x += 16)
        _mm_storeu_si128((__m128i*)(dst + x), _mm_min_epu8(_mm_loadu_si128((const __m128i*)(src + x)), foreground));
#endif
    for (; x < n; x++)
        dst[x] = src[x] ? Foreground : 0;
}

// Returns a bit for each of 64 pixels, set where only one of the pixel and its left neighbor is foreground.
uint64_t findForegroundChanges(const unsigned char* pixels)
{
    uint64_t changes = 0;
#ifdef ARUCO_HAS_SSE2
    for (int i = 0; i < 64; i += 16)
    {
        const __m128i current = _mm_loadu_si128((const __m128i*)(pixels + i));
        const __m128i left = _mm_loadu_si128((const __m128i*)(pixels + i - 1));
        // _mm_movemask_epi8 takes the highest bit of each byte.
        const __m128i highestBits = _mm_slli_epi16(_mm_xor_si128(current, left), 7);
        changes |= (uint64_t)(unsigned)_mm_movemask_epi8(highestBits) << i;
    }
#else
    for (int i = 0; i < 64; i++)
        changes |= (uint64_t)((pixels[i] ^ pixels[i - 1]) & Foreground) << i;
#endif
    return changes;
}

} // namespace

// Returns the number of points on the border. Stores no more than maxSize of them.
int ContourFinder::followBorder(unsigned char* start, cv::Point pt, unsigned lastDir, ptrdiff_t stride, size_t offset, int maxSize)
{
    if (points.size() < offset + (size_t)maxSize)
        points.resize(std::max(points.size() * 2, offset + (size_t)maxSize));
    cv::Point* const out = points.data() + offset;

    const unsigned neighbors = getForegroundNeighbors(start, stride);
    if (!neighbors)
    {
        *start |= OnBorder | EastPassed;
        if (maxSize > 0)
            out[0] = pt;
        return 1;
    }
    else
    {
        ptrdiff_t moves[8];
        for (int i = 0; i < 8; i++)
            moves[i] = dirY[i] * stride + dirX[i];

        unsigned char* p = start;
        unsigned move = moveTable.moves[lastDir][neighbors];
        const unsigned firstDir = move & 7;
        *p |= move & ~7u;

        int size = 0;
        do
        {
            const unsigned dir = move & 7;
            if (size < maxSize)
                out[size] = pt;
            size++;
            p += moves[dir];
            pt.x += dirX[dir];
            pt.y += dirY[dir];
            move = moveTable.moves[dir][getForegroundNeighbors(p, stride)];
            *p |= move & ~7u;
        }
        while (p != start || (move & 7) != firstDir);

        return size;
    }
}

void ContourFinder::find(const cv::Mat& img, int minSize, int maxSize)
{
    CV_Assert(img.type() == CV_8UC1);
    contours.clear();
    maxSize = std::max(maxSize, 0);

    // A border one pixel wide, and rows of a multiple of 64 pixels for findForegroundChanges().
    const size_t stride = ((size_t)img.cols + 2 + 63) & ~(size_t)63;
    if (pixels.size() < stride * ((size_t)img.rows + 2))
        pixels.resize(stride * ((size_t)img.rows + 2));
    std::memset(pixels.data(), 0, stride);
    for (int y = 0; y < img.rows; y++)
    {
        unsigned char* const dst = pixels.data() + stride * ((size_t)y + 1);
        dst[0] = 0;
        copyForeground(img.ptr<unsigned char>(y), dst + 1, img.cols);
        std::memset(dst + img.cols + 1, 0, stride - (size_t)img.cols - 1);
    }
    std::memset(pixels.data() + stride * ((size_t)img.rows + 1), 0, stride);

    size_t offset = 0;
    auto addContour = [&](unsigned char* p, int x, int y, unsigned lastDir) {
        const int size = followBorder(p, {x, y}, lastDir, (ptrdiff_t)stride, offset, maxSize);
        if (minSize < size && size < maxSize)
        {
            contours.push_back({offset, size});
            offset += (size_t)size;
        }
    };

    for (int y = 0; y < img.rows; y++)
    {
        unsigned char* const row = pixels.data() + stride * ((size_t)y + 1);
        for (size_t i = 0; i < stride; i += 64)
        {
            for (uint64_t changes = findForegroundChanges(row + i); changes; changes &= changes - 1)
            {
                unsigned char* const p = row + i + std::countr_zero(changes);
                const int x = int(p - row) - 1;
                if (*p & Foreground)
                {
                    // The search for the first move starts southwest of an outer border's first pixel.
                    if (!(*p & OnBorder))
                        addContour(p, x, y, 7);
                }
                else if (!(p[-1] & EastPassed))
                    // It starts northeast of a hole border's first pixel.
                    addContour(p - 1, x - 1, y, 3);
            }
        }
    }

    std::reverse(contours.begin(), contours.end());
}

// The Ramer-Douglas-Peucker algorithm, then OpenCV's removal of vertices on almost straight lines.
// It follows approxPolyDP_() in OpenCV's approx.cpp step by step. That file has this notice:
//
//                        Intel License Agreement
//                For Open Source Computer Vision Library
//
// Copyright (C) 2000, Intel Corporation, all rights reserved.
// Third party copyrights are property of their respective owners.
//
// Redistribution and use in source and binary forms, with or without modification,
// are permitted provided that the following conditions are met:
//
//   * Redistribution's of source code must retain the above copyright notice,
//     this list of conditions and the following disclaimer.
//
//   * Redistribution's in binary form must reproduce the above copyright notice,
//     this list of conditions and the following disclaimer in the documentation
//     and/or other materials provided with the distribution.
//
//   * The name of Intel Corporation may not be used to endorse or promote products
//     derived from this software without specific prior written permission.
//
// This software is provided by the copyright holders and contributors "as is" and
// any express or implied warranties, including, but not limited to, the implied
// warranties of merchantability and fitness for a particular purpose are disclaimed.
// In no event shall the Intel Corporation or contributors be liable for any direct,
// indirect, incidental, special, exemplary, or consequential damages
// (including, but not limited to, procurement of substitute goods or services;
// loss of use, data, or profits; or business interruption) however caused
// and on any theory of liability, whether in contract, strict liability,
// or tort (including negligence or otherwise) arising in any way out of
// the use of this software, even if advised of the possibility of such damage.

void approximatePolygon(const cv::Point* points, int numPoints, double epsilon,
                        std::vector<cv::Range>& stack, std::vector<cv::Point>& polygon)
{
    polygon.clear();
    stack.clear();
    if (numPoints <= 0)
        return;

    const double maxDist2 = epsilon * epsilon;

    // Cut the contour in two at a point and the point farthest from it.
    int from = 0, to = 0;
    int farthestDist2 = 0;
    for (int i = 0; i < 3; i++)
    {
        from = to;
        farthestDist2 = 0;
        const cv::Point pt = points[from];
        auto findFarthest = [&](int begin, int end) {
            for (int k = begin; k < end; k++)
            {
                const int dx = points[k].x - pt.x, dy = points[k].y - pt.y, dist2 = dx*dx + dy*dy;
                if (dist2 > farthestDist2)
                {
                    farthestDist2 = dist2;
                    to = k;
                }
            }
        };
        findFarthest(from + 1, numPoints);
        findFarthest(0, from);
    }

    if (farthestDist2 <= maxDist2)
        polygon.push_back(points[from]);
    else
    {
        stack.push_back({to, from});
        stack.push_back({from, to});
    }

    while (!stack.empty())
    {
        const cv::Range range = stack.back();
        stack.pop_back();
        const cv::Point a = points[range.start], b = points[range.end];
        const double dx = b.x - a.x, dy = b.y - a.y, length2 = dx*dx + dy*dy;
        // Squared distances to the line segment from a to b, times length2.
        double farthest = 0;
        int split = -1;
        auto findFarthest = [&](int begin, int end) {
            for (int k = begin; k < end; k++)
            {
                const cv::Point pt = points[k];
                const int ax = pt.x - a.x, ay = pt.y - a.y;
                const double projection = ax*dx + ay*dy;
                double dist;
                if (projection < 0)
                    dist = (ax*ax + ay*ay) * length2;
                else if (projection > length2)
                {
                    const int bx = pt.x - b.x, by = pt.y - b.y;
                    dist = (bx*bx + by*by) * length2;
                }
                else
                {
                    const double cross = ay*dx - ax*dy;
                    dist = cross * cross;
                }
                if (dist > farthest)
                {
                    farthest = dist;
                    split = k;
                }
            }
        };
        if (range.start < range.end)
            findFarthest(range.start + 1, range.end);
        else
        {
            findFarthest(range.start + 1, numPoints);
            findFarthest(0, range.end);
        }

        if (farthest > maxDist2 * length2)
        {
            stack.push_back({split, range.end});
            stack.push_back({range.start, split});
        }
        else
            polygon.push_back(a);
    }

    // Drop the vertices that lie almost on the line between their neighbors.
    const int numVertices = (int)polygon.size();
    int numLeft = numVertices, numWritten = 0;
    cv::Point last = polygon[(size_t)numVertices - 1], pt = polygon[0];
    for (int i = 0; i < numVertices && numLeft > 2; i++)
    {
        const cv::Point next = polygon[(size_t)((i + 1) % numVertices)];
        const double dx = next.x - last.x, dy = next.y - last.y;
        const double cross = (pt.x - last.x)*dy - (pt.y - last.y)*dx;
        const int dot = (pt.x - last.x)*(next.x - pt.x) + (pt.y - last.y)*(next.y - pt.y);
        if (cross*cross <= .5*maxDist2*(dx*dx + dy*dy) && (dx != 0 || dy != 0) && dot >= 0)
        {
            // The vertex after a dropped one always stays.
            numLeft--;
            last = next;
            i++;
            pt = polygon[(size_t)((i + 1) % numVertices)];
        }
        else
        {
            last = pt;
            pt = next;
        }
        polygon[(size_t)numWritten++] = last;
    }
    polygon.resize((size_t)numLeft);
}

}
