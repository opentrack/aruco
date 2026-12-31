#include "adaptivethreshold.hpp"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cstdlib>
#include <utility>
#if defined __SSE2__ || defined _M_X64 || defined _M_IX86_FP && _M_IX86_FP >= 2
#   include <emmintrin.h>
#   define ARUCO_HAS_SSE2
#endif

namespace aruco {

namespace {

#ifdef ARUCO_HAS_SSE2
__m128i loadUnaligned(const void* ptr)
{
    return _mm_loadu_si128((const __m128i*)ptr);
}

void storeUnaligned(void* ptr, __m128i value)
{
    _mm_storeu_si128((__m128i*)ptr, value);
}
#endif

// Moves the window that each column's sum covers down by a row.
template<typename T>
void updateColumnSums(T* columnSums, const uchar* added, const uchar* removed, int cols)
{
    int x = 0;
#ifdef ARUCO_HAS_SSE2
    const __m128i zero = _mm_setzero_si128();
    for (; x + 16 <= cols; x += 16)
    {
        const __m128i a = loadUnaligned(added + x), r = loadUnaligned(removed + x);
        const __m128i lo = _mm_sub_epi16(_mm_unpacklo_epi8(a, zero), _mm_unpacklo_epi8(r, zero));
        const __m128i hi = _mm_sub_epi16(_mm_unpackhi_epi8(a, zero), _mm_unpackhi_epi8(r, zero));
        T* const sums = columnSums + x;
        if constexpr (sizeof(T) == 2)
        {
            storeUnaligned(sums, _mm_add_epi16(loadUnaligned(sums), lo));
            storeUnaligned(sums + 8, _mm_add_epi16(loadUnaligned(sums + 8), hi));
        }
        else
        {
            const auto addTo = [](T* ptr, __m128i signExtended) {
                storeUnaligned(ptr, _mm_add_epi32(loadUnaligned(ptr), signExtended));
            };
            addTo(sums, _mm_srai_epi32(_mm_unpacklo_epi16(lo, lo), 16));
            addTo(sums + 4, _mm_srai_epi32(_mm_unpackhi_epi16(lo, lo), 16));
            addTo(sums + 8, _mm_srai_epi32(_mm_unpacklo_epi16(hi, hi), 16));
            addTo(sums + 12, _mm_srai_epi32(_mm_unpackhi_epi16(hi, hi), 16));
        }
    }
#endif
    for (; x < cols; x++)
        columnSums[x] = T(columnSums[x] + added[x] - removed[x]);
}

// Stores in prefixSums[i] the sum of the first i values.
void computePrefixSums(const uint32_t* values, uint32_t* prefixSums, int n)
{
    uint32_t sum = 0;
    int i = 0;
#ifdef ARUCO_HAS_SSE2
    __m128i previous = _mm_setzero_si128();
    for (; i + 4 <= n; i += 4)
    {
        __m128i v = loadUnaligned(values + i);
        v = _mm_add_epi32(v, _mm_slli_si128(v, 4));
        v = _mm_add_epi32(v, _mm_slli_si128(v, 8));
        storeUnaligned(prefixSums + i + 1, _mm_add_epi32(v, previous));
        previous = _mm_add_epi32(previous, _mm_shuffle_epi32(v, _MM_SHUFFLE(3, 3, 3, 3)));
    }
    sum = (uint32_t)_mm_cvtsi128_si32(previous);
#endif
    prefixSums[0] = 0;
    for (; i < n; i++)
    {
        sum += values[i];
        prefixSums[i + 1] = sum;
    }
}

// Both functions named compareWithMean store 255 where the window's mean, rounded to nearest, is at least
// src + delta, and 0 elsewhere. offset is area*delta - area/2.

void compareWithMean(const uchar* src, const uint32_t* prefixSums, uchar* dst, int cols, int windowSize, int offset)
{
    const int area = windowSize * windowSize;
    const uint32_t* const prefixSumsAfter = prefixSums + windowSize;
    int x = 0;
#ifdef ARUCO_HAS_SSE2
    const __m128i zero = _mm_setzero_si128(), areas = _mm_set1_epi32(area), offsets = _mm_set1_epi32(offset - 1);
    for (; x + 16 <= cols; x += 16)
    {
        const __m128i s = loadUnaligned(src + x);
        const __m128i lo = _mm_unpacklo_epi8(s, zero), hi = _mm_unpackhi_epi8(s, zero);
        const auto compare = [&](__m128i pixels, int i) {
            const __m128i sum = _mm_sub_epi32(loadUnaligned(prefixSumsAfter + i), loadUnaligned(prefixSums + i));
            return _mm_cmpgt_epi32(sum, _mm_add_epi32(_mm_madd_epi16(pixels, areas), offsets));
        };
        const __m128i a = compare(_mm_unpacklo_epi16(lo, zero), x), b = compare(_mm_unpackhi_epi16(lo, zero), x + 4);
        const __m128i c = compare(_mm_unpacklo_epi16(hi, zero), x + 8), d = compare(_mm_unpackhi_epi16(hi, zero), x + 12);
        storeUnaligned(dst + x, _mm_packs_epi16(_mm_packs_epi32(a, b), _mm_packs_epi32(c, d)));
    }
#endif
    for (; x < cols; x++)
        dst[x] = area * src[x] + offset <= (int)(prefixSumsAfter[x] - prefixSums[x]) ? 255 : 0;
}

// area*src + offset has to fit in uint16_t. columnSums starts at the first pixel's window.
template<int... I>
void compareWithMean(const uchar* src, const uint16_t* columnSums, uchar* dst, int cols, int offset, std::integer_sequence<int, I...>)
{
    constexpr int area = sizeof...(I) * sizeof...(I);
    int x = 0;
#ifdef ARUCO_HAS_SSE2
    const __m128i zero = _mm_setzero_si128(), areas = _mm_set1_epi16((short)area), offsets = _mm_set1_epi16((short)offset);
    for (; x + 16 <= cols; x += 16)
    {
        const __m128i s = loadUnaligned(src + x);
        const auto compare = [&](__m128i pixels, const uint16_t* sums) {
            __m128i sum = zero;
            ((sum = _mm_add_epi16(sum, loadUnaligned(sums + I))), ...);
            const __m128i minSum = _mm_add_epi16(_mm_mullo_epi16(pixels, areas), offsets);
            return _mm_cmpeq_epi16(_mm_subs_epu16(minSum, sum), zero);
        };
        const __m128i lo = compare(_mm_unpacklo_epi8(s, zero), columnSums + x);
        const __m128i hi = compare(_mm_unpackhi_epi8(s, zero), columnSums + x + 8);
        storeUnaligned(dst + x, _mm_packs_epi16(lo, hi));
    }
#endif
    for (; x < cols; x++)
        dst[x] = area * src[x] + offset <= (columnSums[x + I] + ...) ? 255 : 0;
}

// Calls compareRow(y, columnSums) for each row, with columnSums starting at the first pixel's window.
template<typename T, typename F>
void forEachRow(const cv::Mat& img, int radius, std::vector<T>& buffer, F&& compareRow)
{
    const int rows = img.rows, cols = img.cols, numPadded = cols + 2*radius;

    if (buffer.size() < (size_t)numPadded)
        buffer.resize((size_t)numPadded);
    T* const padded = buffer.data();
    T* const columnSums = padded + radius;

    // The rows and columns past the image's edges repeat the ones at the edges.
    std::fill_n(padded, numPadded, T(0));
    for (int i = -radius; i <= radius; i++)
    {
        const uchar* const row = img.ptr(std::clamp(i, 0, rows - 1));
        for (int x = 0; x < cols; x++)
            columnSums[x] = T(columnSums[x] + row[x]);
    }

    for (int y = 0; y < rows; y++)
    {
        std::fill_n(padded, radius, columnSums[0]);
        std::fill_n(columnSums + cols, radius, columnSums[cols - 1]);
        compareRow(y, padded);
        updateColumnSums(columnSums, img.ptr(std::min(y + radius + 1, rows - 1)), img.ptr(std::max(y - radius, 0)), cols);
    }
}

} // namespace

void AdaptiveThreshold::apply(const cv::Mat& img, cv::Mat& out, int windowSize, double delta)
{
    CV_Assert(img.type() == CV_8UC1 && windowSize % 2 == 1);
    out.create(img.rows, img.cols, CV_8UC1);
    if (img.empty())
        return;

    // _mm_madd_epi16 multiplies by the window's area as a 16-bit signed number.
    constexpr int maxWindowSize = 181;
    if (img.datastart == out.datastart || windowSize > maxWindowSize || std::abs(delta) > 255)
        cv::adaptiveThreshold(img, out, 255, cv::ADAPTIVE_THRESH_MEAN_C, cv::THRESH_BINARY_INV, windowSize, delta);
    else
        applyWithoutAllocating(img, out, windowSize, cvFloor(delta));
}

void AdaptiveThreshold::applyWithoutAllocating(const cv::Mat& img, cv::Mat& out, int windowSize, int delta)
{
    const int radius = windowSize / 2, area = windowSize * windowSize, offset = area * delta - area / 2;

    const auto apply16 = [&](auto windowIndices) {
        forEachRow(img, radius, columnSums16, [&](int y, const uint16_t* columnSums) {
            compareWithMean(img.ptr(y), columnSums, out.ptr(y), img.cols, offset, windowIndices);
        });
    };

    if (offset >= 0 && area * 255 + offset <= UINT16_MAX)
        switch (windowSize)
        {
        case 3: apply16(std::make_integer_sequence<int, 3>{}); return;
        case 5: apply16(std::make_integer_sequence<int, 5>{}); return;
        case 7: apply16(std::make_integer_sequence<int, 7>{}); return;
        case 9: apply16(std::make_integer_sequence<int, 9>{}); return;
        case 11: apply16(std::make_integer_sequence<int, 11>{}); return;
        case 13: apply16(std::make_integer_sequence<int, 13>{}); return;
        case 15: apply16(std::make_integer_sequence<int, 15>{}); return;
        default: break;
        }

    if (prefixSums.size() < (size_t)(img.cols + windowSize))
        prefixSums.resize((size_t)(img.cols + windowSize));
    forEachRow(img, radius, columnSums32, [&](int y, const uint32_t* columnSums) {
        computePrefixSums(columnSums, prefixSums.data(), img.cols + 2*radius);
        compareWithMean(img.ptr(y), prefixSums.data(), out.ptr(y), img.cols, windowSize, offset);
    });
}

}
