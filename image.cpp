#include "image.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace {
const Point kEmpty{std::numeric_limits<float>::quiet_NaN(),
                   std::numeric_limits<float>::quiet_NaN(),
                   std::numeric_limits<float>::quiet_NaN(), 0.0f, 0, 0.0};
}

Image::Image(int rings, int cols) : rings_(rings), cols_(cols) {
    if (rings <= 0 || cols <= 0)
        throw std::invalid_argument("Image dimensions must be positive");
    data_.assign(static_cast<std::size_t>(rings) * cols, kEmpty);
}

int Image::index(int ring, int col) const {
    assert(ring >= 0 && ring < rings_ && col >= 0 && col < cols_);
    return ring * cols_ + col;
}

void Image::set(int ring, int col, const Point& p) { data_[index(ring, col)] = p; }

const Point& Image::at(int ring, int col) const { return data_[index(ring, col)]; }

bool Image::valid(int ring, int col) const {
    const Point& p = at(ring, col);
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

void Image::clear() { std::fill(data_.begin(), data_.end(), kEmpty); }
