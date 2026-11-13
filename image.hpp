#pragma once
#include <cstdint>
#include <vector>

struct Point {
    float x, y, z;
    float intensity;
    std::uint16_t ring;
    double timestamp;
};


class Image {
public:
    Image(int rings, int cols);

    void set(int ring, int col, const Point& p);
    const Point& at(int ring, int col) const;
    bool valid(int ring, int col) const;
    void clear();

    int rings() const { return rings_; }
    int cols() const { return cols_; }

private:
    int index(int ring, int col) const;

    int rings_, cols_;
    std::vector<Point> data_;
};
