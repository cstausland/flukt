#pragma once

#include <complex>
#include <cstddef>
#include <vector>

namespace flukt {

/// A dense matrix of doubles, stored row by row. For the analysis tools (linearization,
/// sensitivities); the equations of motion use the fixed-size Vec3 and Mat3.
class Matrix {
public:
    Matrix() = default;
    Matrix(std::size_t rows, std::size_t cols, double value = 0.0)
        : rows_(rows), cols_(cols), data_(rows * cols, value) {}

    static Matrix identity(std::size_t n);

    std::size_t rows() const noexcept { return rows_; }
    std::size_t cols() const noexcept { return cols_; }
    bool empty() const noexcept { return data_.empty(); }

    double& operator()(std::size_t r, std::size_t c) noexcept { return data_[r * cols_ + c]; }
    double operator()(std::size_t r, std::size_t c) const noexcept { return data_[r * cols_ + c]; }
    /// The values, row by row.
    const std::vector<double>& data() const noexcept { return data_; }
    std::vector<double>& data() noexcept { return data_; }

private:
    std::size_t rows_ = 0;
    std::size_t cols_ = 0;
    std::vector<double> data_;
};

Matrix operator*(const Matrix& a, const Matrix& b);
Matrix operator+(const Matrix& a, const Matrix& b);
Matrix operator-(const Matrix& a, const Matrix& b);
Matrix operator*(double s, const Matrix& a);
Matrix transpose(const Matrix& a);
/// The element-wise absolute values.
Matrix abs(const Matrix& a);
/// The largest absolute value of an element; 0 for an empty matrix.
double max_abs(const Matrix& a);

/// Solves a x = b for x by LU decomposition with partial pivoting; b may have several columns.
/// Throws flukt::Error if a is singular: a pivot no larger than `tolerance` times the largest
/// element. Then `singular_column`, if given, receives the column of a that depends on the
/// ones before it.
Matrix solve(const Matrix& a, const Matrix& b, std::size_t* singular_column = nullptr,
             double tolerance = 1e-14);
Matrix inverse(const Matrix& a);

/// The eigenvalues of a real square matrix, in no particular order: the matrix is balanced,
/// reduced to Hessenberg form by Householder reflections, and its eigenvalues found by the
/// implicitly shifted (Francis double-shift) QR algorithm. Complex eigenvalues come in conjugate
/// pairs. Throws flukt::Error if the iteration does not converge.
std::vector<std::complex<double>> eigenvalues(const Matrix& a);

} // namespace flukt
