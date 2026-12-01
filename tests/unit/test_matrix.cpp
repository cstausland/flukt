// The dense matrices of the analysis tools: products, solving, inverses and eigenvalues.

#include <flukt/core/error.hpp>
#include <flukt/math/matrix.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

using namespace flukt;

namespace {

/// A reproducible matrix of numbers between -1 and 1.
Matrix random_matrix(std::size_t n, std::uint64_t seed) {
    Matrix m(n, n);
    for (double& v : m.data()) {
        seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
        v = static_cast<double>(seed >> 11) * 0x1.0p-53 * 2.0 - 1.0;
    }
    return m;
}

/// The coefficients of det(x I - A), highest power first, by the Faddeev-LeVerrier recursion.
std::vector<double> characteristic(const Matrix& a) {
    const std::size_t n = a.rows();
    std::vector<double> c(n + 1, 0.0);
    c[0] = 1.0;
    Matrix m(n, n);
    for (std::size_t k = 1; k <= n; ++k) {
        m = a * m + c[k - 1] * Matrix::identity(n);
        const Matrix am = a * m;
        double trace = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            trace += am(i, i);
        }
        c[k] = -trace / static_cast<double>(k);
    }
    return c;
}

/// The coefficients of the product of (x - lambda) over the eigenvalues, highest power first.
std::vector<double> from_roots(const std::vector<std::complex<double>>& roots) {
    std::vector<std::complex<double>> c{1.0};
    for (const auto& r : roots) {
        std::vector<std::complex<double>> next(c.size() + 1, 0.0);
        for (std::size_t i = 0; i < c.size(); ++i) {
            next[i] += c[i];
            next[i + 1] -= r * c[i];
        }
        c = next;
    }
    std::vector<double> out;
    for (const auto& v : c) {
        CHECK(std::abs(v.imag()) < 1e-9);
        out.push_back(v.real());
    }
    return out;
}

bool contains(const std::vector<std::complex<double>>& values, std::complex<double> v,
              double tolerance) {
    return std::any_of(values.begin(), values.end(),
                       [&](const auto& x) { return std::abs(x - v) <= tolerance; });
}

} // namespace

TEST_CASE("matrix products, solving and inverses") {
    const Matrix a = random_matrix(5, 1);
    const Matrix b = random_matrix(5, 2);
    const Matrix x = solve(a, b);
    CHECK(max_abs(a * x - b) < 1e-13);
    CHECK(max_abs(a * inverse(a) - Matrix::identity(5)) < 1e-13);
    CHECK(max_abs(transpose(transpose(a)) - a) == 0.0);

    // A singular matrix: its third column is the sum of the first two.
    Matrix s = random_matrix(4, 3);
    for (std::size_t i = 0; i < 4; ++i) {
        s(i, 2) = s(i, 0) + s(i, 1);
    }
    std::size_t column = 99;
    CHECK_THROWS_AS((void)solve(s, Matrix::identity(4), &column), Error);
    CHECK(column == 2);
}

TEST_CASE("eigenvalues of matrices with known ones") {
    // Diagonal, a rotation generator, and a triangular matrix.
    Matrix d(3, 3);
    d(0, 0) = 3.0;
    d(1, 1) = -2.0;
    d(2, 2) = 0.5;
    auto e = eigenvalues(d);
    CHECK(e.size() == 3);
    for (double v : {3.0, -2.0, 0.5}) {
        CHECK(contains(e, {v, 0.0}, 1e-14));
    }
    Matrix r(2, 2);
    r(0, 1) = 1.0;
    r(1, 0) = -1.0;
    e = eigenvalues(r);
    CHECK(contains(e, {0.0, 1.0}, 1e-14));
    CHECK(contains(e, {0.0, -1.0}, 1e-14));
    CHECK(eigenvalues(Matrix(4, 4)).size() == 4);

    // The companion matrix of (x - 1)(x - 2)(x - 3)(x^2 + 2x + 5) = x^5 - 4x^4 + 4x^3 - 14x^2 + 43x
    // - 30.
    const std::vector<double> p{-4.0, 4.0, -14.0, 43.0, -30.0};
    Matrix c(5, 5);
    for (std::size_t j = 0; j < 5; ++j) {
        c(0, j) = -p[j];
    }
    for (std::size_t i = 1; i < 5; ++i) {
        c(i, i - 1) = 1.0;
    }
    e = eigenvalues(c);
    for (std::complex<double> v :
         {std::complex<double>(1, 0), std::complex<double>(2, 0), std::complex<double>(3, 0),
          std::complex<double>(-1, 2), std::complex<double>(-1, -2)}) {
        CHECK(contains(e, v, 1e-10));
    }
}

TEST_CASE("eigenvalues of random matrices give their characteristic polynomials") {
    for (std::size_t n : {3, 6, 10, 16}) {
        for (std::uint64_t seed = 1; seed <= 5; ++seed) {
            CAPTURE(n);
            CAPTURE(seed);
            const Matrix a = random_matrix(n, seed * 1000 + n);
            const auto e = eigenvalues(a);
            REQUIRE(e.size() == n);
            const auto expected = characteristic(a);
            const auto got = from_roots(e);
            for (std::size_t k = 0; k <= n; ++k) {
                CHECK(std::abs(got[k] - expected[k]) <= 1e-9 * (1.0 + std::abs(expected[k])));
            }
        }
    }
    // A badly scaled matrix, as the linearized motion of an orbit gives: rates of order 1e-3
    // and couplings from 1e-6 to 1.
    Matrix orbit(6, 6);
    for (std::size_t i = 0; i < 3; ++i) {
        orbit(i, i + 3) = 1.0;
    }
    const double w2 = 1.2e-6; // mu / r^3
    orbit(3, 0) = 2.0 * w2;
    orbit(4, 1) = -w2;
    orbit(5, 2) = -w2;
    const auto e = eigenvalues(orbit);
    const double w = std::sqrt(w2);
    CHECK(contains(e, {std::sqrt(2.0) * w, 0.0}, 1e-12));
    CHECK(contains(e, {-std::sqrt(2.0) * w, 0.0}, 1e-12));
    CHECK(contains(e, {0.0, w}, 1e-12));
    CHECK(contains(e, {0.0, -w}, 1e-12));
}
