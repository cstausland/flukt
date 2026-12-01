#include <flukt/core/error.hpp>
#include <flukt/math/matrix.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace flukt {

Matrix Matrix::identity(std::size_t n) {
    Matrix m(n, n);
    for (std::size_t i = 0; i < n; ++i) {
        m(i, i) = 1.0;
    }
    return m;
}

Matrix operator*(const Matrix& a, const Matrix& b) {
    if (a.cols() != b.rows()) {
        throw Error("matrix product: " + std::to_string(a.rows()) + "x" + std::to_string(a.cols()) +
                    " times " + std::to_string(b.rows()) + "x" + std::to_string(b.cols()));
    }
    Matrix c(a.rows(), b.cols());
    for (std::size_t i = 0; i < a.rows(); ++i) {
        for (std::size_t k = 0; k < a.cols(); ++k) {
            const double aik = a(i, k);
            if (aik == 0.0) {
                continue;
            }
            for (std::size_t j = 0; j < b.cols(); ++j) {
                c(i, j) += aik * b(k, j);
            }
        }
    }
    return c;
}

namespace {

void check_same(const Matrix& a, const Matrix& b, const char* what) {
    if (a.rows() != b.rows() || a.cols() != b.cols()) {
        throw Error(std::string("matrix ") + what + ": the sizes differ");
    }
}

} // namespace

Matrix operator+(const Matrix& a, const Matrix& b) {
    check_same(a, b, "sum");
    Matrix c = a;
    for (std::size_t i = 0; i < c.data().size(); ++i) {
        c.data()[i] += b.data()[i];
    }
    return c;
}

Matrix operator-(const Matrix& a, const Matrix& b) {
    check_same(a, b, "difference");
    Matrix c = a;
    for (std::size_t i = 0; i < c.data().size(); ++i) {
        c.data()[i] -= b.data()[i];
    }
    return c;
}

Matrix operator*(double s, const Matrix& a) {
    Matrix c = a;
    for (double& v : c.data()) {
        v *= s;
    }
    return c;
}

Matrix transpose(const Matrix& a) {
    Matrix t(a.cols(), a.rows());
    for (std::size_t i = 0; i < a.rows(); ++i) {
        for (std::size_t j = 0; j < a.cols(); ++j) {
            t(j, i) = a(i, j);
        }
    }
    return t;
}

Matrix abs(const Matrix& a) {
    Matrix c = a;
    for (double& v : c.data()) {
        v = std::abs(v);
    }
    return c;
}

double max_abs(const Matrix& a) {
    double m = 0.0;
    for (double v : a.data()) {
        m = std::max(m, std::abs(v));
    }
    return m;
}

Matrix solve(const Matrix& a, const Matrix& b, std::size_t* singular_column, double tolerance) {
    const std::size_t n = a.rows();
    if (a.cols() != n || b.rows() != n) {
        throw Error("solve: the matrix must be square, with as many rows as the right-hand side");
    }
    Matrix lu = a;
    Matrix x = b;
    const double tiny = tolerance * max_abs(a);
    for (std::size_t c = 0; c < n; ++c) {
        std::size_t pivot = c;
        for (std::size_t i = c + 1; i < n; ++i) {
            if (std::abs(lu(i, c)) > std::abs(lu(pivot, c))) {
                pivot = i;
            }
        }
        if (!(std::abs(lu(pivot, c)) > tiny)) {
            if (singular_column != nullptr) {
                *singular_column = c;
            }
            throw Error("solve: the matrix is singular");
        }
        if (pivot != c) {
            for (std::size_t k = 0; k < n; ++k) {
                std::swap(lu(c, k), lu(pivot, k));
            }
            for (std::size_t k = 0; k < x.cols(); ++k) {
                std::swap(x(c, k), x(pivot, k));
            }
        }
        for (std::size_t i = c + 1; i < n; ++i) {
            const double f = lu(i, c) / lu(c, c);
            if (f == 0.0) {
                continue;
            }
            for (std::size_t k = c; k < n; ++k) {
                lu(i, k) -= f * lu(c, k);
            }
            for (std::size_t k = 0; k < x.cols(); ++k) {
                x(i, k) -= f * x(c, k);
            }
        }
    }
    for (std::size_t c = n; c-- > 0;) {
        for (std::size_t k = 0; k < x.cols(); ++k) {
            double s = x(c, k);
            for (std::size_t j = c + 1; j < n; ++j) {
                s -= lu(c, j) * x(j, k);
            }
            x(c, k) = s / lu(c, c);
        }
    }
    return x;
}

Matrix inverse(const Matrix& a) {
    return solve(a, Matrix::identity(a.rows()));
}

// ---------------------------------------------------------------------------------------------
// Eigenvalues

namespace {

/// Scales rows and columns by powers of two so that each row and its column have similar norms
/// (Parlett and Reinsch). The eigenvalues do not change, and they are found more accurately.
void balance(Matrix& h) {
    const std::size_t n = h.rows();
    bool done = false;
    while (!done) {
        done = true;
        for (std::size_t i = 0; i < n; ++i) {
            double c = 0.0, r = 0.0;
            for (std::size_t j = 0; j < n; ++j) {
                if (j != i) {
                    c += std::abs(h(j, i));
                    r += std::abs(h(i, j));
                }
            }
            if (c == 0.0 || r == 0.0) {
                continue;
            }
            const double s = c + r;
            double f = 1.0;
            while (c < r / 2.0) {
                f *= 2.0;
                c *= 4.0;
            }
            while (c > r * 2.0) {
                f /= 2.0;
                c /= 4.0;
            }
            if ((c + r) / f < 0.95 * s) {
                done = false;
                for (std::size_t j = 0; j < n; ++j) {
                    h(i, j) /= f;
                    h(j, i) *= f;
                }
            }
        }
    }
}

/// Reduces h to upper Hessenberg form by Householder reflections, h <- P h P.
void hessenberg(Matrix& h) {
    const std::size_t n = h.rows();
    std::vector<double> v(n);
    for (std::size_t k = 0; k + 2 < n; ++k) {
        double norm2 = 0.0;
        for (std::size_t i = k + 1; i < n; ++i) {
            norm2 += h(i, k) * h(i, k);
        }
        if (norm2 == 0.0) {
            continue;
        }
        const double alpha = h(k + 1, k) > 0.0 ? -std::sqrt(norm2) : std::sqrt(norm2);
        double vv = 0.0;
        for (std::size_t i = k + 1; i < n; ++i) {
            v[i] = h(i, k);
        }
        v[k + 1] -= alpha;
        for (std::size_t i = k + 1; i < n; ++i) {
            vv += v[i] * v[i];
        }
        if (vv == 0.0) {
            continue;
        }
        const double tau = 2.0 / vv;
        for (std::size_t j = k; j < n; ++j) {
            double s = 0.0;
            for (std::size_t i = k + 1; i < n; ++i) {
                s += v[i] * h(i, j);
            }
            s *= tau;
            for (std::size_t i = k + 1; i < n; ++i) {
                h(i, j) -= s * v[i];
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            double s = 0.0;
            for (std::size_t j = k + 1; j < n; ++j) {
                s += h(i, j) * v[j];
            }
            s *= tau;
            for (std::size_t j = k + 1; j < n; ++j) {
                h(i, j) -= s * v[j];
            }
        }
        h(k + 1, k) = alpha;
        for (std::size_t i = k + 2; i < n; ++i) {
            h(i, k) = 0.0;
        }
    }
}

/// The eigenvalues of [[a, b], [c, d]], computed without cancellation.
void two_by_two(double a, double b, double c, double d, std::vector<std::complex<double>>& out) {
    const double p = 0.5 * (a - d);
    const double disc = p * p + b * c;
    if (disc >= 0.0) {
        const double z = p + std::copysign(std::sqrt(disc), p);
        out.emplace_back(d + z, 0.0);
        out.emplace_back(z != 0.0 ? d - b * c / z : d, 0.0);
    } else {
        const double im = std::sqrt(-disc);
        out.emplace_back(d + p, im);
        out.emplace_back(d + p, -im);
    }
}

/// A Householder reflection P = I - tau v v^T with P [x0, x1, ...] = [beta, 0, ...]. Returns
/// false if the vector is already zero below its first element.
bool reflector(const double* x, int m, double* v, double& tau) {
    double tail = 0.0;
    for (int i = 1; i < m; ++i) {
        tail += x[i] * x[i];
    }
    if (tail == 0.0) {
        return false;
    }
    const double norm2 = x[0] * x[0] + tail;
    const double beta = x[0] > 0.0 ? -std::sqrt(norm2) : std::sqrt(norm2);
    for (int i = 0; i < m; ++i) {
        v[i] = x[i];
    }
    v[0] -= beta;
    double vv = 0.0;
    for (int i = 0; i < m; ++i) {
        vv += v[i] * v[i];
    }
    tau = 2.0 / vv;
    return true;
}

} // namespace

std::vector<std::complex<double>> eigenvalues(const Matrix& a) {
    const std::size_t size = a.rows();
    if (a.cols() != size) {
        throw Error("eigenvalues: the matrix must be square");
    }
    std::vector<std::complex<double>> out;
    out.reserve(size);
    if (size == 0) {
        return out;
    }
    for (double v : a.data()) {
        if (!std::isfinite(v)) {
            throw Error("eigenvalues: the matrix has values that are not finite numbers");
        }
    }
    Matrix h = a;
    balance(h);
    hessenberg(h);
    double norm = 0.0;
    for (double v : h.data()) {
        norm += std::abs(v);
    }
    if (norm == 0.0) {
        out.assign(size, {0.0, 0.0});
        return out;
    }
    constexpr double eps = std::numeric_limits<double>::epsilon();
    const int n = static_cast<int>(size);
    auto H = [&](int i, int j) -> double& {
        return h(static_cast<std::size_t>(i), static_cast<std::size_t>(j));
    };
    int hi = n - 1;
    int iterations = 0; // since the last eigenvalue was found
    int total = 0;
    while (hi >= 0) {
        // The active block [lo, hi]: below it, a negligible subdiagonal element.
        int lo = hi;
        while (lo > 0) {
            double s = std::abs(H(lo - 1, lo - 1)) + std::abs(H(lo, lo));
            if (s == 0.0) {
                s = norm;
            }
            if (std::abs(H(lo, lo - 1)) <= eps * s) {
                H(lo, lo - 1) = 0.0;
                break;
            }
            --lo;
        }
        if (lo == hi) {
            out.emplace_back(H(hi, hi), 0.0);
            --hi;
            iterations = 0;
            continue;
        }
        if (lo == hi - 1) {
            two_by_two(H(hi - 1, hi - 1), H(hi - 1, hi), H(hi, hi - 1), H(hi, hi), out);
            hi -= 2;
            iterations = 0;
            continue;
        }
        if (++total > 100 * n) {
            throw Error("eigenvalues: the QR iteration did not converge");
        }
        ++iterations;
        // The two shifts, as the trace s and determinant t of a 2x2 matrix: the trailing block,
        // or every tenth iteration an exceptional pair that breaks cycles.
        double s = 0.0, t = 0.0;
        if (iterations % 10 == 0) {
            const double w = std::abs(H(hi, hi - 1)) + std::abs(H(hi - 1, hi - 2));
            const double d = 0.75 * w + H(hi, hi);
            s = 2.0 * d;
            t = d * d + 0.4375 * w * w;
        } else {
            s = H(hi - 1, hi - 1) + H(hi, hi);
            t = H(hi - 1, hi - 1) * H(hi, hi) - H(hi - 1, hi) * H(hi, hi - 1);
        }
        // The first column of (H - s1)(H - s2), and a Francis double-shift step that chases
        // the bulge it makes down the block.
        double x[3] = {H(lo, lo) * H(lo, lo) + H(lo, lo + 1) * H(lo + 1, lo) - s * H(lo, lo) + t,
                       H(lo + 1, lo) * (H(lo, lo) + H(lo + 1, lo + 1) - s),
                       H(lo + 1, lo) * H(lo + 2, lo + 1)};
        for (int k = lo; k <= hi - 2; ++k) {
            double v[3], tau = 0.0;
            if (reflector(x, 3, v, tau)) {
                const int first = std::max(lo, k - 1);
                for (int j = first; j <= hi; ++j) {
                    const double d =
                        tau * (v[0] * H(k, j) + v[1] * H(k + 1, j) + v[2] * H(k + 2, j));
                    H(k, j) -= d * v[0];
                    H(k + 1, j) -= d * v[1];
                    H(k + 2, j) -= d * v[2];
                }
                const int last = std::min(k + 3, hi);
                for (int i = lo; i <= last; ++i) {
                    const double d =
                        tau * (H(i, k) * v[0] + H(i, k + 1) * v[1] + H(i, k + 2) * v[2]);
                    H(i, k) -= d * v[0];
                    H(i, k + 1) -= d * v[1];
                    H(i, k + 2) -= d * v[2];
                }
                if (k > lo) {
                    H(k + 1, k - 1) = 0.0;
                    H(k + 2, k - 1) = 0.0;
                }
            }
            x[0] = H(k + 1, k);
            x[1] = H(k + 2, k);
            if (k < hi - 2) {
                x[2] = H(k + 3, k);
            }
        }
        double v[2], tau = 0.0;
        if (reflector(x, 2, v, tau)) {
            for (int j = hi - 2; j <= hi; ++j) {
                const double d = tau * (v[0] * H(hi - 1, j) + v[1] * H(hi, j));
                H(hi - 1, j) -= d * v[0];
                H(hi, j) -= d * v[1];
            }
            for (int i = lo; i <= hi; ++i) {
                const double d = tau * (H(i, hi - 1) * v[0] + H(i, hi) * v[1]);
                H(i, hi - 1) -= d * v[0];
                H(i, hi) -= d * v[1];
            }
            H(hi, hi - 2) = 0.0;
        }
    }
    return out;
}

} // namespace flukt
