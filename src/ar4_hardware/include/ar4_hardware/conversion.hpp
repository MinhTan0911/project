#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace ar4 {
// Monotonic calibrated joint radians -> unwrapped motor encoder units.
// Linear gear mappings use two points; nonlinear J5 uses a measured table.
class Conversion {
  std::vector<double> q_, m_;
  static double interpolate(const std::vector<double> &x,
                            const std::vector<double> &y, double v) {
    if (!std::isfinite(v) || v < x.front() || v > x.back())
      throw std::out_of_range("conversion outside calibrated range");
    auto it = std::upper_bound(x.begin(), x.end(), v);
    size_t i = it == x.end() ? x.size() - 2 : size_t(it - x.begin() - 1);
    return y[i] + (v - x[i]) * (y[i + 1] - y[i]) / (x[i + 1] - x[i]);
  }

public:
  Conversion(std::vector<double> q, std::vector<double> m)
      : q_(std::move(q)), m_(std::move(m)) {
    if (q_.size() < 2 || q_.size() != m_.size())
      throw std::invalid_argument("conversion table size");
    for (size_t i = 0; i < q_.size(); ++i) {
      if (!std::isfinite(q_[i]) || !std::isfinite(m_[i]) ||
          (i &&
           (q_[i] <= q_[i - 1] || (m_[i] - m_[i - 1]) * (m_[1] - m_[0]) <= 0)))
        throw std::invalid_argument(
            "conversion must be finite and strictly monotonic");
    }
  }
  double motor(double q) const { return interpolate(q_, m_, q); }
  // d motor / d q at q: slope of the table segment holding q (end segments beyond the table)
  double rate(double q) const {
    const size_t k = size_t(std::upper_bound(q_.begin(), q_.end(), q) - q_.begin());
    const size_t i = std::clamp<size_t>(k, 1, q_.size() - 1) - 1;
    return (m_[i + 1] - m_[i]) / (q_[i + 1] - q_[i]);
  }
  double joint(double m) const {
    if (m_.front() < m_.back())
      return interpolate(m_, q_, m);
    // No allocation on the conversion path, including reversed axes.
    if (!std::isfinite(m) || m > m_.front() || m < m_.back())
      throw std::out_of_range("encoder outside calibration");
    for (size_t i = 1; i < m_.size(); ++i)
      if (m >= m_[i])
        return q_[i - 1] +
               (m - m_[i - 1]) * (q_[i] - q_[i - 1]) / (m_[i] - m_[i - 1]);
    throw std::out_of_range("encoder outside calibration");
  }
};
} // namespace ar4
