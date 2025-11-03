#pragma once
#include <cmath>

class CubicHermite {
public:
  CubicHermite(double P0, double Pf, double V0, double Vf, double t0, double tf)
      : P0_(P0), Pf_(Pf), V0_(V0), Vf_(Vf), t0_(t0), tf_(tf) {
    T_ = tf_ - t0_;
    isTooClose_ = std::abs(T_) <= std::numeric_limits<double>::epsilon();
    TV0_ = V0_ * T_;
    TVf_ = Vf_ * T_;
  }

  double operator()(double t) const { return pos(t); }

  double pos(double t) const {
    if (isTooClose_)
      return P0_;
    double a = normalizeTime(t);
    double b = 1.0 - a;
    double a2 = a * a, b2 = b * b;

    double h00 = (1 + 2 * a) * b2;
    double h10 = a * b2;
    double h01 = (1 + 2 * b) * a2;
    double h11 = -b * a2;

    return h00 * P0_ + h10 * TV0_ + h01 * Pf_ + h11 * TVf_;
  }

  double vel(double t) const {
    if (isTooClose_)
        return V0_;
    double a = normalizeTime(t);
    double b = 1.0 - a;
    double a2 = a * a;

    double h00d = - 6 * a * b;
    double h10d = (1 - 3 * a) * b;
    double h01d = -h00d;
    double h11d = (1 - 3 * b) * a;

    return (h00d * P0_ + h10d * TV0_ + h01d * Pf_ + h11d * TVf_) / T_;
  }

  double t0() const { return t0_; }
  double tf() const { return tf_; }
  double duration() const { return T_; }

private:
  double P0_, Pf_, V0_, Vf_, TV0_, TVf_;
  double t0_{}, tf_{}, T_{};
  bool isTooClose_;

  double normalizeTime(double t) const { return (t - t0_) / T_; }
};