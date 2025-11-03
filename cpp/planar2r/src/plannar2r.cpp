#include "plannar2r.h"

namespace {

double r2(double x, double y) { return x * x + y * y; }

bool isNearer(const Joint2 &current, const Joint2 &a, const Joint2 &b) {
  double distA2 = r2(current.j1 - a.j1, current.j2 - a.j2);
  double distB2 = r2(current.j1 - b.j1, current.j2 - b.j2);
  return distA2 <= distB2;
}

} // namespace

Planar2R::Planar2R(double link1, double link2, double tolerance)
    : l1_(link1), l2_(link2), tolerance_(tolerance) {
  if (link1 <= 0.0 || link2 <= 0.0) {
    throw std::invalid_argument("Link lengths must be positive");
  }
}

Eigen::Vector2d Planar2R::forwardPosition(const Joint2 &theta) const {
  double x = l1_ * cos(theta.j1) + l2_ * cos(theta.j1 + theta.j2);
  double y = l1_ * sin(theta.j1) + l2_ * sin(theta.j1 + theta.j2);
  return Eigen::Vector2d(x, y);
}

bool Planar2R::reachable(const Eigen::Vector2d &position) const {
  double r = std::hypot(position.x(), position.y());
  return (r <= l1_ + l2_) && (r >= std::fabs(l1_ - l2_));
}

std::optional<Joint2>
Planar2R::inversePosition(const Eigen::Vector2d &position,
                          ElbowConfiguration branch) const {
  if (!reachable(position))
    return std::nullopt;

  const auto x = position.x(), y = position.y();
  const auto r2 = x * x + y * y;
  auto c2 = (r2 - l1_ * l1_ - l2_ * l2_) / (2.0 * l1_ * l2_);

  // 虽然理论上 reachable 限制了这个范围
  // 但由于精度问题，限制一下
  c2 = std::clamp(c2, -1.0, 1.0);

  auto s2 = std::sqrt(std::max(0.0, 1.0 - c2 * c2));
  if (branch == ElbowConfiguration::Up)
    s2 = -s2;

  const auto j2 = std::atan2(s2, c2);

  const auto j1 = std::atan2(y, x) - std::atan2(l2_ * s2, l1_ + l2_ * c2);

  return Joint2{j1, j2};
}

Eigen::Matrix2d Planar2R::jacobian(const Joint2 &q) const {
  const double s1 = std::sin(q.j1), c1 = std::cos(q.j1);
  const double s12 = std::sin(q.j1 + q.j2), c12 = std::cos(q.j1 + q.j2);

  Eigen::Matrix2d J;
  // clang-format off
  J << -l1_ * s1 - l2_ * s12,  -l2_ * s12,
        l1_ * c1 + l2_ * c12,   l2_ * c12;
  // clang-format on
  return J;
}

Eigen::Vector2d Planar2R::forwardVelocity(const Joint2 &theta,
                                          const Joint2 &omega) const {
  return jacobian(theta) * omega.asEigen();
}

std::optional<Joint2>
Planar2R::inverseVelocity(const Joint2 &theta,
                          const Eigen::Vector2d &velocity) const {
  Eigen::Matrix2d J = jacobian(theta);
  double det = J.determinant();
  if (std::fabs(det) < tolerance_) {
    return std::nullopt;
  }
  // return J.inverse() * velocity;
  return Joint2::make(J.colPivHouseholderQr().solve(velocity));
}

std::vector<JointSample>
Planar2R::inverseTrajectory(const std::vector<CartSample> &cartTrajectory,
                            std::optional<Joint2> seed) const {
  std::vector<JointSample> jointTrajectory;
  jointTrajectory.reserve(cartTrajectory.size());

  std::optional<Joint2> last = seed;

  for (const auto &cartSample : cartTrajectory) {
    JointSample jointSample;
    jointSample.t = cartSample.t;

    if (!reachable(cartSample.p)) {
      jointSample.reachable = false;
      jointTrajectory.push_back(jointSample);
      continue;
    }
    jointSample.reachable = true;

    auto thetaUp = inversePosition(cartSample.p, ElbowConfiguration::Up);
    auto thetaDown = inversePosition(cartSample.p, ElbowConfiguration::Down);

    if (thetaUp.has_value() && thetaDown.has_value()) {
      if (last.has_value()) {
        const auto isNearerUp = isNearer(last.value(), thetaUp.value(), thetaDown.value());
        jointSample.theta = isNearerUp ? thetaUp.value() : thetaDown.value();
        jointSample.branch = isNearerUp ? ElbowConfiguration::Up : ElbowConfiguration::Down;
      } else {
        jointSample.theta = thetaUp.value();
      }
    } else if (thetaUp.has_value()) {
      jointSample.theta = thetaUp.value();
      jointSample.branch = ElbowConfiguration::Up;
    } else if (thetaDown.has_value()) {
      jointSample.theta = thetaDown.value();
      jointSample.branch = ElbowConfiguration::Down;
    } else {
      throw std::logic_error("Unexpected: position is reachable but no inverse solution found");
    }
    last = jointSample.theta;
    
    auto omegaOpt = inverseVelocity(jointSample.theta, cartSample.v);
    if (omegaOpt.has_value()) {
      jointSample.omega = omegaOpt.value();
      jointSample.omegaValid = true;
    } else {
      jointSample.omegaValid = false;
    }
    jointTrajectory.push_back(jointSample);
  }

  return jointTrajectory;
}