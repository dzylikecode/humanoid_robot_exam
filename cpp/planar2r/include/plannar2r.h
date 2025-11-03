#pragma once
#include <Eigen/Dense>
#include <optional>
#include <vector>

struct Joint2 {
  double j1{0.0}, j2{0.0};

  auto asEigen() const { return Eigen::Map<const Eigen::Vector2d>(&j1); }

  static Joint2 make(const Eigen::Ref<const Eigen::Vector2d> &v) {
    return Joint2{v[0], v[1]};
  }
};

enum class ElbowConfiguration {
  Up,  // 肘上型解
  Down // 肘下型解
};

struct CartSample {
  double t{};
  Eigen::Vector2d p{0, 0};
  Eigen::Vector2d v{0, 0};
};

struct JointSample {
  double t{};
  Joint2 theta{0, 0};
  Joint2 omega{0, 0};
  bool reachable{false};
  bool omegaValid{false};
  ElbowConfiguration branch{ElbowConfiguration::Up};
};

class Planar2R {
public:
  Planar2R(double link1, double link2, double tolerance = 1e-9);
  ~Planar2R() = default;
  Eigen::Vector2d forwardPosition(const Joint2 &theta) const;
  std::optional<Joint2>
  inversePosition(const Eigen::Vector2d &position,
                  ElbowConfiguration branch = ElbowConfiguration::Up) const;

  bool reachable(const Eigen::Vector2d &position) const;

  Eigen::Matrix2d jacobian(const Joint2 &q) const;

  Eigen::Vector2d forwardVelocity(const Joint2 &theta,
                                  const Joint2 &omega) const;

  std::optional<Joint2> inverseVelocity(const Joint2 &theta,
                                        const Eigen::Vector2d &velocity) const;

  std::vector<JointSample>
  inverseTrajectory(const std::vector<CartSample> &cartTrajectory,
                    std::optional<Joint2> seed = std::nullopt) const;

  double l1() const { return l1_; }
  double l2() const { return l2_; }

private:
  double l1_;
  double l2_;
  double tolerance_;
};
