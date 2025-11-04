#include "cubic_hermite.h"
#include "plannar2r.h"
#include <Eigen/Dense>
#include <cmath>
#include <filesystem>
#include <matplot/matplot.h>
#include <vector>

const Eigen::Vector2d startPos(0.3, 0.2);
const Eigen::Vector2d endPos(0.1, 0.4);
const Eigen::Vector2d startVel(0.2, 0.1);
const Eigen::Vector2d endVel(0.1, 0.3);
const double startTime = 0.0;
const double endTime = 4.0;
const double l1 = 0.2;
const double l2 = 0.3;

int main() {
  using namespace matplot;
  std::filesystem::path sourcePath = std::filesystem::absolute(__FILE__);
  const auto figureDir = sourcePath.parent_path()
                             .parent_path()
                             .parent_path()
                             .parent_path()
                             .parent_path()
                             .parent_path() /
                         "figures";

  std::cout << "source path: " << sourcePath.string() << std::endl;

  const CubicHermite trajectoryX(startPos.x(), endPos.x(), startVel.x(),
                                 endVel.x(), startTime, endTime);
  const CubicHermite trajectoryY(startPos.y(), endPos.y(), startVel.y(),
                                 endVel.y(), startTime, endTime);

  std::vector<double> ts = linspace(startTime, endTime);

  std::vector<CartSample> robotPath;
  std::transform(
      ts.begin(), ts.end(), std::back_inserter(robotPath), [&](double ti) {
        CartSample sample;
        sample.t = ti;
        sample.p = Eigen::Vector2d(trajectoryX.pos(ti), trajectoryY.pos(ti));
        sample.v = Eigen::Vector2d(trajectoryX.vel(ti), trajectoryY.vel(ti));
        return sample;
      });

  {
    subplot(3, 2, 0);
    std::vector<double> xs;
    std::transform(robotPath.begin(), robotPath.end(), std::back_inserter(xs),
                   [](const auto &s) { return s.p.x(); });
    std::vector<double> ys;
    std::transform(robotPath.begin(), robotPath.end(), std::back_inserter(ys),
                   [](const auto &s) { return s.p.y(); });
    plot(xs, ys, "-");
    xlabel("x (m)");
    ylabel("y (m)");
  }

  {
    subplot(3, 2, 1);
    std::vector<double> vs;
    std::transform(robotPath.begin(), robotPath.end(), std::back_inserter(vs),
                   [](const auto &s) { return s.v.norm(); });
    plot(ts, vs, "-");
    xlabel("t (s)");
    ylabel("|v| (m/s)");
  }

  const Planar2R robot(l1, l2);
  auto jointPath = robot.inverseTrajectory(robotPath);

  {
    std::vector<double> tReachable;
    std::vector<double> tUnreachable;
    std::vector<double> theta1s;
    std::vector<double> theta2s;
    std::vector<double> theta1Unreachables;
    std::vector<double> theta2Unreachables;
    for (auto i = 0; i < jointPath.size(); ++i) {
      if (jointPath[i].reachable) {
        tReachable.push_back(jointPath[i].t);
        theta1s.push_back(jointPath[i].theta.j1);
        theta2s.push_back(jointPath[i].theta.j2);
      } else {
        tUnreachable.push_back(jointPath[i].t);
        theta1Unreachables.push_back(theta1s.empty() ? 0 : theta1s.back());
        theta2Unreachables.push_back(theta2s.empty() ? 0 : theta2s.back());
      }
    }
    subplot(3, 2, 2);
    plot(tReachable, theta1s, "-b");
    hold(on);
    plot(tUnreachable, theta1Unreachables, ".r");
    hold(off);
    xlabel("t (s)");
    ylabel("θ_1 (rad)");

    subplot(3, 2, 3);
    plot(tReachable, theta2s, "-b");
    hold(on);
    plot(tUnreachable, theta2Unreachables, ".r");
    hold(off);
    xlabel("t (s)");
    ylabel("θ_2 (rad)");
  }

  {
    std::vector<double> tReachable;
    std::vector<double> tUnreachable;
    std::vector<double> omega1s;
    std::vector<double> omega2s;
    std::vector<double> omega1Unreachables;
    std::vector<double> omega2Unreachables;

    for (auto i = 0; i < jointPath.size(); ++i) {
      if (jointPath[i].reachable && jointPath[i].omegaValid) {
        tReachable.push_back(jointPath[i].t);
        omega1s.push_back(jointPath[i].omega.j1);
        omega2s.push_back(jointPath[i].omega.j2);
      } else {
        tUnreachable.push_back(jointPath[i].t);
        omega1Unreachables.push_back(omega1s.empty() ? 0 : omega1s.back());
        omega2Unreachables.push_back(omega2s.empty() ? 0 : omega2s.back());
      }
    }
    subplot(3, 2, 4);
    plot(tReachable, omega1s, "-b");
    hold(on);
    plot(tUnreachable, omega1Unreachables, ".r");
    hold(off);
    xlabel("t (s)");
    ylabel("ω_1 (rad/s)");

    subplot(3, 2, 5);
    plot(tReachable, omega2s, "-b");
    hold(on);
    plot(tUnreachable, omega2Unreachables, ".r");
    hold(off);
    xlabel("t (s)");
    ylabel("ω_2 (rad/s)");
  }

  const auto figurePath = figureDir / "trajectory.png";
  save(figurePath);
  std::cout << "save figure: " << figurePath.string() << std::endl;
  show();
  return 0;
}