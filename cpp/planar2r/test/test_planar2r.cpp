#include <gtest/gtest.h>
#include "plannar2r.h"
#include <cmath>

constexpr double EPSILON = 1e-6;

class Planar2RTest : public ::testing::Test {
protected:
    Planar2R robot{1.0, 1.0};
};

TEST(Planar2RConstructor, ValidParameters) {
    Planar2R robot(1.0, 2.0);
    EXPECT_DOUBLE_EQ(robot.l1(), 1.0);
    EXPECT_DOUBLE_EQ(robot.l2(), 2.0);
}

TEST(Planar2RConstructor, InvalidParameters) {
    EXPECT_THROW(Planar2R(-1.0, 2.0), std::invalid_argument);
    EXPECT_THROW(Planar2R(1.0, -2.0), std::invalid_argument);
    EXPECT_THROW(Planar2R(0.0, 2.0), std::invalid_argument);
}

TEST_F(Planar2RTest, ForwardPositionZeroAngle) {
    Joint2 joint{0.0, 0.0};
    auto pos = robot.forwardPosition(joint);
    EXPECT_NEAR(pos.x(), 2.0, EPSILON);
    EXPECT_NEAR(pos.y(), 0.0, EPSILON);
}

TEST_F(Planar2RTest, ForwardPositionRightAngle) {
    Joint2 joint{M_PI / 2.0, 0.0};
    auto pos = robot.forwardPosition(joint);
    EXPECT_NEAR(pos.x(), 0.0, EPSILON);  
    EXPECT_NEAR(pos.y(), 2.0, EPSILON); 
}

TEST_F(Planar2RTest, ForwardPositionComplexAngle) {
    Joint2 joint{M_PI / 4.0, M_PI / 4.0};
    auto pos = robot.forwardPosition(joint);
    double x = 1.0 * cos(M_PI / 4.0) + 1.0 * cos(M_PI / 2.0);
    double y = 1.0 * sin(M_PI / 4.0) + 1.0 * sin(M_PI / 2.0);
    EXPECT_NEAR(pos.x(), x, EPSILON);
    EXPECT_NEAR(pos.y(), y, EPSILON);
}

TEST_F(Planar2RTest, ReachableOrigin) {
    Eigen::Vector2d pos(0.0, 0.0);
    EXPECT_TRUE(robot.reachable(pos));
}

TEST_F(Planar2RTest, ReachableMaxDistance) {
    Eigen::Vector2d pos(2.0, 0.0);
    EXPECT_TRUE(robot.reachable(pos));
}

TEST_F(Planar2RTest, UnreachableTooFar) {
    Eigen::Vector2d pos(4.0, 0.0);
    EXPECT_FALSE(robot.reachable(pos));
}

TEST_F(Planar2RTest, ReachableMinDistance) {
    Eigen::Vector2d pos(0.0, 0.0);
    EXPECT_TRUE(robot.reachable(pos));
}

// 测试逆运动学
TEST_F(Planar2RTest, InversePositionSimple) {
    Eigen::Vector2d target(2.0, 0.0);
    auto joint = robot.inversePosition(target);
    ASSERT_TRUE(joint.has_value());
    
    // 验证逆解正确性：正运动学应该得到相同的位置
    auto pos = robot.forwardPosition(joint.value());
    EXPECT_NEAR(pos.x(), target.x(), EPSILON);
    EXPECT_NEAR(pos.y(), target.y(), EPSILON);
}

TEST_F(Planar2RTest, InversePositionMultipleSolutions) {
    Eigen::Vector2d target(1.2, 0.5);
    auto joint_up = robot.inversePosition(target, ElbowConfiguration::Up);
    auto joint_down = robot.inversePosition(target, ElbowConfiguration::Down);
    
    ASSERT_TRUE(joint_up.has_value());
    ASSERT_TRUE(joint_down.has_value());
    
    // 两个解都应该到达相同的终端位置
    auto pos_up = robot.forwardPosition(joint_up.value());
    auto pos_down = robot.forwardPosition(joint_down.value());
    
    EXPECT_NEAR(pos_up.x(), target.x(), EPSILON);
    EXPECT_NEAR(pos_up.y(), target.y(), EPSILON);
    EXPECT_NEAR(pos_down.x(), target.x(), EPSILON);
    EXPECT_NEAR(pos_down.y(), target.y(), EPSILON);
}

TEST_F(Planar2RTest, InversePositionUnreachable) {
    Eigen::Vector2d target(3.0, 0.0);
    auto joint = robot.inversePosition(target);
    EXPECT_FALSE(joint.has_value());
}

TEST_F(Planar2RTest, JacobianZeroAngle) {
    Joint2 joint{0.0, 0.0};
    auto J = robot.jacobian(joint);
    
    EXPECT_NEAR(J(0, 0), 0.0, EPSILON);
    EXPECT_NEAR(J(0, 1), 0.0, EPSILON);
    EXPECT_NEAR(J(1, 0), 2.0, EPSILON);
    EXPECT_NEAR(J(1, 1), 1.0, EPSILON);
}


TEST_F(Planar2RTest, ForwardVelocity) {
    Joint2 joint{0.0, 0.0};
    Joint2 omega{1.0, 2.0};
    auto velocity = robot.forwardVelocity(joint, omega);
    
    EXPECT_NEAR(velocity.x(), 0.0, EPSILON);
    EXPECT_NEAR(velocity.y(), 4.0, EPSILON);
}


TEST_F(Planar2RTest, InverseVelocity) {
    Joint2 joint{M_PI / 6.0, M_PI / 4.0};
    Eigen::Vector2d velocity(1.0, 1.0);
    auto omega = robot.inverseVelocity(joint, velocity);
    
    ASSERT_TRUE(omega.has_value());
    
    auto velocity_check = robot.forwardVelocity(joint, omega.value());
    EXPECT_NEAR(velocity_check.x(), velocity.x(), 1e-5);
    EXPECT_NEAR(velocity_check.y(), velocity.y(), 1e-5);
}

TEST_F(Planar2RTest, InverseVelocitySingularity) {
    Planar2R robot2(1.0, 1.0, 1e-3);
    Joint2 joint{0.0, M_PI}; 
    Eigen::Vector2d velocity(1.0, 1.0);
    auto omega = robot2.inverseVelocity(joint, velocity);
    
    EXPECT_FALSE(omega.has_value());
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
