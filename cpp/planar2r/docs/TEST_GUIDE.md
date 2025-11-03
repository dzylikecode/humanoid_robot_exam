# 测试指南

## 项目测试框架

本项目使用 **Google Test (gtest)** 作为单元测试框架。

## 测试结构

### 测试文件位置
- `test/test_planar2r.cpp` - 主要的单元测试文件

### 测试覆盖范围

测试包含以下几个模块：

#### 1. 构造函数测试 (`Planar2RConstructor`)
- ✅ 有效参数的构造
- ✅ 无效参数异常处理

#### 2. 正运动学测试 (`ForwardPosition`)
- ✅ 零角度位置
- ✅ 直角位置  
- ✅ 复杂角度位置

#### 3. 可达性判断测试 (`Reachable`)
- ✅ 原点可达
- ✅ 最大距离可达
- ✅ 超出范围不可达
- ✅ 最小距离可达

#### 4. 逆运动学测试 (`InversePosition`)
- ✅ 简单目标点
- ✅ 多重解（肘上/肘下）
- ✅ 不可达位置

#### 5. Jacobian 矩阵测试 (`Jacobian`)
- ✅ 零角度配置

#### 6. 速度学测试
- ✅ 正向速度变换
- ✅ 逆向速度变换
- ✅ 奇异点检测

## 运行测试

### 构建测试目标
```bash
xmake build planar2r_test
```

### 运行所有测试
```bash
xmake run planar2r_test
```

### 运行特定测试（可选）
```bash
# 运行具体的测试
xmake run planar2r_test -- --gtest_filter="Planar2RTest.ForwardPositionZeroAngle"
```

### 查看详细测试结果
```bash
xmake run planar2r_test -- --gtest_verbose
```

## 添加新测试

### 方法 1：在现有测试文件中添加

编辑 `test/test_planar2r.cpp`，添加新的测试用例：

```cpp
// 使用测试固件（共享设置）
TEST_F(Planar2RTest, YourTestName) {
    // robot 对象已准备好
    Eigen::Vector2d pos = robot.forwardPosition(Joint2{0.0, 0.0});
    EXPECT_NEAR(pos.x(), 2.0, EPSILON);
}

// 或者无需共享状态
TEST(YourTestSuite, YourTestName) {
    Planar2R robot(1.0, 1.5);
    // 你的测试代码
    EXPECT_TRUE(robot.reachable(Eigen::Vector2d(2.0, 0.0)));
}
```

### 方法 2：创建新的测试文件

1. 在 `test/` 目录创建新文件 `test_*.cpp`（必须以 `test_` 开头）
2. 按照 `test_planar2r.cpp` 的格式编写测试

新文件会自动被 `xmake.lua` 中的 `add_files("test/test_*.cpp")` 编译。

## 常用的 Google Test 宏

### 断言宏

| 宏 | 说明 | 例子 |
|---|---|---|
| `ASSERT_*` | 失败时停止测试 | `ASSERT_TRUE(condition)` |
| `EXPECT_*` | 失败时继续运行 | `EXPECT_EQ(a, b)` |
| `EXPECT_NEAR` | 浮点数近似相等 | `EXPECT_NEAR(a, b, epsilon)` |
| `EXPECT_DOUBLE_EQ` | 双精度浮点数相等 | `EXPECT_DOUBLE_EQ(a, b)` |
| `EXPECT_THROW` | 检查异常 | `EXPECT_THROW(statement, exception_type)` |

### 测试固件

```cpp
class Planar2RTest : public ::testing::Test {
protected:
    // SetUp() 在每个测试前运行
    void SetUp() override {
        // 初始化代码
    }
    
    // TearDown() 在每个测试后运行
    void TearDown() override {
        // 清理代码
    }
    
    // 共享的成员变量
    Planar2R robot{1.0, 1.0};
};
```

## 项目配置修改

如需进一步定制，编辑 `xmake.lua`：

```lua
target("planar2r_test")
    set_kind("binary")
    add_files("test/test_*.cpp")
    add_includedirs("include")
    add_deps("planar2r")
    add_packages("eigen", "gtest")
    add_tests("default")  # 注册为默认测试目标
```

## 测试结果解释

当运行 `xmake run planar2r_test` 时，输出示例：

```
[==========] Running 16 tests from 2 test suites.
[----------] 2 tests from Planar2RConstructor
[ RUN      ] Planar2RConstructor.ValidParameters
[       OK ] Planar2RConstructor.ValidParameters (0 ms)
...
[==========] 16 tests from 2 test suites ran. (X ms total)
[  PASSED  ] 16 tests.
```

- `PASSED` - 所有测试通过 ✅
- `FAILED` - 有失败的测试 ❌

## 常见问题

### Q: 如何调试失败的测试？

A: 使用 `EXPECT_*` 宏而不是 `ASSERT_*`，这样可以看到所有失败的断言。也可以添加调试输出：

```cpp
TEST_F(Planar2RTest, Debug) {
    auto result = robot.forwardPosition(Joint2{M_PI/4, M_PI/4});
    std::cout << "Result: (" << result.x() << ", " << result.y() << ")" << std::endl;
    EXPECT_NEAR(result.x(), 1.0, 0.01);
}
```

### Q: 如何测试异常？

A: 使用 `EXPECT_THROW` 宏：

```cpp
TEST(MyTest, Exception) {
    EXPECT_THROW(Planar2R(-1.0, 1.0), std::invalid_argument);
}
```

### Q: 浮点数比较精度？

A: 使用 `EXPECT_NEAR` 设置容差：

```cpp
EXPECT_NEAR(value1, value2, epsilon);  // epsilon 为容差范围
```

## 参考资源

- [Google Test 官方文档](https://google.github.io/googletest/)
- [xmake 测试支持](https://xmake.io/manual/package_management/)
