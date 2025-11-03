# 快速参考：如何添加测试

## 概要

你的 planar2r 项目已经完整集成了单元测试框架！

### 📊 当前测试状态
- ✅ **16 个测试全部通过**
- 📁 测试文件：`test/test_planar2r.cpp`
- 🔨 构建系统：xmake
- 🧪 测试框架：Google Test (gtest)

---

## 快速命令

### 运行测试
```bash
xmake run planar2r_test
```

### 重新构建+运行
```bash
xmake build planar2r_test && xmake run planar2r_test
```

### 查看详细信息
```bash
xmake run planar2r_test -- --gtest_verbose
```

---

## 添加新测试的 3 种方式

### 方式 1️⃣：添加到现有测试类（最简单）

编辑 `test/test_planar2r.cpp`，在 `Planar2RTest` 类后添加：

```cpp
TEST_F(Planar2RTest, MyNewTest) {
    Joint2 q{0.5, 0.5};
    auto result = robot.forwardPosition(q);
    EXPECT_NEAR(result.x(), 1.5, EPSILON);
}
```

### 方式 2️⃣：添加新的独立测试

在同一文件中添加：

```cpp
TEST(Planar2RIndependent, MyTest) {
    Planar2R robot(2.0, 1.5);
    EXPECT_TRUE(robot.reachable(Eigen::Vector2d(3.0, 0.0)));
}
```

### 方式 3️⃣：创建新测试文件

1. 创建 `test/test_new_feature.cpp`
2. 复制以下模板：

```cpp
#include <gtest/gtest.h>
#include "plannar2r.h"

class NewFeatureTest : public ::testing::Test {
protected:
    Planar2R robot{1.0, 1.0};
};

TEST_F(NewFeatureTest, FirstTest) {
    // 你的测试代码
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
```

---

## 常用断言

```cpp
// 整数/布尔比较
EXPECT_EQ(a, b);           // 相等
EXPECT_NE(a, b);           // 不相等
EXPECT_TRUE(condition);    // 为真
EXPECT_FALSE(condition);   // 为假

// 浮点数比较（重要！）
EXPECT_NEAR(a, b, epsilon);        // 在 epsilon 范围内
EXPECT_DOUBLE_EQ(a, b);            // 双精度浮点数相等

// 容器/指针
EXPECT_NULL(ptr);          // 空指针
EXPECT_NOT_NULL(ptr);      // 非空指针

// 异常
EXPECT_THROW(statement, ExceptionType);    // 抛出异常
EXPECT_NO_THROW(statement);                // 不抛出异常

// ASSERT 版本（失败时停止测试）
ASSERT_TRUE(condition);
ASSERT_EQ(a, b);
```

---

## 项目结构

```
planar2r/
├── src/
│   └── plannar2r.cpp          # 实现
├── include/
│   └── plannar2r.h            # 头文件
├── test/
│   └── test_planar2r.cpp      # 测试（16 个测试）
├── xmake.lua                  # 构建配置 ✏️ 已更新
├── TEST_GUIDE.md              # 详细指南
└── TESTING_QUICK_START.md     # 本文件
```

---

## 工作流程示例

### 1️⃣ 开发新功能
```cpp
// 在 include/plannar2r.h 中添加方法
double getMaxReach() const;
```

### 2️⃣ 实现功能
```cpp
// 在 src/plannar2r.cpp 中实现
double Planar2R::getMaxReach() const {
    return l1_ + l2_;
}
```

### 3️⃣ 添加测试
```cpp
// 在 test/test_planar2r.cpp 中添加
TEST_F(Planar2RTest, MaxReach) {
    EXPECT_DOUBLE_EQ(robot.getMaxReach(), 2.0);
}
```

### 4️⃣ 运行测试
```bash
xmake build planar2r_test && xmake run planar2r_test
```

---

## 故障排除

| 问题 | 解决方案 |
|------|--------|
| 编译错误 | 确保文件名以 `test_` 开头且在 `test/` 目录 |
| 浮点数测试失败 | 使用 `EXPECT_NEAR(a, b, 1e-6)` 而不是 `==` |
| 找不到头文件 | 检查 `add_includedirs("include")` 在 xmake.lua |
| 测试运行不了 | 运行 `xmake clean` 后重新构建 |

---

## 下一步

- 📖 详细指南：查看 `TEST_GUIDE.md`
- 🔗 Google Test 文档：https://google.github.io/googletest/
- 💡 添加集成测试、性能测试等

**现在就可以开始添加测试了！** 🚀
