/**
 * Q1: 无约束寻优 - 梯度下降算法
 * 使用 Eigen::Vector2d 实现，尝试不同学习率，记录迭代次数
 * 编译: g++ -I/path/to/eigen3 Q1_gradient_descent.cpp -o Q1_gradient_descent
 * 运行: ./Q1_gradient_descent
 */

#include <iostream>
#include <Eigen/Dense>
#include <cmath>
#include <vector>

/**
 * 梯度下降求解无约束优化问题
 * @param eta  学习率
 * @param tol  收敛容差（到最优点距离）
 * @param max_iter 最大迭代次数
 * @return 迭代次数
 */
int gradientDescent(double eta, double tol = 1e-3, int max_iter = 10000) {
    // 初始点 (0,0)
    Eigen::Vector2d X(0.0, 0.0);
    Eigen::Vector2d optimal(3.0, 3.0);
    int iter = 0;

    while (iter < max_iter) {
        // 计算梯度 ?f = [x-3, 10(y-3)]^T
        Eigen::Vector2d grad;
        grad(0) = X(0) - 3.0;
        grad(1) = 10.0 * (X(1) - 3.0);

        // 梯度下降更新
        X -= eta * grad;
        ++iter;

        // 收敛判断：与最优点的欧氏距离
        if ((X - optimal).norm() < tol) break;
    }

    std::cout << "η = " << eta 
              << " | 迭代次数 = " << iter 
              << " | 最终点 = (" << X(0) << ", " << X(1) << ")"
              << std::endl;
    return iter;
}

int main() {
    std::cout << "===== Q1: 不同学习率下的梯度下降 =====" << std::endl;
    std::vector<double> etas = {0.01, 0.05, 0.1, 0.5, 1.0};
    for (double eta : etas) {
        gradientDescent(eta);
    }
    return 0;
}