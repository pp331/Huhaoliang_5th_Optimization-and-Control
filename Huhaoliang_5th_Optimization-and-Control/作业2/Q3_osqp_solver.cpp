/**
 * Q3: 使用 OSQP 求解二次规划问题
 * 将约束优化问题转化为 QP 标准型并求解
 * 编译: g++ -I/path/to/eigen3 -I/path/to/osqp/include -L/path/to/osqp/lib Q3_osqp_solver.cpp -losqp -o Q3_osqp_solver
 * 运行: ./Q3_osqp_solver
 */

#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <vector>
#include "osqp/osqp.h"

int main() {
    // 问题维度
    int n = 2;  // 变量个数 (x, y)
    int m = 1;  // 约束个数

    // 目标函数: 0.5 * X^T P X + q^T X
    // P = [[1, 0], [0, 10]]
    Eigen::SparseMatrix<double> P_sparse(n, n);
    P_sparse.insert(0, 0) = 1.0;
    P_sparse.insert(1, 1) = 10.0;
    P_sparse.makeCompressed();

    // q = [-3, -30]^T
    Eigen::VectorXd q(n);
    q << -3.0, -30.0;

    // 约束矩阵 A: [1, 1]
    Eigen::SparseMatrix<double> A_sparse(m, n);
    A_sparse.insert(0, 0) = 1.0;
    A_sparse.insert(0, 1) = 1.0;
    A_sparse.makeCompressed();

    // 约束上下界: -inf <= x + y <= 4
    Eigen::VectorXd l(m), u(m);
    l << -1e18;
    u << 4.0;

    // 将 Eigen 稀疏矩阵转换为 OSQP 格式
    std::vector<OSQPFloat> P_x, A_x;
    std::vector<OSQPInt> P_i, P_p, A_i, A_p;

    // 转换 P 矩阵
    P_x.resize(P_sparse.nonZeros());
    P_i.resize(P_sparse.nonZeros());
    P_p.resize(n + 1);
    
    int idx = 0;
    P_p[0] = 0;
    for (int col = 0; col < n; ++col) {
        for (Eigen::SparseMatrix<double>::InnerIterator it(P_sparse, col); it; ++it) {
            P_x[idx] = static_cast<OSQPFloat>(it.value());
            P_i[idx] = static_cast<OSQPInt>(it.row());
            idx++;
        }
        P_p[col + 1] = idx;
    }

    // 转换 A 矩阵
    A_x.resize(A_sparse.nonZeros());
    A_i.resize(A_sparse.nonZeros());
    A_p.resize(n + 1);
    
    idx = 0;
    A_p[0] = 0;
    for (int col = 0; col < n; ++col) {
        for (Eigen::SparseMatrix<double>::InnerIterator it(A_sparse, col); it; ++it) {
            A_x[idx] = static_cast<OSQPFloat>(it.value());
            A_i[idx] = static_cast<OSQPInt>(it.row());
            idx++;
        }
        A_p[col + 1] = idx;
    }

    // ---------- OSQP 数据填充 ----------
    // 创建 CSC 矩阵
    OSQPCscMatrix* P = OSQPCscMatrix_new(n, n, P_sparse.nonZeros(), 
                                         P_x.data(), P_i.data(), P_p.data());
    OSQPCscMatrix* A = OSQPCscMatrix_new(m, n, A_sparse.nonZeros(), 
                                         A_x.data(), A_i.data(), A_p.data());

    // 创建设置
    OSQPSettings* settings = OSQPSettings_new();
    osqp_set_default_settings(settings);
    settings->verbose = true;

    // 创建求解器并设置问题
    OSQPSolver* solver = nullptr;
    osqp_setup(&solver, P, q.data(), A, l.data(), u.data(), m, n, settings);

    // 求解
    osqp_solve(solver);

    // 输出结果
    std::cout << "\n===== Q3: OSQP 求解结果 =====" << std::endl;
    std::cout << "最优解: x = " << solver->solution->x[0] << ", y = " << solver->solution->x[1] << std::endl;
    
    // 目标函数值计算
    double obj = 0.5 * (solver->solution->x[0]*solver->solution->x[0] + 10.0*solver->solution->x[1]*solver->solution->x[1])
                 - 3.0*solver->solution->x[0] - 30.0*solver->solution->x[1] + 49.5;
    std::cout << "目标函数值: " << obj << std::endl;

    // 清理内存
    osqp_cleanup(solver);
    OSQPCscMatrix_free(P);
    OSQPCscMatrix_free(A);
    OSQPSettings_free(settings);

    return 0;
}