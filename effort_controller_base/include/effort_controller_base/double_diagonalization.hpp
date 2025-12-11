#include <Eigen/Dense>
#include <iostream>

#include "effort_controller_base/Utility.h"
#pragma once
// This function computes the damping matrix D_d as in A. Albu-Schaffer, C. Ott,
// U. Frese and G. Hirzinger, "Cartesian impedance control of redundant robots:
// recent results with the DLR-light-weight-arms," 2003 IEEE International
// Conference on Robotics and Automation

/*
Lambda: Inertia matrix of the robot
K_d: Stiffness matrix of the robot
csi: Damping ratio
diag_correction: damping correction to account for inertia inaccuracy
*/


ctrl::Matrix6D compute_correct_damping(
    const ctrl::Matrix6D &Lambda, const ctrl::Matrix6D &K_d,
    const double csi = 1.0,
    // default is zero
    const ctrl::Vector6D diag_correction = ctrl::Vector6D::Zero()) {
  Eigen::GeneralizedSelfAdjointEigenSolver<ctrl::Matrix6D> solver(K_d, Lambda);
  if (solver.info() != Eigen::Success) {
    throw std::runtime_error("Eigen decomposition failed!");
  }
  const ctrl::Matrix6D Q = solver.eigenvectors().transpose().inverse();
  //   std::cout << "Lambda \n"
  //             << Lambda << std::endl
  //             << "Q*Q.t \n"
  //             << Q * Q.transpose() << std::endl;
  //   Eigen::SelfAdjointEigenSolver<const Eigen::MatrixXd>
  //   eigenSolverLambda(Lambda); std::cout << "Lambda eigenvalues: \n"
  //             << eigenSolverLambda.eigenvalues() << std::endl;

  const ctrl::Matrix6D K_d0 = solver.eigenvalues().asDiagonal();
  //   std::cout << "K_d " << K_d << std::endl;
  //   std::cout << "Q * K_d0 * Q.t " << Q * K_d0 * Q.transpose() << std::endl;

  //   Eigen::SelfAdjointEigenSolver<const Eigen::MatrixXd> eigenSolver1(K_d0);
  //   std::cout << "K_d0 eigenvalues: \n"
  //             << eigenSolver1.eigenvalues() << std::endl;

  const ctrl::Matrix6D correction = diag_correction.asDiagonal();
  const ctrl::Matrix6D D_d0 = 2.0 * csi * K_d0.cwiseSqrt() + correction;
  //   std::cout << "D_d0: \n" << D_d0 << std::endl;
  //   Eigen::SelfAdjointEigenSolver<const Eigen::MatrixXd> eigenSolver2(D_d0);
  //   std::cout << "D_d0 eigenvalues: \n"
  //             << eigenSolver2.eigenvalues() << std::endl;

  const ctrl::Matrix6D D_d = Q * D_d0 * Q.transpose();
  //   Eigen::SelfAdjointEigenSolver<const Eigen::MatrixXd> eigenSolver3(D_d);
  //   std::cout << "D_d eigenvalues: \n" << eigenSolver3.eigenvalues() <<
  //   std::endl;

  return D_d;
}
