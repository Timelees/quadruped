/******************************************************************************
Copyright (c) 2020, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#include <gtest/gtest.h>

#include "ocs2_sqp/SqpSolver.h"

#include <ocs2_core/initialization/DefaultInitializer.h>

#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <ocs2_oc/test/testProblemsGeneration.h>

TEST(test_inequalities, linesearch_rejects_cost_decrease_into_wall) {
  ocs2::FilterLinesearch filter;
  filter.g_max = .01; filter.g_min = 1e-6; filter.gamma_c = 1e-6; filter.armijoFactor = 1e-4;
  ocs2::PerformanceIndex baseline, candidate;
  baseline.merit = 100.; candidate.merit = 0.; candidate.inequalityConstraintsSSE = 1.;
  EXPECT_FALSE(filter.acceptStep(baseline,candidate,-1.).first);
}

// A cost-only rollout wants to leave x<=0.25. Both state and reduced-input
// inequalities must reach HPIPM, rather than merely appearing in metrics.
TEST(test_inequalities, state_and_input_with_projected_equalities) {
  using namespace ocs2;
  for (bool project : {true, false}) {
    OptimalControlProblem problem;
    auto dynamics = VectorFunctionLinearApproximation::Zero(1, 1, 2);
    dynamics.dfdu.setOnes();
    problem.dynamicsPtr = getOcs2Dynamics(dynamics);
    auto cost = ScalarFunctionQuadraticApproximation::Zero(1, 2);
    cost.dfdxx(0,0) = 10.;
    cost.dfduu.setIdentity(); cost.dfduu *= .01;
    problem.costPtr->add("tracking", getOcs2Cost(cost));
    problem.finalCostPtr->add("terminal", getOcs2StateCost(cost));
    auto equality = VectorFunctionLinearApproximation::Zero(1, 1, 2);
    equality.dfdu << 1., -1.;
    problem.equalityConstraintPtr->add("same_inputs", getOcs2Constraints(equality));
    auto stateBound = VectorFunctionLinearApproximation::Zero(1, 1, 0);
    stateBound.f[0] = .25; stateBound.dfdx(0,0) = -1.;
    problem.stateInequalityConstraintPtr->add("wall", getOcs2StateOnlyConstraints(stateBound));
    problem.finalInequalityConstraintPtr->add("wall", getOcs2StateOnlyConstraints(stateBound));
    auto inputBound = VectorFunctionLinearApproximation::Zero(2, 1, 2);
    inputBound.f << .3, .3;
    inputBound.dfdu << -1., 0., 1., 0.;
    problem.inequalityConstraintPtr->add("input_bounds", getOcs2Constraints(inputBound));
    auto manager = std::make_shared<ReferenceManager>(TargetTrajectories(
        {0.}, {vector_t::Constant(1, 2.)}, {vector_t::Zero(2)}));
    problem.targetTrajectoriesPtr = &manager->getTargetTrajectories();
    DefaultInitializer initializer(2);
    sqp::Settings settings;
    settings.dt = .05; settings.sqpIteration = 10; settings.nThreads = 1;
    settings.projectStateInputEqualityConstraints = project;
    settings.printSolverStatistics = false;
    settings.enableLogging = false;
    SqpSolver solver(settings, problem, initializer);
    solver.setReferenceManager(manager);
    solver.run(0., vector_t::Zero(1), 1.);
    const auto solution = solver.primalSolution(1.);
    ASSERT_GT(solution.stateTrajectory_.back()[0], .24);
    for (const auto& x : solution.stateTrajectory_) EXPECT_LE(x[0], .25 + 1e-6);
    for (const auto& u : solution.inputTrajectory_) {
      EXPECT_NEAR(u[0], u[1], 1e-6);
      EXPECT_LE(std::abs(u[0]), .3 + 1e-6);
    }
    EXPECT_THROW(solver.run(0., vector_t::Ones(1), 1.), std::runtime_error);
  }
}

namespace ocs2 {
namespace {

std::pair<PrimalSolution, std::vector<PerformanceIndex>> solveWithFeedbackSetting(
    bool feedback, bool emptyConstraint, const VectorFunctionLinearApproximation& dynamicsMatrices,
    const ScalarFunctionQuadraticApproximation& costMatrices) {
  int n = dynamicsMatrices.dfdu.rows();
  int m = dynamicsMatrices.dfdu.cols();

  ocs2::OptimalControlProblem problem;

  // System
  problem.dynamicsPtr = getOcs2Dynamics(dynamicsMatrices);

  // Cost
  problem.costPtr->add("intermediateCost", ocs2::getOcs2Cost(costMatrices));
  problem.finalCostPtr->add("finalCost", ocs2::getOcs2StateCost(costMatrices));

  // Reference Managaer
  ocs2::TargetTrajectories targetTrajectories({0.0}, {ocs2::vector_t::Ones(n)}, {ocs2::vector_t::Ones(m)});
  auto referenceManagerPtr = std::make_shared<ReferenceManager>(targetTrajectories);

  problem.targetTrajectoriesPtr = &referenceManagerPtr->getTargetTrajectories();

  if (emptyConstraint) {
    problem.equalityConstraintPtr->add("intermediateCost", ocs2::getOcs2Constraints(getRandomConstraints(n, m, 0)));
  }

  ocs2::DefaultInitializer zeroInitializer(m);

  // Solver settings
  ocs2::sqp::Settings settings;
  settings.dt = 0.05;
  settings.sqpIteration = 10;
  settings.projectStateInputEqualityConstraints = true;
  settings.useFeedbackPolicy = feedback;
  settings.printSolverStatistics = true;
  settings.printSolverStatus = true;
  settings.printLinesearch = true;
  settings.nThreads = 100;

  // Additional problem definitions
  const ocs2::scalar_t startTime = 0.0;
  const ocs2::scalar_t finalTime = 1.0;
  const ocs2::vector_t initState = ocs2::vector_t::Ones(n);

  // Construct solver
  ocs2::SqpSolver solver(settings, problem, zeroInitializer);
  solver.setReferenceManager(referenceManagerPtr);

  // Solve
  solver.run(startTime, initState, finalTime);
  return {solver.primalSolution(finalTime), solver.getIterationsLog()};
}

}  // namespace
}  // namespace ocs2

TEST(test_unconstrained, withFeedback) {
  int n = 3;
  int m = 2;
  const double tol = 1e-9;
  const auto dynamics = ocs2::getRandomDynamics(n, m);
  const auto costs = ocs2::getRandomCost(n, m);
  const auto solWithEmptyConstraint = ocs2::solveWithFeedbackSetting(true, true, dynamics, costs);
  const auto solWithNullConstraint = ocs2::solveWithFeedbackSetting(true, false, dynamics, costs);

  /*
   * Assert performance
   * - Contains 2 performance indices, 1 for the initialization, 1 for the iteration.
   * - Linear dynamics should be satisfied after the step.
   */
  ASSERT_LE(solWithEmptyConstraint.second.size(), 2);
  ASSERT_LE(solWithNullConstraint.second.size(), 2);
  ASSERT_LT(solWithEmptyConstraint.second.back().dynamicsViolationSSE, tol);
  ASSERT_LT(solWithNullConstraint.second.back().dynamicsViolationSSE, tol);

  // Compare
  const auto& withEmptyConstraint = solWithEmptyConstraint.first;
  const auto& withNullConstraint = solWithNullConstraint.first;
  for (int i = 0; i < withEmptyConstraint.timeTrajectory_.size(); i++) {
    ASSERT_DOUBLE_EQ(withEmptyConstraint.timeTrajectory_[i], withNullConstraint.timeTrajectory_[i]);
    ASSERT_TRUE(withEmptyConstraint.stateTrajectory_[i].isApprox(withNullConstraint.stateTrajectory_[i], tol));
    ASSERT_TRUE(withEmptyConstraint.inputTrajectory_[i].isApprox(withNullConstraint.inputTrajectory_[i], tol));
    const auto t = withEmptyConstraint.timeTrajectory_[i];
    const auto& x = withEmptyConstraint.stateTrajectory_[i];
    ASSERT_TRUE(
        withEmptyConstraint.controllerPtr_->computeInput(t, x).isApprox(withNullConstraint.controllerPtr_->computeInput(t, x), tol));
  }
}

TEST(test_unconstrained, noFeedback) {
  int n = 3;
  int m = 2;
  const double tol = 1e-9;
  const auto dynamics = ocs2::getRandomDynamics(n, m);
  const auto costs = ocs2::getRandomCost(n, m);
  const auto solWithEmptyConstraint = ocs2::solveWithFeedbackSetting(false, true, dynamics, costs);
  const auto solWithNullConstraint = ocs2::solveWithFeedbackSetting(false, false, dynamics, costs);

  /*
   * Assert performance
   * - Contains 2 performance indices, 1 for the initialization, 1 for the iteration.
   * - Linear dynamics should be satisfied after the step.
   */
  ASSERT_LE(solWithEmptyConstraint.second.size(), 2);
  ASSERT_LE(solWithNullConstraint.second.size(), 2);
  ASSERT_LT(solWithEmptyConstraint.second.back().dynamicsViolationSSE, tol);
  ASSERT_LT(solWithNullConstraint.second.back().dynamicsViolationSSE, tol);

  // Compare
  const auto& withEmptyConstraint = solWithEmptyConstraint.first;
  const auto& withNullConstraint = solWithNullConstraint.first;
  for (int i = 0; i < withEmptyConstraint.timeTrajectory_.size(); i++) {
    ASSERT_DOUBLE_EQ(withEmptyConstraint.timeTrajectory_[i], withNullConstraint.timeTrajectory_[i]);
    ASSERT_TRUE(withEmptyConstraint.stateTrajectory_[i].isApprox(withNullConstraint.stateTrajectory_[i], tol));
    ASSERT_TRUE(withEmptyConstraint.inputTrajectory_[i].isApprox(withNullConstraint.inputTrajectory_[i], tol));

    const auto t = withEmptyConstraint.timeTrajectory_[i];
    const auto& x = withEmptyConstraint.stateTrajectory_[i];
    ASSERT_TRUE(
        withEmptyConstraint.controllerPtr_->computeInput(t, x).isApprox(withNullConstraint.controllerPtr_->computeInput(t, x), tol));
  }
}
