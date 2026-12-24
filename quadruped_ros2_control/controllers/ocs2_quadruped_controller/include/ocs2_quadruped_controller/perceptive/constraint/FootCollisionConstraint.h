//
// Created by biao on 3/21/25.
//

#pragma once

#include <ocs2_quadruped_controller/interface/SwitchedModelReferenceManager.h>
#include <ocs2_core/constraint/StateConstraint.h>
#include <ocs2_robotic_tools/end_effector/EndEffectorKinematics.h>
#include <grid_map_sdf/SignedDistanceField.hpp>

#include <iomanip> // 用于格式化输出
#include <chrono>  // 用于添加时间戳
#include <thread>


namespace ocs2::legged_robot
{
    class FootCollisionConstraint final : public StateConstraint
    {
    public:
        FootCollisionConstraint(const SwitchedModelReferenceManager& referenceManager,
                                const EndEffectorKinematics<scalar_t>& endEffectorKinematics,
                                std::shared_ptr<grid_map::SignedDistanceField> sdfPtr, size_t contactPointIndex,
                                scalar_t clearance,
                                const EndEffectorKinematics<scalar_t>* lowerLegKinematics = nullptr);

        ~FootCollisionConstraint() override = default;
        FootCollisionConstraint* clone() const override { return new FootCollisionConstraint(*this); }

        bool isActive(scalar_t time) const override;
        size_t getNumConstraints(scalar_t /*time*/) const override { return lowerLegKinematicsPtr_ ? 3 : 1; }
        vector_t getValue(scalar_t time, const vector_t& state, const PreComputation& preComp) const override;
        VectorFunctionLinearApproximation getLinearApproximation(scalar_t time, const vector_t& state,
                                                                 const PreComputation& preComp) const override;

    private:
        FootCollisionConstraint(const FootCollisionConstraint& rhs);
        bool footActive(scalar_t time) const;

        const SwitchedModelReferenceManager* referenceManagerPtr_;
        std::unique_ptr<EndEffectorKinematics<scalar_t>> endEffectorKinematicsPtr_;
        std::shared_ptr<grid_map::SignedDistanceField> sdfPtr_;

        const size_t contactPointIndex_;
        const scalar_t clearance_;
        std::unique_ptr<EndEffectorKinematics<scalar_t>> lowerLegKinematicsPtr_;
        VectorFunctionLinearApproximation lowerLegApproximation(scalar_t time, const vector_t& state,
                                                                 bool derivatives) const;


        mutable std::mutex sdfMutex_;
        mutable std::atomic<size_t> callCounter_{0}; // 添加调用计数器
    };
} // namespace legged
