/* HPL1Engine addition to Julio Jerez's Newton 1.53 compatibility layer.
* Same zlib licence as the rest of the layer (see LICENSE). Never sent upstream.
*
* In 1.53, a hinge, slider or corkscrew user callback can ask for one extra
* constraint row along the joint's pin: it fills in a NewtonHingeSliderUpdateDesc
* (an acceleration and optional force bounds) and returns non-zero. HPL1 builds
* all its joint limits (doors, levers, drawers, screws), "friction" and motors
* on this. The layer called the callbacks but threw the result away; these
* helpers add the row the way Newton 2.36 (the closest open relative of 1.53,
* dgHingeConstraint / dgSlidingConstraint / dgCorkscrewConstraint) does:
* after the joint's base rows, along the child's pin axis, as a motor row with
* the requested acceleration, bounded by the requested min/max force.
*/

#ifndef NEWTON_HPL1_JOINTS_H
#define NEWTON_HPL1_JOINTS_H

#include "newtonStdafx.h"
#include "Newton.h"

// Unbounded, as in 1.53: a callback that leaves these alone gets a row with no
// force limit. HPL1 sets one side to 0 to make a one-sided stop.
inline void HPL1InitCallbackDesc(NewtonHingeSliderUpdateDesc& param, const ndConstraintDescritor& desc)
{
	param.m_accel = dFloat(0.0f);
	param.m_timestep = desc.m_timestep;
	param.m_minFriction = D_MIN_BOUND;
	param.m_maxFriction = D_MAX_BOUND;
}

// The callback rows of one joint in the current step, kept so the row can be
// solved as 1.53 solved it.
//
// 1.53 solves each step once: the callback's acceleration changes the joint's
// speed by accel * dt, whatever else touches the bodies. Newton 4 splits the
// solve into 4 substeps (ndDynamicsUpdate::CalculateForces) and gives a motor
// row the same acceleration in each of them. HPL1's stop rows ask for
// -speed / dt, so that is the same as long as nothing else acts along the
// pin. But when a contact stops the body first (a drawer closing against a
// wall trim right at its stop), the stop row keeps pushing for the rest of the
// step and throws the body back out at most of its incoming speed (level01_18
// desk drawers). So the row aims at the speed 1.53 would end the step with,
// speed at the start + accel * dt, and each substep asks for whatever is
// still missing over the time left. Alone, that is the same constant
// acceleration as before.
struct HPL1CallbackRows
{
	HPL1CallbackRows() : m_count(0), m_substep(0), m_step(0.0f) {}
	void Reset(const ndConstraintDescritor& desc)
	{
		m_count = 0;
		m_substep = 0;
		m_step = desc.m_timestep;
	}
	ndInt32 m_count;
	ndInt32 m_substep;
	ndFloat32 m_step;
	ndInt32 m_row[2];
	ndFloat32 m_targetSpeed[2];
};

inline ndFloat32 HPL1RowSpeed(const ndJointBilateralConstraint* const joint, const ndJacobianPair& jacobian)
{
	const ndBodyKinematic* const body0 = joint->GetBody0();
	const ndBodyKinematic* const body1 = joint->GetBody1();
	const ndVector speed(
		jacobian.m_jacobianM0.m_linear * body0->GetVelocity() + jacobian.m_jacobianM0.m_angular * body0->GetOmega() +
		jacobian.m_jacobianM1.m_linear * body1->GetVelocity() + jacobian.m_jacobianM1.m_angular * body1->GetOmega());
	return speed.AddHorizontal().GetScalar();
}

// Called from the joint's JointAccelerations, after the base class, once per
// substep: replaces each callback row's acceleration (see HPL1CallbackRows).
inline void HPL1CallbackRowsAccelerations(const ndJointBilateralConstraint* const joint, HPL1CallbackRows& rows, ndJointAccelerationDecriptor* const desc)
{
	if (rows.m_count == 0)
	{
		return;
	}
	const ndFloat32 timeLeft = ndMax(rows.m_step - ndFloat32(rows.m_substep) * desc->m_timestep, desc->m_timestep);
	rows.m_substep++;
	for (ndInt32 i = 0; i < rows.m_count; ++i)
	{
		const ndInt32 k = rows.m_row[i];
		if (k >= desc->m_rowsCount)
		{
			continue;
		}
		const ndFloat32 speed = HPL1RowSpeed(joint, desc->m_leftHandSide[k].m_Jt);
		ndRightHandSide& rhs = desc->m_rightHandSide[k];
		rhs.m_coordenateAccel = (rows.m_targetSpeed[i] - speed) / timeLeft + rhs.m_deltaAccel;
	}
}

// Adds the row a callback asked for. angular = rotation about the pin (hinge,
// corkscrew rotation); otherwise translation along the pin (slider, corkscrew
// translation).
inline void HPL1SubmitCallbackRow(ndJointBilateralConstraint* const joint, ndConstraintDescritor& desc, const NewtonHingeSliderUpdateDesc& param, bool angular, HPL1CallbackRows& rows)
{
	ndMatrix matrix0;
	ndMatrix matrix1;
	joint->CalculateGlobalMatrix(matrix0, matrix1);
	if (angular)
	{
		joint->AddAngularRowJacobian(desc, matrix0.m_front, ndFloat32(0.0f));
	}
	else
	{
		// The point on the parent's pin line closest to the child's pivot, so
		// the row carries no position error of its own (as 2.36 does).
		const ndFloat32 along = (matrix0.m_posit - matrix1.m_posit).DotProduct(matrix1.m_front).GetScalar();
		const ndVector p1(matrix1.m_posit + matrix1.m_front.Scale(along));
		joint->AddLinearRowJacobian(desc, matrix0.m_posit, p1, matrix0.m_front);
	}
	joint->SetMotorAcceleration(desc, param.m_accel);
	const ndInt32 row = desc.m_rowsCount - 1;
	if (rows.m_count < 2)
	{
		rows.m_row[rows.m_count] = row;
		rows.m_targetSpeed[rows.m_count] = HPL1RowSpeed(joint, desc.m_jacobian[row]) + param.m_accel * desc.m_timestep;
		rows.m_count++;
	}
	if (param.m_minFriction > D_MIN_BOUND)
	{
		joint->SetLowerFriction(desc, param.m_minFriction);
	}
	if (param.m_maxFriction < D_MAX_BOUND)
	{
		joint->SetHighFriction(desc, param.m_maxFriction);
	}
}

#endif
