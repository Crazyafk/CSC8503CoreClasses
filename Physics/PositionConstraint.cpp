#include "PositionConstraint.h"
//#include "../../Common/Vector3.h"
#include "GameObject.h"
#include "PhysicsObject.h"
#include "Debug.h"



using namespace NCL;
using namespace Maths;
using namespace CSC8503;

PositionConstraint::PositionConstraint(GameObject* a, GameObject* b, float d)
{
	objectA			= a;
	objectB			= b;
	idealDistance	= d;
	debugColour = {
		(std::rand() / (float)RAND_MAX),
		(std::rand() / (float)RAND_MAX),
		(std::rand() / (float)RAND_MAX) 
	};
}

PositionConstraint::~PositionConstraint()
{

}

//a simple constraint that stops objects from being more than <distance> away
//from each other...this would be all we need to simulate a rope, or a ragdoll
void PositionConstraint::UpdateConstraint(float dt)	{
	const float biasFactor = 0.065f;

	float offset = FindOffset();
	if (abs(offset) == 0) return;

	//if (offset < 0) return; //rope, not rod?

	Vector3 relativePos =
		objectA->GetTransform().GetPosition() -
		objectB->GetTransform().GetPosition();

	PhysicsObject* physA = objectA->GetPhysicsObject();
	PhysicsObject* physB = objectB->GetPhysicsObject();

	float constraintMass = physA->GetInverseMass() + physA->GetInverseMass();
	if (constraintMass == 0) return;

	Vector3 offsetDir = Vector::Normalise(relativePos);
	Vector3 relativeVelocity = physA->GetLinearVelocity() - physB->GetLinearVelocity();
	float velocityDot = Vector::Dot(relativeVelocity, offsetDir); //how much of their velocity impacts constraint

	float bias = -(biasFactor / dt) * offset;
	float lambda = -(velocityDot + bias) / constraintMass;

	physA->ApplyLinearImpulse(offsetDir * lambda);
	physB->ApplyLinearImpulse(-offsetDir * lambda);
}

void PositionConstraint::DebugDraw(float time) {
	const float refOpaqueOffset = 50;

	Vector3 startPos = objectA->GetTransform().GetPosition();
	Vector3 endPos = objectB->GetTransform().GetPosition();

	float alpha = FindOffset() / refOpaqueOffset;
	Vector4 colour = Vector4(debugColour, alpha);

	Debug::DrawLine(startPos, endPos, colour, time);
}

float PositionConstraint::FindOffset() {
	Vector3 relativePos =
		objectA->GetTransform().GetPosition() -
		objectB->GetTransform().GetPosition();
	float currentDistance = Vector::Length(relativePos);

	return idealDistance - currentDistance;
}