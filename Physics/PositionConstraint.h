#pragma once
#include "Constraint.h"

namespace NCL {
	namespace CSC8503 {
		class GameObject;

		class PositionConstraint : public Constraint	{
		public:
			PositionConstraint(GameObject* a, GameObject* b, float d);
			~PositionConstraint();

			void UpdateConstraint(float dt) override;
			void DebugDraw(float time) override;
		protected:
			GameObject* objectA;
			GameObject* objectB;

			float idealDistance;
			Vector3 debugColour;

			float FindOffset();
		};
	}
}