#include "Transform.h"

using namespace NCL::CSC8503;

Transform::Transform()	{
	scale = Vector3(1, 1, 1);
}

Transform::~Transform()	{

}

void Transform::UpdateMatrix() {
	matrix =
		Matrix::Translation(position) *
		Quaternion::RotationMatrix<Matrix4>(orientation) *
		Matrix::Scale(scale);
}

Transform& Transform::SetPosition(const Vector3& worldPos) {
	position = worldPos;
	UpdateMatrix();
	return *this;
}

Transform& Transform::SetScale(const Vector3& worldScale) {
	scale = worldScale;
	UpdateMatrix();
	return *this;
}

Transform& Transform::SetOrientation(const Quaternion& worldOrientation) {
	orientation = worldOrientation;
	UpdateMatrix();
	return *this;
}

Vector3 Transform::Forwards() {
	Vector3 pos = GetPosition();
	Matrix4 mat = GetMatrix();
	Vector3 dir = { mat.array[0][2], mat.array[1][2], mat.array[2][2] };
	return Vector::Normalise(dir);
}

Ray Transform::ForwardsRay() {
	return Ray(GetPosition(), Forwards());
}