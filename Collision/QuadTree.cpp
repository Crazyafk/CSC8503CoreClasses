#include "QuadTree.h"
using namespace NCL;
using namespace NCL::CSC8503;

template<class T>
void QuadTreeNode<T>::OperateOnContents(QuadTreeFunc& func) {
	if (children) {
		for (int i = 0; i < 4; ++i) {
			children[i].OperateOnContents(func);
		}
	}
	else {
		if (!contents.empty()) func(contents);
	}
}

template<class T>
void QuadTreeNode<T>::Split() {
	Vector2 halfSize = size / 2.0f;
	children = new QuadTreeNode<T>[4];

	children[0] = QuadTreeNode<T>(position + Vector2(- halfSize.x, halfSize.y), halfSize);
	children[1] = QuadTreeNode<T>(position + Vector2(halfSize.x, halfSize.y), halfSize);
	children[2] = QuadTreeNode<T>(position + Vector2(-halfSize.x, -halfSize.y), halfSize);
	children[3] = QuadTreeNode<T>(position + Vector2(halfSize.x, -halfSize.y), halfSize);
}

template<class T>
void QuadTreeNode<T>::SplitAndDistribute(int depthLeft, int maxSize) {
	Split();
	for (const auto& entry : contents) {
		for (int i = 0; i < 4; ++i) {
			children[i].Insert(entry.object, entry.pos, entry.size,
				depthLeft - 1, maxSize);
		}
	}
	contents.clear();
}

template<class T>
void QuadTreeNode<T>::Insert(T& object, const Vector3& objectPos, const Vector3& objectSize, int depthLeft, int maxSize) {
	static const float min_y_extent = -1000;
	static const float max_y_extent = 1000;

	if (!CollisionDetection::AABBTest(objectPos, Vector3(position.x, min_y_extent, position.y),
		objectSize, Vector3(size.x, max_y_extent, size.y))) {
		return;		//not in this node's area!
	}
	if (children) { //descend till we find a leaf node
		for (int i = 0; i < 4; ++i) {
			children[i].Insert(object, objectPos, objectSize, depthLeft - 1, maxSize);
		}
	}
	else {			//leaf node!
		contents.push_back(QuadTreeEntry<T>(object, objectPos, objectSize));
		if ((int)contents.size() > maxSize && depthLeft > 0) {
			SplitAndDistribute(depthLeft, maxSize);
		}
	}
}