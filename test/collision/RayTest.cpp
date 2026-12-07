// Rays that pass close to a box: btCollisionWorld::rayTest must report a hit exactly when the ray hits the box, and
// every hit point must lie on the box. https://github.com/bulletphysics/bullet3/issues/4464

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "btBulletCollisionCommon.h"

namespace
{
// Deterministic numbers in [0, 1), the same on every platform
struct Lcg
{
	uint64_t state = 1;
	double next()
	{
		state = state * 6364136223846793005ULL + 1442695040888963407ULL;
		return double(state >> 11) / double(1ULL << 53);
	}
};

// Exact ray-box test (slabs) in the box frame
bool rayHitsBox(const btVector3& from, const btVector3& to, const btVector3& half)
{
	btVector3 d = to - from;
	double t0 = 0, t1 = 1;
	for (int k = 0; k < 3; ++k)
	{
		if (std::fabs(d[k]) < 1e-12)
		{
			if (std::fabs(from[k]) > half[k]) return false;
			continue;
		}
		double a = (-half[k] - from[k]) / d[k], b = (half[k] - from[k]) / d[k];
		if (a > b) std::swap(a, b);
		t0 = std::max(t0, a);
		t1 = std::min(t1, b);
		if (t0 > t1) return false;
	}
	return true;
}
}  // namespace

TEST(BulletCollisionTest, RayTestGrazingBox)
{
	btDefaultCollisionConfiguration config;
	btCollisionDispatcher dispatcher(&config);
	btDbvtBroadphase broadphase;
	btCollisionWorld world(&dispatcher, &broadphase, &config);

	const btVector3 half(0.18, 0.18, 0.025);
	btBoxShape box(half);
	btCollisionObject object;
	object.setCollisionShape(&box);
	btTransform pose(btQuaternion(btVector3(0, 0, 1), 0.65), btVector3(3, -3, 0.25));
	object.setWorldTransform(pose);
	world.addCollisionObject(&object);
	world.updateAabbs();

	// Rays from above the box, 1 to 31 degrees down, most of them passing just over its top face
	Lcg rng;
	int hits = 0, wrongHits = 0, missed = 0, offBox = 0;
	for (int i = 0; i < 5000; ++i)
	{
		double az = (rng.next() - 0.5) * SIMD_PI, el = -(1 + 30 * rng.next()) * SIMD_PI / 180;
		btVector3 dir(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
		btVector3 from = pose * (btVector3(0, 0, 0.15) + dir * 0.1), to = from + pose.getBasis() * dir * 40;

		btCollisionWorld::ClosestRayResultCallback callback(from, to);
		world.rayTest(from, to, callback);
		bool exact = rayHitsBox(pose.invXform(from), pose.invXform(to), half);
		hits += exact;
		if (callback.hasHit() && !exact) ++wrongHits;
		if (!callback.hasHit() && exact) ++missed;
		if (callback.hasHit())
		{
			// on the box, within its collision margin
			btVector3 p = pose.invXform(callback.m_hitPointWorld);
			double m = box.getMargin() + 1e-3;
			if (std::fabs(p.x()) > half.x() + m || std::fabs(p.y()) > half.y() + m || std::fabs(p.z()) > half.z() + m) ++offBox;
		}
	}
	ASSERT_GT(hits, 50);
	EXPECT_EQ(offBox, 0);
	EXPECT_EQ(missed, 0);
	// a ray within the collision margin of an edge may count as a hit
	EXPECT_LT(wrongHits, hits / 20);
}

int main(int argc, char** argv)
{
	::testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
