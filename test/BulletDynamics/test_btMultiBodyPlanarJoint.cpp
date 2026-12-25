#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Featherstone/btMultiBody.h>
#include <gtest/gtest.h>

GTEST_TEST(BulletDynamics, MultiBodyPlanarJointAxisAlongNegativeX)
{
	btMultiBody body(1, 1, btVector3(1, 1, 1), false, false);
	body.setupPlanar(0, 1, btVector3(1, 1, 1), -1, btQuaternion::getIdentity(), btVector3(-1, 0, 0), btVector3(0, 0, 0), false);

	const btVector3 normal = body.getLink(0).getAxisTop(0);
	const btVector3 first = body.getLink(0).getAxisBottom(1);
	const btVector3 second = body.getLink(0).getAxisBottom(2);

	//the two translation axes must be unit vectors spanning the plane
	EXPECT_NEAR(1, first.length(), 1e-6);
	EXPECT_NEAR(1, second.length(), 1e-6);
	EXPECT_NEAR(0, first.dot(normal), 1e-6);
	EXPECT_NEAR(0, second.dot(normal), 1e-6);
	EXPECT_NEAR(0, first.dot(second), 1e-6);
}

int main(int argc, char** argv)
{
	::testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
