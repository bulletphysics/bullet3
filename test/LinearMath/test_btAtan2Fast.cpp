#include "LinearMath/btScalar.h"
#include <gtest/gtest.h>
#include <cmath>

GTEST_TEST(LinearMath, btAtan2FastZero)
{
	btScalar result = btAtan2Fast(btScalar(0.0), btScalar(0.0));
	EXPECT_FALSE(std::isnan(static_cast<double>(result)));
	EXPECT_EQ(btScalar(0.0), result);
}

GTEST_TEST(LinearMath, btAtan2FastLargeFinite)
{
	const btScalar max_finite = SIMD_INFINITY;
	const btScalar x_large = max_finite * btScalar(0.9);
	const btScalar y_large = max_finite * btScalar(0.3);
	const btScalar x_neg = -x_large;
	const btScalar y_neg = -y_large;

	struct Case
	{
		btScalar y;
		btScalar x;
	};
	const Case cases[] = {
		{y_large, x_large},
		{y_neg, x_large},
		{y_large, x_neg},
		{y_neg, x_neg},
	};

	for (const Case& c : cases)
	{
		const btScalar result = btAtan2Fast(c.y, c.x);
		const double expected = std::atan2(static_cast<double>(c.y), static_cast<double>(c.x));
		EXPECT_FALSE(std::isnan(static_cast<double>(result)));
		EXPECT_NEAR(static_cast<double>(result), expected, 0.1);
	}
}

int main(int argc, char** argv)
{
	::testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
