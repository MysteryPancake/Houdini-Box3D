// The Break Thresholds entries' frame rules and Variance (core/Box3DBreakRules.h).
#include "TestUtil.h"
#include "core/Box3DBreakRules.h"

#include <string>

int main()
{
	b3dop::BreakRule r;
	CHECK( !r.atFrameHits( 10.0, 0.5 ) );
	r.useAtFrame = true;
	r.atFrame = 10.0;
	CHECK( r.atFrameHits( 10.0, 0.5 ) );
	CHECK( r.atFrameHits( 10.4, 0.5 ) );
	CHECK( !r.atFrameHits( 10.5, 0.5 ) ); // open window, as Bullet's
	CHECK( !r.atFrameHits( 9.5, 0.5 ) );

	CHECK( !r.fromFrameWaits( 1.0 ) );
	r.useFromFrame = true;
	r.fromFrame = 5.0;
	CHECK( r.fromFrameWaits( 4.9 ) );
	CHECK( !r.fromFrameWaits( 5.0 ) );
	CHECK( r.fromFrameReached( 5.0, 1.0 ) );
	CHECK( r.fromFrameReached( 5.5, 1.0 ) );
	CHECK( !r.fromFrameReached( 6.0, 1.0 ) );
	CHECK( !r.fromFrameReached( 4.5, 1.0 ) );

	CHECK( !r.anyUpdate() );
	r.thresholds[1].use = true;
	r.thresholds[1].update = true;
	CHECK( !r.anyUpdate() ); // no attribute to read
	r.thresholds[1].attrib = "strength";
	CHECK( r.anyUpdate() );

	// Group: empty, blank and "*" take every constraint, anything else limits the entry.
	CHECK( b3dop::kBreakReadings == 5 && std::string( b3dop::kBreakReadingNames[2] ) == "force" );
	CHECK( !r.usesGroup() );
	r.group = "  *";
	CHECK( !r.usesGroup() );
	r.group = " ";
	CHECK( !r.usesGroup() );
	r.group = "@strength>2";
	CHECK( r.usesGroup() && r.groupIsDynamic() );
	r.group = "left*";
	CHECK( r.usesGroup() && !r.groupIsDynamic() );

	// Variance: the same per id, inside [1 - v, 1 + v], spread over it.
	double lo = 2.0, hi = 0.0, sum = 0.0;
	const int n = 10000;
	for ( int i = 0; i < n; ++i )
	{
		const float f = b3dop::breakVarianceFactor( i, 0.25f );
		CHECK( f >= 0.75f && f <= 1.25f );
		lo = f < lo ? f : lo;
		hi = f > hi ? f : hi;
		sum += f;
	}
	CHECK( lo < 0.76 && hi > 1.24 );
	CHECK( near( sum / n, 1.0, 0.01 ) );
	CHECK( b3dop::breakVarianceFactor( 42, 0.25f ) == b3dop::breakVarianceFactor( 42, 0.25f ) );
	CHECK( b3dop::breakVarianceFactor( 42, 0.0f ) == 1.0f );
	return fails ? 1 : 0;
}
