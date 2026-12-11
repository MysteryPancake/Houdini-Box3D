// Box3DDiagnostics.cpp
#include "solver/Box3DDiagnostics.h"

#include <algorithm>
#include <cstring>
#include <iterator>

namespace box3dsolver
{

namespace
{

// One per Warning, in its order. {n} is the count, {name} the name or names.
constexpr const char* kWarningTexts[] = {
	// AffectorNoGeometry
	"{n} affector object(s) have no usable collision geometry (they need polygons, a height field or points) and are "
	"ignored",
	// ConstraintUnknownName
	"{n} constraint primitive(s) have a constraint_name that names no Box3D, Glue, Hard, Spring, Soft or Cone Twist "
	"constraint relationship and are ignored",
	// ConstraintTypeIgnored
	"{n} constraint primitive(s) on a Box3D joint node have a constraint_type of position or rotation, which is only "
	"read for Glue, Hard, Spring, Soft and Cone Twist constraints (the joint type decides what is constrained)",
	// ConstraintUnresolved
	"{n} constraint primitive(s) name a piece or object that does not exist and are ignored",
	// ConstraintBadAnchorId
	"{n} constraint anchor(s) have an anchor_id that is not a point or vertex of the named object and are ignored",
	// ConstraintAnchorNoGeometry
	"{n} constraint anchor(s) have an anchor_id on a body whose geometry could not be read and are ignored",
	// ConstraintAgentAnchor
	"{n} constraint anchor(s) name a crowd agent transform with no ragdoll body on or above it and are ignored",
	// ConstraintNotLine
	"{n} constraint primitive(s) are not two-point lines and are ignored",
	// ConstraintNotMade
	"{n} constraint primitive(s) could not be made (both ends on the world, or the same body twice)",
	// PointFallback
	"{n} point(s): {name}",
	// ObjectFallback
	"{n} object(s): {name}",
	// OverriddenData
	"point attribute(s) {name} override Box3D Data on {n} object(s): the points' values are used. RBD Packed Object "
	"writes these from its own parameters: set them there, or on a Box3D Packed Object",
	// UnsupportedObject
	"{name}: Geometry does not contain any primitive types supported by the solver. Pack the pieces (Pack or Assemble "
	"SOP), or use the Box3D Solver SOP, which packs its inputs. The object is not simulated",
	// UnpackedPrimPoints
	"{n} point(s) belong to primitives that are not packed and are not simulated (only packed primitives and loose "
	"points are)",
	// PointNoBody
	"{n} point(s) could not be turned into a body and are not simulated",
	// ObjectNoBody
	"{n} object(s) could not be turned into a body and are not simulated",
	// AgentNoShapes
	"{n} crowd agent(s) have no collision layer with shapes and are not simulated",
	// AgentNoBody
	"{n} crowd agent body(ies) could not be made and are not simulated",
	// DuplicateId
	"{n} point(s) share an `id` with another point; only the first of each is simulated",
	// NonFiniteP
	"{n} point(s) have a non-finite P and are skipped",
	// NonFiniteVelocity
	"{n} point(s) have a non-finite v or w; it was treated as zero",
	// SourceTypeMismatch
	"{n} deforming piece(s) not updated: the source SOP packs them as another primitive type",
	// SourceSharedName
	"{n} deforming piece(s) not updated: their `name` is not unique",
	// NonFiniteForce
	"{n} body(ies) got a non-finite force or torque from a Force DOP; it was ignored",
	// ObjectNotWritten
	"{n} object(s) have Position data the solver cannot write (not a Position or Motion); their results were not "
	"written back",
	// BodyNotMatched
	"{n} body(ies) could not be matched to a point; their results were not written back",
	// StickyNoName
	"{n} sticky collision(s) not made: a piece has no point `name` (or shares one)",
	// StickyNoNetwork
	"{n} sticky collision(s) not made: no constraint network with Glue data",
	// PinNoName
	"{n} pin(s) not made: a pinned piece has no point `name` (or shares one)",
	// PinNoNetwork
	"{n} pin(s) not made: no constraint network with the Glue, Hard or Soft data a `__pin` of 1, 2 or 3 uses",
	// Box3DAssertion
	"{n} internal Box3D assertion(s) failed this step and were ignored (details in Houdini's console). Results may be "
	"wrong.",
};
static_assert( std::size( kWarningTexts ) == static_cast<size_t>( Warning::Count ), "one text per Warning" );

void fill( std::string& text, const char* key, const std::string& value )
{
	const size_t at = text.find( key );
	if ( at != std::string::npos )
		text.replace( at, std::strlen( key ), value );
}

std::string message( Warning w, int n, const std::string& name )
{
	std::string text = kWarningTexts[static_cast<size_t>( w )];
	fill( text, "{n}", std::to_string( n ) ); // first: a name may hold braces
	fill( text, "{name}", name );
	return text;
}

} // namespace

void Diagnostics::add( Warning w, int n )
{
	myCounts[static_cast<size_t>( w )] += n;
}

void Diagnostics::atLeast( Warning w, int n )
{
	int& count = myCounts[static_cast<size_t>( w )];
	count = std::max( count, n );
}

void Diagnostics::addNamed( Warning w, const std::string& name )
{
	++myNames[{ w, name }];
}

int Diagnostics::count( Warning w ) const
{
	return myCounts[static_cast<size_t>( w )];
}

std::vector<std::string> Diagnostics::messages() const
{
	std::vector<std::string> out;
	auto named = myNames.begin(); // sorted by warning, as the loop goes
	for ( size_t i = 0; i < myCounts.size(); ++i )
	{
		const Warning w = static_cast<Warning>( i );
		const int total = myCounts[i];
		std::string all;
		for ( ; named != myNames.end() && named->first.first == w; ++named )
		{
			if ( total > 0 )
				all += ( all.empty() ? "" : ", " ) + named->first.second;
			else
				out.push_back( message( w, named->second, named->first.second ) );
		}
		if ( total > 0 )
			out.push_back( message( w, total, all ) );
	}
	return out;
}

void Diagnostics::clear()
{
	myCounts.fill( 0 );
	myNames.clear();
}

} // namespace box3dsolver
