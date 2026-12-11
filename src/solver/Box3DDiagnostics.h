// Box3DDiagnostics.h
//
// What a step has to tell the user. Any part adds to Box3DSharedState::diagnostics; the solver node shows it as its
// warnings when the step ends. The texts are one table (Box3DDiagnostics.cpp).
#pragma once

#include <array>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace box3dsolver
{

// In the order the warnings are shown, and that of the texts.
enum class Warning
{
	AffectorNoGeometry,
	ConstraintUnknownName,
	ConstraintTypeIgnored,
	ConstraintUnresolved,
	ConstraintBadAnchorId,
	ConstraintAnchorNoGeometry,
	ConstraintAgentAnchor,
	ConstraintNotLine,
	ConstraintNotMade,
	PointFallback,	   // named: the shape's note
	ObjectFallback,	   // named: the shape's note
	OverriddenData,	   // objects, named: the point attributes
	UnsupportedObject, // named: the object
	UnpackedPrimPoints,
	PointNoBody,
	ObjectNoBody,
	AgentNoShapes,
	AgentNoBody,
	DuplicateId,
	NonFiniteP,
	NonFiniteVelocity,
	SourceTypeMismatch,
	SourceSharedName,
	NonFiniteForce,
	ObjectNotWritten,
	BodyNotMatched,
	StickyNoName,
	StickyNoNetwork,
	PinNoName,
	PinNoNetwork,
	Box3DAssertion,
	Count // not a warning: how many there are
};

class Diagnostics
{
public:
	void add( Warning w, int n = 1 );
	// Keeps the larger count: for what every substep of a frame counts again.
	void atLeast( Warning w, int n );
	// Something the warning names. One message per name, with how often it came; for a warning also counted with add,
	// one message with that count and all the names.
	void addNamed( Warning w, const std::string& name );
	int count( Warning w ) const;
	// The messages' texts, for the warnings that have something to say.
	std::vector<std::string> messages() const;
	void clear();

private:
	std::array<int, static_cast<size_t>( Warning::Count )> myCounts{};
	std::map<std::pair<Warning, std::string>, int> myNames; // (warning, name) -> times
};

} // namespace box3dsolver
