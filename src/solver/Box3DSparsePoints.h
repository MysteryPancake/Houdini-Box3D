// Box3DSparsePoints.h
//
// Settings kept only for the points that have them (drag and limits, sticky collisions, pins): entries in offset
// order, found by point offset and read again when a signature of the attributes changes.
#pragma once

#include <algorithm>
#include <cstdint>
#include <vector>

// `Entry` has the point's offset as `off`.
template <typename Entry> class Box3DSparsePoints
{
public:
	// When `signature` is not the last one: `read( entries )` fills the emptied entries again, in offset order.
	template <typename Read> void refresh( uint64_t signature, Read&& read )
	{
		if ( signature == mySignature )
			return;
		mySignature = signature;
		myEntries.clear();
		read( myEntries );
	}

	// The next refresh reads again.
	void clear()
	{
		mySignature = 0;
		myEntries.clear();
	}

	// The point's entry, or null: it has none, or `pointOff` is below 0 (no point).
	const Entry* find( int64_t pointOff ) const
	{
		const auto it =
			std::lower_bound( myEntries.begin(), myEntries.end(), pointOff,
							  []( const Entry& e, int64_t off ) { return static_cast<int64_t>( e.off ) < off; } );
		return it != myEntries.end() && static_cast<int64_t>( it->off ) == pointOff ? &*it : nullptr;
	}

	bool empty() const
	{
		return myEntries.empty();
	}

	// The signature the entries were read at.
	uint64_t signature() const
	{
		return mySignature;
	}

private:
	std::vector<Entry> myEntries;
	uint64_t mySignature = 0;
};
