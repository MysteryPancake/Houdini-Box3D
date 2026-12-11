// Box3DMemory.h
//
// What the shared state's memory estimate is added up from (Box3DSharedState::estimatedBytes): the buffers and
// hash tables a part of the state holds. Rough sizes: what the elements themselves own is the caller's to add.
#pragma once

#include <cstddef>
#include <type_traits>
#include <vector>

namespace box3dsolver
{

// A vector's buffer.
template <class T> size_t bufferBytes( const std::vector<T>& v )
{
	// T may itself be a pointer: the buffer holds the pointers.
	return v.capacity() * sizeof( T ); // NOLINT(bugprone-sizeof-expression)
}

// A hash map's or set's nodes (each with its two links) and buckets.
template <class M> size_t hashBytes( const M& m )
{
	using Value = typename std::decay_t<M>::value_type;
	return m.size() * ( sizeof( Value ) + 2 * sizeof( void* ) ) + m.bucket_count() * sizeof( void* );
}

} // namespace box3dsolver
