// Box3DAffectorMath.h
//
// Houdini-free matrix helpers for affector (Static Object) colliders. Matrices
// are 16 doubles in Houdini's row-vector layout (UT_DMatrix4: p' = p * M,
// translation in the last row).
#pragma once

#include "core/Box3DMath.h"

#include <cmath>
#include <cstddef>

namespace b3dop
{

// If the matrix is a pure rotation + translation (no scale, shear or
// perspective), returns true and fills `pos` and `quat` (x, y, z, w). Otherwise
// false: the caller bakes the matrix into the vertices.
inline bool decomposeRigid( const double m[16], double pos[3], float quat[4], double tol = 1e-4 )
{
	// No perspective.
	if ( std::fabs( m[3] ) > tol || std::fabs( m[7] ) > tol || std::fabs( m[11] ) > tol ||
		 std::fabs( m[15] - 1.0 ) > tol )
		return false;

	// Rows of the upper 3x3 are the images of the axes: they must be unit length
	// and orthogonal.
	const double *r0 = m, *r1 = m + 4, *r2 = m + 8;
	if ( std::fabs( dot3( r0, r0 ) - 1.0 ) > tol || std::fabs( dot3( r1, r1 ) - 1.0 ) > tol ||
		 std::fabs( dot3( r2, r2 ) - 1.0 ) > tol )
		return false;
	if ( std::fabs( dot3( r0, r1 ) ) > tol || std::fabs( dot3( r0, r2 ) ) > tol || std::fabs( dot3( r1, r2 ) ) > tol )
		return false;
	// Right-handed (a mirror cannot be a body rotation).
	const double det = r0[0] * ( r1[1] * r2[2] - r1[2] * r2[1] ) - r0[1] * ( r1[0] * r2[2] - r1[2] * r2[0] ) +
					   r0[2] * ( r1[0] * r2[1] - r1[1] * r2[0] );
	if ( det < 0.0 )
		return false;

	pos[0] = m[12];
	pos[1] = m[13];
	pos[2] = m[14];

	// R (column-vector convention) is the transpose of the 3x3: R[i][j] = m[4 * j
	// + i].
	auto R = [&]( int i, int j ) { return m[4 * j + i]; };
	const double tr = R( 0, 0 ) + R( 1, 1 ) + R( 2, 2 );
	double x, y, z, w;
	if ( tr > 0.0 )
	{
		const double s = std::sqrt( tr + 1.0 ) * 2.0;
		w = 0.25 * s;
		x = ( R( 2, 1 ) - R( 1, 2 ) ) / s;
		y = ( R( 0, 2 ) - R( 2, 0 ) ) / s;
		z = ( R( 1, 0 ) - R( 0, 1 ) ) / s;
	}
	else if ( R( 0, 0 ) > R( 1, 1 ) && R( 0, 0 ) > R( 2, 2 ) )
	{
		const double s = std::sqrt( 1.0 + R( 0, 0 ) - R( 1, 1 ) - R( 2, 2 ) ) * 2.0;
		w = ( R( 2, 1 ) - R( 1, 2 ) ) / s;
		x = 0.25 * s;
		y = ( R( 0, 1 ) + R( 1, 0 ) ) / s;
		z = ( R( 0, 2 ) + R( 2, 0 ) ) / s;
	}
	else if ( R( 1, 1 ) > R( 2, 2 ) )
	{
		const double s = std::sqrt( 1.0 + R( 1, 1 ) - R( 0, 0 ) - R( 2, 2 ) ) * 2.0;
		w = ( R( 0, 2 ) - R( 2, 0 ) ) / s;
		x = ( R( 0, 1 ) + R( 1, 0 ) ) / s;
		y = 0.25 * s;
		z = ( R( 1, 2 ) + R( 2, 1 ) ) / s;
	}
	else
	{
		const double s = std::sqrt( 1.0 + R( 2, 2 ) - R( 0, 0 ) - R( 1, 1 ) ) * 2.0;
		w = ( R( 1, 0 ) - R( 0, 1 ) ) / s;
		x = ( R( 0, 2 ) + R( 2, 0 ) ) / s;
		y = ( R( 1, 2 ) + R( 2, 1 ) ) / s;
		z = 0.25 * s;
	}
	const double n = std::sqrt( x * x + y * y + z * z + w * w );
	if ( !( n > 0.0 ) || !std::isfinite( n ) )
		return false;
	quat[0] = static_cast<float>( x / n );
	quat[1] = static_cast<float>( y / n );
	quat[2] = static_cast<float>( z / n );
	quat[3] = static_cast<float>( w / n );
	return true;
}

// A rotation, a positive scale per axis and a translation (M = S * R + T in
// row-vector terms: each row of the 3x3 is a rotated axis times its scale). No
// shear, mirror or perspective. Fills `pos`, `quat` and `scale` and returns
// true; false otherwise (the caller bakes the matrix).
inline bool decomposeScaledRigid( const double m[16], double pos[3], float quat[4], float scale[3], double tol = 1e-4 )
{
	double n[16];
	for ( int i = 0; i < 16; ++i )
		n[i] = m[i];
	for ( int r = 0; r < 3; ++r )
	{
		double* row = n + 4 * r;
		const double len = length3( row );
		if ( !( len > 1e-6 ) || !std::isfinite( len ) )
			return false;
		for ( int c = 0; c < 3; ++c )
			row[c] /= len;
		scale[r] = static_cast<float>( len );
	}
	return decomposeRigid( n, pos, quat, tol );
}

// Row-vector product: p * a * b == p * out (`a` first). `out` may not be `a` or
// `b`.
inline void mulMatrix4( const double a[16], const double b[16], double out[16] )
{
	for ( int r = 0; r < 4; ++r )
		for ( int c = 0; c < 4; ++c )
		{
			double s = 0.0;
			for ( int k = 0; k < 4; ++k )
				s += a[4 * r + k] * b[4 * k + c];
			out[4 * r + c] = s;
		}
}

// Three of the `n` points `xyz` that span them: the first, the one farthest
// from it, and the one farthest from the line through those two (indices into
// the points). False if they all lie on one line, which no rotation can be read
// from.
inline bool pickRigidAnchors( const float* xyz, size_t n, size_t out[3] )
{
	if ( n < 3 )
		return false;
	auto at = [&]( size_t i, double p[3] ) {
		for ( size_t k = 0; k < 3; ++k )
			p[k] = static_cast<double>( xyz[3 * i + k] );
	};
	double p0[3], p1[3], p[3], d[3];
	at( 0, p0 );
	size_t far = 0;
	double best = 0.0;
	for ( size_t i = 1; i < n; ++i )
	{
		at( i, p );
		for ( int k = 0; k < 3; ++k )
			d[k] = p[k] - p0[k];
		const double l = dot3( d, d );
		if ( l > best )
		{
			best = l;
			far = i;
		}
	}
	if ( !( best > 0.0 ) || !std::isfinite( best ) )
		return false;
	at( far, p1 );
	double axis[3];
	for ( int k = 0; k < 3; ++k )
		axis[k] = p1[k] - p0[k];
	size_t side = 0;
	double bestArea = 0.0;
	for ( size_t i = 1; i < n; ++i )
	{
		at( i, p );
		for ( int k = 0; k < 3; ++k )
			d[k] = p[k] - p0[k];
		double c[3];
		cross3( axis, d, c );
		const double a = dot3( c, c );
		if ( a > bestArea )
		{
			bestArea = a;
			side = i;
		}
	}
	// The third point's distance from the line, against the line's length: a
	// sliver gives no rotation about the line worth trusting.
	if ( !( bestArea > 1e-12 * best * best ) || !std::isfinite( bestArea ) )
		return false;
	out[0] = 0;
	out[1] = far;
	out[2] = side;
	return true;
}

// The rotation + translation (row-vector) that takes the three points `from`
// (x, y, z each) to the three points `to`, read from the orthonormal frames
// they span. Exact only when `to` is a rigid move of `from`: a caller checks
// the other points against it. False if either triple lies on a line.
inline bool rigidFromThreePoints( const double from[9], const double to[9], double out[16] )
{
	auto frame = []( const double* p, double e[3][3] ) {
		double u[3], v[3];
		for ( int k = 0; k < 3; ++k )
		{
			u[k] = p[3 + k] - p[k];
			v[k] = p[6 + k] - p[k];
		}
		const double lu = length3( u );
		if ( !( lu > 0.0 ) || !std::isfinite( lu ) )
			return false;
		for ( int k = 0; k < 3; ++k )
			e[0][k] = u[k] / lu;
		const double along = dot3( v, e[0] );
		for ( int k = 0; k < 3; ++k )
			v[k] -= along * e[0][k];
		const double lv = length3( v );
		if ( !( lv > 1e-9 * lu ) || !std::isfinite( lv ) )
			return false;
		for ( int k = 0; k < 3; ++k )
			e[1][k] = v[k] / lv;
		cross3( e[0], e[1], e[2] );
		return true;
	};
	double ef[3][3], et[3][3];
	if ( !frame( from, ef ) || !frame( to, et ) )
		return false;
	// A vector's coordinates in the `from` frame, put back along the `to`
	// frame's axes: R = Ffrom^T * Fto, the frames' axes as rows.
	for ( int i = 0; i < 3; ++i )
		for ( int j = 0; j < 3; ++j )
			out[4 * i + j] = ef[0][i] * et[0][j] + ef[1][i] * et[1][j] + ef[2][i] * et[2][j];
	out[3] = out[7] = out[11] = 0.0;
	out[15] = 1.0;
	for ( int j = 0; j < 3; ++j )
		out[12 + j] = to[j] - ( from[0] * out[j] + from[1] * out[4 + j] + from[2] * out[8 + j] );
	return true;
}

} // namespace b3dop
