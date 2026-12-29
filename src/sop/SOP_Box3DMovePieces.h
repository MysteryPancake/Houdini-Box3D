// SOP_Box3DMovePieces.h
//
// The node that makes the Box3D Solver SOP's Geometry output: it drops the
// pieces the solver deleted and moves the others by their simulation points, as
// the asset's remove_deleted and Transform Pieces do for the usual attributes
// (docs/agents/solver-sop-outputs.md). With Constraint Network on it makes the
// constraints output instead: nothing deleted, world anchors left in place.
// Geometry it cannot move as they would comes from its fourth input (the asset's
// Transform Pieces), which it cooks only then. Hidden: only the asset uses it.
#pragma once

#include <GU/GU_Detail.h>
#include <SOP/SOP_Node.h>
#include <UT/UT_StringHolder.h>
#include <algorithm>
#include <memory>
#include <vector>

class OP_OperatorTable;

class SOP_Box3DMovePieces : public SOP_Node
{
public:
	static void registerOperator( OP_OperatorTable* table );
	bool unloadData() override;

protected:
	SOP_Box3DMovePieces( OP_Network* net, const char* name, OP_Operator* op );
	~SOP_Box3DMovePieces() override = default;

	OP_ERROR cookMySop( OP_Context& context ) override;
	const char* inputLabel( OP_InputIdx idx ) const override;

private:
	static OP_Node* create( OP_Network* net, const char* name, OP_Operator* op );

	// A simulation point: the motion since rest (pivot -> scale -> rotation -> P)
	// and the velocities.
	struct Piece
	{
		double p[3];
		double pivot[3];
		double scale[3];
		double q[4];
		double w[3];
		double v[3];
		bool operator==( const Piece& o ) const
		{
			return std::equal( p, p + 3, o.p ) && std::equal( pivot, pivot + 3, o.pivot ) &&
				   std::equal( scale, scale + 3, o.scale ) && std::equal( q, q + 4, o.q ) &&
				   std::equal( w, w + 3, o.w ) && std::equal( v, v + 3, o.v );
		}
	};

	// An input detail as it was last read.
	struct Source
	{
		exint id = -1;
		int64 count = -1;
		bool operator==( const Source& o ) const
		{
			return id == o.id && count == o.count;
		}
	};

	static Source sourceOf( const GU_Detail* detail );
	static void readPieces( const GU_Detail& sim, std::vector<Piece>& out );
	// Whether the names differ from the last cook's, which are replaced.
	bool updateNames( const GU_Detail& sim );
	// Copies input 0, deletes what the solver did (not in a constraint network)
	// and finds each point's piece.
	void rebuild( const GU_Detail& src, const GU_Detail* simulated );
	void movePoints( const GU_Detail& src, const std::vector<char>& changed );
	void moveVertexNormals( const GU_Detail& src, const std::vector<char>& changed );
	void movePacked( const GU_Detail& src, const std::vector<char>& changed );
	// Frees what the moves keep between cooks; the next cook that moves rebuilds.
	void releaseKept();

	Source mySource;
	Source mySimulated;
	bool myConstraints = false; // Constraint Network, as the last rebuild had it
	GA_DataId myNameId = GA_INVALID_DATAID;
	std::vector<UT_StringHolder> myNames; // the simulation points' names, in point order
	std::vector<Piece> myPieces;		  // in point order
	// What the output is made of, by its own offsets: the piece of a point (-1:
	// none) and the input's element (empty: the same offset).
	std::vector<int> myPointPiece;
	std::vector<GA_Offset> myInPoint;
	std::vector<GA_Offset> myInVertex;
	std::vector<GA_Offset> myInPrim;
	// The output as the last cook left it. Not gdp itself: Houdini gives the node
	// an empty one each cook while nodes after it hold the last. Released with
	// the node's data.
	std::unique_ptr<GU_Detail> myKept;
};
