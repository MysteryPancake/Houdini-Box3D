// Box3DState.h
//
// The solver's state, shared between timestep copies of SIM_Box3DWorld: the
// body mirror, per-object sync records, affector bodies, joint entries and the
// per-step scratch arrays. Everything here is a rebuildable cache of what the
// DOP objects hold; nothing in it is a SIM_Data (the DOP class that owns it is
// dop/SIM_Box3DWorld.h). The state's stamp (sim time of the last step) lives
// here, not in the copies, so an older timestep cannot claim the world is
// current.
#pragma once

#include "core/Box3DCompound.h"
#include "core/Box3DGlue.h"
#include "core/Box3DShapes.h"
#include "core/Box3DSideFX.h"
#include "core/Box3DWorld.h"
#include "sync/Box3DAttribNames.h"
#include "sync/Box3DBodyState.h"
#include "sync/Box3DCompoundState.h"
#include "sync/Box3DJointState.h"

#include <GA/GA_Types.h>
#include <UT/UT_StringHolder.h>
#include <UT/UT_StringMap.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <iterator>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// When this step's Break Thresholds are tested (Box3DJointThresholds.cpp), set
// by the solver: the global time and frame at the end of the step, the step and
// half of it in frames (At Frame's window, as Bullet's 0.5 / Global Substeps).
struct Box3DBreakClock
{
	double time = 0.0, frame = 0.0, stepFrames = 0.0, window = 0.0;
};

// One contact recorded for the Impacts data. `fromOther`: cp was read from the
// other body's side.
struct Box3DImpactHit
{
	const Box3DBodyMirror *self, *other;
	b3dop::ContactPoint cp;
	bool fromOther;
	uint64_t key; // impactKey, set only while the frame's steps are merged
};

// One slot of the table collectImpacts uses to find, in a later substep, the
// hit an earlier one already made for the same contact (open addressing; key 0
// is an empty slot).
struct Box3DImpactSlot
{
	uint64_t key = 0;
	uint32_t group = 0, hit = 0;
};

// The impact hits of one object this step (see recordImpacts).
struct Box3DImpactGroup
{
	int objectId = 0;
	std::vector<Box3DImpactHit> hits;
};

// What Add Touch Data last wrote for one piece (Box3DTouches.cpp).
struct Box3DTouchState
{
	std::vector<int> now;	// the `id`s it touched at the end of the last frame (-1: not a piece), sorted
	bool fresh = true;		// not written yet: what it touched before is read from its point
	bool transient = false; // touchbegan or touchended is not empty, so the next frame clears them
};

// One contact point that may stick two pieces together (Box3DSticky.cpp), found after a Box3D step.
struct Box3DStickyHit
{
	uint64_t keyA = 0, keyB = 0;		// who it is between: a piece's makeBodyKey, or a collider's / the ground's
	const Box3DBodyMirror* a = nullptr; // the piece that asked for it (always a piece)
	const Box3DBodyMirror* b = nullptr; // the other side if it is a piece, else null
	const std::string* colliderName = nullptr; // the other side if it is a static collider object
	b3dop::BodyHandle other = 0;			   // the other side's body (a static one for a collider or the ground)
	b3dop::BodyHandle body = 0;				   // a's side of the contact: its own body, or the compound it is in
	uint64_t otherShape = 0;				   // the point's shape on `other`: which piece of a compound it is
	double pos[3] = { 0, 0, 0 };
	float normal[3] = { 0, 1, 0 }; // from a into the other side
	float depth = 0.0f;			   // how far the point is inside, 0 or more
	float impulse = 0.0f;
};

// A hit that makes a sticky line (Box3DSticky.cpp): the anchors' names (B's is empty for the world), the network
// it goes in, and the weld made for it between the frame's steps (0: none, the hit was in the frame's last step).
struct Box3DStickyLine
{
	Box3DStickyHit hit;
	std::string nameA, nameB;
	uint64_t network = 0;
	b3dop::JointHandle weld = 0;
};

// What the networks' sticky lines say, per pair of parties (key: pairKey) and per party: how many lines, and how many
// others it is stuck to (Box3DSticky.cpp).
struct Box3DStickyCounts
{
	std::unordered_map<uint64_t, int> lines;
	std::unordered_map<uint64_t, int> stuck;

	static uint64_t pairKey( uint64_t a, uint64_t b )
	{
		if ( a > b )
			std::swap( a, b );
		return b3dop::mixHash( b3dop::mixHash( b3dop::kHashSeed, a ), b );
	}

	// A line between a and b (the stuck counts once per pair).
	void add( uint64_t a, uint64_t b )
	{
		if ( ++lines[pairKey( a, b )] == 1 )
		{
			++stuck[a];
			++stuck[b];
		}
	}
};

// Export Collision Shapes: one body's outline in body space (xyz per point;
// `idx` the points of every polyline, `ends` the cumulative count of it after
// each) and where its points and polylines sit in the object's exported
// geometry.
struct Box3DShapeExportBody
{
	std::vector<float> pts;
	std::vector<int> idx;
	std::vector<uint32_t> ends;
	uint32_t pointStart = 0, lineStart = 0;
};

// What the last full export of one object wrote. `sig` says which bodies and
// shapes it was made for (also stored in the geometry, which is what decides
// whether the lines can be moved instead of rebuilt).
struct Box3DShapeExport
{
	uint64_t sig = 0;
	uint32_t points = 0, lines = 0;
	std::vector<Box3DShapeExportBody> bodies;
};

// A piece's pose in its source SOP, as last seen (Box3DSourceSync.cpp).
struct Box3DSourcePose
{
	double pos[3] = { 0, 0, 0 };
	float rot[4] = { 0, 0, 0, 1 };
	double scale[3] = { 1, 1, 1 }; // the packed transform's row lengths
	uint64_t shape = 0;			   // a deforming piece: packedShapeSignature, else 0
};

// What followSourceSops keeps per object (Box3DSourceSync.cpp). Pieces are matched by name once, then by number: a
// point's name is looked up again only when it differs from the one the point had before.

// packedShapeSignature's last walk of a source's primitives, and the markers of the geometry it read.
struct Box3DWiringHash
{
	uint64_t key = 0;
	uint64_t hash = 0;
};

// A piece that follows, or has followed, its source SOP, or is `deforming`. Its number is its place in
// Box3DSourceCache::pieces, kept for as long as the object is.
struct Box3DSourcePiece
{
	// The pose it had in the source when last read (`known`). The piece is moved only when this changes (and on its
	// object's first step), so other edits (a SOP Solver) stand.
	Box3DSourcePose pose;
	bool known = false;
	GA_Offset point = GA_INVALID_OFFSET; // its point in the source SOP, the last one of its name
	bool follows = false;				 // a follower's, and in Box3DSourceCache::following
	bool deforms = false;				 // a `deforming` point's (its shape is read), and in `following` too
	bool sourceShared = false;			 // the source has more than one point of its name
	// This step: never read before it, in the source now, its pose changed, and the scale in it did.
	bool fresh = false, read = false, moved = false, scaled = false;
	bool reshaped = false;	// this step: a deforming piece's geometry or packed pivot changed
	bool refused = false;	// this step: a deforming point of it did not take the source's change
	Box3DSourcePose before; // the pose it had when read before this step's
	Box3DWiringHash wiring; // a deforming piece's
};

// A piece read for the first time this step that was already moving: where it was a step earlier.
struct Box3DSourceStart
{
	int objectId = 0;
	GA_Offset off = GA_INVALID_OFFSET;
	Box3DSourcePose before;
	bool resumed = false; // not on the object's first step: a state rebuilt later reads its pieces anew
};

// A point's name and the number of the piece it names (-1: none, or not looked up).
struct Box3DSourceName
{
	UT_StringHolder name;
	int piece = -1;
};

// A point of the object that follows, or a `deforming` one that does not.
struct Box3DSourceFollower
{
	GA_Offset off = GA_INVALID_OFFSET;
	int piece = -1;
	float rest[4] = { 0, 0, 0, 1 };	   // the rotation of its restxform
	double restScale[3] = { 1, 1, 1 }; // the row lengths of its restxform
	// Not marked kWasAnimatedName as the followers were found: it had just become `animated`.
	bool joined = false;
	bool deforms = false;
	// Follows and is `deforming`: takes its source's geometry as it follows (writeFollowerShapes).
	bool takesShape = false;
	// `deforming` only, and marked kSourceRefusedName: tried again every step.
	bool refused = false;
	// `deforming` and still marked kSourceFollowed or kSourceReleased: it has stopped following, and is to be written.
	bool released = false;
	// `deforming` only: where its origin is at rest, and whether another point of the object has its name.
	double restPos[3] = { 0, 0, 0 };
	bool shared = false;
};

struct Box3DSourceCache
{
	std::vector<Box3DSourcePiece> pieces;
	UT_StringMap<int> numbers;	// piece name -> its number
	std::vector<int> following; // the pieces of `followers` and `deforming`, each once
	// The points that follow, and the markers of the geometry they were read
	// from (not P or orient: the solver writes those every step).
	bool followersKnown = false;
	uint64_t followersKey = 0;
	// The point count and offset range the followers were found over: a step's own writes renew the key's data ids
	// (followersKey is recorded again after them), but deleted points must still make the followers be found again.
	size_t followersPoints = 0, followersOffsets = 0;
	std::vector<Box3DSourceFollower> followers;
	std::vector<Box3DSourceFollower> deforming; // static and dynamic `deforming` points
	std::vector<Box3DSourceName> names;			// per point of the object
	// The source's names, per point, the markers they were read from and how many pieces there were then.
	bool sourceKnown = false;
	uint64_t sourceKey = 0;
	size_t sourcePieces = 0;
	std::vector<Box3DSourceName> sourceNames;
};

// Everything shared between timestep copies.
struct Box3DSharedState
{
	b3dop::Box3DWorld world;
	Box3DMirrorMap mirror;									// key: makeBodyKey(object id, point id)
	std::unordered_map<int, Box3DSourceCache> sourceCaches; // per object: what its animated pieces follow
	std::vector<Box3DSourceStart> sourceStarts;				// this step's, for startSourceVelocities
	int sourceTypeMismatches = 0; // this step's `deforming` pieces whose source is packed as another type
	int sourceSharedNames = 0;	  // and those left alone because their name is not unique

	// Bumped once per sync; stampedCount current entries (equal to mirror.size():
	// nothing to remove).
	uint64_t syncStamp = 0;
	size_t stampedCount = 0;

	std::unordered_map<int, Box3DObjectSync> objectSync;  // per object seen by the last sync
	std::unordered_map<int, Box3DAffectorBody> affectors; // key: object id of the affector

	// Joints (Box3DJointSync.cpp). Entries are joint user data, so they must not
	// move (Box3DJointTable keeps them in place).
	Box3DJointTable joints;										   // key: network key + primitive offset
	std::unordered_map<uint64_t, Box3DJointNetwork> jointNetworks; // key: relationship name (or object id)
	// some object has a constraint network: keep Box3DObjectSync::byName
	bool wantNames = false;
	// Some object has a point with a drag or a speed limit (Box3DMotion.cpp): the
	// step's speed clamp looks at its moved bodies.
	bool anyMotion = false;
	// The solver's Ambient Wind, added to every point's `wind` (Box3DForces.cpp).
	float ambientWind[3] = { 0.0f, 0.0f, 0.0f };
	// The solver's World Scale (set each frame, finite and above 0): the simulation runs at this times the size
	// the point forces, drag and speed limits are written in, so those are read through it (Box3DMotion.cpp,
	// Box3DForces.cpp).
	float worldScale = 1.0f;
	// The bodies with accelmax / angaccelmax this frame (refreshAccelLimits), and
	// each one's slot by body.
	std::vector<Box3DAccelSlot> accelSlots;
	std::unordered_map<b3dop::BodyHandle, size_t> accelSlotOf;
	// The joints re-aimed each frame (Box3DJointEntry::reaim), for reaimJoints;
	// entries stay in place in `joints`, so the pointers hold until an entry is
	// erased (it leaves the list then).
	std::vector<Box3DJointEntry*> reaimEntries;
	// The joints on a moving world anchor's body (Box3DJointEntry::anchorBody),
	// for driveWorldAnchors.
	std::vector<Box3DJointEntry*> anchorEntries;
	// solver Reap Dead Points: `dead` points are deleted (else kept, out of the
	// simulation)
	bool reapDead = true;
	// solver Bounding Box Inertia (BodyProps::shapeBoundsInertia)
	bool shapeBoundsInertia = false;
	// solver Reap At Frame End: points that die during the step (aging) are
	// deleted at its end; else kept this frame and deleted by the next step
	bool reapAtFrameEnd = true;
	uint64_t bodyVersion = 0; // bumped whenever bodies are added or removed
	// Objects the sync scanned in full this step (an object whose markers are
	// unchanged is skipped, and none of its bodies can differ from the mirror).
	uint32_t fullScans = 0;
	// This sync's changes of the body set, for the constraint networks: handles
	// of the bodies removed, whether any was added, whether an affector came or
	// went (every network is read again), and a counter of renamed pieces.
	std::vector<b3dop::BodyHandle> removedBodies;
	bool bodiesAdded = false;
	bool allNetworksDirty = false;
	uint64_t nameVersion = 0;

	// Scratch reused every step.
	std::unordered_map<int, std::vector<Box3DPointSlot>> slots; // key: object id
	std::vector<Box3DWriteItem> writeItems;
	std::vector<b3dop::BodyMove> moves; // this step's move events (read once after the step)
	// Substeps: one step's events and broken joints, and each body's slot in
	// `moves` while the frame's steps are merged. Kept so nothing is allocated
	// per frame.
	std::vector<b3dop::BodyMove> stepEvents;
	std::vector<void*> stepBroken;
	std::unordered_map<b3dop::BodyHandle, size_t> moveSlots;
	// The frame's moves came from one step's events as they are (mergeMoveEvents)
	// and their bodies have not noted their slot yet.
	bool moveSlotsPending = false;
	std::vector<b3dop::ContactImpulse> impulseEvents; // this step's, for Impacts
	// recordImpacts scratch: the first `impactGroupCount` entries are in use this
	// step. Entries (and their hit vectors) are kept so capacity is reused.
	std::vector<Box3DImpactGroup> impactGroups;
	size_t impactGroupCount = 0;
	std::vector<Box3DImpactSlot> impactSlots; // see Box3DImpactSlot
	// Export Collision Shapes: the outlines of each object's bodies, by object
	// id (exportCollisionShapes).
	std::unordered_map<int, Box3DShapeExport> shapeExports;
	// The last step wrote the exported shapes, for the bodies of bodyVersion
	// `shapesVersion`: a step with no move, no scan and the same bodies leaves
	// them as they are.
	bool shapesFresh = false;
	uint64_t shapesVersion = 0;
	// Filled by the sync (in object order), used after the step:
	std::vector<Box3DPointWrite> pointWrites;
	std::vector<Box3DDeletion> deletions;
	// Objects whose Geometry this step's own writes touched (noteOwnWrite).
	std::vector<int> writtenObjects;
	std::vector<int> impactObjects; // objects with Impacts data from last step (sorted)

	float stepDt = 0.0f; // this step's Box3D time step (DOP step * Time Scale)
	// Enable Aging: the time step added to each constraint's `age` this step (the
	// DOP step, not Time Scale-adjusted), 0 when aging is off.
	float constraintAgeDt = 0.0f;
	// Break Thresholds (Box3DJointThresholds.cpp): when this step ends. Each
	// network's entries are in Box3DJointNetwork::breaks.
	Box3DBreakClock breakClock;
	// Joints that went over their threshold in any of this frame's Box3D steps
	// (Substeps > 1), each destroyed right after the step it broke in
	// (breakJointsInStep) and listed once, for jointsAfterStep to mark broken.
	// Used only when brokenCollected is set.
	std::vector<void*> brokenThisFrame;
	bool brokenCollected = false;
	// Glue (syncJoints, estimateGlueBreaks, collectGlueHits, advanceGlue): the
	// live bonds and their bodies this frame, and the bonds that went over their
	// strength (joint user data, broken by breakGlueBeforeStep before the steps
	// or by jointsAfterStep after them).
	// The graph is rebuilt only when a network was read again, a network went
	// away or a joint broke (glueDirty); glueBondNodes holds each bond's two
	// node indices, parallel to glueBonds.
	std::vector<Box3DGlueNode> glueNodes;
	std::unordered_map<b3dop::BodyHandle, int> glueNodeOf;
	// Bumped each time the graph is rebuilt (glueNodes changes), for glueSlots.
	uint64_t glueNodesVersion = 0;
	// The glue group (the pieces joined by bonds) of each node, which
	// estimateGlueBreaks and collectGlueHits keep contacts inside from counting
	// as hits. Worked out
	// again when the bond list or the node count changed (a bond broken in the
	// middle of a frame splits its group from the next frame).
	std::vector<int> glueGroup;
	uint64_t glueGroupSignature = 0;
	size_t glueGroupNodes = 0;
	bool glueGroupKnown = false;
	// estimateGlueBreaks: whether a bond can still break, for the bonds as of
	// glueEpoch.
	uint64_t glueCanBreakEpoch = ~0ull;
	bool glueCanBreak = false;
	// applyGlueNoCollide: the glue state it last ran for, how many bodies it gave
	// a number (another count in the world: it was made again), and the last
	// number used.
	uint64_t glueNoCollideSignature = 0;
	size_t glueNoCollideNodes = 0;
	size_t glueNoCollideBodies = 0;
	bool glueNoCollideKnown = false;
	int glueNoCollideLast = 0;
	// What it gave each node (parallel to glueNodes), the nodes of each number, and the bonds, cuts
	// (glueCutVersion) and bodies (bodyVersion) that was for: while bonds are only added, their numbers join in
	// place (joinNoCollideGroups).
	std::vector<int> glueNoCollideOf;
	std::unordered_map<int, std::vector<int>> glueNoCollideMembers;
	size_t glueNoCollideBonds = 0;
	uint64_t glueNoCollideCut = ~0ull;
	uint64_t glueNoCollideBodyVersion = ~0ull;
	std::vector<Box3DJointEntry*> glueBonds;
	std::vector<std::pair<int, int>> glueBondNodes;
	// The bonds that broke since the lists were made: syncJoints takes them out
	// of the lists (and the signature) in place instead of rebuilding, and the
	// nodes they joined (glueTouched) are the components syncCompounds works out
	// again. glueFull: a change the lists cannot follow (a joint that is not a
	// bond broke, many nodes lost all their bonds): rebuild them.
	std::vector<Box3DJointEntry*> glueRemoved;
	// The joints a sync made from a network's appended primitives alone (Box3DJointNetwork::appended): their bonds
	// go into the lists in place (their nodes into glueTouched), and glueGrown has syncCompounds work out the
	// touched components again, which only bonds that broke would not.
	std::vector<Box3DJointEntry*> jointsAppended;
	bool glueGrown = false;
	std::vector<int> glueTouched;
	bool glueFull = false;
	size_t glueOrphans = 0; // nodes that lost every bond, kept until a rebuild
	// Bumped whenever bonds leave the lists or the lists are made again: while it holds, bonds were only added, at
	// the end of glueBonds, and the node indices stand.
	uint64_t glueCutVersion = 0;
	// The hash of the bond list (computeGlueSignature), kept up to date.
	uint64_t glueSignature = 0;
	// advanceGlue's copy of the glue bonds (their nodes, strength settings and
	// impact), kept between frames so the frame does not walk every bond's entry
	// to make it. It stays good while glueEpoch is the one it was made at: every
	// place that adds, removes, breaks or remakes a bond, or sets its settings or
	// impact, calls touchGlueBonds. glueMirrorQuiet: no bond has an impact (or
	// a NaN) after the last advance, so with no hits either the frame is idle.
	// glueGraph: the mirror's bonds around each node, cleared with it.
	std::vector<b3dop::GlueBond> glueMirror;
	b3dop::GlueGraph glueGraph;
	uint64_t glueEpoch = 0;
	uint64_t glueMirrorEpoch = ~0ull;
	bool glueMirrorQuiet = false;
	void touchGlueBonds()
	{
		++glueEpoch;
	}
	uint64_t computeGlueSignature() const
	{
		uint64_t sum = static_cast<uint64_t>( glueBondNodes.size() ) * kGlueCountSalt;
		for ( const auto& ab : glueBondNodes )
			sum += glueBondHash( glueNodes[static_cast<size_t>( ab.first )].body,
								 glueNodes[static_cast<size_t>( ab.second )].body );
		return sum;
	}
	std::vector<void*> glueBroken;
	// Bonds broken before the frame's steps (breakGlueBeforeStep): their joints
	// are gone and they left the glue lists; jointsAfterStep only writes them.
	std::vector<Box3DJointEntry*> glueBrokenEarly;
	bool glueDirty = true;
	// The bodies awake after this frame's steps, a flag per b3dop::bodySlot
	// (markMovedBodies): the joint write-back's quiet check reads it in place of
	// asking Box3D per joint.
	std::vector<uint8_t> movedBodies;
	// Each body's move event in `moves` this frame, by b3dop::bodySlot
	// (markMovedBodies; kNoMove: none): the joint write-back places its joints'
	// frames with the pose the event holds instead of asking Box3D per joint end.
	static constexpr uint32_t kNoMove = UINT32_MAX;
	std::vector<uint32_t> movePose;
	// What each body is to the glue, by b3dop::bodySlot (refreshGlueSlots): its
	// glue node, and a parked piece's compound and member. Glue Hits and the
	// joint write-back read it in place of glueNodeOf / compoundOf lookups. Made
	// again when compoundsVersion or glueNodesVersion differ from the versions it
	// was made for, so it is kept between frames.
	std::vector<Box3DGlueSlot> glueSlots;
	// The glue nodes that are not pieces of a compound, in order (made with
	// glueSlots): collectGlueHits walks these and the compounds.
	std::vector<int> looseGlueNodes;
	uint64_t glueSlotsCompounds = ~static_cast<uint64_t>( 0 );
	uint64_t glueSlotsNodes = ~static_cast<uint64_t>( 0 );
	// The last Box3DCompound::serial given out.
	uint64_t compoundSerial = 0;
	// The joint entries of each network (key: network key) for jointsAfterStep, in primitive order, rebuilt only
	// after syncJoints erased joints or read a network whole (networkEntriesDirty). The entries a sync added from
	// appended primitives alone (entriesAppended, made or not) are merged into them in place instead.
	std::unordered_map<uint64_t, std::vector<Box3DJointEntry*>> networkEntries;
	bool networkEntriesDirty = true;
	std::vector<Box3DJointEntry*> entriesAppended;
	// Glued groups as compound bodies (syncCompounds): the solver's switch, the
	// live compounds, each piece's own body -> its compound and index, and what
	// the groups were last worked out from (the graph and body versions), so an
	// unchanged scene skips the work.
	// The bodies on a joint that is not a glue bond and cannot move onto a compound (carriable, filtersBodies), as of
	// the last full regrouping (tiedKnown): partial regrouping after bond breaks reuses it.
	std::unordered_set<b3dop::BodyHandle> tiedBodies;
	bool tiedKnown = false;
	// Joints on parked pieces (carryCompoundJoints): bumped whenever a joint that is not a two-body bond is made;
	// the keys of those joints as of carryListMade; the compoundsVersion the copies were last made for; how many
	// entries have one or carry nothing.
	uint64_t otherJointsMade = 0;
	uint64_t carryListMade = ~static_cast<uint64_t>( 0 );
	std::vector<uint64_t> carryList;
	uint64_t carryCompounds = ~static_cast<uint64_t>( 0 );
	size_t carriedCount = 0;
	bool glueCompounds = false;
	// Write `compound_id` onto the points of glued pieces.
	bool compoundIds = false;
	// The pieces in a compound or showing its `compound_id` (keys into
	// `mirror`), so one that leaves it shows -1 even if it never showed its id.
	std::vector<uint64_t> compoundIdKeys;
	std::vector<std::unique_ptr<Box3DCompound>> compounds;
	std::unordered_map<b3dop::BodyHandle, std::pair<Box3DCompound*, int>> compoundOf;
	// Bumped whenever compoundOf changes (dissolve, shrink, parkPieces), for
	// glueSlots.
	uint64_t compoundsVersion = 0;
	uint64_t groupsSignature = ~static_cast<uint64_t>( 0 ); // of the Glue graph, as grouped
	uint64_t groupsBodyVersion = ~static_cast<uint64_t>( 0 );
	bool groupsRecheck = true;
	// The glue components as syncCompounds last worked them out, kept so that a frame that only adds bonds joins
	// them in place (Box3DGlueSets).
	Box3DGlueSets glueSets;
	// Each compound's body -> the glue group its pieces are in, for contacts
	// with a compound of the same group (estimateGlueBreaks and collectGlueHits
	// make it).
	std::unordered_map<b3dop::BodyHandle, int> compoundGroup;
	// The bodies marked for Box3DWorld::collideMarked (setGlueMarks), sorted.
	std::vector<b3dop::BodyHandle> glueMarked;
	// Live SideFX Spring joints last step: syncJoints looks for changed masses
	// only while there are any.
	size_t springEntries = 0;
	// The same for hit events (Impact Min Speed): hitPairs already holds every
	// Box3D step of this frame, so recordImpacts must not refill it from the
	// last.
	bool hitsCollected = false;
	// The frame's impact hits were collected after each Box3D step already
	// (Substeps > 1; collectImpacts): the impulses of every step add up, where
	// reading the contacts after the last alone found a resting body's.
	bool impactsCollected = false;
	// The frame has more than one Box3D step: the hits carry their `key`, so a
	// later step can find them.
	bool impactKeys = false;
	// Add Touch Data (Box3DTouches.cpp): the frame's touch events, appended after every Box3D step; what each
	// piece touched (key: makeBodyKey); the pieces not written yet and those with a began / ended list to clear;
	// the objects that asked, and the body version that was last looked at.
	std::vector<b3dop::TouchEvent> touchEvents;
	std::unordered_map<uint64_t, Box3DTouchState> touchStates;
	std::vector<uint64_t> touchFresh, touchTransient;
	std::vector<int> touchTracked;
	uint64_t touchBodyVersion = ~static_cast<uint64_t>( 0 );
	// Sticky collisions (Box3DSticky.cpp): some solved object has a point that asks for them (set by refreshSticky),
	// the solver's External Constraint Network and Use Internal Constraint Networks, one step's contact points
	// (scratch), the frame's lines and what it could not make, and the networks that hold a `newstickycollisions`
	// group, which the next frame clears.
	bool anySticky = false;
	std::string stickyNetwork;
	bool stickyInternal = true;
	std::vector<Box3DStickyHit> stickyHits;
	std::vector<Box3DStickyLine> stickyLines;
	int stickyNoName = 0, stickyNoNetwork = 0;
	// The frame's object names (by object id), made on the frame's first hit: no sync runs between its steps.
	std::unordered_map<int, std::string> stickyObjectNames;
	// The contact points already decided this frame (by contact, point and asking piece): a later step's reading of
	// one makes no second line.
	std::unordered_set<uint64_t> stickySlots;
	// The welds made between last frame's steps, which hold until this frame's joint sync has made their lines'
	// joints (dropStickyWelds).
	std::vector<b3dop::JointHandle> stickyWelds;
	// The networks' lines as counted (with the lines decided since added), and the key of the networks' sticky state
	// they hold for: compared at the start of each frame (beginSticky), taken again after the solver's own writes at
	// its end (writeSticky), and dropped when a joint breaks.
	Box3DStickyCounts stickyCounts;
	uint64_t stickyCountsKey = 0;
	bool stickyCountsKnown = false;
	std::unordered_set<uint64_t> stickyNewNets;
	// Pins (Box3DPins.cpp): some solved object has a point with `__pin` above 0 (refreshPins); the last plan found or
	// added pin lines (so a frame with no pinned point still releases them); the pinned pieces the lines hold, whose
	// velocity is zeroed every frame, and those it left alone for not being dynamic; and the key of the pins and
	// networks that plan holds for (pinStateKey), taken after its writes. A different key plans again. The pins that
	// plan could not make are warned about every frame.
	bool anyPins = false;
	bool pinLines = false;
	std::vector<Box3DBodyMirror*> pinHeld;
	std::vector<Box3DBodyMirror*> pinIdle;
	uint64_t pinKey = 0;
	bool pinKnown = false;
	int pinNoName = 0, pinNoNetwork = 0;

	double stampTime = 0.0; // SIM_Engine::getSimulationTime() at the last solve
	bool stamped = false;

	// The size reported to the cache (SIM_Box3DWorld::getMemorySizeSubclass),
	// set after each solve: the timestep copies share this state, so only the
	// one that stepped it last (memoryOwner) reports it.
	std::atomic<size_t> memoryBytes{ 0 };
	std::atomic<const void*> memoryOwner{ nullptr };
	// The estimate visits every hull in Box3D's database, so it is kept for kMemoryEvery solves, or until the number of
	// affectors changes, or that of bodies, meshes or joints by more than an eighth (refreshMemoryEstimate). memoryAge
	// counts the solves since it was taken, memoryCounts holds the numbers there were then.
	static constexpr int kMemoryEvery = 24;
	int memoryAge = kMemoryEvery;
	std::array<size_t, 4> memoryCounts{}; // affectors, bodies, meshes, joints

	void refreshMemoryEstimate()
	{
		const std::array<size_t, 4> counts = { affectors.size(), mirror.size(),
											   static_cast<size_t>( world.meshCount() ), joints.size() };
		bool changed = counts[0] != memoryCounts[0];
		for ( size_t i = 1; i < counts.size(); ++i )
		{
			const size_t now = counts[i], was = memoryCounts[i];
			changed = changed || ( now > was ? now - was : was - now ) > was / 8;
		}
		if ( ++memoryAge < kMemoryEvery && !changed )
			return;
		memoryAge = 0;
		memoryCounts = counts;
		memoryBytes.store( estimatedBytes() );
	}

	// A rough size of everything this state holds: Box3D's world, the per-body,
	// per-object and per-joint records, and the scratch kept between steps.
	size_t estimatedBytes() const
	{
		constexpr size_t kNode = 2 * sizeof( void* ); // a hash node's links
		auto mapBytes = []( const auto& m ) {
			using Value = typename std::decay_t<decltype( m )>::value_type;
			return m.size() * ( sizeof( Value ) + kNode ) + m.bucket_count() * sizeof( void* );
		};
		size_t n = world.estimatedBytes() + mirror.bytes() + mapBytes( objectSync ) + mapBytes( affectors ) +
				   joints.bytes() + mapBytes( jointNetworks ) + mapBytes( slots );
		for ( const auto& kv : objectSync )
		{
			const Box3DObjectSync& os = kv.second;
			n += os.bodies.capacity() * sizeof( Box3DBodyMirror* ) + mapBytes( os.byName ) +
				 mapBytes( os.stickyNames ) + os.overridesReported.capacity();
		}
		for ( const auto& kv : slots )
			n += kv.second.capacity() * sizeof( Box3DPointSlot );
		return n + writeItems.capacity() * sizeof( Box3DWriteItem ) + moves.capacity() * sizeof( b3dop::BodyMove ) +
			   stepEvents.capacity() * sizeof( b3dop::BodyMove ) + movedBodies.capacity() +
			   movePose.capacity() * sizeof( uint32_t ) + glueSlots.capacity() * sizeof( Box3DGlueSlot ) +
			   looseGlueNodes.capacity() * sizeof( int ) + impulseEvents.capacity() * sizeof( b3dop::ContactImpulse ) +
			   impactGroups.capacity() * sizeof( Box3DImpactGroup ) +
			   touchEvents.capacity() * sizeof( b3dop::TouchEvent ) + mapBytes( touchStates ) +
			   ( touchFresh.capacity() + touchTransient.capacity() ) * sizeof( uint64_t ) +
			   touchTracked.capacity() * sizeof( int ) + pointWrites.capacity() * sizeof( Box3DPointWrite ) +
			   deletions.capacity() * sizeof( Box3DDeletion );
	}

	std::mutex mutex;

	// Current: its object was visited by the latest sync and it carries the
	// object's liveStamp. (m.sync is valid here: records are only erased after
	// their unvisited bodies are removed.)
	bool isLive( const Box3DBodyMirror& m ) const
	{
		return m.sync && m.sync->visited == syncStamp && m.stamp == m.sync->liveStamp;
	}

	// Last stepped exactly one timestep before `now` (as a difference, so it does
	// not matter whether the engine reports the start or end of the step).
	bool canContinue( double now, double timestep ) const
	{
		if ( !stamped )
			return false;
		const double tol = 1e-3 * ( timestep > 0.0 ? timestep : 1.0 );
		const double d = ( now - stampTime ) - timestep;
		return ( d < 0 ? -d : d ) <= tol;
	}
};
